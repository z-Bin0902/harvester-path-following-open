"""Audit native truth, compare paired complete phases, and preserve failure denominators."""
from pathlib import Path
import time
import numpy as np
from shared_plan import ARMS, OUT, ROOT, SPEEDS, START, SW, WAVES, digest, immutable, read, save
from omega_score import COUNTS, audit, network, series, write_table
from score_fluctuation import PHASES, expected_environment, operational, speed_series, speed_stats
from speed_score import add_middle

REFS=('before','fixed','mhe')
EPS=1e-6


def exit_recovery(row):
    result={}
    if row['known_diagnostics']:
        f=ROOT / row['source']
        tr=series(f);s=tr['s_truth_m'];ey=100*tr['ey_truth_m']
        seg=np.loadtxt(f/'segments.csv',delimiter=',')
        for i,segidx in enumerate((8,16),1):
            if row[f'exit{i}_cm'] is None:continue
            start=np.flatnonzero(s>=seg[segidx,0])[0]
            error=ey[start:start+30]
            assert len(error)==30 and abs(np.sqrt(np.mean(error**2))-row[f'exit{i}_cm'])<1e-7
            # Staying through the end with >=5 consecutive 0.2-s sample intervals of support.
            # A run must enter by t=4.8 s to verify this in the last sample at 5.8 s.
            outside=np.flatnonzero(abs(error)>5.)
            first=int(outside[-1]+1) if len(outside) else 0
            result[i]=float(.2*first) if first<=24 else None
    for i in (1,2):row[f'exit{i}_sustained_5cm_s']=result.get(i)


def checked(c,a,nets,p_hash):
    folder=OUT/'test'/c['level']/c['case_id']/a
    if not (folder/'result.json').exists():return None
    cache=OUT/'verified'/c['case_id']/(a+'.json')
    # Bind score to original files; native driver writes result after all traces are available.
    manifest={k:digest(folder/k) for k in ('request.json','result.json','run.mat','series.csv','segments.csv','trace.csv') if (folder/k).is_file()}
    if cache.exists():
        result=read(cache)
        assert result['manifest']==manifest and result['protocol_sha256']==p_hash
        return result['row']
    r=audit(c,a,nets,study=OUT,environment_at=lambda t:expected_environment(c,t))
    add_middle(r);operational(r);exit_recovery(r)
    r.update(source_id=c['source_id'],wave=c['wave'],force_n=c['force_n'])
    if a in nets:r['network_sha256']=nets[a][1]
    if r['known_diagnostics']:
        tr,vx,sens=speed_series(folder)
        r.update(speed_stats(tr,vx,sens,c['speed_mps']))
        res=read(folder/'result.json');assert res['force_input_max_error_n']<1e-7
    save(cache,dict(manifest=manifest,protocol_sha256=p_hash,row=r))
    return r


def avg(values):
    return float(np.mean(values)) if len(values) else None


def aggregate(rows,plan):
    by={(r['case_id'],r['arm']):r for r in rows}
    assert len(by)==len(rows)==4*len(plan['test'])
    stages=[];pairs=[];status=[];per_path=[];recovery=[];same=[]
    for c in plan['test']:
        case=c['case_id']
        for k in PHASES:
            per_path.append(dict(case_id=case,speed=c['speed_mps'],wave=c['wave'],phase=k,
                 **{a+'_cm':by[case,a][k+'_cm'] for a in ARMS}))
    for v in SPEEDS:
        for w in (*WAVES,'all'):
            ids=[c['case_id'] for c in plan['test'] if c['speed_mps']==v and (w=='all' or c['wave']==w)]
            for a in ARMS:
                group=[by[i,a] for i in ids];known=[r for r in group if r['known_diagnostics']]
                status.append(dict(speed=v,wave=w,arm=a,n=len(group),completed=sum(r['completed'] for r in group),
                    safe=sum(r['safe'] for r in group),unknown=len(group)-len(known),
                    fallback_runs=sum(r['fallback_count']>0 for r in known),**{k:sum(r[k] for r in known) for k in COUNTS},
                    mean_actual_p05=avg([r['v05'] for r in known]),mean_actual_p95=avg([r['v95'] for r in known]),
                    mean_speed_rms_dev=avg([r['v_rms_dev'] for r in known])))
            for ph in PHASES:
                k=ph+'_cm'
                four=[i for i in ids if all(by[i,a][k] is not None for a in ARMS)]
                rr=dict(speed=v,wave=w,phase=ph,n=len(four),total=len(ids),paired_ids=' '.join(four),
                        **{a+'_cm':avg([by[i,a][k] for i in four]) for a in ARMS})
                rr['wins_vs_both_mpc']=sum(all(by[i,'trained'][k]<by[i,a][k]-EPS for a in ('fixed','mhe')) for i in four)
                stages.append(rr)
                for ref in REFS:
                    shared=[i for i in ids if all(by[i,a][k] is not None for a in ('trained',ref))]
                    changes=[by[i,'trained'][k]-by[i,ref][k] for i in shared]
                    clean=[i for i in shared if by[i,'trained']['safe'] and by[i,ref]['safe']]
                    pairs.append(dict(speed=v,wave=w,phase=ph,reference=ref,n=len(shared),total=len(ids),
                        trained_cm=avg([by[i,'trained'][k] for i in shared]),reference_cm=avg([by[i,ref][k] for i in shared]),
                        delta_cm=avg(changes),wins=sum(x < -EPS for x in changes),ties=sum(abs(x)<=EPS for x in changes),
                        losses=sum(x>EPS for x in changes),clean_n=len(clean),clean_delta_cm=avg([by[i,'trained'][k]-by[i,ref][k] for i in clean])))
                if w!='all':
                    # Same eight geometry identities across force levels, where all four arms have this stage at all strengths.
                    sources=[c['source_id'] for c in plan['test'] if c['wave']==w and c['speed_mps']==v]
                    valid=[i for i in sources if all(by[i+'_'+w0,a][k] is not None for w0 in WAVES for a in ARMS)]
                    same.append(dict(speed=v,wave=w,phase=ph,n=len(valid),
                        **{a+'_cm':avg([by[i+'_'+w,a][k] for i in valid]) for a in ARMS}))
            for j in (1,2):
                eligible=[i for i in ids if all(by[i,a][f'exit{j}_cm'] is not None for a in ARMS)]
                for a in ARMS:
                    vals=[by[i,a][f'exit{j}_sustained_5cm_s'] for i in eligible]
                    ok=[x for x in vals if x is not None]
                    recovery.append(dict(speed=v,wave=w,exit=j,arm=a,completed_exit=len(vals),retained_5cm=len(ok),
                                unconfirmed=len(vals)-len(ok),median_among_confirmed=float(np.median(ok)) if ok else None))
    guard=[]
    for q in pairs:
        if q['wave']=='all' or q['reference']!='before':continue
        v=q['speed'];ph=q['phase']
        if v==2:
            if ph!='exit':continue
            tol=max(.75,.03*q['reference_cm'])
        elif ph in ('turns_exit','exit','straight'):
            tol=max(.15 if ph=='straight' else .25,.05*q['reference_cm'])
        else:continue
        delta=q['delta_cm']
        guard.append(dict(speed=v,wave=q['wave'],phase=ph,n=q['n'],total=q['total'],before_cm=q['reference_cm'],trained_cm=q['trained_cm'],
             delta_cm=delta,limit_increase_cm=tol,passes=bool(q['n']==q['total'] and delta<=tol+1e-9)))
    for name,table in [('phase_scores',rows),('phase_means',stages),('paired_changes',pairs),('completion',status),('per_path',per_path),
                       ('retention',guard),('exit_recovery',recovery),('same_paths_all_strengths',same)]:
        write_table(OUT/(name+'.csv'),table)
    return guard


def main():
    p=read(OUT/'protocol.json');ph=digest(OUT/'protocol.json')
    while not (OUT/'export_lock.json').exists():time.sleep(2)
    lock=read(OUT/'lock.json');nets={'before':network(START),'trained':network(ROOT / lock['selected']['actor'])}
    assert nets['trained'][1]==lock['selected']['sha256'] and ph==lock['protocol_sha256']
    pending=[(c,a) for c in p['test'] for a in ARMS];rows=[]
    while pending:
        remaining=[]
        for c,a in pending:
            row=checked(c,a,nets,ph)
            if row is None:remaining.append((c,a))
            else:rows.append(row)
        if len(remaining)<len(pending):print('Audited',len(rows),'of',4*len(p['test']),flush=True)
        pending=remaining
        if pending:time.sleep(5)
    while not (OUT/'done.json').exists():time.sleep(1)
    for c in p['test']:
        group=[r for r in rows if r['case_id']==c['case_id'] and r['known_diagnostics']]
        assert len({r['path_sha256'] for r in group})==len({r['state_sha256'] for r in group})==1
    rows.sort(key=lambda r:(r['case_id'],ARMS.index(r['arm'])))
    guard=aggregate(rows,p)
    clean=[r for r in rows if r['known_diagnostics']]
    immutable(OUT/'audit.json',dict(conditions=len(p['test']),runs=len(rows),usable_native_logs=len(clean),paired_path_and_initial_state=True,
        policy_actions_replayed=sum(r.get('policy_ticks',0) for r in clean),max_action_replay_diff_deg=max(r.get('actor_replay_deg',0) for r in clean),
        truth_error_reconstruction_m=max(r['header_reconstruction_m'] for r in clean),
        freeze_before_blind=True,protocol_sha256=ph,protected_cells_passed=sum(g['passes'] for g in guard),
        protected_cells=len(guard),mat_sha256=digest(OUT/'candidate.mat')))
    print('Verified all paired evaluations and saved phase comparisons',flush=True)


if __name__=='__main__':main()
