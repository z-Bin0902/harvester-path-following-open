"""Recompute true header error and compare four separately simulated controllers."""
import argparse
from collections import Counter
from pathlib import Path
import time

import numpy as np

from speed_omega import ARMS, BASE_HASH, EPS, FAST_HASH, KEYS, OUT, ROOT, SPEEDS, audit_weights, digest, read, save
from omega_score import COUNTS, audit, network, numeric_log, series, write_table

MAIN = ('switch1','switch2','switch3','switch4','switch','middle1','middle2','middle','turns')
PHASES = (*MAIN,'initial','straight','omega1','omega2','other_turn','exit1','exit2','exit')
OVERVIEW = ('switch','middle','turns')
REFS = ('before','fixed','mhe')
STATE = [0,1,2,3,4,5,8,9,10,11,12,13,14,15,6,7,33,34]


def add_middle(row):
    phases = ('middle1','middle2','middle')
    if not row['known_diagnostics']:
        for ph in phases:
            for field in ('cm','peak_cm','within5_pct','ticks'): row[f'{ph}_{field}']=None
        return
    folder=Path(row['source']); tr=series(folder); st=tr['s_truth_m']; error=100*tr['ey_truth_m']
    seg=np.loadtxt(folder/'segments.csv',delimiter=','); first,second=seg[[4,12]]
    assert first[2]==first[3] and second[2]==second[3] and abs(first[2]+second[2])<1e-12
    masks=[];finished=[]
    for start,length,_,_ in (first,second):
        masks.append((st>=start)&(st<start+length));finished.append(bool((st>=start+length).any()))
    assert not (masks[0]&masks[1]).any()
    for ph,mask,done in zip(phases,[*masks,masks[0]|masks[1]],[*finished,all(finished)]):
        vals=error[mask];row[ph+'_ticks']=len(vals)
        ok=done and len(vals)>0
        row[ph+'_cm']=float(np.sqrt(np.mean(vals**2))) if ok else None
        row[ph+'_peak_cm']=float(max(abs(vals))) if ok else None
        row[ph+'_within5_pct']=float(100*np.mean(abs(vals)<=5)) if ok else None
    if row['turns_cm'] is not None:
        turn=((st>=seg[1,0])&(st<seg[8,0]))|((st>=seg[9,0])&(st<seg[16,0]))
        sw=np.logical_or.reduce([(st>=seg[i,0])&(st<seg[i,0]+seg[i,1]) for i in (3,5,11,13)])
        mid=masks[0]|masks[1]; remaining=turn&~(mid|sw)
        assert not (mid&sw).any() and np.all(turn[mid|sw])
        assert row['turns_ticks']==turn.sum() and row['switch_ticks']==sw.sum()
        rebuilt=(row['switch_cm']**2*sw.sum()+row['middle_cm']**2*mid.sum()+np.sum(error[remaining]**2))/turn.sum()
        assert abs(rebuilt**.5-row['turns_cm'])<1e-7


def diff_arrays(a,b):
    if a.shape!=b.shape: return None
    assert np.all(np.isfinite(a)) and np.all(np.isfinite(b))
    return float(np.max(np.abs(a-b)))


def low_replay(base,scheduled):
    record=dict(case_id=base['case_id'],speed=base['speed'],same_termination=(base['termination']==scheduled['termination']),
                both_completed=base['completed'] and scheduled['completed'],same_limits=all(base[k]==scheduled[k] for k in COUNTS),
                compared=False,exact=False,retained=False,ticks=0,plant_samples=0)
    if not (base['known_diagnostics'] and scheduled['known_diagnostics']):return record
    a,b=(Path(r['source']) for r in (base,scheduled))
    assert not (a/'run.mat').samefile(b/'run.mat')
    z,w=(series(f) for f in (a,b)); pa,pb=(np.loadtxt(f/'trace.csv',delimiter=',',ndmin=2) for f in (a,b))
    keys=['/r/logs/truth/t','/r/logs/truth/values']
    plant=[]
    for d,trace in ((a,z),(b,w)):
        v=numeric_log(d/'run.mat',keys);tt=v[keys[0]].ravel();use=tt<=trace['t_s'][-1]+1e-8
        plant.append((tt[use],v[keys[1]][STATE][:,use]))
    assert z.dtype.names==w.dtype.names
    diff={k:diff_arrays(z[k],w[k]) for k in z.dtype.names}
    diff.update(policy_trace=diff_arrays(pa,pb),plant_time=diff_arrays(plant[0][0],plant[1][0]),
                physical_states=diff_arrays(plant[0][1],plant[1][1]),
                real_wheel_rad=diff_arrays(plant[0][1][14],plant[1][1][14]))
    stage=[abs(base[ph+'_cm']-scheduled[ph+'_cm']) for ph in PHASES if base[ph+'_cm'] is not None and scheduled[ph+'_cm'] is not None]
    same_phases=all((base[ph+'_cm'] is None)==(scheduled[ph+'_cm'] is None) for ph in PHASES)
    valid=all(v is not None for v in diff.values()) and same_phases
    stage_max=max(stage,default=None)
    record.update(compared=True,ticks=len(pa),plant_samples=len(plant[0][0]),exact=valid and max(diff.values())==0,
                  max_phase_rms_diff_cm=stage_max,max_command_diff_rad=diff['delta_cmd_rad'],
                  max_actual_wheel_diff_rad=diff['real_wheel_rad'],max_lateral_diff_m=diff['ey_truth_m'],
                  max_physical_state_diff=diff['physical_states'],max_observation_action_log_diff=diff['policy_trace'])
    record['retained']=bool(valid and record['same_termination'] and record['same_limits'] and record['both_completed']
                            and max(diff.values())<=1e-8 and stage_max is not None and stage_max<=EPS)
    return record


def check_case(c,p,nets):
    folder=OUT/'test'/c['level']/c['case_id'];cache=OUT/'case_audits'/(c['case_id']+'.json')
    fingerprints={arm:{n:digest(folder/arm/n) for n in ('result.json','request.json','run.mat') if (folder/arm/n).exists()} for arm in ARMS}
    if cache.exists():
        rec=read(cache)
        if rec['files']==fingerprints and rec['protocol_sha256']==digest(OUT/'protocol.json'):return rec
    ftab={'before':nets['original'],'scheduled':nets['fast' if c['speed_mps']==2. else 'original']}
    rows=[]
    for arm in ARMS:
        row=audit(c,arm,ftab,study=OUT);add_middle(row)
        row.update(radius_m=c['R_m'],row_m=c['row_m'],spacing_m=c['spacing_m'],transition_m=c['transition_m'],
                   ey0_cm=100*c['ey_m'],heading0_deg=c['heading_deg'])
        if arm in ftab: row['network_sha256']=ftab[arm][1]
        rows.append(row)
    logged=[r for r in rows if r['known_diagnostics']]
    assert len({r['path_sha256'] for r in logged})<=1 and len({r['state_sha256'] for r in logged})<=1
    rec=dict(files=fingerprints,protocol_sha256=digest(OUT/'protocol.json'),rows=rows,
             replay=low_replay(rows[0],rows[1]) if c['speed_mps']<2. else None)
    save(cache,rec);return rec


def avg(values):
    return float(np.mean(values)) if values else None


def tables(p,rows):
    by={(r['case_id'],r['arm']):r for r in rows}
    four=[];paired=[];status=[];per_path=[];joint=[]
    for speed in SPEEDS:
        ids=[c['case_id'] for c in p['test'] if c['speed_mps']==speed]
        for arm in ARMS:
            own=[by[i,arm] for i in ids];known=[r for r in own if r['known_diagnostics']]
            status.append(dict(speed=speed,arm=arm,total=len(ids),completed=sum(r['completed'] for r in own),
                clean=sum(r['safe'] for r in own),unknown=len(own)-len(known),
                fallback_paths=sum(r['fallback_count']>0 for r in known),**{k:sum(r[k] for r in known) for k in COUNTS}))
        for ph in PHASES:
            key=ph+'_cm';ok=[i for i in ids if all(by[i,a][key] is not None for a in ARMS)]
            ent=dict(speed=speed,phase=ph,n=len(ok),total=len(ids),clean_n=sum(all(by[i,a]['safe'] for a in ARMS) for i in ok))
            for a in ARMS:
                group=[by[i,a] for i in ok];ent[a+'_cm']=avg([r[key] for r in group]);ent[a+'_peak_cm']=max((r[ph+'_peak_cm'] for r in group),default=None)
                ent[a+'_within5_pct']=avg([r[ph+'_within5_pct'] for r in group]);ent[a+'_worst_rms_cm']=max((r[key] for r in group),default=None)
            ent['beats_both']=sum(all(by[i,'scheduled'][key]<by[i,ref][key]-EPS for ref in ('fixed','mhe')) for i in ok)
            four.append(ent)
            for ref in REFS:
                pair=[i for i in ids if by[i,'scheduled'][key] is not None and by[i,ref][key] is not None]
                ds=[by[i,'scheduled'][key]-by[i,ref][key] for i in pair]
                paired.append(dict(speed=speed,phase=ph,reference=ref,n=len(ds),total=len(ids),
                    scheduled_cm=avg([by[i,'scheduled'][key] for i in pair]),reference_cm=avg([by[i,ref][key] for i in pair]),
                    delta_cm=avg(ds),wins=sum(x < -EPS for x in ds),ties=sum(abs(x)<=EPS for x in ds),losses=sum(x>EPS for x in ds)))
            if speed==2. and ph in MAIN:
                for i in ids:
                    rec=dict(case_id=i,phase=ph,**{a+'_cm':by[i,a][key] for a in ARMS})
                    rec['beats_both']=bool(i in ok and all(by[i,'scheduled'][key]<by[i,ref][key]-EPS for ref in ('fixed','mhe'))) if i in ok else None
                    per_path.append(rec)
        for name,phases in (('all_three',OVERVIEW),('each_of_four',MAIN[:4])):
            ok=[i for i in ids if all(by[i,a][ph+'_cm'] is not None for a in ARMS for ph in phases)]
            win=[i for i in ok if all(by[i,'scheduled'][ph+'_cm']<by[i,a][ph+'_cm']-EPS for a in ('fixed','mhe') for ph in phases)]
            joint.append(dict(speed=speed,comparison=name,n=len(ok),simultaneous_wins=len(win),paths=win))
    return four,paired,status,per_path,joint


def main(watch):
    p=read(OUT/'protocol.json');audit_weights(p)
    nets={k:network(ROOT/v['file']) for k,v in p['weights'].items()}
    assert nets['original'][1]==BASE_HASH and nets['fast'][1]==FAST_HASH
    cases=list(p['test']);pending=sorted(cases,key=lambda c:(-c['speed_mps'],c['case_id'])); records=[]
    while pending:
        ready=[c for c in pending if all((OUT/'test'/c['level']/c['case_id']/arm/'result.json').exists() for arm in ARMS)]
        if not ready:
            if not watch:raise RuntimeError('Incomplete four-arm test at '+pending[0]['case_id'])
            time.sleep(5);continue
        for c in ready:
            records.append(check_case(c,p,nets));pending.remove(c)
            print('Verified four native runs',c['case_id'],len(records),'of',len(cases),flush=True)
    if watch:
        while not (OUT/'done.json').is_file():time.sleep(.4)
    done=read(OUT/'done.json');lock=read(OUT/'design_lock.json');assert lock['protocol_sha256']==done['protocol_sha256']==digest(OUT/'protocol.json')
    assert read(OUT/'native_geometry.json')['count']==8
    assert len({tuple(c[k] for k in KEYS) for c in cases})==8
    assert all(digest(ROOT/f)==d for f,d in p['excluded_manifests'].items())
    req=list((OUT/'test').glob('*/*/*/request.json'));assert len(req)==128 and min(f.stat().st_mtime for f in req)>=(OUT/'design_lock.json').stat().st_mtime-2
    for geom in p['geometries']:
        group=[c for c in cases if c['case_id'].startswith(geom['case_id'])];assert {c['speed_mps'] for c in group}==set(SPEEDS)
        assert len({(c['ey_m'],c['heading_deg']) for c in group})==1
    rows=[r for obj in records for r in obj['rows']];assert len(rows)==done['runs']==128
    logged=[r for r in rows if r['known_diagnostics']];assert logged and np.ptp([r['tire_check'] for r in logged])<1e-6
    parity=[obj['replay'] for obj in records if obj['replay'] is not None];assert len(parity)==24
    four,pairs,status,detail,joint=tables(p,rows)
    for name,data in [('phase_scores',rows),('four_controllers',four),('paired',pairs),('completion',status),('high_paths',detail),('low_replay',parity)]:
        write_table(OUT/(name+'.csv'),data)
    stats=dict(conditions=len(cases),geometries=len(p['geometries']),test_runs=len(rows),native_logs=len(logged),
        terminations=dict(Counter(r['termination'] for r in rows)),training_updates=0,excluded_manifests=len(p['excluded_manifests']),
        archived_geometries=p['archived_geometries'],native_checkpoints_verified={k:v[1] for k,v in nets.items()},
        actor_commands_verified=sum(r.get('policy_ticks',0) for r in rows),max_replayed_command_deg=max(r.get('actor_replay_deg',0) for r in logged),
        max_error_rebuild_m=max(r['header_reconstruction_m'] for r in logged),joint=joint,
        low_parity_cases=len(parity),identical_low=sum(r['exact'] for r in parity),retained_low=sum(r['retained'] for r in parity),
        low_actions=sum(r['ticks'] for r in parity),low_plant_samples=sum(r['plant_samples'] for r in parity),
        max_low_phase_difference_cm=max((r['max_phase_rms_diff_cm'] for r in parity if r.get('max_phase_rms_diff_cm') is not None),default=None),
        max_low_command_difference_rad=max((r['max_command_diff_rad'] for r in parity if r.get('max_command_diff_rad') is not None),default=None))
    save(OUT/'audit.json',stats)


if __name__=='__main__':
    cli=argparse.ArgumentParser();cli.add_argument('--watch',action='store_true');main(cli.parse_args().watch)
