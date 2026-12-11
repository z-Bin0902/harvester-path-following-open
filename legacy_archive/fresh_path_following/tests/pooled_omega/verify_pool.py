"""Audit sensor lags, causal returns, checkpoint lineage and blind paired steering."""
from collections import Counter
import csv
from pathlib import Path
import h5py
import numpy as np

from train_pool import OUT, ROOT, read, write, hashfile, load_array, measure, group


def csv_table(path, rows):
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with path.open("w",encoding="utf-8-sig",newline="") as dest:
        writer=csv.DictWriter(dest,fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def legacy():
    p=ROOT/'results/online_omega_bends_20261207'
    def rows(name):
        with (p/'scores'/name).open(encoding='utf-8-sig') as src:
            return list(csv.DictReader(src))
    final=[x for x in rows('learning.csv') if x['stage']=='6']
    updates=[x for x in rows('loss.csv') if x['section']=='train' and x['arm']=='turn']
    counts={}
    for seed in ['17831','27367','39079']:
        q=[x for x in updates if f'/s{seed}/' in x['path']]
        counts[seed]=dict(updates=len(q),used=sum(int(x['samples']) for x in q))
    lags=[]
    for native in sorted((p/'runs/acute').glob('*/probe/trajectory.csv')):
        z=np.genfromtxt(native,delimiter=',',names=True)
        du=np.diff(z['rear_command_rad']);da=np.diff(z['rear_actual_rad'])
        coeff=[np.corrcoef(du[:len(du)-i],da[i:])[0,1] for i in range(13)]
        peak=int(np.argmax(coeff))
        lags.append(dict(case=native.parent.parent.name,lag_s=.2*peak,correlation=float(coeff[peak])))
    fit=load_array(p/'runs/train/turn/s17831/t1/fits.csv',9)
    f1=fit[fit[:,1]==1]
    pretraining=ROOT/'results/rl13_shared_omega_20261130/ppo'
    first15=[read(pretraining/f'u{j:02d}/update.json') for j in range(1,16)]
    return dict(min_steps=min(int(x['steps']) for x in final),max_steps=max(int(x['steps']) for x in final),
                original_ppo15_eligible_actions=sum(x['ticks'] for x in first15),original_ppo15_rollouts=6*len(first15),
                chains=len(final),turn_by_seed=counts,example_first_action_s=float(f1[:,0].min()),
                example_last_action_s=float(f1[:,0].max()),first_commit_s=round(float(f1[:,0].max())+.2,6),
                lags=lags,old_10s=.97**50,old_20s=.97**100,new_10s=.995**50,new_20s=.995**100)


def audit_ticks(folder, baseline_scale, gamma):
    v=read(folder/'result.json');x=load_array(folder/'ticks.csv',14)
    np.testing.assert_allclose(x[:,0],.2*np.arange(len(x)),atol=1e-7)
    assert v['steps']==len(x)-1
    if v['known']:
        assert x[-1,0]<=v['stop_s']+1e-7 and v['command_error']<1e-10
    angles=np.clip(x[:,10]+baseline_scale*.1*x[:,8],-baseline_scale,baseline_scale)
    np.testing.assert_allclose(angles,x[:,9],rtol=0,atol=1e-9)
    flags=x[:,4]>.5
    if v['origin']=='warm':
        mask=flags & (x[:,12]==0)
        if np.any(mask):
            np.testing.assert_allclose(x[mask,5],x[mask,13],atol=2e-6,rtol=0)
    with h5py.File(folder/'run.mat') as raw:
        z=np.asarray(raw['obs'])
        assert z.shape==(len(x),31)
        signed=np.column_stack([z[:,0],z[:,1],x[:,10]/baseline_scale-z[:,5]])
        for j,d in enumerate([2,4,10]):
            lag=z[:,22+3*j:25+3*j]
            np.testing.assert_allclose(lag[:d],0.,atol=1e-13)
            if len(x)>d:np.testing.assert_allclose(lag[d:],signed[:-d],atol=1e-9,rtol=1e-9)
    fits=load_array(folder/'updates.csv',11)
    windows=load_array(folder/'windows.csv',5)
    used=0;fitted=[0,0,0];used_mask=np.zeros(len(x),bool)
    for commit,idx,n,version,l1,l2,l3,kl,loss,avg,epochs in fits:
        w=windows[(abs(windows[:,1]-commit)<1e-7)&(windows[:,2]==idx)]
        assert len(w)==1
        valid=flags&(x[:,0]>=w[0,0]-1e-8)&(x[:,0]<commit-1e-8)
        assert int(valid.sum())==n and np.unique(x[valid,12]).size==1
        assert not np.any(used_mask & valid)
        used_mask|=valid
        rewards=x[valid,11]
        returns=np.zeros(len(rewards))
        g=0.
        for k in range(len(returns)-1,-1,-1):
            g=rewards[k]+gamma*g;returns[k]=g
        np.testing.assert_allclose(returns.mean(),avg,atol=3e-7)
        assert kl<=.018+1e-9 and 0<=epochs<=3 and np.isfinite(loss)
        used+=int(n)
        fitted=[a+int(b>1e-10) for a,b in zip(fitted,(l1,l2,l3))]
    assert used==v['fit_actions'] and used<=v['observed_actions']
    if v['mode']=='eval':
        assert len(fits)==0 and np.max(abs(x[:,6]))==0
    sg=load_array(folder/'segments.csv',4)
    turn=np.zeros(len(x),bool);arc=turn.copy();exit_window=turn.copy()
    for j in range(v['planned_turns']):
        station=x[:,1]
        b=sg[8*j+np.array([1,4,5,8]),0]
        turn|=(station>=b[0])&(station<b[3])
        arc|=(station>=b[1])&(station<b[2])
        crossed=np.flatnonzero(flags & (station>=b[3]))
        if len(crossed):
            out=x[crossed[0],0]
            exit_window|=(x[:,0]>=out)&(x[:,0]<out+6-1e-8)
    phases=dict(fit_arc=int(sum(used_mask & arc)),fit_other_turn=int(sum(used_mask & turn & ~arc)),
                fit_exit=int(sum(used_mask & ~turn & exit_window)),fit_straight=int(sum(used_mask & ~turn & ~exit_window)))
    assert sum(phases.values())==used
    return dict(fits=len(fits),samples=used,layer_updates=fitted,phases=phases)


def prefix(parent,learned):
    hold=load_array(parent/'ticks.csv',14);up=load_array(learned/'ticks.csv',14)
    events=load_array(learned/'updates.csv',11)
    row=dict(exposed=False,gate_s=None,state_difference=None,command_difference=None)
    if not len(events):
        # A vehicle that already failed on the approach has no first-turn update.
        assert len(hold)==len(up)
        np.testing.assert_allclose(hold[:,:13],up[:,:13],atol=1e-9,rtol=0)
        return row
    assert len(events)==1
    gate=events[0,0];kept=hold[:,0]<gate-1e-8;other=up[:,0]<gate-1e-8
    np.testing.assert_array_equal(hold[kept,0],up[other,0])
    diff_cmd=float(np.max(abs(hold[kept,9]-up[other,9]),initial=0))
    assert diff_cmd<1e-10
    for z in [hold,up]:
        assert np.max(abs(z[z[:,0]>=gate-1e-8,6]),initial=0)<1e-13
    dirs=[parent,learned];hist=[]
    for f in dirs:
        if not read(f/'result.json')['known']:
            break
        with h5py.File(f/'run.mat') as native:
            q=native['r/logs/truth'];t=np.asarray(q['t']).ravel()
            state=np.asarray(q['values'])[:18,:].T
            inds=np.searchsorted(t,up[other,0]+1e-9,side='right')-1
            assert max(abs(t[inds]-up[other,0]))<1e-7
            hist.append(state[inds])
    delta=None
    if len(hist)==2:
        delta=float(np.max(abs(hist[0]-hist[1]),initial=0));assert delta<1e-8
    return dict(exposed=True,gate_s=gate,command_difference=diff_cmd,state_difference=delta)


def verify():
    plan=read(OUT/'protocol.json')
    scores=OUT/'scores';scores.mkdir(exist_ok=True)
    for name,value in read(OUT/'implementation.json').items():
        assert hashfile(ROOT/name)==value,name
    checksum=hashfile(OUT/'protocol.json')
    cases=[];turns=[];chains=[];comparisons=[];initial_pairs=[];checkpoints=[];policy_updates=[]
    seen={};all_training={};layer_changes=np.zeros(3,int)
    totals=Counter();full_checkpoints={}
    for seed in plan['seeds']:
        for origin in plan['origins']:
            chain=read(OUT/f'chains/{origin}/{seed}/finished.json')
            blind=read(OUT/f'chains/{origin}/{seed}/blind.json')
            hist=chain['history'];total=0;fit=0;gates=0;previous=None;last_version=0;native_evals=0;phases=Counter();native_wall=0.
            assert hist[-1]['target']>=plan['min_steps'] and hist[-1]['target']<=plan['max_steps']
            assert [x['target'] for x in hist]==list(range(0,hist[-1]['target']+1,plan['check_every']))
            assert all(x['steps']>=x['target'] for x in hist)
            assert min(h['score']['objective'] for h in hist)==chain['best']['score']['objective']
            if chain['reason']=='validation_plateau':
                assert hist[-1]['since_material_improvement']>=plan['patience']
            else:
                assert chain['reason']=='interaction_budget' and hist[-1]['target']==plan['max_steps']
            train=OUT/f'runs/train/{origin}/{seed}'
            episodes=sorted(train.glob('*/result.json'))
            for i,f in enumerate(episodes,1):
                directory=f.parent;s=read(f);req=read(directory/'request.json');c=req['scene']
                native_wall+=s['wall_s']
                assert req['study_hash']==s['study_hash']==checksum
                assert req['parent']==str(previous or '') and s['start_ver']==last_version
                if previous:assert req['parent_sha256']==hashfile(previous)
                previous=directory/'state.mat';last_version=s['end_ver']
                sid=(seed,i)
                signature=(c,req['noise_seed'])
                if sid in seen:assert seen[sid]==signature
                else:seen[sid]=signature
                assert all(c['geometry']!=e['geometry'] for e in plan['val']+plan['test'])
                ids=all_training.setdefault(seed,set());ids.add(c['id'])
                result=audit_ticks(directory,np.deg2rad(32),plan['learner']['gamma'])
                layer_changes+=result['layer_updates']
                phases.update(result['phases'])
                for u in load_array(directory/'updates.csv',11):
                    policy_updates.append(dict(origin=origin,seed=seed,episode=i,steps=total+round(u[0]/.2),
                        samples=int(u[2]),version=int(u[3]),first_layer_l2=u[4],second_layer_l2=u[5],
                        output_layer_l2=u[6],kl=u[7],ppo_loss=u[8],mean_discounted_window_return=u[9]))
                fit+=result['samples'];gates+=result['fits'];total+=s['steps']
                totals['training']+=1;totals['complete_train']+=s['complete']
                score=measure(directory)
                for t in score.pop('turns'):
                    turns.append(dict(section='train',origin=origin,seed=seed,path=score['path'],**t))
                cases.append(dict(section='train',origin=origin,seed=seed,episode=i,total_steps=total,**score))
            assert total==chain['last']['steps'] and len(episodes)==chain['last']['episodes']
            for record in hist:
                if record['checkpoint']:
                    assert (ROOT / record['checkpoint']).exists()
                checkpoints.append(dict(origin=origin,seed=seed,step_target=record['target'],steps=record['steps'],
                                        episodes=record['episodes'],**record['score']))
                for v in record['cases']:
                    folder=OUT/v['path']; audit_ticks(folder,np.deg2rad(32),plan['learner']['gamma'])
                    native_evals+=1
                    cases.append(dict(section='validation',origin=origin,seed=seed,stage=record['target'],**{k:v[k] for k in v if k!='turns'}))
                    for t in v['turns']:turns.append(dict(section='validation',origin=origin,seed=seed,path=v['path'],**t))
            totals['validation']+=native_evals
            for kind,rows in blind.items():
                for v in rows:
                    folder=OUT/v['path'];audit_ticks(folder,np.deg2rad(32),plan['learner']['gamma'])
                    totals['blind']+=1
                    cases.append(dict(section='blind',branch=kind,origin=origin,seed=seed,**{k:v[k] for k in v if k!='turns'}))
                    for t in v['turns']:turns.append(dict(section='blind',origin=origin,seed=seed,branch=kind,path=v['path'],**t))
            for hold,up in zip(blind['hold'],blind['update']):
                v=prefix(OUT/hold['path'],OUT/up['path']);a=hold['turns'];b=up['turns']
                row=dict(origin=origin,seed=seed,case=up['case'],complete_hold=hold['complete'],complete_update=up['complete'],
                         planned=up['planned'],hold_retained=hold['retained'],update_retained=up['retained'],**v)
                if a and b:
                    for k in ['rms','arc','peak']:
                        if a[1][k] is not None and b[1][k] is not None:
                            row['bend2_'+k+'_delta']=b[1][k]-a[1][k]
                    row.update(hold_b2_retained=bool(a[1]['retained']),update_b2_retained=bool(b[1]['retained']))
                comparisons.append(row)
            for base,selected in zip(blind['initial'],blind['selected']):
                assert base['case']==selected['case']
                pair=dict(origin=origin,seed=seed,case=base['case'],initial_complete=base['complete'],
                          learned_complete=selected['complete'],planned=base['planned'],
                          initial_exits=base['retained'],learned_exits=selected['retained'])
                if base['complete'] and selected['complete']:
                    pair.update(rms_delta=selected['rms']-base['rms'],arc_delta=selected['arc']-base['arc'])
                initial_pairs.append(pair)
            chains.append(dict(origin=origin,seed=seed,steps=total,episodes=len(episodes),fit_actions=fit,updates=gates,
                               native_training_wall_minutes=native_wall/60,
                               best_steps=chain['best']['steps'],best_J=chain['best']['score']['objective'],
                               last_J=chain['last']['score']['objective'],stop=chain['reason'],**phases))
    for name,rows in [('chains',chains),('checkpoints',checkpoints),('cases',cases),('turns',turns),
                      ('policy_updates',policy_updates),('paired_first_update',comparisons),('paired_initial_final',initial_pairs)]:
        csv_table(scores/(name+'.csv'),rows)
    blind_stats={}
    for origin in plan['origins']:
        blind_stats[origin]={}
        for branch in ['initial','selected','hold','update']:
            rows=[x for x in cases if x['section']=='blind' and x['origin']==origin and x['branch']==branch]
            blind_stats[origin][branch]=group(rows)
    incidents=[]
    for c in cases:
        s=read(OUT/c['path']/'result.json')
        if not s['complete'] or s['faults'] or s['fallback'] or np.any(s['violations']):
            incidents.append(dict(section=c['section'],origin=c['origin'],seed=c['seed'],case=c['case'],path=c['path'],
                                  known=s['known'],reason=s['reason'],faults=s['faults'],fallback=s['fallback'],violations=s['violations']))
    csv_table(scores/'incidents.csv',incidents)
    began=min(f.stat().st_mtime for f in (OUT/'runs/validation/000000').rglob('request.json'))
    ended=max(f.stat().st_mtime for f in (OUT/'chains').glob('*/*/finished.json'))
    verify=dict(protocol_sha256=checksum,native_runs=len(cases),complete=sum(c['complete'] for c in cases),
                elapsed_from_first_validation_request_to_last_stop_minutes=(ended-began)/60,
                counts=dict(totals),training_steps=sum(c['steps'] for c in chains),training_fit_actions=sum(c['fit_actions'] for c in chains),
                training_updates=sum(c['updates'] for c in chains),trained_layer_updates=layer_changes.tolist(),blind=blind_stats,
                blind_pairs=len(comparisons),exposed=sum(x['exposed'] for x in comparisons),
                unknown=sum(not c['known'] for c in cases),old=legacy())
    write(OUT/'verification.json',verify)
    return verify


if __name__=='__main__':
    verify()
