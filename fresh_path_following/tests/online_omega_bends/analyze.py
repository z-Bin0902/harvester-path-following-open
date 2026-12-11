"""Score actual header trajectories and audit the first-turn counterfactual."""
import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path
import sys

import h5py
import numpy as np

from serve import OUT, ROOT
from launch_final import hashfile, write

sys.path.insert(0,str(ROOT/'tests/fusion_continuous'))
# The native scoring functions interpolate the last band entry using the 6 s window.
from score import lasting_return, crossed
from score_final import table

ARMS=('probe','short','penalty','turn','critic','gae','band')
LABEL=dict(probe='不更新（同探索）',short='4 秒回报',penalty='加失败代价',turn='整弯回报',critic='加 Critic',gae='加 GAE',band='再加回带奖励')
def read(p):return json.loads(p.read_text())
def arr(path,cols):
    if not path.is_file() or path.stat().st_size==0:return np.empty((0,cols))
    return np.loadtxt(path,delimiter=',',ndmin=2)
def csvrows(path):
    with path.open(encoding='utf-8-sig',newline='') as g:return list(csv.DictReader(g))
def mag(a):return float(np.max(np.abs(a),initial=0))
def rms(a):return float(np.sqrt(np.mean(a*a)))
def at(f,channel,t):
    q=f['r/logs/'+channel];times=q['t'][()].ravel()
    ix=np.searchsorted(times,t+1e-9,side='right')-1
    assert np.all(ix>=0) and mag(times[ix]-t)<1e-7
    return q['values'][()].reshape(-1,len(times)).T[ix]
def measure(row,key,e,mask,full):
    row[key+'_n']=int(mask.sum())
    if full and mask.any():
        row[key+'_rms_cm']=rms(e[mask]);row[key+'_max_cm']=mag(e[mask])
def case(folder,p,section,make_trace):
    job=read(folder/'request.json');s=read(folder/'result.json');scene=job['scene']
    assert s['checkpoint']==p['release']['sha256'] and s['study_hash']==hashfile(OUT/'protocol.json')
    base=dict(section=section,case=scene['id'],arm=job['arm'],path=str(folder.relative_to(OUT)),
              complete=s['complete'],known=s['known'],termination=s['termination'],faults=s['faults'],
              fallback=s['fallback'],violations=sum(s['violations']),steps=s['steps'],updates=s['updates'],
              penalized=s['penalized'],turns=scene['turns'])
    turns=[dict(section=section,case=scene['id'],arm=job['arm'],turn=j+1,retained=False,exit_observed=False) for j in range(scene['turns'])]
    ticks=arr(folder/'ticks.csv',17);updates=arr(folder/'updates.csv',10);events=arr(folder/'events.csv',5)
    fit=arr(folder/'fits.csv',9)
    if len(fit):
        assert np.isfinite(fit).all()
        for gg in np.unique(fit[:,1]):
            rows=fit[fit[:,1]==gg]
            learning=job['arm'];short=learning in ('short','penalty');with_v=learning in ('critic','gae','band')
            target=rows[-1,4] if with_v else 0.
            prev=0.; lam=p['learner']['lambda'] if learning in ('gae','band') else 1.
            for k in range(len(rows)-1,-1,-1):
                _,_,_,v,vn,reward,logged_target,logged_adv,_=rows[k]
                if short and (k+1)%p['learner']['window']==0:target=0.
                dec=p['learner']['gamma'];target=reward+dec*target
                prev=reward+dec*vn-v+dec*lam*prev if with_v else target
                np.testing.assert_allclose([target,prev],[logged_target,logged_adv],atol=2e-8,rtol=1e-9)
    if not s['known']:
        base.update(faults=None,fallback=None,violations=None)
        return base,turns,{}
    tr=np.genfromtxt(folder/'series.csv',names=True,delimiter=',',ndmin=1)
    t=tr['t_s']; station=tr['s_truth_m']
    with h5py.File(folder/'run.mat') as m:
        phy=at(m,'truth',t);cmd=at(m,'applied',t)[:,0];ct=at(m,'controller',t)
        assert m['r/meta/truth_isolation_wiring_verified'][()].item()
        np.testing.assert_allclose(np.rad2deg([m['r/analysis_meta/'+k][()].item() for k in ('uMax','rateMax','deltaPhysicalMax','physicalRateMax')]),[32,16,33,16],atol=1e-7)
        off=s['header_offset']-phy[:,39];hx=phy[:,0]+off*np.cos(phy[:,2]);hy=phy[:,1]+off*np.sin(phy[:,2])
        e=100*(-(hx-tr['ref_x_m'])*np.sin(tr['ref_psi_rad'])+(hy-tr['ref_y_m'])*np.cos(tr['ref_psi_rad']))
        np.testing.assert_allclose(e,tr['ey_truth_m']*100,atol=1e-8)
        assert mag(phy[:,42])<1e-10
        np.testing.assert_allclose(cmd,ct[:,12],atol=1e-10)
        times=ticks[:,0]; ix=np.searchsorted(times+1e-8,t)
        keep=ix<len(times)
        np.testing.assert_allclose(t[keep],times[ix[keep]],atol=1e-8)
        np.testing.assert_allclose(cmd[keep],ticks[ix[keep],11],atol=1e-10)
        if len(ticks)>1:np.testing.assert_allclose(ticks[1:,5],ticks[:-1,11],atol=2e-8)
        env=at(m,'environment',t);np.testing.assert_allclose(env[:,0],2.,atol=1e-10)
        np.testing.assert_allclose(env[:,2],0.,atol=1e-10)
        path=m['r/path/samples']; route=np.column_stack([path[k][()].ravel() for k in ['s','X','Y']])
        route_path=OUT/'geometry'/f"{scene['id']}.csv";route_path.parent.mkdir(exist_ok=True)
        if not route_path.exists():np.savetxt(route_path,route,delimiter=',',header='s_m,x_m,y_m',comments='',fmt='%.10g')
    trace=dict(t_s=t,station_m=station,x_m=hx,y_m=hy,ref_x_m=tr['ref_x_m'],ref_y_m=tr['ref_y_m'],
               ey_cm=e,epsi_rad=tr['epsi_truth_rad'],rear_command_rad=cmd,rear_actual_rad=phy[:,6],force_n=env[:,1])
    if make_trace:np.savetxt(folder/'trajectory.csv',np.column_stack(tuple(trace.values())),delimiter=',',header=','.join(trace),comments='',fmt='%.12g')
    sg=arr(folder/'segments.csv',4);assert len(sg)==8*len(turns)+1
    turn_mask=np.zeros(len(t),bool);arc_mask=turn_mask.copy();sw_mask=turn_mask.copy();ex_mask=turn_mask.copy()
    for j,row in enumerate(turns):
        i=8*j
        b=sg[i+np.array([1,4,5,8]),0]
        tin,ain,aout,tout=[crossed(t,station,v) for v in b]
        for key,time,mark in zip(['turn_in','arc_in','arc_out','turn_out'],[tin,ain,aout,tout],b):
            row[key+'_s']=time;row[key+'_m']=mark
        tm=(station>=b[0])&(station<b[3]);am=(station>=b[1])&(station<b[2])
        sm=np.zeros(len(t),bool)
        for k in (i+3,i+5):sm|=(station>=sg[k,0])&(station<sg[k+1,0])
        xm=(t>=tout)&(t<tout+6) if tout is not None else np.zeros(len(t),bool)
        turn_mask|=tm;arc_mask|=am;sw_mask|=sm;ex_mask|=xm
        measure(row,'turn',e,tm,tout is not None);measure(row,'arc',e,am,aout is not None)
        measure(row,'switch',e,sm,tout is not None)
        recovery=lasting_return(t,e,tout)
        row.update(recovery)
        measure(row,'exit',e,xm,recovery['exit_observed'])
    for name,mask,complete in [('whole',np.ones(len(t),bool),s['complete']),('turn',turn_mask,all(v.get('turn_out_s') is not None for v in turns)),
               ('arc',arc_mask,all(v.get('arc_out_s') is not None for v in turns)),('switch',sw_mask,all(v.get('turn_out_s') is not None for v in turns)),
               ('exit',ex_mask,all(v['exit_observed'] for v in turns)),('initial',t<6,t[-1]>=6),
               ('straight',(t>=6)&~turn_mask&~ex_mask,s['complete'])]:
        measure(base,name,e,mask,complete)
    base.update(retained=sum(bool(v.get('retained')) for v in turns),observed=sum(v['exit_observed'] for v in turns),
                score=-float(ticks[-1,15])-(0 if s['complete'] else p['learner']['failure_cost']),
                actor_l2=float(ticks[-1,13]),first_gate_s=float(events[0,0]) if len(events) else None)
    return base,turns,dict(t=t,phy=phy,command=cmd,env=env,trace=trace,ticks=ticks)
def paired_stats(cases,turns):
    agg=[]
    def avg(seq,key):
        values=[a[key] for a in seq if a.get(key) is not None]
        return float(np.mean(values)) if values else None
    for section in ['acute','multi','stress']:
        ctl={s['case']:s for s in cases if s['section']==section and s['arm']=='probe'}
        ct={(r['case'],r['turn']):r for r in turns if r['section']==section and r['arm']=='probe'}
        for arm in ARMS:
            group=[s for s in cases if s['section']==section and s['arm']==arm]
            if not group:continue
            row=dict(section=section,arm=arm,runs=len(group),complete=sum(s['complete'] for s in group),
                     retained=sum(s.get('retained',0) for s in group),planned=sum(s['turns'] for s in group),
                     penalized=sum(s['penalized'] for s in group))
            for key in ['whole','arc','turn','switch']:
                k=key+'_rms_cm';pairs=[(s[k],ctl[s['case']][k]) for s in group if s.get(k) is not None and ctl[s['case']].get(k) is not None]
                row[k]=np.mean([x for x,y in pairs]) if pairs else None
                row[key+'_delta_cm']=np.mean([x-y for x,y in pairs]) if pairs else None
                row[key+'_pairs']=len(pairs)
            for j in range(1,max(s['turns'] for s in group)+1):
                ts=[r for r in turns if r['section']==section and r['arm']==arm and r['turn']==j]
                for k in ['turn_rms_cm','arc_rms_cm','switch_rms_cm','exit_rms_cm','turn_max_cm']:
                    pairs=[(x[k],ct[(x['case'],j)][k]) for x in ts if x.get(k) is not None and ct[(x['case'],j)].get(k) is not None]
                    key=f'b{j}_{k}'
                    row[key]=float(np.mean([x for x,y in pairs])) if pairs else None
                    ds=[x-y for x,y in pairs];row[key+'_delta']=float(np.mean(ds)) if ds else None
                    row[key+'_wins']=sum(d < -1e-8 for d in ds);row[key+'_pairs']=len(ds)
                row[f'b{j}_retained']=sum(bool(x.get('retained')) for x in ts)
            agg.append(row)
    return agg
def run():
    p=read(OUT/'protocol.json');scores=OUT/'scores';scores.mkdir(exist_ok=True)
    cases=[];turns=[];curves=[];loss=[];counter=[];pairrows=[];gates=[]
    for section in ['acute','multi','stress','train','evaluation','cal']:
        for res in sorted((OUT/'runs'/section).rglob('result.json')):
            f=res.parent; key=str(f.relative_to(OUT/'runs'))
            s,ts,data=case(f,p,section,section in ('acute','multi','stress','evaluation'))
            cases.append(s);turns.extend(ts)
            for u in arr(f/'updates.csv',10):
                loss.append(dict(path=key,section=section,arm=s['arm'],time_s=u[0],gate=int(u[1]),samples=int(u[2]),head_step=u[3],kl=u[4],
                                 actor_loss=u[5],value_mse_before=u[6],value_mse_after=u[7],mean_target=u[8],failure=bool(u[9])))
            for g in arr(f/'events.csv',5):
                gates.append(dict(path=key,gate=int(g[1]),time_s=g[0],terminal=bool(g[3]),measured_retained=bool(g[4])))
            if section in ('acute','multi','stress') and s['arm']!='probe' and data:
                ref=f.parent/'probe';q=read(ref/'result.json')
                if not q['known'] or s['first_gate_s'] is None:continue
                t=data['t'];pre=t<=s['first_gate_s']+1e-8
                with h5py.File(ref/'run.mat') as m:
                    truth=at(m,'truth',t[pre]);ctrl=at(m,'applied',t[pre])[:,0];env=at(m,'environment',t[pre])
                a=mag(data['phy'][pre]-truth);b=mag(data['command'][pre]-ctrl);d=mag(data['env'][pre]-env)
                assert max(a,b,d)<1e-7,(key,a,b,d)
                rt=arr(ref/'ticks.csv',17);st=data['ticks']
                n=min(len(rt),len(st));assert mag(st[:n,8]-rt[:n,8])<1e-12
                counter.append(dict(section=section,case=s['case'],arm=s['arm'],first_gate_s=s['first_gate_s'],
                                    prefix_ticks=int(pre.sum()),state_difference=a,command_difference_rad=b,force_difference=d))
    bykey={x['path']:x for x in cases}
    for arm in p['arms']:
        for seed in p['learning_seeds']:
            for stage in p['checkpoints']:
                f='runs/evaluation/base' if not stage else f'runs/evaluation/{arm}/s{seed}/e{stage}'
                v=bykey[f]; training=[bykey[f'runs/train/{arm}/s{seed}/t{i}'] for i in range(1,stage+1)]
                curves.append(dict(arm=arm,seed=seed,stage=stage,steps=sum(x['steps'] for x in training),
                                   score=v.get('score'),complete=v['complete'],whole_cm=v.get('whole_rms_cm'),arc_cm=v.get('arc_rms_cm'),
                                   recoveries=v.get('retained',0),planned=v['turns']))
    agg=paired_stats(cases,turns)
    idx={(x['section'],x['case'],x['turn'],x['arm']):x for x in turns}
    for t in turns:
        if t['section'] not in ('acute','multi','stress'):continue
        b=idx[(t['section'],t['case'],t['turn'],'probe')]
        pair=dict(section=t['section'],case=t['case'],turn=t['turn'],arm=t['arm'],retained=t.get('retained'),control_retained=b.get('retained'))
        for m in ('turn_rms_cm','arc_rms_cm','switch_rms_cm','turn_max_cm','exit_rms_cm','retained_s'):
            if t.get(m) is not None and b.get(m) is not None:pair[m+'_delta']=t[m]-b[m]
        pairrows.append(pair)
    for name,rows in [('cases',cases),('turns',turns),('paired_turns',pairrows),('summary',agg),('learning',curves),
                      ('loss',loss),('counterfactual',counter),('updates_at',gates)]:
        table(scores/(name+'.csv'),rows)
    table(scores/'incidents.csv',[x for x in cases if not x['complete'] or x['fallback'] or x['faults'] or x['violations']],
          fields=['section','case','arm','path','termination','complete','fallback','faults','violations'])
    write(OUT/'verification.json',dict(native_runs=len(cases),complete=sum(x['complete'] for x in cases),planned_turns=sum(x['turns'] for x in cases),
          first_gate_pairs=len(counter),max_prefix_state=max(x['state_difference'] for x in counter),
          max_prefix_command_rad=max(x['command_difference_rad'] for x in counter),fit_batches=len(loss),
          commands_and_returns_recomputed=True))
    print(f'{len(cases)} closed loops, {len(counter)} identical branch prefixes, {len(curves)} learning points')
if __name__=='__main__':run()
