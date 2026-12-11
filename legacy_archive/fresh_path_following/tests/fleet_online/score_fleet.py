"""Score the registered paired study from independently reconstructed 100 Hz header paths."""
from collections import defaultdict
from functools import lru_cache
from pathlib import Path
import csv
import json
import sys
import h5py
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'results/fleet_online_20261208'
sys.path.insert(0,str(ROOT/'tests/dualtrack'))
from readout import project
sys.path.insert(0,str(ROOT/'tests/fusion_continuous'))
from score import crossed,lasting_return

P=json.loads((OUT/'protocol.json').read_text())
EXTRA=json.loads((OUT/'supplement_protocol.json').read_text())
SCORE=OUT/'scores'
VEH=['双履带','轮式']; MAN=['直线','Ω 掉头','U 形掉头','S 形换行','圆弧转向']
def number(x):
    if isinstance(x,(np.floating,np.integer)):return x.item()
    if isinstance(x,np.bool_):return bool(x)
    raise TypeError(type(x).__name__)
def dump(path,obj):path.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False,default=number)+'\n')
def table(name,rows):
    with (SCORE/name).open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def rms(x):return float(np.sqrt(np.mean(x*x))) if len(x) else None
def span(t,a,b):
    if a is None or b is None:return slice(0,0)
    return slice(np.searchsorted(t,a-1e-8),np.searchsorted(t,b+1e-8,side='right'))
@lru_cache(maxsize=3)
def road(id):
    d=OUT/'roads'/str(id)
    with h5py.File(d/'geometry.mat') as f:r=[f[k][:].T.copy() for k in ['samples','gates','maneuvers']]
    r.append(json.loads((d/'environment.json').read_text()));return r
def load_ticks(folder):
    cols=json.loads((folder/'columns.json').read_text())
    with h5py.File(folder/'ticks.mat') as f:
        carts=[{k:r for k,r in zip(cols,f[v][:])} for v in ['trackLog','wheelLog']]
        b=f['branches'];branches=b[:].T if len(b.shape)==2 else np.empty((0,9))
    return carts,branches
def records():
    for ch in [1,2]:
        for arm in P['arms']:
            base=OUT/f'chain{ch}'/arm
            for r,id in enumerate(P['training_environments'][ch-1],1):
                yield ('训练',ch,arm,r,id),base/f'round{r:02}'
            for r in P['checkpoints_for_test']:
                for id in P['test_environments']:
                    yield ('留出',ch,arm,r,id),base/f'test{r:02}'/str(id)
            for id in EXTRA['environments']:
                yield ('变弯数补测',ch,arm,6,id),base/'extra06'/str(id)
def score_all():
    SCORE.mkdir(exist_ok=True)
    runs=[];turns=[];shocks=[];curves=[];courses=[];projections=[];pairtraces={};pairs=[];seeds={}
    for id in P['test_environments']+sum(P['training_environments'],[])+EXTRA['environments']:
        ref,gates,armap,env=road(id)
        courses.append(dict(env=id,length_m=ref[-1,0],omega=len(gates),u=int(sum(armap[:,2]==2)),s=int(sum(armap[:,2]==3)),
                           circular=int(sum(armap[:,2]==4)),planned_shocks=len(env['events']),track_dry_kg=env['tracked']['dryMass'],
                           wheel_dry_kg=env['wheel'][0],wheel_tire_factor=env['wheel'][2],wheel_actuator_wn=env['wheel'][3],
                           jumps_kg=' '.join(map(str,np.diff(env['levels']).astype(int)))))
    for (stage,ch,arm,r,id),folder in records():
        ref,gates,armap,env=road(id);cars,branches=load_ticks(folder);outcomes=json.loads((folder/'outcome.json').read_text())
        replay=np.array(json.loads((folder/'replay.json').read_text()))
        with h5py.File(folder/'fine.mat') as f:
            for i,vehicle in enumerate(VEH):
                z=cars[i];tt=z['time_s'];ep=z['episode'];tstep=.2
                a=f[['track','wheel'][i]][:].T;ft=a[:,0];hint=np.interp(ft,tt,z['station_m'])
                fs,ey=project(a,hint,ref)
                sample_error=np.max(np.abs(np.interp(tt,ft,ey)-z['ey_m']*100))
                assert sample_error<.004
                projections.append(float(sample_error))
                key=dict(stage=stage,chain=ch,arm=arm,round=r,environment=id,vehicle=vehicle)
                outcome=outcomes[i];clean=outcome['reason']=='END' and outcome['episodes']==1
                nomass=max(abs(z['plant_mass_kg']-z['payload_kg']-(env['tracked']['dryMass'] if i==0 else env['wheel'][0])))
                assert nomass<1e-8
                end=tt[-1];arcs=np.zeros(len(ft),bool);turnlist=[]
                for j,g in enumerate(gates):
                    t0,li,lo,exit=[crossed(ft,fs,q) for q in g[:4]];seg=span(ft,t0,exit);arc=span(ft,li,lo);arcs[arc]=True
                    ret=lasting_return(ft,ey,exit)
                    tr=dict(**key,omega=j+1,long_entry_s=li,long_exit_s=lo,full_exit_s=exit,long_rms_cm=rms(ey[arc]),
                            full_turn_rms_cm=rms(ey[seg]),full_turn_peak_cm=max(abs(ey[seg])) if len(ey[seg]) else None,
                            window_observed=int(ret['exit_observed']),retained=int(bool(ret['retained'])),return_s=ret['retained_s'])
                    turns.append(tr);turnlist.append(tr)
                adds=[]
                for j,k in enumerate(env['events']):
                    t=k*tstep;before,after=env['levels'][j:j+2]
                    shock=dict(**key,event=j+1,time_s=t,before_kg=before,after_kg=after,jump_kg=after-before,
                               reached=0,observed=0,road_type='',pre_rms_cm=None,post_rms_cm=None,peak_cm=None,initial_cm=None,
                               retained=0,return_s=None,branch_observed=0,with_step_rms_5hz_cm=None,no_step_rms_5hz_cm=None,
                               paired_difference_cm=None,no_step_retained=None)
                    if t<=end:
                        shock['reached']=1;ix=np.searchsorted(tt,t-1e-6)
                        assert abs(tt[ix]-t)<1e-7 and z['payload_kg'][ix-1]==before and z['payload_kg'][ix]==after
                        diff=z['plant_mass_kg'][ix]-z['plant_mass_kg'][ix-1];assert abs(diff-(after-before))<1e-8
                        adds.append(abs(diff))
                        s=z['station_m'][ix];loc=armap[(armap[:,0]<=s)&(s<=armap[:,1])]
                        shock['road_type']=MAN[int(loc[0,2])] if len(loc) else MAN[0]
                        if t+6<=end+1e-8:
                            sl=span(ft,t,t+6);sr=lasting_return(ft,ey,t)
                            shock.update(observed=1,pre_rms_cm=rms(ey[span(ft,t-6,t)]),post_rms_cm=rms(ey[sl]),
                                         peak_cm=max(abs(ey[sl])),initial_cm=ey[sl][0],retained=int(bool(sr['retained'])),return_s=sr['retained_s'])
                            branch=branches[(branches[:,0]==j+1)&(branches[:,1]==i+1)]
                            if len(branch)==31 and np.isclose(branch[-1,3],6):
                                assert np.max(abs(branch[:,6]-(env['tracked']['dryMass'] if i==0 else env['wheel'][0])-before))<1e-8
                                es=z['ey_m'][ix:ix+31]*100;eb=branch[:,5]*100
                                assert abs(es[0]-eb[0])<1e-6 and np.allclose(tt[ix:ix+31],branch[:,2])
                                with_step=rms(es);without_step=rms(eb)
                                shock.update(branch_observed=1,with_step_rms_5hz_cm=with_step,no_step_rms_5hz_cm=without_step,
                                             paired_difference_cm=with_step-without_step,no_step_retained=int(bool(lasting_return(branch[:,3],eb,0)['retained'])))
                    shocks.append(shock)
                total=outcome['transitions_added'];assert total==z['model_samples'][-1]-z['model_samples'][0]
                if stage=='训练':assert total*.2>=P['minimum_training_seconds_per_vehicle_per_round']
                expected_updates=z['model_updates'][-1]-z['model_updates'][0]
                age=z['time_s']<=1e-8
                vstart=z['value_updates'][age][0];vdelta=z['value_updates'][-1]-vstart
                # Use the physical actuator limits of each platform and the common command slew limit.
                normalized=z['normalized_command'];bad=(abs(normalized)>1.05+1e-8)|(abs(np.diff(normalized,prepend=0))>.105+1e-8)
                if i==0:
                    for cname in ['physical_command_1','physical_command_2']:
                        v=z[cname];bad|=(abs(np.diff(v,prepend=2))>.195+1e-8)|(v<.25-1e-8)|(v>3.75+1e-8)
                else:bad|=(abs(z['physical_actual_1'])>np.deg2rad(33)+1e-8)|(abs(z['applied_steer_rate'])>np.deg2rad(16)+1e-8)
                echo=max(abs(z['echo_err']));assert echo<1e-9
                nreturn=sum(x['retained'] for x in turnlist);nok=sum(x['long_rms_cm'] is not None and x['long_rms_cm']<=15 for x in turnlist)
                whole=rms(ey);accepted=clean and not bad.any() and whole<=15 and nreturn==len(gates) and nok==len(gates)
                runs.append(dict(**key,route_m=ref[-1,0],actual_path_m=outcome['length'],progress_m=max(fs),uninterrupted=int(clean),end_reason=outcome['reason'],
                                 reentries=outcome['episodes']-1,elapsed_min=end/60,online_minutes=total*.2/60,local_steps=total,local_model_updates=int(expected_updates),
                                 value_updates=int(vdelta),critic_rows_at_start=int(z['value_samples'][0]),critic_rows_at_end=int(z['value_samples'][-1]),
                                 rms_cm=whole,arc_rms_cm=rms(ey[arcs]),peak_cm=max(abs(ey)),planned_omega=len(gates),arc_pass=nok,
                                 observed_exits=sum(x['window_observed'] for x in turnlist),returns=nreturn,accepted=int(accepted),jumps=len(adds),planned_jumps=len(env['events']),
                                 actual_mean_speed=np.mean(z['speed']),violation_ticks=int(np.count_nonzero(bad)),actuator_echo_max=echo,plant_invalid=int(np.count_nonzero(z['valid']==0)),
                                 replay_max_xy_m=replay[i,0],mass_error_kg=nomass,source=str(folder.relative_to(OUT))))
                for start in np.arange(0,end,120):
                    mask=(tt>=start)&(tt<min(end,start+120))&np.isfinite(z['cost']);td=z['td_cost_error'][mask]
                    if not mask.any():continue
                    curves.append(dict(**key,elapsed_min=(start+min(end,start+120))/120,n=int(mask.sum()),mean_step_reward=-np.mean(z['cost'][mask]),
                                       mean_V=np.mean(z['V'][mask]),td_rmse=rms(td[np.isfinite(td)]),value_updates_total=int(z['value_updates'][mask][-1]),
                                       local_transitions_total=int(z['model_samples'][mask][-1])))
                common_key=(stage,ch,r,id,vehicle)
                if arm=='independent':
                    pairtraces[common_key]=(fs.copy()[::5],ey.copy()[::5],tt[:2].copy(),z['header_x'][0],z['header_y'][0],whole,rms(ey[arcs]),nreturn)
                else:
                    sn,en,_,x0,y0,r0,arc0,n0=pairtraces.pop(common_key)
                    assert abs(x0-z['header_x'][0])+abs(y0-z['header_y'][0])<1e-10
                    grid=np.arange(max(fs[0],sn[0]),min(max(fs),max(sn)),.4)
                    es=np.interp(grid,fs,ey);ei=np.interp(grid,sn,en)
                    pairs.append(dict(stage=stage,chain=ch,round=r,environment=id,vehicle=vehicle,common_station_m=grid[-1]-grid[0],
                                    independent_rms_on_common_cm=rms(ei),shared_rms_on_common_cm=rms(es),difference_on_common_cm=rms(es)-rms(ei),
                                    difference_whole_cm=whole-r0,difference_arc_cm=rms(ey[arcs])-arc0,difference_returns=nreturn-n0))
    table('逐场成绩.csv',runs);table('逐个Ω成绩.csv',turns);table('负载阶跃逐事件.csv',shocks);table('各轮学习曲线.csv',curves);table('配对差值.csv',pairs);table('路线与环境.csv',courses)
    groups=[]
    for stage in ['训练','留出','变弯数补测','四路合计']:
        for r in (list(range(1,7)) if stage=='训练' else (P['checkpoints_for_test'] if stage=='留出' else [6])):
            for arm in P['arms']:
                for vehicle in VEH:
                    g=[v for v in runs if (v['stage']==stage or stage=='四路合计' and v['stage']!='训练') and (v['round'],v['arm'],v['vehicle'])==(r,arm,vehicle)]
                    groups.append(dict(stage=stage,round=r,arm=arm,vehicle=vehicle,n=len(g),complete=sum(v['uninterrupted'] for v in g),
                                       accepted=sum(v['accepted'] for v in g),rms_cm=np.mean([v['rms_cm'] for v in g]),arc_cm=np.mean([v['arc_rms_cm'] for v in g]),
                                       max_peak_cm=max(v['peak_cm'] for v in g),arc_pass=sum(v['arc_pass'] for v in g),retained=sum(v['returns'] for v in g),
                                       omega=sum(v['planned_omega'] for v in g),observed=sum(v['observed_exits'] for v in g)))
    table('汇总成绩.csv',groups)
    train=[v for v in runs if v['stage']=='训练'];selected=[v for v in shocks if v['stage']=='留出' and v['round']==6 and v['arm']=='shared']
    sd=[]
    data_sets=[('首批',selected),('变弯数补测',[e for e in shocks if e['stage']=='变弯数补测' and e['arm']=='shared'])]
    for batch,subset,i in [(name,x,vehicle) for name,x in data_sets for vehicle in VEH]:
        chosen=[e for e in subset if e['vehicle']==i];d=[e for e in chosen if e['branch_observed']]
        sd.append(dict(batch=batch,vehicle=i,n=len(chosen),forks=len(d),actual_cm=np.mean([e['with_step_rms_5hz_cm'] for e in d]),
                       held_cm=np.mean([e['no_step_rms_5hz_cm'] for e in d]),mean_delta=np.mean([e['paired_difference_cm'] for e in d]),
                       max_abs_delta=max(abs(e['paired_difference_cm']) for e in d),recovery=sum(e['retained'] for e in chosen),
                       in_band_at_shock=sum(e['observed'] and abs(e['initial_cm'])<=5 for e in chosen),worst_peak_cm=max(e['peak_cm'] for e in chosen if e['observed']),
                       by_sign=[dict(direction=di,n=len(sub),delta_cm=np.mean([e['paired_difference_cm'] for e in sub])) for di in ['加','卸']
                                if (sub:=[e for e in d if (e['jump_kg']>0)==(di=='加')])]))
    summary=dict(episodes=len(runs),training_pairs=len(train)//2,training_length=[min(v['route_m'] for v in train),max(v['route_m'] for v in train)],
                 training_actual=[min(v['actual_path_m'] for v in train),max(v['actual_path_m'] for v in train)],
                 training_minutes=[min(v['online_minutes'] for v in train),max(v['online_minutes'] for v in train)],
                 training_steps=[min(v['local_steps'] for v in train),max(v['local_steps'] for v in train)],
                 train_completions=sum(v['uninterrupted'] for v in train),training_jumps=sum(v['jumps'] for v in train),
                 training_jump_range=[min(abs(e['jump_kg']) for e in shocks if e['stage']=='训练'),max(abs(e['jump_kg']) for e in shocks if e['stage']=='训练')],
                 omega_range=[min(v['planned_omega'] for v in train),max(v['planned_omega'] for v in train)],
                 invalid=sum(v['plant_invalid'] for v in runs),reentries=sum(v['reentries'] for v in runs),violations=sum(v['violation_ticks'] for v in runs),
                 max_echo=max(v['actuator_echo_max'] for v in runs),projected_cm=max(projections),replay_xy_m=max(v['replay_max_xy_m'] for v in runs),
                 mass_kg=max(v['mass_error_kg'] for v in runs),heldout=[s for s in groups if s['stage']=='留出'],counterfactual=[v for v in sd if v['batch']=='首批'],supplement_shocks=[v for v in sd if v['batch']=='变弯数补测'],
                 supplement=[v for v in groups if v['stage']=='变弯数补测'],combined=[v for v in groups if v['stage']=='四路合计'])
    assert len(runs)==112 and len(pairs)==56 and not pairtraces and all(v['forks']==v['n'] for v in sd if v['batch']=='首批')
    # Same route noise, initial draw, payload clock and trajectory-indexed commands were checked above.
    assert all(v['observed_exits']==v['planned_omega'] for v in runs if v['uninterrupted'])
    dump(OUT/'summary.json',summary);print(json.dumps(summary,ensure_ascii=False,default=number),flush=True)
if __name__=='__main__':score_all()
