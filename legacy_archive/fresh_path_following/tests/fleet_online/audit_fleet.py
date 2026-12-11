from pathlib import Path
from hashlib import sha256
import numpy as np
import json
import csv
from score_fleet import OUT,ROOT,P,VEH,load_ticks,records,road,table,dump

def audit():
    ends={};checks=0;shared_ticks=0;both_rows=0;step_rows=0;max_sync=0;worst=None;early=[];totals={}
    for (stage,ch,arm,r,id),folder in records():
        z,branches=load_ticks(folder);key=(ch,arm,r-1 if stage=='训练' else r)
        local,head,weight=ends.get(key,([0,0],[0,0],[0.,0.]))
        # R0 starts from scratch; evaluation on each road reads the same training snapshot.
        for i,v in enumerate(z):
            assert v['model_samples'][0]==local[i] and v['value_samples'][0]==head[i]
            assert abs(v['value_norm'][0]-weight[i])<1e-9
            checks+=1
            if stage=='留出':
                raw=v['ey_m']*100;t=v['time_s'];s=v['station_m']
                row=dict(chain=ch,arm=arm,round=r,environment=id,vehicle=VEH[i])
                for name,start,stop in [('first_20s_cm',0,20),('first_minute_cm',0,60),('after_15min_cm',900,t[-1])]:
                    e=raw[(t>=start)&(t<stop)];row[name]=np.sqrt(np.mean(e**2))
                early.append(row)
                if r==6 and arm=='shared':
                    j=np.argmax(abs(raw));obj=dict(**row,time=t[j],station_m=s[j],signed_cm=raw[j])
                    if worst is None or abs(obj['signed_cm'])>abs(worst['signed_cm']):worst=obj
        if arm=='shared':
            size=min(len(v['time_s']) for v in z)
            for k in ['time_s','value_samples','value_updates','value_norm']:
                delta=max(abs(z[0][k][:size]-z[1][k][:size]));max_sync=max(max_sync,delta);assert delta<1e-12
            shared_ticks+=size
            nh=max(v['value_samples'][-1] for v in z)
            actual=sum(np.count_nonzero(np.isfinite(v['td_cost_error'])) for v in z)
            assert nh-head[0]==actual
            both_rows+=actual;step_rows+=int(sum(np.isfinite(z[0]['td_cost_error'][:size])&np.isfinite(z[1]['td_cost_error'][:size])))
        else:
            for i,v in enumerate(z):assert v['value_samples'][-1]-head[i]==sum(np.isfinite(v['td_cost_error']))
        if stage=='训练':
            endlocal=[v['model_samples'][-1] for v in z];endhead=[v['value_samples'][-1] for v in z];endnorm=[v['value_norm'][-1] for v in z]
            if arm=='shared':
                j=np.argmax(endhead);endhead=[endhead[j]]*2;endnorm=[endnorm[j]]*2
            ends[(ch,arm,r)]=(endlocal,endhead,endnorm)
            if r==6:
                totals[f'chain{ch}/{arm}']=dict(local_samples=[int(q) for q in endlocal],value_rows=[int(q) for q in endhead],
                     value_updates=[int(max(v['value_updates'][-1] for v in z))]*2 if arm=='shared' else [int(v['value_updates'][-1]) for v in z])
    ref,_,m,en=road(worst['environment']);s=worst['station_m'];hit=m[(m[:,0]<=s)&(m[:,1]>=s)]
    worst['section']=['直线','Ω 掉头','U 形掉头','S 形换行','圆弧转向'][int(hit[0,2])] if len(hit) else '直线'
    audit=dict(checked_initial_states=checks,shared_synchronous_vehicle_ticks=shared_ticks,shared_valid_value_rows=both_rows,both_vehicles_contributed_same_tick=step_rows,
               largest_shared_sync_difference=max_sync,final_training_counters=totals,worst_shared_final=worst)
    sealed=json.loads((OUT/'supplement_checkpoint_sha256.json').read_text())
    assert len(sealed)==4 and all(sha256((OUT/f).read_bytes()).hexdigest()==dg for f,dg in sealed.items())
    audit['supplement_checkpoints_sha256_unchanged']=len(sealed)
    dump(OUT/'learning_audit.json',audit);table('留出起步与后程.csv',early)
    with (OUT/'scores/负载阶跃逐事件.csv').open(encoding='utf-8-sig') as f:
        forks=[e for e in csv.DictReader(f) if e['branch_observed']=='1']
    contrast=[]
    for label in ['留出','变弯数补测','四路合计']:
        for v in VEH:
            samples=[e for e in forks if e['vehicle']==v and (label=='四路合计' or e['stage']==label)]
            delta=np.array([float(e['paired_difference_cm']) for e in samples])
            load=np.array([float(e['jump_kg'])>0 for e in samples])
            contrast.append(dict(batch=label,vehicle=v,paired_windows=len(delta),with_shock_cm=np.mean([float(e['with_step_rms_5hz_cm']) for e in samples]),
                 without_shock_cm=np.mean([float(e['no_step_rms_5hz_cm']) for e in samples]),mean_difference_cm=np.mean(delta),peak_absolute_difference_cm=max(abs(delta)),
                 loading_difference_cm=np.mean(delta[load]),unloading_difference_cm=np.mean(delta[~load]),recovery=sum(int(e['retained']) for e in samples)))
    table('负载阶跃配对汇总.csv',contrast)
    local=ROOT/'tests/fleet_online'
    paths=[q for q in local.iterdir() if q.is_file() and q.suffix in ['.m','.cpp','.py','.json']]+[
       ROOT/s for s in ('src/+dualtrack/advance.cpp','src/+dualtrack/vehicle.m','src/plant_known_18state_sfun.m','src/reference_compound_omega_path.m','init_pfcs18_params.m',
       'tests/dualtrack/track_nav.m','tests/dualtrack/track_project.m','tests/dualtrack_value/ValueTrack.m','tests/dualtrack_value/value_plan.cpp','tests/dualtrack_value/build_macos.sh',
       'tests/dualtrack/readout.py','tests/fusion_continuous/score.py','results/dualtrack_value_20261208/runtime/dualtrack_value_plan.mexmaca64','results/dualtrack_20261208/runtime/dualtrack_step.mexmaca64')]
    paths+=list((OUT/'runtime').glob('*.mexmaca64'))
    dump(OUT/'implementation_sha256.json',{str(q.relative_to(ROOT)):sha256(q.read_bytes()).hexdigest() for q in sorted(paths)})
    print('verified',checks,'initial learning states and',shared_ticks,'shared simultaneous vehicle ticks')
if __name__=='__main__':audit()
