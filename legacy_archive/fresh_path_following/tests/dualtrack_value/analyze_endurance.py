import itertools
import json
import numpy as np
from analyze_value import OUT,P,ARMS,aggregate,dump,result,metrics


def analyze():
    home=OUT/'endurance';rows=[];turns=[];frozen=[];differences=[];long_groups=[];budget_groups=[]
    b=json.loads((home/'protocol.json').read_text())['learning_seconds']
    for g in P['new_roads']:
        tag=f'r{g}_18';d=home/'roads'/tag
        ref=np.loadtxt(d/'reference.csv',delimiter=',');gate=np.loadtxt(d/'turns.csv',delimiter=',')
        oldref,_=metrics.road(f'r{g}_6')
        assert np.array_equal(oldref[:-1],ref[:len(oldref)-1])
        for seed,arm in itertools.product(P['new_seeds'],ARMS):
            f=home/'runs'/tag/arm/str(seed)/'run.mat'
            r,tt,_,_=metrics.score(f,(ref,gate));rows.append(r);turns.extend(tt)
            source=OUT/'runs/new'/f'r{g}_6/adverse'/arm/str(seed)/'run.mat'
            fields=['t','state','cmd','measured','field','weights','projection','fine']
            a=metrics.saved(source,fields);z=metrics.saved(f,fields)
            cut=np.flatnonzero(a['projection'][:,0]>=oldref[-1,0]-25.)
            n=int(cut[0]) if len(cut) else len(a['t'])
            assert len(z['t'])>=n
            delta=max(np.max(abs(a[k][:n]-z[k][:n])) for k in fields[:-1])
            fine_n=1+20*(n-1);delta=max(delta,np.max(abs(a['fine'][:fine_n]-z['fine'][:fine_n])))
            differences.append(float(delta));assert delta<1e-10,(g,arm,seed,delta)
            for sec in b:
                rr,_=result('endurance/probes','new',g,'adverse',arm,seed,sec);frozen.append(rr)
    for arm in ARMS:
        group=[r for r in rows if r['arm']==arm];long_groups.append(dict(arm=arm,**aggregate(group)))
        for sec in b:
            group=[r for r in frozen if r['arm']==arm and r['budget_s']==sec]
            budget_groups.append(dict(arm=arm,budget_s=sec,available=sum(r['termination']!='BUDGET_NOT_REACHED' for r in group),
                                      **aggregate(group)))
    metrics.csvwrite(home/'18弯逐场.csv',rows);metrics.csvwrite(home/'18弯逐弯.csv',turns)
    metrics.csvwrite(home/'18弯汇总.csv',long_groups);metrics.csvwrite(home/'冻结复验逐场.csv',frozen)
    metrics.csvwrite(home/'加时学习曲线.csv',budget_groups)
    dump('endurance/verification.json',dict(training_runs=len(rows),planned_probes=len(frozen),
        budget_not_reached=sum(r['termination']=='BUDGET_NOT_REACHED' for r in frozen),
        actual_probe_runs=sum(r['termination']!='BUDGET_NOT_REACHED' for r in frozen),
        violations=sum(r['violations'] for r in rows+frozen),fallbacks=sum(r['fallback'] for r in rows+frozen),
        actuator_echo=max(r['max_echo_error'] for r in rows+frozen),prefix_pairs=len(differences),
        maximum_prefix_difference=max(differences),original_end_exclusion_m=25))


if __name__=='__main__':analyze()
