"""Rescore the physical 100 Hz header traces, preserving failed cases and paired units."""
import itertools
import json
from pathlib import Path
import sys

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'results/dualtrack_value_20261208'
OLD=ROOT/'results/dualtrack_20261208'
sys.path.insert(0,str(ROOT/'tests/dualtrack'))
import readout as metrics
metrics.OUT=OUT
P=json.loads((OUT/'protocol.json').read_text())
ARMS=P['arms']
LABEL={'model':'原模型学习','critic':'加入 Critic','active':'加入主动探索','both':'Critic＋主动探索',
       'zero':'不使用价值','entry':'使用首弯入口价值','exit':'使用首弯出口价值'}


def dump(name,data):
    def convert(x):
        if isinstance(x,np.generic):return x.item()
        raise TypeError(type(x))
    (OUT/name).write_text(json.dumps(data,ensure_ascii=False,indent=2,default=convert,allow_nan=False)+'\n')


def case_path(stage,cohort,g,mode,arm,seed,b=None):
    if stage=='runs':return OUT/stage/cohort/f'r{g}_6'/mode/arm/str(seed)/'run.mat'
    if stage=='forks':return OUT/stage/cohort/f'r{g}_2'/str(seed)/arm/'run.mat'
    return OUT/stage/f'r{g}_6'/arm/str(seed)/f's{b}'/'run.mat'


def aggregate(rr):
    g=metrics.group(rr)
    g['violations']=sum(r['violations'] for r in rr)
    g['fallbacks']=sum(r['fallback'] for r in rr)
    return g


def result(stage,cohort,g,mode,arm,seed,b=None):
    f=case_path(stage,cohort,g,mode,arm,seed,b);n=2 if stage=='forks' else 6
    if f.is_file():
        row,turns,_,_=metrics.score(f)
        log=metrics.saved(f,['learnLog','weights','policyLog'])
        diag=log['learnLog'];ninfo=int(np.count_nonzero(diag[:,10]>0))
        row.update(value_updates=int(diag[-1,4]),informative_actions=ninfo,
                   max_info_gain=float(max(0,diag[:,10].max())),max_explore_extra=float(max(0,diag[:,11].max())),
                   max_abs_terminal_cost=float(np.max(abs(diag[:,7]))))
        if stage.endswith('probes'):
            assert np.ptp(log['policyLog'][:,6:8],axis=0).max()==0 and np.ptp(log['weights'],axis=0).max()==0
            assert ninfo==0
        if stage=='runs' and arm in ('model','active'):assert np.all(diag[:,7]==0)
        if stage=='runs' and arm in ('critic','model'):assert ninfo==0
        if ninfo:
            margin=json.loads((OUT/'selection.json').read_text())['margin']
            assert row['max_explore_extra']<=margin+1e-10
    else:
        detail=json.loads(f.with_name('error.json').read_text())
        row=dict(road=g,turns=n,mode=mode,arm=arm,seed=seed,complete=False,accepted=False,
                 termination=detail['reason'],rms_cm=None,observed_rms_cm=None,arc_cm=None,peak_observed_cm=None,
                 progress=0,retained=0,observed_exits=0,planned_exits=n,poor_arc=0,missed_band=0,
                 seconds=0,updates=0,samples=0,actual_speed_mps=None,no_fix_seconds=None,max_slip_mps=None,
                 saturated_differential_fraction=None,violations=0,fallback=0,max_echo_error=0,
                 source=str(f.with_name('error.json').relative_to(OUT)),value_updates=0,informative_actions=0,
                 max_info_gain=0,max_explore_extra=0,max_abs_terminal_cost=0)
        turns=[dict(road=g,turns=n,mode=mode,arm=arm,seed=seed,turn=j,entry_m=None,long_in_m=None,
                    long_out_m=None,exit_m=None,radius_m=None,entry_s=None,exit_s=None,turn_rms_cm=None,
                    peak_cm=None,long_rms_cm=None,observed=False,retained=False,return_s=None) for j in range(1,n+1)]
    row.update(stage=stage,cohort=cohort,budget_s=b)
    for t in turns:t.update(stage=stage,cohort=cohort,budget_s=b)
    return row,turns


def average(values):
    valid=[x for x in values if x is not None]
    return float(np.mean(valid)) if valid else None


def analyze(main_only=False):
    rows=[];turns=[];fork_count=0;max_prefix=0.;max_archive=0.;archive_pairs=0
    for cohort,roads,seeds in [('historical',P['old_roads'],P['old_seeds']),('new',P['new_roads'],P['new_seeds'])]:
        modes=['adverse','mechanical'] if cohort=='new' else ['adverse']
        for g,seed in itertools.product(roads,seeds):
            for mode,arm in itertools.product(modes,ARMS):
                r,tt=result('runs',cohort,g,mode,arm,seed);rows.append(r);turns.extend(tt)
            if cohort=='historical':
                a=case_path('runs',cohort,g,'adverse','model',seed)
                b=OLD/'runs'/f'r{g}_6'/'adverse/io'/str(seed)/'run.mat'
                aa=metrics.saved(a,['state','cmd','fine']);bb=metrics.saved(b,['state','cmd','fine'])
                diff=max(float(np.max(abs(aa[k]-bb[k]))) for k in aa)
                max_archive=max(max_archive,diff);archive_pairs+=1
                assert diff<1e-9,(a,diff)
            prefix=None
            for arm in ['zero','entry','exit']:
                r,tt=result('forks',cohort,g,'adverse',arm,seed);rows.append(r);turns.extend(tt)
                file=case_path('forks',cohort,g,'adverse',arm,seed)
                if not file.is_file():continue
                a=metrics.saved(file,['forkTick','state','cmd','field','measured','learnLog','weights','t','fine'])
                cut=int(a['forkTick'])-1
                # State/measurement agree even on the decision boundary; past actions and values agree strictly before it.
                shared=np.r_[a['state'][:cut+1].ravel(),a['measured'][:cut+1].ravel(),a['cmd'][:cut].ravel(),
                             a['field'][:cut].ravel(),a['weights'][:cut].ravel(),
                             a['fine'][a['fine'][:,0]<=a['t'][cut]+1e-8].ravel()]
                if prefix is not None:
                    diff=float(np.max(abs(shared-prefix)));assert diff==0;max_prefix=max(max_prefix,diff);fork_count+=1
                prefix=shared
                assert np.max(np.ptp(a['weights'][cut:],axis=0))==0
            if cohort=='new' and not main_only:
                for arm,b in itertools.product(ARMS,P['budgets_s']):
                    r,tt=result('probes',cohort,g,'adverse',arm,seed,b);rows.append(r);turns.extend(tt)
    scores=OUT/'scores'
    metrics.csvwrite(scores/'逐场成绩.csv',rows);metrics.csvwrite(scores/'逐弯成绩.csv',turns)
    full=[];branches=[];budget=[];paired=[]
    for cohort,mode in [('historical','adverse'),('new','adverse'),('new','mechanical')]:
        for arm in ARMS:
            rr=[r for r in rows if (r['stage'],r['cohort'],r['mode'],r['arm'])==('runs',cohort,mode,arm)]
            full.append(dict(cohort=cohort,mode=mode,arm=arm,**aggregate(rr),
                             informative_actions=sum(r['informative_actions'] for r in rr),
                             total_ticks=sum(round(r['seconds']/.2)+1 for r in rr)))
    for cohort in ['historical','new']:
        selected=[r for r in turns if r['stage']=='forks' and r['cohort']==cohort and r['turn']==2]
        for arm in ['zero','entry','exit']:
            s=[t for t in selected if t['arm']==arm]
            branches.append(dict(cohort=cohort,arm=arm,planned=len(s),observed=sum(t['observed'] for t in s),
                retained=sum(t['retained'] for t in s),turn_rms_cm=average(t['turn_rms_cm'] for t in s),
                arc_rms_cm=average(t['long_rms_cm'] for t in s),peak_mean_cm=average(t['peak_cm'] for t in s)))
        for (road,seed) in sorted(set((r['road'],r['seed']) for r in selected)):
            s={r['arm']:r for r in selected if r['road']==road and r['seed']==seed}
            item=dict(cohort=cohort,road=road,seed=seed)
            for arm,r in s.items():
                for key in ('turn_rms_cm','long_rms_cm','peak_cm','retained','return_s'):item[f'{arm}_{key}']=r[key]
            paired.append(item)
    if not main_only:
        for arm,b in itertools.product(ARMS,P['budgets_s']):
            s=[r for r in rows if r['stage']=='probes' and r['arm']==arm and r['budget_s']==b]
            budget.append(dict(arm=arm,budget_s=b,**aggregate(s)))
        metrics.csvwrite(scores/'冻结策略学习曲线.csv',budget)
    metrics.csvwrite(scores/'连续六弯.csv',full);metrics.csvwrite(scores/'同状态第二弯.csv',branches)
    metrics.csvwrite(scores/'第二弯逐对.csv',paired)
    check=dict(main=len([r for r in rows if r['stage']=='runs']),branches=len([r for r in rows if r['stage']=='forks']),
               probes=len([r for r in rows if r['stage']=='probes']),archive_pairs=archive_pairs,archive_max_difference=max_archive,
               fork_pair_checks=fork_count,fork_prefix_max_difference=max_prefix,
               physical_stops=sum(r['termination']=='LEFT_PATH' for r in rows),fallbacks=sum(r['fallback'] for r in rows),
               command_violations=sum(r['violations'] for r in rows),maximum_actuator_echo=max(r['max_echo_error'] for r in rows),
               numeric_or_missing=sum(r['termination'] not in ('PATH_END_REACHED','LEFT_PATH','TIMEOUT','BUDGET_NOT_REACHED') for r in rows),
               budget_not_reached=sum(r['termination']=='BUDGET_NOT_REACHED' for r in rows))
    dump('verification.json',check)
    return rows,turns,full,branches,budget,paired


if __name__=='__main__':
    analyze('--main-only' in sys.argv)
