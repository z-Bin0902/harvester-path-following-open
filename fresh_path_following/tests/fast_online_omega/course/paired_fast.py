"""Isolate learning in the first turn at a common physical state; compare objectives on matched roads."""
import sys
from pathlib import Path
import shutil
import h5py
import numpy as np
import study_course as course
from study_course import pool,fleet,hashfile
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from score_fast import table,replay

OUT=course.OUT/'paired'


def prepare():
    parent=course.OUT; p=pool.read(parent/'protocol.json')
    select=pool.read(parent/'selection.json')
    p['learner']['course_weight']=select['selected_course_weight']
    p['learner']['ru']=select['selected_ru']
    p['old_ru']=pool.read(course.base.OUT/'selection.json')['selected_ru']
    p['design']='The same random policy is improved on the opening straight and then drives unchanged throughout the first turn and its six-second exit. A shadow model uses the applied actions and identical measurements. At the common fork only the adopt arm switches to the shadow policy. Both stop improving after the fork. Also test the previous objective on exactly these routes and seeds.'
    runtime=OUT/'runtime'; runtime.mkdir(parents=True,exist_ok=True)
    for name in ('fast_native_runner.m','fast_native_sfun.m'):
        shutil.copyfile(parent/'runtime'/name,runtime/name)
    for fn in ('course_worker','course_case'):
        s=(parent/'runtime'/(fn+'.m')).read_text()
        s=s.replace('course_case','paired_case').replace('course_worker','paired_worker')
        if fn=='course_case':
            text='learner=CourseBellman(policy.cfg,p.learner,job,segments,ceil(ts/.2)+5);'
            assert s.count(text)==1
            s=s.replace(text,"if ismember(string(job.rule),[\"retain\",\"adopt\"])\n    learner=ShadowBellman(policy.cfg,p.learner,job,segments,ceil(ts/.2)+5);\nelse\n    "+text+"\nend")
            s=s.replace("save(fullfile(folder,'run.mat')","if isa(learner,'ShadowBellman'), writematrix(learner.alternatives(1:n,:),fullfile(folder,'shadow.csv')); end\nsave(fullfile(folder,'run.mat')")
        (runtime/(fn.replace('course_','paired_')+'.m')).write_text(s)
    pool.immutable(OUT/'protocol.json',p)
    return p


def run():
    p=prepare(); lock=hashfile(OUT/'protocol.json'); jobs=[]
    for sc in p['scenes']:
        for seed in p['seeds']:
            for label,rule in [('retain','retain'),('adopt','adopt'),('baseline_online','online'),('baseline_s20','s20')]:
                old=label.startswith('baseline')
                jobs.append(dict(directory=str(OUT/'runs'/sc['id']/str(seed)/label),scene=sc,chain_seed=seed,
                          rule=rule,budget=20 if rule=='s20' else 1000,ru=p['old_ru'] if old else p['learner']['ru'],
                          course_weight=0 if old else p['learner']['course_weight'],study_hash=lock))
    pool.batch(jobs,fleet.workers(OUT))


def score():
    p=pool.read(OUT/'protocol.json'); pool.OUT=course.OUT
    rows=[]; comparisons=[]; matches=[]
    for sc in p['scenes']:
        for seed in p['seeds']:
            d=OUT/'runs'/sc['id']/str(seed); pair={}
            for rule in ('retain','adopt'):
                f=d/rule
                ticks,_,_=replay(f,p['learner'],p['learner']['ru'])
                r=pool.measure(f); shadow=pool.load_array(f/'shadow.csv',6)
                gate=np.flatnonzero(shadow[:,5]>.5)
                pair[rule]=(ticks,r,shadow,int(gate[0]) if len(gate) else None)
            a,aa,sa,k=pair['retain']; b,bb,sb,kb=pair['adopt']; assert k==kb
            n=min(len(a),len(b)) if k is None else k
            assert np.array_equal(a[:n,:11],b[:n,:11]) and np.array_equal(sa[:n],sb[:n])
            if k is not None:
                assert np.array_equal(a[k,:7],b[k,:7]) and np.array_equal(sa[k],sb[k])
                cut=a[k,0]
                with h5py.File(d/'retain/run.mat') as left,h5py.File(d/'adopt/run.mat') as right:
                    x=left['r/logs/truth/values'][:].T; y=right['r/logs/truth/values'][:].T
                    tx=left['r/logs/truth/t'][:].ravel(); ty=right['r/logs/truth/t'][:].ravel()
                    early=tx<cut-1e-7; other=ty<cut-1e-7
                    assert np.array_equal(tx[early],ty[other]) and np.array_equal(x[early],y[other])
                    ix=np.flatnonzero(abs(tx-cut)<1e-7)[0]; iy=np.flatnonzero(abs(ty-cut)<1e-7)[0]
                    assert np.array_equal(x[ix],y[iy])
                    # Plant outputs 1:16, 34, 35 carry all 18 continuous states.
                    matches.append(dict(case=sc['id'],seed=seed,fork_s=float(cut),truth_times=int(early.sum()),
                          pre_fork_all_truth_max_abs=0.,fork_all_truth_max_abs=0.,fork_18_state_max_abs=0.))
            row=dict(case=sc['id'],seed=seed,fork_s=None if k is None else float(a[k,0]),
                     common_ticks=n,first_turn_updates=None if k is None else int(sa[k,4]-sa[k,3]))
            for label,metric in [('retain',aa),('adopt',bb)]:
                t=metric['turns'][1]
                row.update({label+'_'+key:t[key] for key in ['rms','arc','retained','seconds']})
            rows.append(row)
            for rule in ('online','s20'):
                base=pool.measure(d/('baseline_'+rule)); newer=pool.measure(course.OUT/'runs/formal'/sc['id']/str(seed)/rule)
                row=dict(case=sc['id'],seed=seed,rule=rule)
                for label,metric in [('base',base),('course',newer)]:
                    row.update({label+'_'+key:metric[key] for key in ['complete','rms','arc','retained']})
                comparisons.append(row)
    table(OUT/'scores/共同出弯状态第二弯.csv',rows)
    table(OUT/'scores/同路线代价对照.csv',comparisons)
    raw=[pool.read(f) for f in (OUT/'runs').rglob('result.json')]
    course.base.write(OUT/'verification.json',dict(pairs=len(matches),runs=len(raw),
        max_native_command_difference_rad=max(s['command_error'] for s in raw),
        faults=sum(s['faults'] for s in raw),fallbacks=sum(s['fallback'] for s in raw),
        violations=np.sum([s['violations'] for s in raw],axis=0).tolist(),by_pair=matches))


if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='serve': fleet.serve(4,study=OUT,code=OUT/'runtime',entry='paired_worker',prepare=prepare)
    elif mode=='stop': fleet.halt(OUT)
    elif mode=='run': run()
    elif mode=='score': score()
    elif mode=='prepare': prepare()
    else: raise SystemExit('unknown mode')
