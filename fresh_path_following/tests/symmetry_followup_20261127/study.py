"""Isolated paired tests with one serialized MATLAB-process budget across every stage."""
import argparse
import datetime as dt
import fcntl
import hashlib
import json
import os
from pathlib import Path
import runpy
import signal
import subprocess
import time

CODE=Path(__file__).resolve().parent
ROOT=CODE.parents[1]
OUT=ROOT/'results/symmetry_followup_20261127'
PREV=ROOT/'results/force_switch_20261127'
shared=runpy.run_path(str(ROOT/'tests/rl_closed_loop_search/launch.py'))
policy=ROOT/'results/rl_bc_coverage_r4_20261112/bc_M_s04/bc_policy.mat'
STAGES={
    'mirror':[('L60',a,f,'straight') for f in (0,1000,-1000) for a in ('RL','FG','MHE')],
    'projected':[(g,'SYM',f,'straight') for g,forces in [('R60',(0,-1000,1000)),('L60',(0,1000)),('L120',(0,-1000))] for f in forces],
    'transfer':[('R75',a,f,'straight') for f in (0,-1000) for a in ('RL','SYM','FG')],
    'observer':[(g,'OBS',f,'straight') for g,fs in [('R60',(0,-1000,1000)),('R75',(0,-1000))] for f in fs],
    'labels':[],
}
EXTRA={
    'bend_pairs':[('L60',a,f,'bend') for f in (1000,-1000) for a in ('RL','FG','MHE')],
    'initial_sign':[('L60same','RL',f,'bend' if f else 'off') for f in (0,1000,-1000)],
    'history':[(g,'HIST',f,'straight') for g in ('R60','R75') for f in (0,-1000)],
}
def load(f):
    return json.loads(f.read_bytes())
def persist(f,obj):
    f.parent.mkdir(parents=True,exist_ok=True)
    if f.exists():
        if load(f)!=obj: raise ValueError(f'Conflicting manifest {f}')
        return
    tmp=f.with_suffix('.tmp')
    tmp.write_text(json.dumps(obj,ensure_ascii=False,indent=2)+'\n'); os.replace(tmp,f)
def digest(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()
def cases(stage):
    return [dict(id=f'{g}_{arm}_{force}'+('_bend' if ph=='bend' else ''),geometry=g,scene=2 if g=='L120' else 6,arm=arm,force_n=force,
                 onset_s=(21 if ph=='bend' else (9.2 if g=='R75' else (8 if force else 1))),duration_s=3 if g=='R75' else 2,
                 phase=ph if force else 'off') for g,arm,force,ph in (STAGES|EXTRA)[stage]]
def register():
    assert digest(policy)=='3820c71852a3b6bab39a8ea5a28ab5251a873c3fb75c8c3f8009f4949c82f6a8'
    persist(OUT/'protocol.json',dict(stages={k:cases(k) for k in STAGES},
        prior_matlab_s=load(PREV/'matlab_ledger.json')['combined_matlab_s'],limit_s=54000,
        mirror='Reflect original R60 about longitudinal axis: geometry, initial ey/heading and body force change sign. Match old zero/positive/negative R60 records. Fixed original controllers.',
        candidate='Exact odd action projection of frozen M-s04; diagnostic candidate, never replace frozen model. Retain L120 baseline protection check.',
        transfer='Preselected before trial: previously unused combined R=6.3 m, right 75 deg, station 1.6, ey=-0.15 m, heading +3 deg, 9.2–12.2 s pulse. Analysis uses C1 phase RMS and peak through finish.',
        admission='No faults/fallback/violations, lower affected right bend peak and RMS than stock, protect left turn and acquisition RMS within 5% relative to stock; report criteria case by case.',
        observer='Paired against Fixed-MPC, only one causal bounded lateral model innovation. No estimation of the true applied force assumed.',
        labels='Independent offline expert-label pilot; inspect actual pilot data manifest.'))
def ledger():
    prior=load(PREV/'matlab_ledger.json')['combined_matlab_s']
    ends=[]
    for f in OUT.glob('jobs/*/attempt*/start.json'):
        end=f.with_name('end.json')
        if not end.exists(): raise RuntimeError(f'Open prior process ledger {f}')
        ends.append(load(end)['seconds'])
    return dict(prior_matlab_s=prior,new_matlab_s=sum(ends),combined_matlab_s=prior+sum(ends),
                remaining_matlab_s=54000-prior-sum(ends),attempts=len(ends))
def run(stage):
    register()
    if stage in EXTRA:
        persist(OUT/('extension_'+stage+'.json'),dict(cases=cases(stage),purpose={
            'bend_pairs':'Mirror the previous bending pulses as well; one-to-one pairs at 21–23s.',
            'initial_sign':'Change the initial signs alone on L60 and compare with L120 with the same initial conditions and pulse.',
            'history':'Preselect additive student-state/history model before its test scores; assess right bend both on diagnostic and transfer geometry.'}[stage]))
    with (OUT/'budget.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        parent=OUT/'jobs'/stage
        if (parent/'done.json').exists(): return
        requested=cases(stage)
        if stage=='initial_sign':
            # Share startup and cache costs under the one cumulative MATLAB budget.
            has_history=(OUT/'candidate_student_history.json').exists()
            requested=cases('transfer')+(cases('history') if has_history else [])+cases('initial_sign')
            persist(OUT/'pooled_last_batch.json',dict(stages=['transfer','history','initial_sign'],
                                                      history_weights_ready=has_history,cases=requested))
        records=[x for x in requested if not (OUT/'runs'/x['id']/'summary.json').exists()]
        if any((OUT/'runs'/x['id']/'started.json').exists() for x in records):
            raise RuntimeError('Incomplete prior trajectory; inspect without replacing it')
        remaining=ledger()['remaining_matlab_s']
        if remaining<25: raise RuntimeError('Insufficient process budget')
        a=parent/f'attempt{len(list(parent.glob("attempt*")))+1:02}'
        spec=a/'request.json';persist(spec,dict(root=str(ROOT),out=str(OUT),cases=records))
        provenance=[policy,CODE/'run_symmetry_batch.m',Path(__file__),PREV/'matlab_ledger.json']
        if stage in ('projected','transfer'): provenance.append(CODE/'candidate_mirror.m')
        if stage=='observer': provenance.extend(sorted((CODE/'observer').glob('*.m')))
        if stage=='labels': provenance.append(CODE/'candidate_label.m')
        if any(x['arm']=='HIST' for x in requested):
            provenance.extend([CODE/f for f in ['candidate_correction.m','candidate_correction_actor.m','candidate_check_trace.m']])
            provenance.append(OUT/'candidate_student_history.json')
        persist(a/'inputs.json',{str(p.relative_to(ROOT)):digest(p) for p in provenance})
        q=lambda t:"'"+str(t).replace("'","''")+"'"
        call=f'candidate_label({q(ROOT)})' if stage=='labels' else f'run_symmetry_batch({q(spec)})'
        expr=f"fid=fopen('batch_ready.txt','w');fclose(fid);addpath({q(CODE)});{call};"
        child=None
        def stop(*_):raise KeyboardInterrupt
        signal.signal(signal.SIGTERM,stop)
        signal.signal(signal.SIGINT,stop)
        started=time.monotonic()
        persist(a/'start.json',dict(unix=time.time(),budget_remaining_s=remaining))
        try:
            with (a/'console.log').open('wb') as log:
                child=subprocess.Popen([shared['MATLAB'],'-singleCompThread','-batch',expr],cwd=a,stdout=log,
                        stderr=subprocess.STDOUT,start_new_session=True,
                        env=dict(os.environ,MATLAB_JAVA=shared['JAVA'],OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1'))
                persist(a/'pid.json',dict(pid=child.pid))
                while child.poll() is None:
                    age=time.monotonic()-started
                    if age>26 and not (a/'batch_ready.txt').exists():raise TimeoutError('MATLAB startup timed out before first line')
                    if age>=remaining-12:raise TimeoutError('Budget stop')
                    time.sleep(.3)
                if child.returncode:raise RuntimeError(f'MATLAB exited with {child.returncode}: {a}')
            for c in requested:
                s=load(OUT/'runs'/c['id']/'summary.json'); assert s['analysis_status']=='COMPLETED',c
        finally:
            if child and child.poll() is None: shared['terminate_group'](child)
            persist(a/'end.json',dict(seconds=time.monotonic()-started,returncode=child.returncode if child else None))
            totals=ledger()
            stamp=dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
            persist(OUT/f'ledger_{stamp}.json',totals);print(json.dumps(totals),flush=True)
        persist(parent/'done.json',dict(done=True))
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('stage',choices=[*STAGES,*EXTRA,'register']);opt=ap.parse_args()
    if opt.stage=='register':register()
    else:run(opt.stage)
