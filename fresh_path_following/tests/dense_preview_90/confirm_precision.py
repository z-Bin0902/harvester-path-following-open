"""Post hoc two-step-size sensitivity with matched frozen controllers and starting states."""
import csv
import fcntl
import os
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np

import confirm_launch as main
import confirm_score as check

OUT=main.STUDY/'confirmation_precision'
CASES=[c for c in main.scenes(('fixed','dense13')) if c['side']=='R' and c['speed_mps']==.85]
assert len(CASES)==4

def batch(c):
    if (OUT/'runs'/c['id']/'summary.json').exists():return
    base=OUT/'jobs'/c['id'];job=base/f'attempt{len(list(base.glob("attempt*")))+1:02d}';job.mkdir(parents=True)
    partial=OUT/'runs'/c['id']
    if partial.exists():partial.rename(job/'incomplete')
    req=job/'request.json';main.save(req,dict(root=str(main.ROOT),prior=str(main.OUT),out=str(OUT),cases=[c]))
    q=lambda p:"'"+str(p).replace("'","''")+"'"
    expr=f'addpath({q(main.CODE)});confirm_precision_batch({q(req)});'
    with (job/'console.log').open('w') as log:
        start=time.time()
        code=subprocess.run([main.MATLAB,'-singleCompThread','-batch',expr],cwd=job,stdout=log,stderr=subprocess.STDOUT,
                env=dict(os.environ,MATLAB_JAVA=main.JAVA,OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1')).returncode
    main.save(job/'exit.json',dict(code=code,seconds=time.time()-start))
    if code:raise RuntimeError((job/'console.log').read_text()[-1800:])

def scores():
    ref=check.LIB['reference_windows']()
    nets={'dense13':check.network(main.STUDY/'training')}
    prior={}
    with (main.OUT/'phase_scores.csv').open() as f:
        for row in csv.DictReader(f):prior[row['id']]=row
    result=[]; pairs=[]
    for ms,root in [(10,main.OUT),(5,OUT)]:
        check.OUT=root
        by={}
        for c in CASES:
            r=check.score(c,ref,nets)
            if ms==10:
                assert abs(r['bend_rms_cm']-float(prior[c['id']]['bend_rms_cm']))<1e-10
                assert r['run_sha256']==prior[c['id']]['run_sha256']
            t=np.array(check.LIB['read_mat_matrices'](root/'runs'/c['id']/'run.mat',['/r/logs/truth/t'])['/r/logs/truth/t']).ravel()
            step=1000*max(np.diff(t));assert abs(step-ms)<1e-7
            result.append(dict(step_ms=ms,measured_step_ms=step,**r));by[c['attitude'],c['arm']]=r
        for label in ('toward','away'):
            a=by[label,'dense13'];b=by[label,'fixed'];delta=a['bend_rms_cm']-b['bend_rms_cm']
            pairs.append(dict(attitude=label,max_step_ms=ms,control_period_s=.2,dense_bend_rms_cm=a['bend_rms_cm'],
                        fixed_bend_rms_cm=b['bend_rms_cm'],dense_minus_fixed_cm=delta,
                        lowest_bend_rms='dense13' if delta<0 else 'fixed' if delta>0 else 'tie',
                        dense_initial_cm=a['initial_rms_cm'],fixed_initial_cm=b['initial_rms_cm'],
                        dense_straight_cm=a['straight_rms_cm'],fixed_straight_cm=b['straight_rms_cm']))
    check.WRITE(OUT/'phase_scores.csv',result);check.WRITE(OUT/'paired.csv',pairs)
    main.save(OUT/'audit.json',dict(post_hoc=True,scope='two right turns; changing only maximum plant integration step',
         original_files_rechecked=4,new_files_rechecked=4,runs_completed=sum(x['completed'] for x in result),
         faults=sum(x['faults'] for x in result),fallbacks=sum(x['fallbacks'] for x in result),violations=sum(x['violations'] for x in result),
         max_reconstruction_error_m=max(x['geometry_error_m'] for x in result),controls_sample_time_s=.2,
         original_confirmation_protocol_sha=main.sha(main.STUDY/'protocol.json'),dense_candidate_sha=main.sha(main.STUDY/'training/candidate.mat'),
         pair_sha=main.sha(OUT/'paired.csv')))

if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    with (OUT/'run.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        with ThreadPoolExecutor(4) as pool:list(pool.map(batch,CASES))
        scores()
