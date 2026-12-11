"""Run only the frozen, zero-force, large-initial-pose mirror pairs."""
import concurrent.futures
import fcntl
import json
import os
from pathlib import Path
import runpy
import subprocess
import threading
import time

CODE=Path(__file__).resolve().parent
ROOT=CODE.parents[1]
OUT=ROOT/'results/large_initial_mirror_20261127'
SHARED=runpy.run_path(str(ROOT/'tests/rl_closed_loop_search/launch.py'))
PREV=ROOT/'results/symmetry_followup_20261127/matlab_ledger.json'
BOOT=threading.Lock()

def put(f, data):
    value=json.dumps(data,ensure_ascii=False,indent=2)+'\n'
    f.parent.mkdir(parents=True, exist_ok=True)
    if f.exists():
        if f.read_text()!=value: raise RuntimeError(f'Registration mismatch: {f}')
        return
    temp=f.with_suffix('.tmp')
    temp.write_text(value); temp.replace(f)

def cases(side):
    out=[]
    for level,angle in [('toward',10),('away',-10)]:
        for arm in ('RL','FG','MHE'):
            out.append(dict(id=f'{level}_{side}_{arm}',scene=6,level=level,side=side,arm=arm,
                            ey_m=.6 if side=='L' else -.6,psi_deg=-angle if side=='L' else angle,
                            force_n=0,phase='off',onset_s=1))
    return out

def run_side(side):
    group=cases(side);jobs=OUT/'jobs'/side
    for _ in range(4):
        pending=[]
        for c in group:
            directory=OUT/'runs'/c['id']
            if (directory/'summary.json').exists():
                result=json.loads((directory/'summary.json').read_bytes())
                assert result['analysis_status']=='COMPLETED',directory
            elif (directory/'started.json').exists():raise RuntimeError(f'Interrupted physical record: {directory}')
            else:pending.append(c)
        if not pending:return
        job=jobs/f'attempt{len(list(jobs.glob("attempt*")))+1:02d}'
        request=job/'request.json'
        put(request,dict(root=str(ROOT),out=str(OUT),cases=pending))
        q=lambda s:"'"+str(s).replace("'","''")+"'"
        expr=f'addpath({q(CODE)});run_large_mirror({q(request)});'
        proc=None;start=None
        try:
            with (job/'console.log').open('wb') as log:
                with BOOT:
                    start=time.monotonic(); put(job/'start.json',dict(unix=time.time()))
                    proc=subprocess.Popen([SHARED['MATLAB'],'-singleCompThread','-batch',expr],cwd=job,
                          env=dict(os.environ,MATLAB_JAVA=SHARED['JAVA'],OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1'),
                          stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                    put(job/'pid.json',dict(pid=proc.pid))
                    while proc.poll() is None and not (job/'matlab_entered.json').exists() and time.monotonic()-start<45:
                        time.sleep(.3)
                if not (job/'matlab_entered.json').exists():continue
                if proc.wait():raise RuntimeError(f'MATLAB stopped after initialization: {job}')
        finally:
            if proc and proc.poll() is None: SHARED['terminate_group'](proc)
            if start is not None:put(job/'end.json',dict(seconds=time.monotonic()-start,exitcode=proc.returncode if proc else None))
    if not all((OUT/'runs'/r['id']/'summary.json').exists() for r in group):
        raise RuntimeError(f'Unable to enter MATLAB for {side}')

if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    with (OUT/'study.lock').open('a') as handle:
        fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
        prev=json.loads(PREV.read_bytes())['combined_matlab_s']
        put(OUT/'protocol.json', dict(scope='Two fresh matched original-controller trials per side (toward and away), no force.',
            prior_matlab_s=prev,time_limit_s=None,cases=cases('R')+cases('L'),radius_m=5.8,
            arc_degrees=60,speed_mps=1,payload_kg=0,initial_station_m=2,c1_bend_exit_window_s=6,
            compare='All trajectories, report fallbacks and constraint violations; max |ey_L+ey_R| with matched time and station.',
            baseline_replay='Right side against old E3 (toward) / E5 (away) runs, scene 6; smaller mirror in symmetry_followup.'))
        try:
            with concurrent.futures.ThreadPoolExecutor(2) as pool:
                list(pool.map(run_side,['R','L']))
        finally:
            total=sum(json.loads(f.read_bytes())['seconds'] for f in OUT.glob('jobs/*/*/end.json'))
            results=list(OUT.glob('runs/*/summary.json'))
            account=dict(previous_matlab_s=prev,new_matlab_s=total,combined_matlab_s=prev+total,
                         completed=sum(json.loads(f.read_bytes())['analysis_status']=='COMPLETED' for f in results))
            put(OUT/('matlab_ledger.json' if account['completed']==12 else f'partial_{int(time.time())}.json'),account)
            print(json.dumps(account),flush=True)
