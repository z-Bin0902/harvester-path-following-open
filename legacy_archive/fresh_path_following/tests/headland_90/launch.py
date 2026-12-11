"""Run only the frozen, zero-force, 90-degree mirror pairs."""
import concurrent.futures
import fcntl
import hashlib
import json
import os
from pathlib import Path
import runpy
import subprocess
import threading
import time

CODE=Path(__file__).resolve().parent
ROOT=CODE.parents[1]
OUT=ROOT/'results/headland_90_20261127'
SHARED=runpy.run_path(str(ROOT/'tests/rl_closed_loop_search/launch.py'))
PREV=ROOT/'results/large_initial_mirror_20261127/matlab_ledger.json'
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
    sign = 1 if side == 'L' else -1
    for level, offset, heading in [
            ('small', .3, -5), ('toward', .6, -10), ('away', .6, 10),
            ('opposite_small', -.3, 5), ('opposite_large', -.6, 5)]:
        for arm in ('RL','FG','MHE'):
            out.append(dict(id=f'{level}_{side}_{arm}',scene=6,level=level,side=side,arm=arm,
                            ey_m=sign*offset,psi_deg=sign*heading,
                            force_n=0,phase='off',onset_s=1))
    return out

def run_side(side, group=None, out=OUT):
    if group is None:
        group=cases(side)
    jobs=out/'jobs'/side
    for _ in range(4):
        pending=[]
        for c in group:
            directory=out/'runs'/c['id']
            if (directory/'summary.json').exists():
                result=json.loads((directory/'summary.json').read_bytes())
                assert result['analysis_status']=='COMPLETED',directory
            elif (directory/'started.json').exists():raise RuntimeError(f'Interrupted physical record: {directory}')
            else:pending.append(c)
        if not pending:return
        job=jobs/f'attempt{len(list(jobs.glob("attempt*")))+1:02d}'
        request=job/'request.json'
        put(request,dict(root=str(ROOT),out=str(out),cases=pending))
        q=lambda s:"'"+str(s).replace("'","''")+"'"
        expr=f'addpath({q(CODE)});run_headland_90({q(request)});'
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
    if not all((out/'runs'/r['id']/'summary.json').exists() for r in group):
        raise RuntimeError(f'Unable to enter MATLAB for {side}')

if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    with (OUT/'study.lock').open('a') as handle:
        fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
        prev=json.loads(PREV.read_bytes())['combined_matlab_s']
        inputs=[ROOT/'results/rl_bc_coverage_r4_20261112/bc_M_s04/bc_policy.mat',
                ROOT/'results/rl_bc_coverage_r4_20261112/roll_M_s04/c1_s06/predeclared.mat',
                ROOT/'results/mpc_confirm_c1_20261028/matrix/fg_k0_s06/predeclared.mat',
                ROOT/'results/mpc_confirm_c1_20261028/matrix/mpg_k0_s06/predeclared.mat',
                ROOT/'src/reference_path_library.m', ROOT/'init_pfcs18_params.m']
        def hashes():
            return {str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in inputs}
        frozen=hashes()
        assert frozen[str(inputs[0].relative_to(ROOT))]=='3820c71852a3b6bab39a8ea5a28ab5251a873c3fb75c8c3f8009f4949c82f6a8'
        groups=cases('L')+cases('R')
        assert len(set((c['side'],c['arm'],c['ey_m'],c['psi_deg']) for c in groups))==30
        put(OUT/'protocol.json', dict(scope='New zero-force nominal 90-degree mirrored headland quarter turns.',
            prior_matlab_s=prev,time_limit_s=None,cases=groups,radius_m=5.8,lead_in_m=20,lead_out_m=20,
            arc_degrees=90,speed_mps=1,payload_kg=0,initial_station_m=2,c1_bend_exit_window_s=6,
            frozen_inputs_sha256=frozen,
            compare='Report all five paired initial poses and all three controllers by phase, with fallbacks and actuator violations.'))
        try:
            with concurrent.futures.ThreadPoolExecutor(2) as pool:
                list(pool.map(run_side,['R','L']))
        finally:
            total=sum(json.loads(f.read_bytes())['seconds'] for f in OUT.glob('jobs/*/*/end.json'))
            results=list(OUT.glob('runs/*/summary.json'))
            account=dict(previous_matlab_s=prev,new_matlab_s=total,combined_matlab_s=prev+total,
                         completed=sum(json.loads(f.read_bytes())['analysis_status']=='COMPLETED' for f in results))
            account['frozen_inputs_match']=hashes()==frozen
            assert account['frozen_inputs_match']
            put(OUT/('matlab_ledger.json' if account['completed']==30 else f'partial_{int(time.time())}.json'),account)
            print(json.dumps(account),flush=True)
