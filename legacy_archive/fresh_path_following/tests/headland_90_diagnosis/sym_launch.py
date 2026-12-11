"""Run the quarter-turn projection diagnostic from the exact recorded trial declarations."""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import runpy
import subprocess
import time

CODE=Path(__file__).resolve().parent
ROOT=CODE.parents[1]
OUT=ROOT / 'results/headland_90_diagnosis_20261127'
BASE=ROOT / 'results/headland_90_20261127'
LIB=runpy.run_path(str(ROOT/'tests/headland_90/launch.py'))
put=LIB['put']

def main():
    OUT.mkdir(parents=True,exist_ok=True)
    with (OUT/'sym.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        plan=json.loads((BASE/'protocol.json').read_bytes())
        ids=[c['id'] for c in plan['cases'] if c['arm']=='RL']
        assert len(ids)==10
        projection=ROOT/'tests/symmetry_followup_20261127/candidate_mirror.m'
        put(OUT/'sym_protocol.json',dict(root=str(ROOT),out=str(OUT),ids=ids,baseline=str(BASE),
            action='(pi(x)-pi(Sx))/2 before command accumulation and existing clamps',
            projection_sha256=hashlib.sha256(projection.read_bytes()).hexdigest(),
            frozen_inputs=plan['frozen_inputs_sha256']))
        for path,expected in plan['frozen_inputs_sha256'].items():
            assert hashlib.sha256((ROOT/path).read_bytes()).hexdigest()==expected
        for attempt in range(1,5):
            todo=[]
            for name in ids:
                folder=OUT/'runs'/('SYM_'+name)
                if not folder.exists():
                    todo.append(name)
                else:
                    assert json.loads((folder/'summary.json').read_bytes())['analysis_status']=='COMPLETED'
            if not todo:break
            job=OUT/'jobs'/f'sym_{attempt:02d}'
            if (job/'end.json').exists(): continue
            request=job/'request.json'
            put(request,dict(root=str(ROOT),out=str(OUT),ids=todo))
            def quote(path):
                return "'"+str(path).replace("'","''")+"'"
            expr=f'addpath({quote(CODE)});sym_batch({quote(request)});'
            start=time.monotonic()
            shared=LIB['SHARED']
            with (job/'console.log').open('wb') as log:
                proc=subprocess.Popen([shared['MATLAB'],'-singleCompThread','-batch',expr],cwd=job,
                    env=dict(os.environ,MATLAB_JAVA=shared['JAVA'],OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1'),
                    start_new_session=True,stdout=log,stderr=subprocess.STDOUT)
                try:
                    while not (job/'entered.json').exists() and proc.poll() is None and time.monotonic()-start<65:
                        time.sleep(.3)
                    if (job/'entered.json').exists():
                        assert proc.wait()==0,job
                finally:
                    if proc.poll() is None: shared['terminate_group'](proc)
                    put(job/'end.json',dict(seconds=time.monotonic()-start,exitcode=proc.returncode))
        assert all((OUT/'runs'/('SYM_'+name)/'summary.json').exists() for name in ids)
        put(OUT/'sym_time.json',dict(matlab_process_seconds=sum(json.loads(f.read_bytes())['seconds'] for f in OUT.glob('jobs/sym_*/end.json')),completed=len(ids)))

if __name__=='__main__':
    main()
