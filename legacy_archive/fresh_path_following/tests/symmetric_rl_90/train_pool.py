"""Reusable MATLAB processes, one private Simulink cache per worker."""
import os
import json
import subprocess
import time
from pathlib import Path
from train_design import CODE, OUT, ROOT, store

MATLAB='/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA=(os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))

def worker(id):
    return OUT/'workers'/f'worker{id}'

def run_pool():
    processes=[]
    for n in range(3):
        folder=worker(n)
        folder.mkdir(parents=True,exist_ok=True)
        if (folder/'stop').exists(): return
        q=lambda x:"'"+str(x).replace("'","''")+"'"
        attempts=sorted(folder.glob('attempt*'))
        att=folder/f'attempt{len(attempts)+1:02d}';att.mkdir()
        expr=f'addpath({q(CODE)});train_worker({q(ROOT)},{q(folder)});'
        log=(att/'console.log').open('ab')
        p=subprocess.Popen([MATLAB,'-singleCompThread','-batch',expr],cwd=att,
            env=dict(os.environ,MATLAB_JAVA=JAVA,OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1'),
            stdout=log,stderr=subprocess.STDOUT)
        processes.append((p,att)); store(att/'pid.json',dict(pid=p.pid,start=time.time()))
        end=time.time()+100
        while not (att/'entered.json').exists() and p.poll() is None and time.time()<end:time.sleep(.3)
        if not (att/'entered.json').exists():
            p.terminate()
            raise RuntimeError(f'MATLAB worker failed to enter {att}')
    for p,att in processes:
        code=p.wait();store(att/'end.json',dict(exit=code,end=time.time()))
        if code: raise RuntimeError(f'Worker stopped unexpectedly: {att}')
if __name__=='__main__':run_pool()
