"""Run the four independent MATLAB evaluation workers against read-only training checkpoints."""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

ROOT=Path(__file__).resolve().parents[2]
SOURCE=ROOT/'results/fleet_online_20261208'
OUT=ROOT/'results/fleet_convergence_20261208'
def hashes():
    return {str(p.relative_to(SOURCE)):hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(SOURCE.glob('chain*/*/round*/checkpoint.mat'))}

def worker(index):
    time.sleep(2*(index-1))
    log=OUT/f'matlab-{index}.log'
    env=dict(os.environ,OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1')
    java=Path.home()/'.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'
    if java.exists():env.setdefault('MATLAB_JAVA',str(java))
    matlab=env.get('MATLAB_BIN','/Applications/MATLAB_R2026b.app/bin/matlab')
    command="disp('VALUE_AUDIT_READY');addpath('tests/fleet_convergence');run_fleet_value_audit(%d);"%index
    for _ in range(3):
        with log.open('w') as stream:
            proc=subprocess.Popen([matlab,'-singleCompThread','-batch',command],cwd=ROOT,env=env,stdout=stream,stderr=subprocess.STDOUT)
            deadline=time.monotonic()+80
            while proc.poll() is None and time.monotonic()<deadline:
                if 'VALUE_AUDIT_READY' in log.read_text(errors='replace'):break
                time.sleep(1)
            if proc.poll() is None and 'VALUE_AUDIT_READY' not in log.read_text(errors='replace'):
                proc.terminate()
                try:proc.wait(timeout=8)
                except subprocess.TimeoutExpired:proc.kill();proc.wait()
                continue
            if proc.wait():raise RuntimeError(log.read_text(errors='replace')[-4000:])
            return
    raise RuntimeError('MATLAB did not reach the evaluation entry point: '+str(log))
if __name__=='__main__':
    OUT.mkdir(exist_ok=True)
    previous=hashes();assert len(previous)==24
    with ThreadPoolExecutor(max_workers=4) as pool:
        for _ in pool.map(worker,range(1,5)):pass
    assert hashes()==previous
    (OUT/'original_checkpoint_sha256.json').write_text(json.dumps(previous,indent=2)+'\n')
    print('All 32 additional paired online evaluations finished; 24 saved training checkpoints verified.')
