"""Start measured native simulations. Usage: python3 run_jobs.py PROJECT STAGE [workers]."""
import concurrent.futures
import os
import subprocess
import sys
from pathlib import Path

study=Path(__file__).resolve().parent
project=Path(sys.argv[1]).resolve()
stage=int(sys.argv[2])
workers=int(sys.argv[3]) if len(sys.argv)>3 else 4
subprocess.run([sys.executable,str(study/'freeze.py'),str(project)],check=True)
matlab=os.environ.get("MATLAB_BIN","matlab")
env=dict(os.environ,OMP_NUM_THREADS="1",VECLIB_MAXIMUM_THREADS="1")
quote=lambda p:"'"+str(p).replace("'","''")+"'"
def run(shard):
    expression=f"addpath({quote(study)});run_slice({quote(project)},{quote(study)},{stage},{shard},{workers})"
    logs=study/'runs'/'_workers';logs.mkdir(parents=True,exist_ok=True)
    with (logs/f'stage{stage}_{shard}.log').open('a') as f:
        return subprocess.run([matlab,'-singleCompThread','-batch',expression],env=env,stdout=f,stderr=subprocess.STDOUT).returncode
with concurrent.futures.ThreadPoolExecutor(workers) as pool:
    codes=list(pool.map(run,range(1,workers+1)))
print('MATLAB exit codes:',codes)
sys.exit(int(any(codes)))
