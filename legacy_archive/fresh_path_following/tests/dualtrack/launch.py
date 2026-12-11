"""Parallel, paired MATLAB trials. Keep a hash of the experiment before seeing its scores."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from pathlib import Path
import argparse
import json
import os
import shutil
import subprocess

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'results/dualtrack_20261208'
TEST=Path(__file__).resolve().parent


def checksum(path):
    return sha256(path.read_bytes()).hexdigest()


def sources():
    direct=[*sorted((ROOT/'src/+dualtrack').glob('*')),ROOT/'src/dualtrack_plant_sfun.m',
            ROOT/'run_dualtrack_study.m',ROOT/'build_dualtrack_harvester.m',
            TEST/'TrackController.m',*sorted(TEST.glob('track_*.m')),TEST/'io_rollout.cpp',TEST/'protocol.json',
            ROOT/'tests/continual_omega/forecast/ForecastOmega.m',ROOT/'tests/continual_omega/ContinuingOmega.m',
            ROOT/'tests/fast_online_omega/course/CourseBellman.m',ROOT/'tests/fast_online_omega/FastBellman.m',
            ROOT/'results/continual_omega_20261208/forecast/runtime/forecast_rollout.cpp',
            ROOT/'results/continual_omega_20261208/forecast/selection.json',ROOT/'results/continual_omega_20261208/forecast/protocol.json']
    return {str(p.relative_to(ROOT)):checksum(p) for p in direct if p.is_file()}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--workers',type=int,default=5)
    args=parser.parse_args()
    if args.workers<1:parser.error('workers must be positive')
    matlab=os.getenv('MATLAB_BIN') or shutil.which('matlab') or '/Applications/MATLAB_R2026b.app/bin/matlab'
    env=dict(os.environ,OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1')
    java=Path.home()/'.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'
    if java.is_dir():env.setdefault('MATLAB_JAVA',str(java))
    logs=OUT/'native_logs';logs.mkdir(exist_ok=True,parents=True)
    def run(label,expr):
        with (logs/(label+'.log')).open('w') as f:
            subprocess.run([matlab,'-singleCompThread','-batch',expr],cwd=ROOT,stdout=f,stderr=subprocess.STDOUT,env=env,check=True)
    contract=OUT/'implementation_lock.json';now=sources()
    if contract.exists():
        if json.loads(contract.read_text())!=now:raise RuntimeError('Existing runs use a different implementation.')
    else:contract.write_text(json.dumps(now,indent=2,ensure_ascii=False)+'\n')
    run('prepare',"run_dualtrack_study('prepare');run_dualtrack_study('pilot');")
    print('Open-loop verification passed. Dispatching the formal cases.',flush=True)
    with ThreadPoolExecutor(args.workers) as pool:
        futures=[pool.submit(run,f'batch{i}',f"run_dualtrack_study('batch',{i},{args.workers});") for i in range(1,args.workers+1)]
        for f in futures:f.result()
    assert sources()==now
    print('Formal cases saved. Replaying the plant and the five control policies.',flush=True)
    run('replay',"run_dualtrack_study('replay');")
    print('Native replay complete.',flush=True)


if __name__=='__main__':main()
