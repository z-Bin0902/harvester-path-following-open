"""Registered native MATLAB study, including development-only selection."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

TEST = Path(__file__).resolve().parent
ROOT = TEST.parents[1]
OUT = ROOT / 'results/dualtrack_value_20261208'
OLD = ROOT / 'results/dualtrack_20261208'
sys.path.insert(0, str(ROOT / 'tests/dualtrack'))
import readout
readout.OUT = OUT


def write(path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def immutable(path, obj):
    if path.exists():
        if json.loads(path.read_text()) != obj:
            raise RuntimeError(f'Record belongs to different inputs: {path}')
    else:
        write(path, obj)


def fingerprint():
    prior = json.loads((OLD/'implementation_lock.json').read_text())
    used = [TEST/'ValueTrack.m', TEST/'value_plan.cpp', TEST/'value_trial.m', TEST/'protocol.json', TEST/'build_macos.sh',
            ROOT/'run_dualtrack_value_learning.m', ROOT/'tests/dualtrack/readout.py',
            ROOT/'tests/fusion_continuous/score.py', *[ROOT/name for name in prior]]
    return {str(p.relative_to(ROOT)): sha256(p.read_bytes()).hexdigest() for p in used}


def select():
    protocol = json.loads((TEST/'protocol.json').read_text())
    variants = [('model',0,0),('c035',.35,0),('c100',1.,0),('a035',0,.035),('a140',0,.14)]
    scores = []
    for tag,gain,margin in variants:
        group = []
        for road in protocol['development_roads']:
            p = OUT/'development'/tag/f'r{road}_6'/'run.mat'
            group.append(readout.score(p)[0])
        scores.append(dict(tag=tag,gain=gain,margin=margin,**readout.group(group)))
    def order(r):
        return (-r['complete'],-r['accepted'],-r['retained'],r['over_threshold_arcs'],r['arc_cm'] or 1e6)
    chosen = dict(gain=min(scores[1:3],key=order)['gain'],margin=min(scores[3:],key=order)['margin'])
    # Scalar counts from legacy scoring can have numpy scalar types.
    import numpy as np
    scores = [{k:v.item() if isinstance(v,np.generic) else v for k,v in r.items()} for r in scores]
    immutable(OUT/'development/scores.json',scores)
    immutable(OUT/'selection.json',chosen)
    print('Selected from 15 development cases:',chosen,flush=True)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('stage',choices=['prepare','development','formal','probe','endurance','run'])
    parser.add_argument('--workers',type=int,default=5)
    args=parser.parse_args()
    if args.workers<1: parser.error('workers must be positive')
    env=dict(os.environ,OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1')
    java=Path.home()/'.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'
    if java.exists(): env.setdefault('MATLAB_JAVA',str(java))
    matlab=os.getenv('MATLAB_BIN') or shutil.which('matlab') or '/Applications/MATLAB_R2026b.app/bin/matlab'
    logdir=OUT/'native_logs';logdir.mkdir(parents=True,exist_ok=True)
    def native(stage,worker,count):
        # Concurrent application startup can stall before MATLAB evaluates the
        # batch expression. Retry startup only; preserve any simulation failure.
        time.sleep(2.5*(worker-1))
        ready='VALUE_TRACK_NATIVE_READY'
        path=logdir/f'{stage}-{worker}.log'
        for attempt in range(3):
            expression=f"run_dualtrack_value_learning('{stage}',{worker},{count});"
            if stage=='endurance':
                expression=f"addpath('tests/dualtrack_value');run_value_endurance({worker},{count});"
            cmd=[matlab,'-singleCompThread','-batch',f"disp('{ready}');{expression}"]
            with path.open('w') as log:
                child=subprocess.Popen(cmd,cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT)
                deadline=time.monotonic()+65
                while child.poll() is None and time.monotonic()<deadline and ready not in path.read_text(errors='replace'):
                    time.sleep(1)
                if child.poll() is not None or ready in path.read_text(errors='replace'):
                    code=child.wait()
                    if code:raise subprocess.CalledProcessError(code,cmd)
                    return
                child.terminate()
                try:child.wait(timeout=8)
                except subprocess.TimeoutExpired:child.kill();child.wait()
            path.rename(logdir/f'{stage}-{worker}-startup-{attempt+1}.log')
        raise RuntimeError(f'MATLAB did not start for {stage} worker {worker}')
    stages=['development','formal','probe'] if args.stage=='run' else [args.stage]
    if args.stage=='run' and not (OUT/'planner_parity.json').exists():
        native('prepare',1,1)
    for stage in stages:
        if stage in ('formal','probe','endurance'):
            immutable(OUT/'implementation_lock.json',fingerprint())
            if not (OUT/'selection.json').is_file(): raise RuntimeError('Missing development selection.')
        if stage=='endurance':
            immutable(OUT/'endurance/protocol.json',json.loads((TEST/'long_protocol.json').read_text()))
            extra=[TEST/'run_value_endurance.m',TEST/'long_protocol.json',OUT/'selection.json',OUT/'implementation_lock.json']
            immutable(OUT/'endurance/implementation.json',{str(p.relative_to(ROOT)):sha256(p.read_bytes()).hexdigest() for p in extra})
        n=1 if stage=='prepare' else args.workers
        print('Starting',stage,flush=True)
        with ThreadPoolExecutor(n) as pool:
            futures=[pool.submit(native,stage,i,n) for i in range(1,n+1)]
            for f in futures: f.result()
        if stage=='development': select()
        if stage in ('formal','probe'): immutable(OUT/'implementation_lock.json',fingerprint())
        print('Finished',stage,flush=True)


if __name__=='__main__':
    main()
