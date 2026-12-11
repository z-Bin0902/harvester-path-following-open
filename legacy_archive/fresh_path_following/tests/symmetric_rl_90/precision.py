"""Run and independently score the step-size sensitivity pair from the protocol."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import runpy
import subprocess
import sys
import time

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
STUDY = ROOT/'results/symmetric_rl_90'
OUT = STUDY/'precision'
PAST = ROOT/'results/headland_90_diagnosis_20261127/sym_refinement/frozen_0.005/runs'
CANDIDATE = STUDY/'training/candidate.mat'
LAUNCH = runpy.run_path(str(ROOT/'tests/rl_closed_loop_search/launch.py'))
ANALYZE = runpy.run_path(str(ROOT/'tests/force_switch/analyze.py'))


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def put(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False)+'\n')


def run(batch):
    arms = ['FG','MHE'] if batch == 'baselines' else ['candidate']
    ids = [f'{s}_{a}' for s in ('L','R') for a in arms]
    todo = [i for i in ids if not (OUT/'runs'/i/'summary.json').exists()]
    if not todo:
        return
    assert all(not (OUT/'runs'/i).exists() for i in todo)
    OUT.mkdir(parents=True,exist_ok=True)
    attempts = OUT/'jobs'/batch
    job = attempts/f'run{1+len(list(attempts.glob("run*"))):02d}'
    job.mkdir(parents=True)
    req = {'root':str(ROOT), 'out':str(OUT), 'batch':batch,'ids':todo,'policy':''}
    if batch == 'candidate':
        lock=json.loads((STUDY/'training/candidate_lock.json').read_bytes())
        assert sha(CANDIDATE)==lock['candidate_sha256']
        sys.path.insert(0,str(ROOT/'tests/headland_90_diagnosis'))
        from sym_refine import isolated_runner
        harness = job/'harness'
        harness.mkdir()
        test_runner = harness/'sym_refined_runner.m'
        test_runner.write_text(isolated_runner(.005))
        req.update(policy=str(CANDIDATE), policy_sha256=sha(CANDIDATE), runner_sha256=sha(test_runner))
    request = job/'request.json'
    put(request,req)
    def quote(path):
        return "'"+str(path).replace("'","''")+"'"
    expression = f"addpath({quote(CODE)});precision_batch({quote(request)});"
    with (job/'console.log').open('wb') as stream:
        start = time.monotonic()
        proc = subprocess.Popen([LAUNCH['MATLAB'],'-singleCompThread','-batch',expression],cwd=job,
                   stdout=stream,stderr=subprocess.STDOUT,start_new_session=True,
                   env=dict(os.environ,MATLAB_JAVA=LAUNCH['JAVA'],OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1'))
        put(job/'started.json',{'pid':proc.pid})
        try:
            while proc.poll() is None and not (job/'entered.json').exists() and time.monotonic()-start<90:
                time.sleep(.4)
            if not (job/'entered.json').exists() or proc.wait():
                raise RuntimeError(f'Check the fine-step simulation log in {job}')
        finally:
            if proc.poll() is None:
                LAUNCH['terminate_group'](proc)
            put(job/'end.json',dict(seconds=time.monotonic()-start,exitcode=proc.returncode))


def score():
    records = []
    for side in ('L','R'):
        for arm in ('RL','FG','MHE','candidate'):
            folder = PAST/f'RAW_away_{side}_RL' if arm=='RL' else OUT/'runs'/f'{side}_{arm}'
            summary = json.loads((folder/'summary.json').read_bytes())
            rows = ANALYZE['table'](folder/'series.csv')
            assert summary['max_logged_step_s']<=.005+1e-9 and summary['path_completed']
            assert math.isclose(abs(rows[-1]['ref_psi_rad']),math.pi/2)
            assert math.isclose(abs(rows[0]['ey_truth_m']),.6)
            assert math.isclose(math.degrees(rows[0]['epsi_truth_rad']),10 if side=='L' else -10)
            phases = {k:[] for k in ['initial','straight','bend']}
            arc_end = -math.inf
            for tick in rows:
                t = tick['t_s']
                if abs(tick['kappa_per_m'])>1e-9:
                    arc_end = t
                phase = 'bend' if t<=arc_end+6 else 'initial' if t<6 else 'straight'
                phases[phase].append(100*tick['ey_truth_m'])
            values = {key+'_rms_cm':math.sqrt(sum(y*y for y in v)/len(v)) for key,v in phases.items()}
            counts = {k:summary[k] for k in ANALYZE['COUNTS']}
            records.append(dict(side=side,arm=arm,source=str(folder.relative_to(ROOT)),
                           max_logged_step_s=summary['max_logged_step_s'],**values,**counts))
    ANALYZE['write'](OUT/'scores.csv',records)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['baselines','candidate','score'])
    action=parser.parse_args().action
    score() if action=='score' else run(action)
