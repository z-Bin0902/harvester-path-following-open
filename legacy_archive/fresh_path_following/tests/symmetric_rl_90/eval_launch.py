"""Run the declared validation matrix; baseline comparisons may run before the candidate is locked."""
import argparse
import concurrent.futures
import fcntl
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
BASE = ROOT/'results/headland_90_20261127'
OUT = ROOT/'results/symmetric_rl_90/evaluation'
TRAIN = ROOT/'results/symmetric_rl_90/training'
MATLAB='/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA=(os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
ARMS=('RL','FG','MHE','NEW')
POSES={'small':(.3,-5),'toward':(.6,-10),'away':(.6,10),'opposite_small':(-.3,5),'opposite_large':(-.6,5)}

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def write(path,d):
    txt=json.dumps(d,ensure_ascii=False,indent=2,sort_keys=True)+'\n'
    path.parent.mkdir(exist_ok=True,parents=True)
    if path.exists():
        assert path.read_text()==txt,path
    else:
        tmp=path.with_suffix('.tmp');tmp.write_text(txt);tmp.replace(path)

def design():
    cases=[]
    for track in ('primary','holdout'):
        for level, (ey,heading) in POSES.items():
            if track=='holdout' and level not in ('toward','away'):continue
            for side,sign in [('L',1),('R',-1)]:
                for arm in ARMS:
                    primary=track=='primary'
                    cases.append(dict(id=f'{track}_{level}_{side}_{arm}',track=track,level=level,side=side,arm=arm,
                            radius_m=5.8 if primary else 5.55,lead_in=20 if primary else 21,lead_out=20 if primary else 19,
                            speed_mps=1 if primary else 1.1,ey_m=ey*sign,heading_deg=heading*sign,
                            seed=2026082501 if primary else 2026112707))
    return cases

def folder(c):
    if c['track']=='primary' and c['arm']!='NEW':
        return BASE/'runs'/f"{c['level']}_{c['side']}_{c['arm']}"
    return OUT/'runs'/c['id']

def register():
    plan=json.loads((BASE/'protocol.json').read_bytes())
    for f,d in plan['frozen_inputs_sha256'].items():assert digest(ROOT/f)==d,f
    manifest={}
    for c in design():
        if c['track']=='primary' and c['arm']!='NEW':
            for name in ('run.mat','series.csv','summary.json','declaration.json'):
                p=folder(c)/name;manifest[str(p.relative_to(ROOT))]=digest(p)
    write(OUT/'protocol.json',dict(cases=design(),frozen_inputs=plan['frozen_inputs_sha256'],baseline_files=manifest,
            goals=dict(right='Candidate bend RMS < Fixed-MPC for each matched right turn.',
                       left='Candidate bend RMS <= M-s04 for each matched left turn; separately report +5% tolerance.',
                       phases='First 6 s acquisition; arc + 6 s following arc exit; remaining straight ticks.',
                       comparison='Compare each side by mean and worst case. No training or selection on these cases.'),
            solver=dict(method='ode15s',max_step_s=.01),force_n=0,payload_kg=0))
    return design()

def run_worker(tag,group):
    group=[c for c in group if not (folder(c)/'summary.json').is_file()]
    if not group:return
    assert all(not folder(c).exists() for c in group)
    job=OUT/'jobs'/tag/f'attempt{len(list((OUT/"jobs"/tag).glob("attempt*")))+1:02}'
    req=job/'request.json'
    write(req,dict(root=str(ROOT),out=str(OUT),cases=group,policy=str(TRAIN/'candidate.mat')))
    q=lambda v:"'"+str(v).replace("'","''")+"'"
    cmd=[MATLAB,'-singleCompThread','-batch',f'addpath({q(CODE)});eval_batch({q(req)});']
    start=time.monotonic()
    with (job/'console.log').open('wb') as log:
        rc=subprocess.run(cmd,cwd=job,env=dict(os.environ,MATLAB_JAVA=JAVA,OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1'),
             stdout=log,stderr=subprocess.STDOUT).returncode
    write(job/'end.json',dict(seconds=time.monotonic()-start,exit_code=rc))
    if rc:raise RuntimeError(f'Check {job}/console.log')
    assert all((folder(c)/'summary.json').exists() for c in group)

def main():
    ap=argparse.ArgumentParser();ap.add_argument('stage',choices=['baseline','candidate']);ap.add_argument('--workers',type=int,default=2)
    ap.add_argument('--wait-lock',action='store_true',help='Wait for the committed training lock before launching candidate simulations.')
    a=ap.parse_args()
    OUT.mkdir(exist_ok=True,parents=True)
    with (OUT/f'{a.stage}.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        cases=register()
        if a.stage=='candidate':
            if a.wait_lock:
                while not (TRAIN/'candidate_lock.json').is_file():
                    time.sleep(2)
            l=json.loads((TRAIN/'candidate_lock.json').read_bytes())
            assert digest(TRAIN/'candidate.mat')==l['candidate_sha256']
            assert digest(TRAIN/'candidate_network.json')==l['network_sha256']
            write(OUT/'tested_policy.json',dict(mat_sha256=l['candidate_sha256'],network_sha256=l['network_sha256'],lock_sha256=digest(TRAIN/'candidate_lock.json')))
            cases=[c for c in cases if c['arm']=='NEW']
        else:cases=[c for c in cases if c['track']=='holdout' and c['arm']!='NEW']
        with concurrent.futures.ThreadPoolExecutor(a.workers) as executor:
            futures=[executor.submit(run_worker,f'{a.stage}_{i}',cases[i::a.workers]) for i in range(a.workers)]
            for future in futures:future.result()
        print(a.stage,len(cases),'completed',flush=True)

if __name__=='__main__':main()
