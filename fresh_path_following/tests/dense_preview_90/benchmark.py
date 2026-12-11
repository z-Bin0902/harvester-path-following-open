"""Register paired 90-degree turns and run one locked dense policy on the existing benchmark."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import fcntl
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
STUDY = ROOT/'results/dense_preview_90'
OUT = STUDY/'evaluation'
OLD = ROOT/'results/symmetric_rl_90/evaluation'
TRAIN = STUDY/'training'
SPARSE = ROOT/'results/symmetric_rl_90/training'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))

def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()

def save(path, value):
    value = json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2)+'\n'
    path.parent.mkdir(exist_ok=True, parents=True)
    if path.is_file():
        assert value == path.read_text(), path
    else:
        tmp = path.with_suffix('.partial')
        tmp.write_text(value)
        tmp.replace(path)

def cases():
    registered = json.loads((OLD/'protocol.json').read_bytes())['cases']
    cases = []
    for c in registered:
        if c['arm'] != 'NEW':
            continue
        source = OLD/'runs'/c['id']
        cases.append(dict(c, template=str(source.relative_to(ROOT)), id=c['id'].replace('_NEW','_dense'), arm='DENSE', step=.01))
    assert len(cases) == 14
    fine = [dict(c, id=c['id']+'_5ms', step=.005) for c in cases if c['level']=='away' and c['track']=='primary']
    return cases+fine

def register():
    import csv
    rows = list(csv.DictReader((OLD/'phase_scores.csv').open()))
    assert len(rows)==56
    frozen = {}
    for r in rows:
        for name in ('series.csv','run.mat','declaration.json','summary.json'):
            path = ROOT/r['source']/name
            frozen[str(path.relative_to(ROOT))] = sha(path)
    for path in (OLD/'phase_scores.csv',OLD/'audit.json',SPARSE/'candidate.mat',SPARSE/'candidate_lock.json'):
        frozen[str(path.relative_to(ROOT))] = sha(path)
    assert sha(SPARSE/'candidate.mat')==json.loads((SPARSE/'candidate_lock.json').read_bytes())['candidate_sha256']
    save(OUT/'protocol.json', dict(cases=cases(),historical_sha256=frozen,policy='Use exclusively a training-development locked dense policy; obtain SHA before this evaluation.',
            arms=['original M-s04','Fixed-MPC','MHE-MPC','matched symmetric 3-point RL','matched symmetric 13-point RL'],
            track='Primary R=5.8,v=1; prior holdout R=5.55,v=1.1. Both groups have already been viewed. Separate newly held out confirmation is not pooled.',
            phases='first 6 s acquisition, nonzero curvature and 6s following last curved tick turning, all other ticks stable straight, RMS cm at header centre; scene-equal averages',
            comparison='Compare dense vs matched 3-point in both turns / three phases, strict right win vs Fixed, strict left non-regression vs M-s04, joint pair success; retain all faults and fallbacks.',
            fine='Left and right primary away starts additionally verified with maximum solver step .005 s, matched to previously tested fine-grid baselines; all other main comparisons use .01 s.'))

def launch(batch, cases, lock):
    todo = [c for c in cases if not (OUT/'runs'/c['id']/'summary.json').exists()]
    if not todo:
        return
    jobs = OUT/'jobs'/f'worker{batch:02d}'
    job = jobs/f'run{1+len(list(jobs.glob("run*"))):02d}'
    job.mkdir(parents=True)
    for c in todo:
        dest = OUT/'runs'/c['id']
        if dest.exists():
            dest.rename(job/('previous_incomplete_'+c['id']))
    req = job/'request.json'
    save(req, dict(root=str(ROOT),out=str(OUT),policy=str(TRAIN/'candidate.mat'),lock=lock,cases=todo))
    quote = lambda x: "'"+str(x).replace("'","''")+"'"
    cli = [MATLAB,'-singleCompThread','-batch',f'addpath({quote(CODE)});benchmark_batch({quote(req)});']
    start = time.monotonic()
    with (job/'console.log').open('w') as log:
        rc = subprocess.run(cli, cwd=job, stdout=log, stderr=subprocess.STDOUT, env=dict(os.environ,
                            MATLAB_JAVA=JAVA, OMP_NUM_THREADS='1', VECLIB_MAXIMUM_THREADS='1')).returncode
    save(job/'end.json',dict(exit_code=rc,seconds=time.monotonic()-start))
    if rc:
        raise RuntimeError((job/'console.log').read_text()[-2800:])

def main():
    p = argparse.ArgumentParser()
    p.add_argument('action', choices=['register','run'])
    p.add_argument('--workers', type=int, default=2)
    p.add_argument('--wait-lock', action='store_true',help='Start the benchmark when the trainer publishes the frozen actor.')
    a=p.parse_args()
    register()
    if a.action=='register':
        return
    with (OUT/'study.lock').open('a') as guard:
        fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
        lockfile=TRAIN/'candidate_lock.json'
        while a.wait_lock and not lockfile.is_file():
            time.sleep(1)
        details=json.loads(lockfile.read_bytes())
        networkhash=sha(TRAIN/'candidate_network.json')
        policyhash=sha(TRAIN/'candidate.mat')
        assert details['candidate_sha256']==policyhash and details['network_sha256']==networkhash
        lock=dict(policy_sha256=policyhash,network_sha256=networkhash,candidate_lock_sha256=sha(lockfile),locked_at_launch=True)
        save(OUT/'policy_at_launch.json',lock)
        design=cases()
        with ThreadPoolExecutor(a.workers) as executor:
            workers=[executor.submit(launch,k,design[k::a.workers],lock) for k in range(a.workers)]
            for worker in workers:worker.result()
        assert sha(TRAIN/'candidate.mat')==policyhash and sha(lockfile)==lock['candidate_lock_sha256']

if __name__=='__main__':
    main()
