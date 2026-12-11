"""Launch paired branches from pinned source archives and frozen policies."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import hashlib, json, os, subprocess,time,sys
import runtime_prepare as prep
ROOT=prep.ROOT
CODE=Path(__file__).resolve().parent
OUT=ROOT/'results/exit_cross_90'
SOURCE=ROOT/'results/dense_preview_90/confirmation/runs'
POLICY={'matched3':ROOT/'results/symmetric_rl_90/training/candidate.mat','dense13':ROOT/'results/dense_preview_90/training/candidate.mat'}
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,v):p.write_text(json.dumps(v,indent=2,ensure_ascii=False)+'\n')
def worker(index,cases):
    remaining=[name for name in cases if not all((OUT/'runs'/(name+'_to_'+arm)/'summary.json').is_file() for arm in POLICY)]
    if not remaining:return
    jobs=OUT/'jobs'/f'worker{index}'
    job=jobs/f'attempt{len(list(jobs.glob("attempt*")))+1:02d}'
    job.mkdir(parents=True)
    inputs=[]
    for name in remaining:
        files={str(p):sha(p) for p in [SOURCE/name/'run.mat',SOURCE/name/'series.csv',*POLICY.values()]}
        arms=[]
        for arm,path in POLICY.items():
            assert sha(path)==json.loads((path.parent/'candidate_lock.json').read_bytes())['candidate_sha256']
            dest=OUT/'runs'/(name+'_to_'+arm)
            if (dest/'summary.json').is_file():continue
            if dest.exists():dest.rename(job/('incomplete_'+dest.name))
            arms.append(arm)
        inputs.append(dict(name=name,arms=arms,hashes=files))
    req=job/'input.json';save(req,dict(root=str(ROOT),out=str(OUT),sources=str(SOURCE),policies={k:str(v) for k,v in POLICY.items()},cases=inputs))
    q=lambda s:"'"+str(s).replace("'","''")+"'"
    matlab='/Applications/MATLAB_R2026b.app/bin/matlab'
    java=(os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
    start=time.monotonic()
    with (job/'console.log').open('w') as f:
        code=subprocess.run([matlab,'-singleCompThread','-batch',f'addpath({q(CODE)});run_exit_batch({q(req)});'],cwd=job,env=dict(os.environ,MATLAB_JAVA=java,OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1'),stdout=f,stderr=subprocess.STDOUT).returncode
    save(job/'end.json',dict(code=code,seconds=time.monotonic()-start))
    if code:raise RuntimeError((job/'console.log').read_text()[-2600:])
if __name__=='__main__':
    cases=[f'{g}_{att}_{side}_{arm}' for g in ('tight','wide') for att in ('toward','away') for side in ('L','R') for arm in POLICY]
    n=int(sys.argv[1]) if len(sys.argv)>1 else 3
    with ThreadPoolExecutor(n) as pool:
        results=[pool.submit(worker,i,cases[i::n]) for i in range(n)]
        for r in results:r.result()
