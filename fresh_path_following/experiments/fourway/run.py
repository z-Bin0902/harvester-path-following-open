"""Launch the supplemental MATLAB study. No writes to the source checkout."""
import json, hashlib, sys, os, argparse, concurrent.futures, subprocess
from pathlib import Path
HERE=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def folder(j,root=HERE):return root/'runs'/j['cohort']/j['scene']/str(j['seed'])/j['mode']
def inputs(project):
    base=project/'experiments'/'normal_measurement_v2'
    subprocess.run([sys.executable,'-B',str(base/'check.py'),str(project)],check=True)
    m=json.loads((HERE/'locked.json').read_text())
    for file,ref in m.items():
        if sha(base/file[2:] if file.startswith('N/') else HERE/file)!=ref:raise RuntimeError(file)
    tasks=json.loads((HERE/'schedule.json').read_text())
    if len(tasks)!=120:raise RuntimeError('task count')
    return tasks
def main():
    ap=argparse.ArgumentParser();ap.add_argument('project',type=Path);ap.add_argument('--workers',type=int,choices=range(4),default=0)
    a=ap.parse_args();project=a.project.expanduser().resolve()
    plan=inputs(project)
    if not a.workers:return
    logs=HERE/'runs'/'_workers';logs.mkdir(parents=True,exist_ok=True)
    def quote(s):return "'"+str(s).replace("'","''")+"'"
    def part(i):
        expr=f"addpath({quote(HERE)});run_comparison({quote(project)},{quote(HERE)},{i},{a.workers})"
        with (logs/f'{i}.log').open('a') as log:
            r=subprocess.run([os.environ.get('MATLAB_BIN','matlab'),'-singleCompThread','-batch',expr],
               cwd=HERE,env=dict(os.environ,OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1'),stdout=log,stderr=subprocess.STDOUT)
        return r.returncode
    with concurrent.futures.ThreadPoolExecutor(a.workers) as pool:codes=list(pool.map(part,range(1,a.workers+1)))
    print('MATLAB exit codes:',codes)
    if any(codes) or any(not (folder(j)/f).is_file() for j in plan for f in ['trajectory.mat','outcome.json']):
        raise SystemExit('Incomplete. See runs/_workers/*.log.')
if __name__=='__main__': main()
