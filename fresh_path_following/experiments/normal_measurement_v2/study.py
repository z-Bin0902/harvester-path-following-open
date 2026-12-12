"""Lock a run matrix before execution. All operations are local, with append-only run records."""
from pathlib import Path
import hashlib, json, os, argparse, subprocess, concurrent.futures

HERE=Path(__file__).resolve().parent
MODES=['online','freeze10','freezeLoad','freezeUnload','mpc','half','rl','guard3']
COHORTS={'paired':([102181,116593,138239,157271],[46337,62773,90149]),
         'new':([208127,226381,244997,267193],[51193,73589,95383])}

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def folder(j):
    return HERE/'runs'/j['cohort']/j['scene']/str(j['seed'])/j['mode']

def jobs():
    return [dict(cohort=c,route=r,seed=s,scene=f'r{r}_shock',mode=m)
            for m in MODES for c,(rr,ss) in COHORTS.items() for r in rr for s in ss]

def verify(project,register=False):
    v2=project/'experiments/counterfactual_v2'
    for name,exp in json.loads((v2/'registered_sha256.json').read_text()).items():
        src=project/name[3:] if name.startswith('v1/') else v2/name
        if sha(src)!=exp:raise RuntimeError(f'Original source changed: {src}')
    def record(name,obj):
        path=HERE/name
        if register and not path.exists() and not (HERE/'runs').exists():
            with path.open('x') as f:json.dump(obj,f,indent=2,ensure_ascii=False);f.write('\n')
        if json.loads(path.read_text())!=obj:raise RuntimeError(f'Frozen inputs changed: {name}')
    record('schedule.json',jobs())
    local=['normal_trial.m','normal_slice.m','replay_check.m','study.py','protocol.md','schedule.json']
    dep=['setup_adaptive_shared.m','experiments/counterfactual_v2/registered_sha256.json',
         'experiments/counterfactual_v2/setup_cf.m','src/fusion_command_mix.m',
         'src/reference_config.m','src/reference_compound_omega_path.m',
         'src/+adaptive_shared/value_forecast_plan.cpp','tests/dualtrack_value/value_plan.cpp',
         'tests/dualtrack_value/build_macos.sh','tests/dualtrack/track_nav.m','tests/dualtrack/track_route.m',
         'tests/dualtrack/track_project.m','tests/dualtrack/track_field.m',
         'src/+dualtrack/advance.cpp','src/+dualtrack/vehicle.m','src/+dualtrack/vector.m']
    record('registered_sha256.json',{**{n:sha(HERE/n) for n in local},**{'project/'+n:sha(project/n) for n in dep}})
    print('Verified 192 fixed jobs and all driver, protocol and dependency digests.',flush=True)

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('project',type=Path)
    ap.add_argument('--register',action='store_true')
    ap.add_argument('--workers',type=int,default=0,choices=range(0,5))
    a=ap.parse_args()
    project=a.project.expanduser().resolve()
    verify(project,a.register)
    if not a.workers:return
    logdir=HERE/'runs/_workers';logdir.mkdir(parents=True,exist_ok=True)
    env=dict(os.environ,OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1')
    def quote(s):return "'"+str(s).replace("'","''")+"'"
    def run(k):
        expr=f"addpath({quote(HERE)});normal_slice({quote(project)},{quote(HERE)},{k},{a.workers})"
        with (logdir/f'worker{k}.log').open('a') as log:
            return subprocess.run([os.getenv('MATLAB_BIN','matlab'),'-singleCompThread','-batch',expr],
                       cwd=HERE,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
    with concurrent.futures.ThreadPoolExecutor(a.workers) as pool:
        codes=list(pool.map(run,range(1,a.workers+1)))
    print('MATLAB exits',codes)
    if any(codes) or any(not (folder(j)/'outcome.json').is_file() or not (folder(j)/'trajectory.mat').is_file() for j in jobs()):
        raise SystemExit('Incomplete run. Inspect runs/_workers and rerun the same command to resume.')
if __name__=='__main__': main()
