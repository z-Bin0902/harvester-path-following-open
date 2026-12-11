"""Run registered, paired MATLAB chains. Resume only atomically completed rounds."""
import argparse
from hashlib import sha256
import json
import concurrent.futures
import os
from pathlib import Path
import subprocess
import time

here=Path(__file__).resolve().parent
root=here.parents[1]
out=root/'results/fleet_online_20261208'
parser=argparse.ArgumentParser()
parser.add_argument('stage',choices=['prepare','all','train','test','test0','test3','test6','replay','extra_prepare','extra','replay_extra'])
parser.add_argument('--workers',nargs='+',type=int,default=[1,2,3,4])
args=parser.parse_args()
env=dict(os.environ,OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1')
jre=Path.home()/'.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'
if jre.is_dir():env['MATLAB_JAVA']=str(jre)
logdir=out/'native_logs'
logdir.mkdir(parents=True,exist_ok=True)
matlab=Path(os.environ.get('MATLAB_BIN','/Applications/MATLAB_R2026b.app/bin/matlab'))
if args.stage=='prepare':
    # This project's macOS builder uses the installed Command Line Tools SDK.
    build=root/'tests/dualtrack_value/build_macos.sh'
    binaries=[(root/'src/+dualtrack/advance.cpp',root/'results/dualtrack_20261208/runtime/dualtrack_step.mexmaca64'),
              (root/'tests/dualtrack_value/value_plan.cpp',root/'results/dualtrack_value_20261208/runtime/dualtrack_value_plan.mexmaca64'),
              (here/'wheel18.cpp',out/'runtime/fleet_wheel_step.mexmaca64'),
              (here/'wheel18_trace.cpp',out/'runtime/fleet_wheel_trace.mexmaca64')]
    for source,binary in binaries:
        depends=[source]+([here/'wheel18.cpp'] if source.name=='wheel18_trace.cpp' else [])
        if not binary.is_file() or binary.stat().st_mtime<max(f.stat().st_mtime for f in depends):
            binary.parent.mkdir(parents=True,exist_ok=True)
            subprocess.run(['sh',str(build),str(matlab.parents[1]),str(source),str(binary)],check=True,cwd=root)
if 'extra' in args.stage:
    registered=json.loads((here/'supplement_protocol.json').read_text())
    supplied=out/'supplement_protocol.json';seal=out/'supplement_checkpoint_sha256.json'
    checkpoints=sorted(out.glob('chain*/*/round06/checkpoint.mat'))
    if len(checkpoints)!=4:raise RuntimeError('The four round-six training checkpoints are required for supplementary evaluation.')
    frozen={str(k.relative_to(out)):sha256(k.read_bytes()).hexdigest() for k in checkpoints}
    for file,value in [(supplied,registered),(seal,frozen)]:
        if file.exists():
            if json.loads(file.read_text())!=value:raise RuntimeError(f'Supplement inputs changed: {file}')
        else:file.write_text(json.dumps(value,indent=2)+'\n')
def work(w):
    time.sleep((w-1)*2.5)
    logpath=logdir/f'{args.stage}-{w}.log'
    for attempt in range(3):
        expression=f"disp('FLEET_NATIVE_READY');addpath('tests/fleet_online');run_fleet(\"{args.stage}\",{w});"
        cmd=[str(matlab),'-singleCompThread','-batch',expression]
        print(f'worker {w} {args.stage} log {logpath.name}',flush=True)
        with logpath.open('w') as f:
            task=subprocess.Popen(cmd,cwd=root,env=env,stdout=f,stderr=subprocess.STDOUT)
            deadline=time.monotonic()+85
            while task.poll() is None and time.monotonic()<deadline:
                if 'FLEET_NATIVE_READY' in logpath.read_text(errors='replace'):break
                time.sleep(1)
            if task.poll() is None and 'FLEET_NATIVE_READY' not in logpath.read_text(errors='replace'):
                task.terminate()
                try:task.wait(timeout=8)
                except subprocess.TimeoutExpired:task.kill();task.wait()
                continue
            if task.wait()!=0:raise RuntimeError(logpath.read_text(errors='replace')[-5000:])
            return
    raise RuntimeError(f'MATLAB startup {w}')
with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
    futures=[pool.submit(work,w) for w in ([1] if args.stage in ['prepare','extra_prepare'] else args.workers)]
    for f in futures:f.result()
