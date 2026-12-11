"""Run the source-command replay and matched native-state diagnostic in original Simulink."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / 'results/m_s04_turn_replay'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))


def make_case(name, step, start, side, use_right_state=False, use_right_command=False):
    return dict(id=name, step=step, start=start, side=side, state_right=use_right_state,
                command_right=use_right_command, reflect_state=(side=='R' and not use_right_state),
                cmd_sign=-1 if side=='R' and not use_right_command else 1)


def cases():
    records=[]
    for step,grid in ((.005,'grid05'),(.01,'grid10')):
        for time0,label in ((19.8,'_edge'),(20.,'')):
            for side in ('L','R'):
                records.append(make_case(f'{grid}{label}_{side}',step,time0,side))
    records.extend([make_case('grid05_native_R',.005,20.,'R',True,True),
                    make_case('grid05_switch_R',.005,20.,'R',True,False)])
    return records


def write(path,record):
    path.write_text(json.dumps(record,indent=2)+'\n')


def main():
    todo=[r for r in cases() if not (OUT/'runs'/r['id']/'summary.json').exists()]
    if not todo: return
    jobs=OUT/'jobs'
    job=jobs/f'run{1+len(list(jobs.glob("run*"))):02d}'
    job.mkdir(parents=True)
    for c in todo:
        dest=OUT/'runs'/c['id']
        if dest.exists():
            dest.rename(job/('previous_incomplete_'+c['id']))
    frozen=[ROOT/'src/plant_known_18state_sfun.m',ROOT/'src/reference_error.m',ROOT/'src/pfcs_mismatch_plant_bind.m',CODE/'runner_command.m',CODE/'runner_batch.m']
    frozen += [ROOT/f'results/headland_90_20261127/runs/away_{side}_RL/run.mat' for side in ('L','R')]
    req=job/'request.json'
    write(req,dict(root=str(ROOT),out=str(OUT),cases=todo,hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in frozen}))
    def quote(p):return "'"+str(p).replace("'","''")+"'"
    expr=f'addpath({quote(CODE)});runner_batch({quote(req)});'
    with (job/'console.log').open('wb') as f:
        began=time.monotonic()
        proc=subprocess.Popen([MATLAB,'-singleCompThread','-batch',expr],cwd=job,stdout=f,stderr=subprocess.STDOUT,
                env=dict(os.environ,MATLAB_JAVA=JAVA,OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1'))
        write(job/'started.json',{'pid':proc.pid})
        result=proc.wait()
        write(job/'end.json',dict(exitcode=result,seconds=time.monotonic()-began))
        if result: raise RuntimeError((job/'console.log').read_text()[-5500:])

if __name__=='__main__':
    main()
