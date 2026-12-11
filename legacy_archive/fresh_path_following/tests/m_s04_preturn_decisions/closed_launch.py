"""Isolated live-observation controller experiment, changing only the frozen network query."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

CODE=Path(__file__).resolve().parent
ROOT=CODE.parents[1]
OUT=ROOT/'results/m_s04_preturn_decisions/closed_loop'
MATLAB='/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA=(os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
BASE=ROOT/'results/headland_90_20261127/runs/away_R_RL'
POLICY=ROOT/'results/rl_bc_coverage_r4_20261112/bc_M_s04/bc_policy.mat'
MAIN=[('original',0,0),('pre5',75,100),('preview',87,100),('from15',75,10000),('from20',100,10000),('always',0,10000),('start_to_entry',0,100),('from_preview',87,10000)]


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def put(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False)+'\n')


def single(s,old,new):
    assert s.count(old)==1,old
    return s.replace(old,new)


def build(h,step):
    source=ROOT/'src/rl_td3_scenario_runner.m'
    controller=ROOT/'src/rl_td3_preview_controller_sfun.m'
    a=source.read_text()
    a=single(a,'function run = rl_td3_scenario_runner(','function run = closed_runner(')
    a=single(a,"fileparts(fileparts(mfilename('fullpath')))","fileparts(fileparts(which('rl_td3_scenario_runner')))")
    a=single(a,"controllerFunction = 'rl_td3_preview_controller_sfun';","controllerFunction = 'closed_controller';")
    a=single(a,'["rl_td3_preview_controller_sfun","restored_shared_rl_controller_sfun"]','["closed_controller","restored_shared_rl_controller_sfun"]')
    a=single(a,"'MaxStep', '0.01', 'RelTol'",f"'MaxStep', '{step}', 'RelTol'")
    a=single(a,"'MaxStep',0.01,'RelTol'",f"'MaxStep',{step},'RelTol'")
    (h/'closed_runner.m').write_text(a)
    b=single(controller.read_text(),'function rl_td3_preview_controller_sfun(block)','function closed_controller(block)')
    b=single(b,"a = double(extractdata(predict(policy.actor,dlarray(single(obs),'CB'))));","a = closed_action(policy,obs,b.CurrentTime);")
    (h/'closed_controller.m').write_text(b)
    return [source,controller,h/'closed_runner.m',h/'closed_controller.m']


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--grid',choices=[5,10],type=int,required=True)
    ap.add_argument('--extra',type=Path);args=ap.parse_args()
    cfg=[dict(case=n,first_tick=b,end_tick=e,mode='mirror' if n!='original' else 'original') for n,b,e in MAIN]
    tag='main'
    if args.extra:
        cfg=json.loads(args.extra.read_bytes())
        tag=args.extra.stem
    step=args.grid/1000
    for c in cfg:
        c.update(id=f"grid{args.grid:02d}_"+c['case'],step=step)
    todo=[c for c in cfg if not (OUT/'runs'/c['id']/'summary.json').is_file()]
    if not todo:return
    jobs=OUT/'jobs'/f'{tag}{args.grid:02d}';job=jobs/f'run{1+len(list(jobs.glob("run*"))):02d}'
    h=job/'harness';h.mkdir(parents=True)
    for c in todo:
        dest=OUT/'runs'/c['id']
        if dest.exists():dest.rename(job/('previous_incomplete_'+c['id']))
    files=build(h,step)+[CODE/'closed_action.m',CODE/'closed_batch.m',BASE/'run.mat',POLICY]
    if args.extra:
        files.append(args.extra)
        probes = [c['mode'] in ('far_response','previous_command_response') for c in cfg]
        if any(probes):
            assert all(probes)
            source = CODE/'feature_probes'/'closed_extra_action.m'
            override = h/'closed_extra_action.m'
            override.write_bytes(source.read_bytes())
            files.extend([source,override])
        else:
            files.append(CODE/'closed_extra_action.m')
    assert sha(POLICY)=='3820c71852a3b6bab39a8ea5a28ab5251a873c3fb75c8c3f8009f4949c82f6a8'
    req=job/'request.json';put(req,dict(root=str(ROOT),out=str(OUT),step=step,cases=todo,sha256={str(p):sha(p) for p in files}))
    def quote(x):return "'"+str(x).replace("'","''")+"'"
    expr=f'addpath({quote(CODE)});closed_batch({quote(req)});'
    with (job/'console.log').open('wb') as f:
        start=time.monotonic()
        p=subprocess.Popen([MATLAB,'-singleCompThread','-batch',expr],cwd=job,env=dict(os.environ,MATLAB_JAVA=JAVA,OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1'),stdout=f,stderr=subprocess.STDOUT)
        put(job/'started.json',dict(pid=p.pid));rc=p.wait()
        put(job/'end.json',dict(exitcode=rc,seconds=time.monotonic()-start))
        if rc:raise RuntimeError((job/'console.log').read_text()[-3500:])
    assert all(sha(p)==v for p,v in [(Path(k),v) for k,v in json.loads(req.read_bytes())['sha256'].items()])


if __name__=='__main__':main()
