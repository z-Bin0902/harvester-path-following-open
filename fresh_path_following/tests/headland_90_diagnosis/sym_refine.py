"""Refine the Plant solver step on isolated copies of the frozen RL test harness."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time
import numpy as np
from sym_launch import ROOT, OUT, CODE, LIB, put
from sym_score import SC, ACTOR

SOURCE=ROOT/'src/rl_td3_scenario_runner.m'
IDS=['away_L_RL','away_R_RL']
FINE=OUT/'sym_refinement'

def replace_once(text,old,new):
    assert text.count(old)==1, old
    return text.replace(old,new)

def isolated_runner(step):
    text=SOURCE.read_text()
    text=replace_once(text,'function run = rl_td3_scenario_runner(','function run = sym_refined_runner(')
    text=replace_once(text,"fileparts(fileparts(mfilename('fullpath')))","fileparts(fileparts(which('rl_td3_scenario_runner')))")
    text=replace_once(text,"'MaxStep', '0.01', 'RelTol'",f"'MaxStep', '{step}', 'RelTol'")
    text=replace_once(text,"'MaxStep',0.01,'RelTol'",f"'MaxStep',{step},'RelTol'")
    # Read back the live model configuration immediately before starting the simulation.
    old='    simOut = sim(simulation);'
    check=f"    assert(str2double(get_param(model,'MaxStep'))=={step} && strcmp(get_param(model,'Solver'),'ode15s'));\n"
    return replace_once(text,old,check+old)

def run(step,frozen=False):
    out=FINE/('frozen_'+str(step) if frozen else str(step))
    prefix='RAW_' if frozen else 'SYM_'
    ids=[i for i in IDS if not (out/'runs'/(prefix+i)/'summary.json').exists()]
    if not ids: return out
    assert not any((out/'runs'/(prefix+i)).exists() for i in ids)
    job=out/'jobs'/f'run{len(list((out/"jobs").glob("run*")))+1:02d}'
    folder=job/'diagnostic_runner'; folder.mkdir(parents=True)
    code=folder/'sym_refined_runner.m'; code.write_text(isolated_runner(step))
    req=job/'request.json'
    put(req,dict(root=str(ROOT),out=str(out),ids=ids,max_step_s=step,use_frozen=frozen,source_sha256=hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
                 isolated_runner_sha256=hashlib.sha256(code.read_bytes()).hexdigest()))
    shared=LIB['SHARED']
    def quote(p): return "'"+str(p).replace("'","''")+"'"
    expr=f'addpath({quote(CODE)});sym_batch({quote(req)});'
    with (job/'console.log').open('wb') as log:
        start=time.monotonic()
        proc=subprocess.Popen([shared['MATLAB'],'-singleCompThread','-batch',expr],cwd=job,
                env=dict(os.environ,MATLAB_JAVA=shared['JAVA'],OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1'),
                start_new_session=True,stdout=log,stderr=subprocess.STDOUT)
        try:
            while not (job/'entered.json').exists() and proc.poll() is None and time.monotonic()-start<65: time.sleep(.3)
            assert (job/'entered.json').exists() and proc.wait()==0,job
        finally:
            if proc.poll() is None: shared['terminate_group'](proc)
            put(job/'end.json',dict(seconds=time.monotonic()-start,exitcode=proc.returncode))
    return out

def score(step,out,prefix='SYM_'):
    sc=[SC['score'](out/'runs'/(prefix+i),SC['LIB']['reference_windows']()) for i in IDS]
    pair=SC['paired'](*sc)
    records=[ACTOR['load'](out/'runs'/(prefix+i)) for i in IDS]
    n=pair['shared_ticks']; t=records[0][0][:n]
    left,right=[r[1][:n] for r in records]
    net=ACTOR['frozen_network'](); replay_errors=[]
    for z in [left,right]:
        x=z[:,:12]
        if prefix=='SYM_':
            act=1.6*(ACTOR['action'](net,x)-ACTOR['action'](net,x*ACTOR['SIGN']))
        else:
            act=3.2*ACTOR['action'](net,x)
        replay_errors.append(max(abs(np.clip(32*x[:,7]+act,-32,32)-np.rad2deg(z[:,13]))))
    assert max(replay_errors)<2e-5
    defect=np.abs(left[:,:12]*ACTOR['SIGN']-right[:,:12])
    cmds=np.abs(np.rad2deg(left[:,13]+right[:,13]))
    def first(mask):
        return float(t[np.where(mask)[0][0]]) if np.any(mask) else None
    max_logged_step=max(np.diff(SC['read_signals'](out/'runs'/(prefix+i))[1].ravel()).max() for i in IDS)
    assert max_logged_step<=step+1e-8
    return dict(step_s=step,**pair,rel_tol=1e-6,abs_tol=1e-8,max_logged_step_s=max_logged_step,
                max_command_replay_error_deg=max(replay_errors),
                first_observation_mirror_difference_gt_1e_4=first(np.max(defect,axis=1)>1e-4),
                first_command_mirror_difference_gt_0_01_deg=first(cmds>.01),
                max_command_mirror_difference_deg=float(max(cmds)),
                max_steer_difference_at_1_8s_deg=32*float(defect[9,5]),
                completed=sum(x['row']['completed'] for x in sc),
                faults=sum(x['row']['fault_count'] for x in sc),fallbacks=sum(x['row']['fallback_count'] for x in sc),
                actuator_violations=sum(x['row']['actuator_violations'] for x in sc))

if __name__=='__main__':
    os.makedirs(FINE,exist_ok=True)
    put(FINE/'protocol.json',dict(scope='Step size sensitivity for symmetric candidate, away L and R, all other settings fixed.',
        source=str(SOURCE),ids=IDS,baseline_step_s=.01,intermediate_step_s=.005,conditional_smaller_step_s=.0025,
        rule='Use the third grid if the intermediate grid mirror residual exceeds 0.001 cm.'))
    rows=[score(.01,OUT)]
    for step in [.005,.0025]:
        rows.append(score(step,run(step)))
        SC['LIB']['write'](FINE/'grid.csv',rows)
        if rows[-1]['max_mirror_residual_cm']<.001: break
    print(rows, flush=True)
