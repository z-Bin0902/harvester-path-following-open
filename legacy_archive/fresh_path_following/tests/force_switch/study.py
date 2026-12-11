"""Freeze inputs, run the matched force pulses, and cap the sum of MATLAB process lifetimes."""
import concurrent.futures
import datetime as dt
import fcntl
import json
import os
from pathlib import Path
import runpy
import signal
import subprocess
import sys
import threading
import time

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / 'results/force_switch_20261127'
PRIOR = ROOT / 'results/rl_initial_error_sweep_20261125/matlab_ledger.json'
OLD = runpy.run_path(str(ROOT / 'tests/rl_initial_error_sweep/launch.py'))
RUNTIME = runpy.run_path(str(OLD['SHARED']))
save, read, digest = (OLD[k] for k in ('record', 'read', 'digest'))
limit = 54000
stop = threading.Event()
boot = threading.Lock()
meter = threading.RLock()
active = {}
used = 0.0

def freeze():
    scenes = [2, 6]
    pulses = [('off', 1, 0)] + [(ph, on, f) for ph,on in [('initial',1),('straight',8),('bend',21)]
                                     for f in [1000,-1000]]
    cases = [dict(id=f's{s:02d}_{ph}_{f}_{a}', scene=s, phase=ph, onset_s=on, force_n=f, arm=a)
             for s in scenes for ph,on,f in pulses for a in ['RL','FG','MHE']]
    plan = dict(cases=cases, payload_kg=0, nominal_mass_kg=7800, rhoCalpha=1.1,
                speed_mps=1, initial_ey_m=-.3, initial_heading_deg=5, initial_s_m=2,
                height_m=1, ramp_s=.2, plateau_s=1.6, duration_s=2, recovery_window_s=8,
                peak_window='onset to removal + 8 s inclusive; same absolute time against same-arm same-path zero',
                recovery='first 5 Hz tick in +/-5 cm held continuously across 1 s of sampled data; the full hold must fit within 8 s',
                phase_definition='C1: initial t<6 before first bend, bend includes 6 s after exit, rest straight',
                observations='one pulse per independent trajectory; fixed common seeds; case count is not an independent replicate count',
                prior_s=read(PRIOR)['combined_matlab_s'], combined_limit_s=limit, stop_reserve_s=45)
    save(OUT/'protocol.json', plan)
    sources=[CODE/'run_force_batch.m',Path(__file__),PRIOR,OLD['POLICY'],ROOT/'src/pfcs_mismatch_plant.m',
             ROOT/'src/pfcs_mismatch_plant_bind.m',ROOT/'src/rl_td3_scenario_runner.m',ROOT/'src/fixed_mpc_scenario_runner.m',
             ROOT/'src/plant_known_18state_sfun.m', ROOT/'tests/mpc_confirm_c1/c1_scenes.m']
    for s in scenes:
        for folder in [ROOT/f'results/rl_bc_coverage_r4_20261112/roll_M_s04/c1_s{s:02d}']+[
            ROOT/f'results/mpc_confirm_c1_20261028/matrix/{a}_k0_s{s:02d}' for a in ['fg','mpg']]:
            sources.append(folder/'predeclared.mat')
    assert digest(OLD['POLICY']) == '3820c71852a3b6bab39a8ea5a28ab5251a873c3fb75c8c3f8009f4949c82f6a8'
    save(OUT/'frozen_inputs.json',{str(p.relative_to(ROOT)):digest(p) for p in sources})
    return plan

def spent():
    with meter:
        return used+sum(time.monotonic()-t for t in active.values())

def guard():
    if stop.is_set() or spent()>=limit-45:
        stop.set()
        raise TimeoutError('Coordinator stopped at combined process budget or peer failure')

def one_scene(scene, cases):
    global used
    for attempt in range(1,5):
        guard()
        group=[c for c in cases if not (OUT/'runs'/c['id']/'summary.json').exists()]
        if not group:
            return
        if any((OUT/'runs'/c['id']/'started.json').exists() for c in group):
            raise RuntimeError('Incomplete trajectory already on disk; must audit before retry')
        folder=OUT/'jobs'/str(scene)/f'attempt{attempt:02d}'
        if folder.exists():
            continue
        spec=folder/'request.json'
        save(spec,dict(root=str(ROOT),out=str(OUT),cases=group))
        quote=lambda x:"'"+str(x).replace("'","''")+"'"
        expr=f"addpath({quote(CODE)});run_force_batch({quote(spec)});"
        proc=None
        started=None
        entered=folder/'matlab_entered.json'
        try:
            with (folder/'console.log').open('wb') as log:
                with boot:
                    guard()
                    started=time.monotonic()
                    with meter:
                        active[scene]=started
                    save(folder/'start.json',dict(monotonic=started,unix=time.time()))
                    proc=subprocess.Popen([RUNTIME['MATLAB'],'-singleCompThread','-batch',expr],
                        cwd=folder,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,
                        env=dict(os.environ,MATLAB_JAVA=RUNTIME['JAVA'],OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1'))
                    save(folder/'pid.json',dict(pid=proc.pid))
                    while proc.poll() is None and not entered.exists() and time.monotonic()-started<55:
                        guard()
                        time.sleep(.3)
                if not entered.exists():
                    continue
                while proc.poll() is None:
                    guard()
                    time.sleep(.4)
                if proc.returncode:
                    raise RuntimeError(f'MATLAB exited {proc.returncode}; see {folder}')
                if not all((OUT/'runs'/c['id']/'summary.json').exists() for c in group):
                    raise RuntimeError(f'Missing trajectories for scene {scene}')
                return
        finally:
            if proc is not None and proc.poll() is None:
                RUNTIME['terminate_group'](proc)
            if started is not None:
                elapsed=time.monotonic()-started
                with meter:
                    used+=elapsed
                    del active[scene]
                save(folder/'end.json',dict(seconds=elapsed,entered=entered.exists()))
    raise RuntimeError(f'Could not enter MATLAB for scene {scene}')

def run():
    global used
    plan=freeze()
    literature=read(OUT/'reading_gate.json')
    assert literature['distinct_fulltext_read']>=100 and digest(OUT/'literature.tsv')==literature['index_sha256']
    with (OUT/'run.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        used=plan['prior_s']
        for f in OUT.glob('jobs/*/*/start.json'):
            used+=read(f.with_name('end.json'))['seconds']
        for sig in [signal.SIGINT,signal.SIGTERM]:
            signal.signal(sig,lambda *_: stop.set())
        try:
            with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
                futures=[pool.submit(one_scene,s,[c for c in plan['cases'] if c['scene']==s]) for s in [2,6]]
                for f in concurrent.futures.as_completed(futures):
                    try:
                        f.result()
                    except BaseException:
                        stop.set()
                        raise
        finally:
            total=spent()
            done=list(OUT.glob('runs/*/summary.json'))
            stamp=dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
            account=dict(previous_matlab_s=plan['prior_s'],new_matlab_s=total-plan['prior_s'],
                         combined_matlab_s=total,remaining_matlab_s=limit-total,finished_records=len(done))
            save(OUT/f'ledger_{stamp}.json',account)
            print(json.dumps(account),flush=True)
            if len(done)==len(plan['cases']):
                save(OUT/'matlab_ledger.json',account)

if __name__=='__main__':
    if sys.argv[1]=='prepare': freeze()
    elif sys.argv[1]=='run': run()
    else: raise ValueError('Use prepare or run')
