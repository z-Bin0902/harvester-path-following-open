"""Paired closed-loop speed-disturbance experiment using the frozen speed-scheduled benchmark."""
import argparse
import fcntl
import math
from pathlib import Path
import sys

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / "results/rl13_speed_fluctuation_20261130"
sys.path.insert(0, str(ROOT / "tests/rl13_speed_omega"))
import speed_omega as baseline
from speed_omega import fleet, read, save, digest, weight_for_speed, record_solver_failure

ARMS = ("scheduled", "fixed", "mhe")
FORCES = {"Z": 0, "W1": 1500, "W2": 3000}
WORKER = ROOT / "tests/rl13_omega_focus/omega_worker.m"
RL = ROOT / "results/dense_preview_90/runtime/harness/dense_runtime_runner.m"
MPC = ROOT / "results/rl13_mismatch_90/runtime/mismatch90_mpc_runner.m"


def bind_harness():
    """Derive isolated native harnesses: only the plant body-axis Fx source and argument plumbing differ."""
    runtime = OUT / "runtime"
    runtime.mkdir(exist_ok=True)
    def generate(src, name, changes):
        text = src.read_text()
        for old, new in changes:
            assert text.count(old) == 1, (src,old)
            text = text.replace(old, new)
        f = runtime / (name+".m")
        if f.exists():
            assert f.read_text() == text, f
        else:
            f.write_text(text)
    generate(RL, "wave_rl_runner", [
        ("function run = dense_runtime_runner(", "function run = wave_rl_runner("),
        ("tEnd, agent, plantOverride, runContext, plantVariant)\n", "tEnd, agent, plantOverride, runContext, plantVariant, longitudinalForce)\n"),
        ("variables.mismatch_enabled=usingMismatch;", "variables.longitudinal_force=longitudinalForce;\nvariables.mismatch_enabled=usingMismatch;"),
        ("assignin(mw, 'rleval_vxRef', v.vxRef);", "assignin(mw, 'rleval_vxRef', v.vxRef);\nassignin(mw,'rleval_longitudinal',v.longitudinal_force);"),
        ("    if v.mismatch_enabled && k==2", """    if k==1
        add_block('simulink/Sources/From Workspace',[model '/Disturbance 1'], ...
            'VariableName','rleval_longitudinal','Interpolate','on','OutputAfterFinalValue','Holding final value');
        continue;
    end
    if v.mismatch_enabled && k==2""")])
    generate(MPC, "wave_mpc_runner", [
        ("function run = mismatch90_mpc_runner(", "function run = wave_mpc_runner("),
        ("    shadowOptions, plantVariant)\n", "    shadowOptions, plantVariant, longitudinalForce)\n"),
        ("elseif nargin == 10 || nargin == 11", "elseif nargin == 12"),
        ("variables.mismatch_enabled=usingMismatch;", "variables.longitudinal_force=longitudinalForce;\nvariables.mismatch_enabled=usingMismatch;"),
        ("assignin(mw, 'fmpsr_vxRef', variables.vxRef);", "assignin(mw, 'fmpsr_vxRef', variables.vxRef);\nassignin(mw,'fmpsr_longitudinal',variables.longitudinal_force);"),
        ("        if variables.mismatch_enabled && i==2", """        if i==1
            add_block('simulink/Sources/From Workspace',[model '/Fdx'], ...
                'VariableName','fmpsr_longitudinal','Interpolate','on','OutputAfterFinalValue','Holding final value');
            continue;
        end
        if variables.mismatch_enabled && i==2""")])
    generate(WORKER, "wave_native_worker", [
        ("function omega_worker(", "function wave_native_worker("),
        ("initial=struct('s',2,", "longitudinalForce=wave_force_input(duration,c);\ninitial=struct('s',2,"),
        ("runner=@mismatch90_mpc_runner;", "runner=@wave_mpc_runner;"),
        ("duration,ctx,shadow,variant);", "duration,ctx,shadow,variant,longitudinalForce);"),
        ("runner=@dense_runtime_runner;", "runner=@wave_rl_runner;"),
        ("duration,policy,struct(),ctx,actual);", "duration,policy,struct(),ctx,actual,longitudinalForce);"),
        ("'initial_errors',initial,'run_context',ctx,", "'initial_errors',initial,'longitudinal_force_time_n',longitudinalForce,'run_context',ctx,")])
    return {str(f.relative_to(ROOT)):digest(f) for f in [RL,MPC,WORKER,*sorted(runtime.glob("*.m")),CODE/"wave_worker.m",CODE/"wave_force_input.m"]}


def register():
    OUT.mkdir(exist_ok=True)
    old=read(baseline.OUT/"protocol.json")
    baseline.audit_weights(old)
    lock=read(baseline.OUT/"design_lock.json")
    assert digest(baseline.OUT/"protocol.json")==lock["protocol_sha256"]
    native=bind_harness()
    cases=[]
    for c in old["test"]:
        i=int(c["case_id"][1:3])-1
        kinds=["W1","W2"]
        if c["case_id"] in ("N04v4","N04v3"):
            kinds.insert(0,"Z")
        for kind in kinds:
            cases.append(dict(c,case_id=c["case_id"]+"_"+kind,source_id=c["case_id"],wave=kind,
                              force_n=FORCES[kind],slow_phase=2*math.pi*i/8,
                              fast_phase=2*math.pi*((3*i+1)%8)/8))
    assert len(cases)==66
    plan=dict(test=cases,arms=ARMS,weights=old["weights"],base_protocol=lock["protocol_sha256"],
              native_sources=native,baseline_phase_sha256=digest(baseline.OUT/"phase_scores.csv"),
              physics="Fixed task speed and longitudinal PI reference. Only plant Fdx(t) varies. Same body-axis force waveform in each 3-arm cell; tyre, load, steering, ideal synchronous sensors, lateral force, yaw moment, actuator limits and initial conditions are unchanged. No future force or speed is fed to controllers. Path-specific phases are fixed across speeds and both amplitudes.",
              wave="Fx=A*(1-cos(pi*min(t/4,1)))/2 * [0.68*sin(2*pi*t/16+slow_phase)+0.32*sin(2*pi*t/5+fast_phase)]; force samples every 0.1 s, linearly interpolated. Strengths are chosen sensitivity inputs, not measured field percentiles. The vehicle generates its actual speed dynamically.",
              route="Select RL and both fixed MPC controller configurations once from the task speed, identical to the archived baseline; no online weight switching, training or controller modification.",
              paired="Eight previous test geometries, all four nominal speeds. 96 archived fixed-task-speed/no-Fx control trajectories; 192 new disturbed runs and 6 zero-input wiring controls. Retain all runs and failures. Primary operational metric is per-path RMS of both turns plus their following 6 s; also score initial, settled straight, four reversals, middle constant-radius arcs, turns, and exits separately. Comparison means use common completed paired phases. Measure actual vx at control times and after ramp, range and deviation from v0, constraints, completion, fault, fallback.")
    p=OUT/"protocol.json"
    if p.exists(): assert read(p)==dict(plan,arms=list(ARMS))
    else: save(p,plan)
    seal=dict(protocol_sha256=digest(p),low=baseline.BASE_HASH,high=baseline.FAST_HASH,training_updates=0)
    path=OUT/"design_lock.json"
    if path.exists(): assert read(path)==seal
    else: save(path,seal)
    return plan


def run(p):
    base=read(baseline.OUT/"protocol.json")
    order=sorted(p["test"],key=lambda c:(c["wave"]!="Z", -c["speed_mps"], c["source_id"], c["wave"]))
    tasks=[]
    for c in order:
        for arm in ("mhe","scheduled","fixed"):
            net=weight_for_speed(base,c["speed_mps"]) if arm=="scheduled" else ROOT/base["weights"]["original"]["file"]
            folder=OUT/"test"/c["level"]/c["case_id"]/arm
            j=fleet.task("test",c,net,folder,native=True,study=OUT)
            j.update(arm=arm)
            tasks.append(j)
    fleet.dispatch(tasks,study=OUT,timeout_s=7200,handle_failure=record_solver_failure)
    assert len(list((OUT/"test/aligned").glob("*/*/result.json")))==len(tasks)==198
    save(OUT/"done.json",dict(runs=len(tasks),perturbed=192,zero_checks=6,
                               archived_baselines=96,training_updates=0,protocol_sha256=digest(OUT/"protocol.json")))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("mode",choices=("register","serve","run","stop"))
    parser.add_argument("--workers",type=int,default=6)
    a=parser.parse_args()
    if a.mode=="serve":
        fleet.serve(a.workers,study=OUT,code=CODE,entry="wave_worker",prepare=register)
    elif a.mode=="stop":
        fleet.halt(OUT)
    else:
        plan=register()
        if a.mode=="run":
            with (OUT/"coordinator.lock").open("a") as guard:
                fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB);run(plan)
        else: print("Registered",len(plan["test"]),"conditions",flush=True)

