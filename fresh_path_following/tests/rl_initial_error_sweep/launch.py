"""Register and run the paired initial-error sweep on the frozen nominal Plant."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
import fcntl
import hashlib
import json
import os
from pathlib import Path
import runpy
import signal
import subprocess
import threading
import time


CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / "results/rl_initial_error_sweep_20261125"
SHARED = ROOT / "tests/rl_closed_loop_search/launch.py"
PRIOR = ROOT / "results/rl_mirror_consistency_20261125/summary.json"
REFERENCE = ROOT / "results/rl_plant_mismatch_p1b_20261118/comparison.csv"
POLICY = ROOT / "results/rl_bc_coverage_r4_20261112/bc_M_s04/bc_policy.mat"
LIMIT = 54_000.
RESERVE = 65.
PRIOR_SECONDS = 50405.65766035403
LEVELS = [(-.60, 5), (-.30, 10), (-.60, 10), (-.30, -5), (-.60, -10)]
SCENES = (2, 6, 16)
ARMS = ("RL", "FG", "MHE")
BOOT = threading.Lock()
METER = threading.Lock()
STOP = threading.Event()
active = {}
closed_seconds = 0.


def read(file):
    return json.loads(file.read_bytes())


def record(file, data):
    if file.exists():
        if read(file) != data:
            raise ValueError(f"Existing record differs: {file}")
        return
    file.parent.mkdir(parents=True, exist_ok=True)
    tmp = file.with_name(file.name + f".{os.getpid()}.{threading.get_ident()}.tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf8")
    os.replace(tmp, file)


def digest(file):
    h = hashlib.sha256()
    with file.open("rb") as inp:
        for block in iter(lambda: inp.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def prepare():
    if read(PRIOR)["combined_matlab_s"] != PRIOR_SECONDS:
        raise ValueError("Prior MATLAB ledger changed")
    with REFERENCE.open() as inp:
        baselines = [dict(scene=int(v["scene"]), arm=v["arm"], record=v["record"], ey_m=-.30, psi_deg=5)
                     for v in csv.DictReader(inp)
                     if v["condition"] == "K0" and int(v["scene"]) in SCENES and v["arm"] in ARMS]
    assert {(v["scene"], v["arm"]) for v in baselines} == {(s, a) for s in SCENES for a in ARMS}
    assert len(baselines) == 9
    cases = [dict(id=f"E{i}_s{scene:02d}_{arm}", scene=scene, arm=arm, ey_m=ey, psi_deg=psi)
             for i, (ey, psi) in enumerate(LEVELS, 1) for scene in SCENES for arm in ARMS]
    plan = dict(study="Initial-error sensitivity of frozen M-s04, FG and MHE-MPC",
                condition="K0 nominal empty", scenes=list(SCENES), cases=cases, baselines=baselines,
                previous_matlab_s=PRIOR_SECONDS, combined_limit_s=LIMIT, shutdown_reserve_s=RESERVE,
                thresholds="Frozen C1 windows: initial before first curve and t<6s, curve plus 6s after each exit, remaining straight.",
                primary="Within-scene RMS in cm by phase; compare each arm with its matched frozen baseline and peers. Report all failed cases separately.",
                holdout_opened=False, conclusion_allowed=False)
    paths = [Path(__file__).resolve(), CODE/"run_initial_batch.m", SHARED, PRIOR, REFERENCE, POLICY,
             ROOT/"tests/mpc_confirm_c1/c1_scenes.m", ROOT/"tests/mpc_confirm_c1/c1_case.m",
             ROOT/"tests/mpc_confirm_c1/c1_metrics.py", ROOT/"tests/rl_bc_coverage_r4/r4_case.m",
             ROOT/"tests/unified_four_algorithm_20261023/unified_analyze.m",
             ROOT/"init_pfcs18_params.m", ROOT/"src/reference_config.m", ROOT/"src/controller_config.m",
             ROOT/"src/fixed_mpc_scenario_runner.m", ROOT/"src/rl_td3_scenario_runner.m",
             ROOT/"src/rl_td3_preview_controller_sfun.m", ROOT/"src/rl_td3_preview_config.m",
             ROOT/"results/mhe_actuator_stage2_20261024/peff_attempt_01/peff_summary.json"]
    paths.extend(ROOT/b["record"]/name for b in baselines
                 for name in ("predeclared.mat", "run.mat", "series.csv", "summary.json", "truth.csv"))
    hashes = {str(p.relative_to(ROOT)): digest(p) for p in paths}
    if hashes[str(POLICY.relative_to(ROOT))] != "3820c71852a3b6bab39a8ea5a28ab5251a873c3fb75c8c3f8009f4949c82f6a8":
        raise ValueError("Frozen policy changed")
    record(OUT/"protocol.json", plan)
    record(OUT/"frozen_inputs.json", hashes)
    return plan


def clock_init():
    global closed_seconds
    closed_seconds = 0.
    for f in OUT.glob("jobs/*/attempt*/start.json"):
        end = f.with_name("end.json")
        if not end.exists():
            raise RuntimeError(f"MATLAB attempt has no closed ledger: {f}")
        closed_seconds += read(end)["seconds"]


def spent():
    with METER:
        return PRIOR_SECONDS + closed_seconds + sum(time.monotonic()-t for t in active.values())


def guard():
    if spent() >= LIMIT - RESERVE:
        STOP.set()
        raise TimeoutError("Reached the combined MATLAB shutdown reserve")
    if STOP.is_set():
        raise InterruptedError("Coordinator stopping")


def run_job(label, group, shared):
    global closed_seconds
    folder = OUT/"jobs"/label
    original = dict(root=str(ROOT), out=str(OUT), cases=group)
    record(folder/"job.json", original)
    for _ in range(3):
        guard()
        new_cases = []
        for case in group:
            run = OUT/"runs"/case["id"]
            if (run/"summary.json").exists():
                continue
            if (run/"started.json").exists():
                raise RuntimeError(f"Preserving incomplete physical attempt: {run}")
            new_cases.append(case)
        if not new_cases:
            break
        att = folder/f"attempt{len(list(folder.glob('attempt*')))+1:02d}"
        spec = att/"request.json"
        record(spec, dict(original, cases=new_cases))
        quote = lambda v: "'" + str(v).replace("'", "''") + "'"
        expr = f"addpath({quote(CODE)});run_initial_batch({quote(spec)});"
        entered = att/"matlab_entered.json"
        proc = None
        start = None
        try:
            with (att/"console.log").open("wb") as log:
                with BOOT:
                    guard()
                    start = time.monotonic()
                    record(att/"start.json", dict(unix=time.time(), monotonic=start))
                    with METER:
                        active[str(att)] = start
                    proc = subprocess.Popen([shared["MATLAB"], "-singleCompThread", "-batch", expr],
                                            cwd=att, env=dict(os.environ, MATLAB_JAVA=shared["JAVA"],
                                            OMP_NUM_THREADS="1", VECLIB_MAXIMUM_THREADS="1"),
                                            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                    record(att/"pid.json", dict(pid=proc.pid))
                    while proc.poll() is None and not entered.exists() and time.monotonic()-start < 110:
                        guard()
                        time.sleep(.35)
                if not entered.exists():
                    if any((OUT/"runs"/z["id"]/"started.json").exists() for z in new_cases):
                        raise RuntimeError(f"Unverified entry state in {att}")
                    continue
                while proc.poll() is None:
                    guard()
                    time.sleep(.45)
                if proc.returncode or not all((OUT/"runs"/v["id"]/"summary.json").exists() for v in new_cases):
                    raise RuntimeError(f"MATLAB reported an incomplete job. See {att/'console.log'}")
                break
        finally:
            if proc is not None and proc.poll() is None:
                shared["terminate_group"](proc)
            if start is not None:
                elapsed = time.monotonic() - start
                record(att/"end.json", dict(seconds=elapsed, entered=entered.exists()))
                with METER:
                    active.pop(str(att))
                    closed_seconds += elapsed
    else:
        raise RuntimeError(f"MATLAB could not start for {label}")
    record(folder/"done.json", dict(completed=True))
    print(f"{label} complete, combined MATLAB {spent()/3600:.3f} h", flush=True)


def status():
    ends = list(OUT.glob("jobs/*/attempt*/end.json"))
    running = [f for f in OUT.glob("jobs/*/attempt*/start.json") if not f.with_name("end.json").exists()]
    used = PRIOR_SECONDS + sum(read(f)["seconds"] for f in ends)
    used += sum(max(0., time.monotonic()-read(f)["monotonic"]) for f in running)
    return dict(started=len(list(OUT.glob("runs/*/started.json"))),
                scored=len(list(OUT.glob("runs/*/summary.json"))),
                active_attempts=len(running), combined_matlab_s=used, remaining_matlab_s=LIMIT-used)


def run():
    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT/"coordinator.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        plan = prepare()
        shared = runpy.run_path(str(SHARED))
        clock_init()
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: STOP.set())
        groups = [plan["cases"][i:i+len(ARMS)] for i in range(0, len(plan["cases"]), len(ARMS))]
        with ThreadPoolExecutor(max_workers=2) as pool:
            futures = [pool.submit(run_job, group[0]["id"].rsplit("_",1)[0], group, shared) for group in groups]
            try:
                for future in as_completed(futures):
                    future.result()
            except BaseException:
                STOP.set()
                for f in futures:
                    f.cancel()
                raise
        result = status()
        assert result["started"] == result["scored"] == 45 and result["active_attempts"] == 0
        assert result["combined_matlab_s"] <= LIMIT
        record(OUT/"matlab_ledger.json", dict(result, previous_matlab_s=PRIOR_SECONDS,
                                              new_matlab_s=result["combined_matlab_s"]-PRIOR_SECONDS))
        print(json.dumps(result), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=["prepare","run","status"])
    action = parser.parse_args().action
    if action == "prepare":
        prepare()
    elif action == "run":
        run()
    else:
        print(json.dumps(status()))
