"""Predeclare and execute paired frozen-policy rollouts on novel mirrored quarter turns."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import fcntl
import hashlib
import itertools
import json
import os
from pathlib import Path
import subprocess
import time

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / "results/rl13_reward_ablation_90"
TRAIN = ROOT / "results/dense_preview_90/training"
TEMPLATE = ROOT / "results/rl_bc_coverage_r4_20261112/bc_M_s04/bc_policy.mat"
MATLAB = "/Applications/MATLAB_R2026b.app/bin/matlab"
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
ARMS = ("bc13", "r06")


def read(path):
    return json.loads(path.read_text())


def save(path, obj):
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json.dumps(obj, indent=2, ensure_ascii=False) + "\n")
    temp.replace(path)


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b""):
            h.update(chunk)
    return h.hexdigest()


def protocol():
    training = read(TRAIN / "protocol.json")
    lock = read(TRAIN / "candidate_lock.json")
    assert sha(TRAIN / "protocol.json") == lock["protocol_sha256"]
    policies = dict(bc13=TRAIN / "weights/bc.json", r06=TRAIN / "candidate.mat")
    nets = dict(bc13=policies["bc13"], r06=TRAIN / "candidate_network.json")
    assert sha(policies["r06"]) == lock["candidate_sha256"] and sha(nets["r06"]) == lock["network_sha256"]
    assert read(nets["r06"]) == read(TRAIN / "weights/r06.json")
    assert read(nets["bc13"]) == read(TRAIN / "weights/r04.json") and read(nets["bc13"]) != read(nets["r06"])
    used = {c["radius"] for c in training["train"] + training["development"]} | set(training["source_teacher_geometry"])
    prior = read(TRAIN.parent / "protocol.json")["new_confirmation"]["geometry"]
    used.update(c["R_m"] for c in prior)
    used.update(c[0] for c in training["forbidden_geometry"])
    radii, speeds = [5.40, 5.68], [.90, 1.15]
    assert used.isdisjoint(radii)
    init = [("small_toward", .30, -5), ("large_toward", .60, -10), ("large_away", .60, 10)]
    cases = []
    for idx, (radius, speed, (posture, offset, heading)) in enumerate(itertools.product(radii, speeds, init)):
        for side, sg in (("L", 1), ("R", -1)):
            case_id = f"R{int(round(radius*100))}_V{int(round(speed*100))}_{posture}_{side}"
            cases.append(dict(case_id=case_id, R_m=radius, speed_mps=speed, lead_in_m=20., lead_out_m=19.8,
                              start_s_m=2., side=side, posture=posture, ey_m=sg*offset, heading_deg=sg*heading,
                              seed=2711900+idx, pair_number=idx+1))
    return dict(cases=cases, frozen_weights={a:dict(path=str(policies[a]), sha256=sha(policies[a]),
                       network_path=str(nets[a]), network_sha256=sha(nets[a])) for a in ARMS},
                actor_template=str(TEMPLATE), template_sha256=sha(TEMPLATE),
                previous_training_protocol_sha256=sha(TRAIN / "protocol.json"), original_freeze_sha256=sha(TRAIN / "candidate_lock.json"),
                training_development_teacher_and_previous_assessment_radii_m=sorted(used),
                evaluation="24 cases = 12 mirrored pairs at two crossed radii and speeds, 3 initial poses; both arms per case",
                controls=dict(period_s=.2, preview_s=[k/5 for k in range(1,14)], command_deg=32, rate_deg_s=16,
                              wheel_deg=33, actual_rate_deg_s=16, angle_deg=90, force_N=0, payload_kg=0,
                              vehicle_mass_kg=7800, tire_stiffness_factor=1.1, sensors="SENS-IDEAL-SYNC"),
                scoring=dict(signal="truth cutter-header lateral displacement at 5 Hz, up to logical path end; cm RMS per case; each case counts equally",
                             acquisition="0 <= t < 6 s", arc="nonzero reference curvature at true projected station",
                             exit="first 30 straight controller ticks after last curved tick", straight="all other straight ticks, before and after turn",
                             change="BC RMS minus R06 RMS; positive means lower error after reward optimization",
                             secondary="recompute frozen training objective from sensor and original safety rule; .6 mean + .4 max",
                             incomplete="report all incomplete or unsafe attempts; cost 1000 as in training; withhold unavailable phase results",
                             tie_tolerance_cm=1e-6))


def register():
    OUT.mkdir(parents=True, exist_ok=True)
    p = OUT / "protocol.json"
    wanted = protocol()
    if p.is_file():
        assert read(p) == wanted
    else:
        save(p, wanted)
    return wanted


def batch(plan, rows, index):
    remaining = [r for r in rows if not (OUT / "runs" / r["id"] / "result.json").exists()]
    if not remaining:
        return
    base = OUT / "jobs" / f"worker{index+1}"
    job = base / f"attempt{len(list(base.glob('attempt*')))+1:02d}"
    job.mkdir(parents=True)
    for r in remaining:
        old = OUT / "runs" / r["id"]
        if old.exists():
            old.rename(job / ("incomplete_" + r["id"]))
    req = job / "request.json"
    save(req, dict(root=str(ROOT), output=str(OUT), cases=remaining, policies=plan["frozen_weights"],
                   template=plan["actor_template"], protocol_sha256=sha(OUT / "protocol.json")))
    def matlab_quote(path):
        return "'" + str(path).replace("'", "''") + "'"
    expr = f"addpath({matlab_quote(CODE)});frozen_pair_batch({matlab_quote(req)});"
    start = time.monotonic()
    with (job / "console.log").open("w") as log:
        rc = subprocess.run([MATLAB, "-singleCompThread", "-batch", expr], cwd=job, stdout=log, stderr=subprocess.STDOUT,
                            env=dict(os.environ, MATLAB_JAVA=JAVA, OMP_NUM_THREADS="1", VECLIB_MAXIMUM_THREADS="1")).returncode
    save(job / "end.json", dict(exit_status=rc, elapsed_s=time.monotonic()-start))
    if rc:
        raise RuntimeError((job / "console.log").read_text()[-2300:])


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("mode", choices=("register", "run"))
    args = cli.parse_args()
    plan = register()
    print("registered cases", len(plan["cases"]), "protocol", sha(OUT/"protocol.json"), flush=True)
    if args.mode == "run":
        rows = [dict(c, arm=a, id=c["case_id"]+"_"+a) for c in plan["cases"] for a in ARMS]
        with (OUT/"run.lock").open("a") as lock, ThreadPoolExecutor(3) as pool:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            # Run both actors on each mirror pair in the same fresh MATLAB process.
            futures = [pool.submit(batch, plan, [r for r in rows if (r["pair_number"]-1)%3==i], i) for i in range(3)]
            for f in futures:
                f.result()
