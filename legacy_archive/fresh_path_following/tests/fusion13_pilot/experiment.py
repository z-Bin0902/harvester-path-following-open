"""Register the development scenarios and dispatch the frozen controllers and fusion arms."""
import argparse
import hashlib
import json
import sys
import time
from pathlib import Path

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / "results/fusion13_pilot_20261202"
OLD = ROOT / "results/final_three_matrix_20261201"
sys.path.insert(0, str(ROOT / "tests/final_three_matrix"))
from launch_final import fleet, hashfile, write

MODES = ("error", "half", "preview")
ARMS = ("fixed", "mhe", "rl") + MODES


def read(path):
    return json.loads(path.read_text())


def register():
    source = read(OLD / "protocol.json")
    by_id = {s["id"]: s for s in source["scenes"]}
    probes = [by_id[key] for key in ("paper_K0_p1v2", "omegaG_G01v4_aligned")]
    scenes = []
    geometries = [
        dict(radius=5.5073, length=44.71, rowSpacing=3.097, transitionLength=2.937),
        dict(radius=5.7631, length=51.29, rowSpacing=3.287, transitionLength=3.079),
    ]
    for i, geometry in enumerate(geometries):
        prefix = "AB"[i]
        for suffix, speed, force, response in (
            ("V08", .8, 0, "matched"), ("V10", 1., 0, "matched"),
            ("V125", 1.25, 0, "matched"), ("V20", 2., 0, "matched"),
            ("V20wave", 2., 3000, "matched"), ("V20steer", 2., 0, "changed"),
        ):
            scene = dict(probes[1], id=prefix + "_" + suffix, geometry=geometry,
                         speed_mps=speed, ey_m=[-.3, .3][i], heading_deg=[5., -5.][i],
                         seed=26120200+i, force_n=force,
                         slow_phase=[1.0347, 3.7261][i], fast_phase=[4.1123, .6275][i])
            if response == "changed":
                scene.update(wn=1.5, zeta=.9)
            scenes.append(scene)
    for side, sign in (("left", 1), ("right", -1)):
        scenes.append(dict(probes[0], id="Q_" + side, path="turn_" + side,
                           geometry=dict(radius=5.6427, leadIn=20.71, leadOut=21.37),
                           speed_mps=1., ey_m=-.6*sign, heading_deg=-10.*sign,
                           seed=26120217, tire=.94, payload=2300., wn=1.5, zeta=.9))
    previous = {(s["path"], json.dumps(s["geometry"], sort_keys=True)) for s in source["scenes"]}
    assert all((s["path"], json.dumps(s["geometry"], sort_keys=True)) not in previous for s in scenes)
    protocol = dict(
        date="2026-12-02", pilot="paired development study", arms=ARMS, probes=probes, scenes=scenes,
        checkpoint=read(ROOT / "models/final_rl_controller.json")["policy"]["sha256"],
        baseline_protocol_sha256=hashfile(OLD / "protocol.json"),
        weight="RL fraction of the two complete target wheel angles. Both use the prior applied command.",
        old_error=dict(initial=.2, cap=.8, window=3, weights=[1, 4], threshold=.5, eta=.1,
                       timing="use current alpha, update for next sample"),
        half=.5,
        preview=dict(speed_low_mps=1.25, speed_high_mps=2., max_alpha=.8, preview_samples=13,
                     speed="linear clipped measured speed", curvature="max(0,min(sign(k0)*k)/max(abs(k))) over current plus thirteen forward samples; zero on a straight",
                     slew="immediate decrease; at most 0.8/13 increase per 0.2 s"),
        guard="Both candidates feasible about actual preceding command. MHE estimate valid, ANMPC exit flag 1, no fault or fallback and RL reference/action valid to admit RL in the three mechanisms. Disable/reference exception slews towards zero. Projection of MPC fallback and projection of numerical roundoff recorded separately.",
        controls="Independent Fixed-MPC, MHE-MPC, adopted PPO15. Endpoints: forced zero and forced one for comparison with respective independent authority on two previous cases.",
        outcomes="per-case header RMS in cm for startup, stable straight, switches, middle arcs, entire turns and first 6 s after exits; lasting +/-5 cm; completion, fallback, four steering bounds; realised alpha and candidate disagreements",
        pilot_question="On matched 2 m/s Omega does preview weighting reduce whole-turn error relative to MHE while preserving switching and exit accuracy? Report all arm failures and all complete-pair denominators. No fitting or weight selection on these paths.",
    )
    OUT.mkdir(exist_ok=True)
    file = OUT / "protocol.json"
    if file.exists():
        assert read(file) == json.loads(json.dumps(protocol))
    else:
        write(file, protocol)
    return read(file)


def jobs(stage, plan):
    lock = hashfile(OUT / "protocol.json")
    cases = plan["probes"] if stage == "parity" else plan["scenes"]
    modes = {"baselines": ARMS[:3], "parity": ("zero", "one"), "matrix": MODES}[stage]
    for c in cases:
        for arm in modes:
            folder = OUT / ("parity" if stage == "parity" else "runs") / c["id"] / arm
            origin = OLD if stage == "parity" else OUT
            yield dict(scene=c, arm=arm, directory=str(folder), study_hash=lock,
                       base_directory=str(origin / "runs" / c["id"] / "mhe"))


def dispatch(stage):
    plan = register()
    if stage == "matrix":
        assert read(OUT / "parity.json")["passed"]
    workers = fleet.workers(OUT)
    queue = []
    for job in jobs(stage, plan):
        folder = Path(job["directory"])
        manifest = folder / "request.json"
        if manifest.exists():
            assert read(manifest) == job
        else:
            write(manifest, job)
        if (folder / "result.json").exists():
            saved = read(folder / "result.json")
            assert saved["id"] == job["scene"]["id"] and saved["arm"] == job["arm"] and saved["study_hash"] == job["study_hash"]
        else:
            attempt = len(list(folder.glob("ack*.json"))) + 1
            queue.append(dict(job, ack=str(folder / f"ack{attempt:02d}.json")))
    active = {}
    while active or queue:
        for worker in workers:
            if (worker / "stop").exists() or (worker.parent / "end.json").exists():
                raise RuntimeError(f"Worker exited: {worker}")
            if worker in active:
                job = active[worker]
                if not Path(job["ack"]).exists():
                    continue
                response = read(Path(job["ack"]))
                if not response["ok"]:
                    raise RuntimeError(f"{job['scene']['id']} / {job['arm']}: {response}")
                del active[worker]
                print(stage, job["scene"]["id"], job["arm"], flush=True)
            request = worker / "next.json"
            if queue and not request.exists():
                job = queue.pop(0)
                write(request, job)
                active[worker] = job
        if active or queue:
            time.sleep(.4)


if __name__ == "__main__":
    action = argparse.ArgumentParser()
    action.add_argument("stage", choices=("register", "serve", "baselines", "parity", "matrix", "stop"))
    stage = action.parse_args().stage
    if stage == "register":
        print("Registered", len(register()["scenes"]), "scenarios", hashfile(OUT / "protocol.json"))
    elif stage == "serve":
        fleet.serve(6, study=OUT, code=CODE, entry="fusion13_worker", prepare=register)
    elif stage == "stop":
        fleet.halt(study=OUT)
    else:
        dispatch(stage)
