"""Cross-trip online adaptation in the existing native Simulink experiment."""
import argparse
import fcntl
import json
from pathlib import Path
import subprocess
import sys
import time

import h5py
import numpy as np

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / "results/cumulative_online_20261207"
SOURCE = ROOT / "results/joint_mismatch_online_20261207"
sys.path.insert(0, str(ROOT / "tests/final_three_matrix"))
from launch_final import fleet, hashfile, write

FAMILIES = ("fusion", "rl")
SEEDS = [12761, 23063, 34919, 45137, 56209]
# Physical templates reproduce the existing mismatch mechanism. Every geometry is new.
ROUTES = [
    ("T1_L", "R1_L", 5.473182, (18.61, 20.16), 1.25),
    ("T2_O", "R1_O", 5.581724, (34.16, 3.107, 2.937), 2.0),
    ("T3_S", "R2_S", 5.638417, (15.92, 17.14, 20.08), 1.0),
    ("T4_O", "R3_O", 5.746239, (35.82, 3.185, 2.981), 2.0),
    ("E1_O", "R1_O", 5.603851, (36.24, 3.152, 2.963), 2.0),
    ("E2_R", "R2_R", 5.524138, (17.76, 21.38), 1.25),
]

def read(path):
    return json.loads(path.read_text())

def retain(path, value):
    if path.exists():
        assert read(path) == value, f"Registration changed: {path}"
    else:
        write(path, value)

def register():
    OUT.mkdir(exist_ok=True)
    prior = read(SOURCE / "protocol.json")
    for name, sha in read(SOURCE / "implementation.json").items():
        assert hashfile(ROOT / name) == sha, name
    release = read(ROOT / "models/final_rl_controller.json")
    for item in (release["policy"], release["actor_weights"], *release["runtime"]):
        assert hashfile(ROOT / item["file"]) == item["sha256"]
    assert release["policy"] == prior["starting_policy"]
    manifests = sorted({path for pattern in ("*/protocol.json", "*/*/protocol.json",
                                             "*/geometry_cases.json", "*/native_geometry.json")
                        for path in (ROOT / "results").glob(pattern) if OUT not in path.parents})
    for path in manifests:
        body = path.read_text()
        assert all(str(row[2]) not in body for row in ROUTES), path
    scenes = {}
    for i, (sid, template, radius, lengths, speed) in enumerate(ROUTES):
        c = dict(next(s for s in prior["scenes"] if s["id"] == template + "_gap"))
        geometry = dict(c["geometry"], radius=radius)
        for k, size in zip([k for k in geometry if k != "radius"], lengths, strict=True):
            geometry[k] = size
        c.update(id=sid, route=sid, geometry=geometry, speed_mps=speed,
                 seed=4170710+i, noise_seed=0, slow_phase=.32+.68*i, fast_phase=.94+.57*i,
                 ey_m=round(c["ey_m"]*.95, 5), heading_deg=round(c["heading_deg"]*.94, 4),
                 tire=round(c["tire"]*(.996-.001*i), 6), nom_tire=round(c["nom_tire"]*(1.004+.0007*i), 6),
                 wn=round(c["wn"]*(1.015+.001*i), 6), zeta=round(c["zeta"]*.986, 6),
                 loads=[round(x*(.976+.007*i)) for x in c["loads"]],
                 side_n=round(c["side_n"]*(.976+.009*i)), force_n=round(c["force_n"]*(1.014+.004*i)))
        scenes[sid] = c
    keep = ("starting_policy", "actor", "learner", "old_error", "preview", "half", "scales",
            "load_fraction", "side_fraction", "side_shape")
    plan = {k: prior[k] for k in keep}
    plan.update(seeds=SEEDS, families=list(FAMILIES), train=list(scenes)[:4], evaluation=list(scenes)[4:],
                checkpoints=[0, 2, 4], scenes=scenes, source_protocol_sha256=hashfile(SOURCE/"protocol.json"),
                heldout_check="All six radii disjoint from each other and from prior registered protocol/geometry manifests.",
                learning="Five paired exploration seeds. In each chain, learn the 65 output-layer coefficients on four successive routes. Every next route inherits the last causally available head. The trust radius remains anchored at released PPO15. Each vehicle, estimator and window start afresh on a new route. Initial checkpoint shared across seeds.",
                test="After 0, 2 and 4 training routes, run a separate deterministic copy from each checkpoint on both fixed routes; no exploration or updates in these copies. Test data never enter the chain. MHE-MPC on the same two routes.",
                score="Sum of all measured, undiscounted prefix-cost increments, minus 1000 times the released speed scale on failure to finish. If an exception has no logged reward, the observed sum is zero. Also publish raw return, completions, incidents, RMS and six-second exit recovery. No terminal penalty is added to online training.",
                clock="Count completed native 0.2 s transitions up to logical termination. Without a logical stop use the last committed learner tick. Unknown termination carries the previous head unchanged. Never count evaluation steps.",
                aggregation="Equal route weights within seed. Show individual evaluation points at true training steps; checkpoint mean x is mean actual training steps. Vertical spread is sample SD across five seeds. No smoothing, no checkpoint selection.")
    retain(OUT/"protocol.json", plan)
    return plan

def prepare():
    runtime = OUT / "runtime"
    runtime.mkdir(exist_ok=True)
    def derive(src, name, edits):
        body = src.read_text()
        for before, after in edits:
            assert body.count(before) == 1, before
            body = body.replace(before, after)
        target = runtime/name
        if target.exists():
            assert target.read_text() == body
        else:
            target.write_text(body)
    derive(SOURCE/"runtime/joint_worker.m", "cumulative_worker.m", [
        ("function joint_worker(", "function cumulative_worker("),
        ("fullfile(out,'runtime')", "fullfile(root,'results','joint_mismatch_online_20261207','runtime'),fullfile(out,'runtime')"),
        ("joint_case(job,", "cumulative_case(job,")])
    derive(ROOT/"tests/joint_mismatch_online/joint_case.m", "cumulative_case.m", [
        ("function joint_case(", "function cumulative_case("),
        ("native=fullfile(folder", "decl.inherited_head=job.head(:); decl.parent=job.parent;\nnative=fullfile(folder"),
        ("        joint_learner(learner);", """        head=job.head(:);
        assert(numel(head)==65 && all(isfinite(head)) && norm(head-learner.theta0)<=p.learner.max_head_norm+1e-9);
        learner.theta=head; learner.heads=head;
        joint_learner(learner);""")])
    files = [CODE/"cumulative.py", *sorted(runtime.glob("*.m"))]
    retain(OUT/"implementation.json", {str(f.relative_to(ROOT)):hashfile(f) for f in files})

def origin(plan):
    w = read(ROOT / plan["actor"]["file"])
    return np.r_[np.ravel(w["w3"]), np.ravel(w["b3"])].tolist()

def inherited(folder, job):
    result = read(folder/"result.json")
    assert result["study_hash"] == job["study_hash"]
    with h5py.File(folder/"run.mat") as f:
        heads = np.asarray(f["learned/heads"]).reshape(-1, 65)
        np.testing.assert_allclose(heads[0], job["head"], rtol=0, atol=2e-15)
        if result["known"]:
            ticks = np.asarray(f["learned/ticks"])
            steps = int(round(ticks[0, ticks[0] <= result["logical_time_s"]+1e-8][-1]/.2))
            head = heads[result["updates"]].tolist()
        else:
            ticks = np.asarray(f["learned/ticks"])
            steps = int(round(ticks[0, -1]/.2)) if ticks.ndim == 2 and ticks.shape[0] == 17 and ticks.shape[1] else 0
            head = job["head"]
    return head, steps

def batch(jobs, workers):
    pending = []
    for job in jobs:
        folder = Path(job["directory"])
        folder.mkdir(exist_ok=True, parents=True)
        retain(folder/"request.json", job)
        if (folder/"result.json").exists():
            assert read(folder/"result.json")["study_hash"] == job["study_hash"] and (folder/"run.mat").is_file()
        else:
            pending.append(dict(job, ack=str(folder/f"ack{len(list(folder.glob('ack*.json')))+1:03}.json")))
    active = {}
    errors = []
    while pending or active:
        for w in workers:
            if w in active:
                j, start = active[w]
                if Path(j["ack"]).exists():
                    reply = read(Path(j["ack"]))
                    if not reply["ok"]:
                        errors.append((j["directory"], reply))
                    del active[w]
                elif time.monotonic()-start > 1800 or (w.parent/"end.json").exists():
                    raise RuntimeError("Native worker exited or timed out: "+j["directory"])
            if w not in active and pending and not errors:
                assert not (w/"next.json").exists() and not (w/"stop").exists()
                j = pending.pop(0)
                write(w/"next.json", j)
                active[w] = (j, time.monotonic())
        if errors and not active:
            raise RuntimeError(str(errors))
        if pending or active:
            time.sleep(.3)

def dispatch(p, workers):
    lock = hashfile(OUT/"protocol.json")
    initial = origin(p)
    def job(key, arm, scene, head, parent, total, seed, stage):
        return dict(directory=str(OUT/"runs"/key), arm=arm, scene=scene, head=head, parent=parent,
                    training_steps=total, chain_seed=seed, checkpoint=stage, study_hash=lock)
    initial_jobs = [job(f"base/{kind}/{cid}", kind+"_frozen" if kind!="mhe" else kind,
                        p["scenes"][cid], initial if kind!="mhe" else [], "PPO15" if kind!="mhe" else "MHE",
                        0, 0, 0) for cid in p["evaluation"] for kind in (*FAMILIES,"mhe")]
    states = {(kind, seed):(initial, 0, "PPO15") for kind in FAMILIES for seed in SEEDS}
    for stage, cid in enumerate(p["train"], 1):
        tasks = []
        for (kind, seed), (head, total, parent) in states.items():
            scene = dict(p["scenes"][cid], noise_seed=seed+100003*stage)
            tasks.append(job(f"{kind}/s{seed}/t{stage}", kind+"_online", scene, head, parent, total, seed, stage))
        batch(tasks + (initial_jobs if stage==1 else []), workers)
        evaluation = []
        for j in tasks:
            folder = Path(j["directory"])
            head, steps = inherited(folder, j)
            kind = j["arm"].split("_")[0]
            seed = j["chain_seed"]
            total = j["training_steps"]+steps
            parent = str(folder.relative_to(OUT))
            retain(folder/"checkpoint.json", dict(head=head, cumulative_steps=total, parent=j["parent"],
                                                 inherited_updates=read(folder/"result.json")["updates"] if read(folder/"result.json")["known"] else 0))
            states[kind,seed] = (head,total,parent)
            if stage in p["checkpoints"]:
                for test_id in p["evaluation"]:
                    evaluation.append(job(f"{kind}/s{seed}/e{stage}/{test_id}", kind+"_frozen",
                                          p["scenes"][test_id], head, parent, total, seed, stage))
        print(f"Completed training trip {stage} in all 10 chains", flush=True)
        if evaluation:
            evaluation.sort(key=lambda j:(j["arm"]!="fusion_frozen",j["scene"]["path"]!="compound_omega"))
            batch(evaluation, workers)
            print(f"Completed held-out evaluation at checkpoint {stage}", flush=True)

def run(workers):
    p = register()
    prepare()
    with (OUT/"dispatch.lock").open("a") as f:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        previous = fleet.workers(OUT) if (OUT/"workers/current.json").exists() else []
        if previous and not (previous[0].parent/"end.json").is_file():
            raise RuntimeError("Existing MATLAB pool still active")
        server = subprocess.Popen([sys.executable, str(CODE/"cumulative.py"), "serve", "-n", str(workers)])
        try:
            while not (OUT/"workers/current.json").exists() or fleet.workers(OUT)==previous:
                if server.poll() is not None:
                    raise RuntimeError("MATLAB startup failed")
                time.sleep(.4)
            dispatch(p,fleet.workers(OUT))
        finally:
            if (OUT/"workers/current.json").exists() and fleet.workers(OUT)!=previous:
                fleet.halt(OUT)
            server.wait()

if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("action",choices=["register","run","serve"])
    parser.add_argument("-n",type=int,default=6)
    args = parser.parse_args()
    if args.action=="serve":
        fleet.serve(args.n,study=OUT,code=OUT/"runtime",entry="cumulative_worker",prepare=lambda:None)
    elif args.action=="register":
        register()
        prepare()
    else:
        run(args.n)
