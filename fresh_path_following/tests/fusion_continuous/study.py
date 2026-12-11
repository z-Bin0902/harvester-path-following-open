"""Register and run seven cold-start controllers on four held-out double omegas."""
import argparse
import json
import re
import sys
import time
from pathlib import Path

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / "results/fusion_continuous_20261202"
PRIOR = ROOT / "results/fusion_handoff_20261202"
PILOT = ROOT / "results/fusion13_pilot_20261202"
sys.path.insert(0, str(ROOT / "tests/final_three_matrix"))
from launch_final import fleet, hashfile, write

ARMS = ("fixed", "mhe", "rl", "error", "entry", "early", "exit_mhe")
GEOMETRY = ("radius", "length", "rowSpacing", "transitionLength")
DESIGNS = (
    ("G", (5.31743, 46.83, 3.043, 2.857), (.913, 2.621)),
    ("H", (5.47861, 53.27, 3.207, 2.963), (2.813, .539)),
    ("I", (5.61827, 44.39, 3.119, 2.911), (4.397, 5.017)),
    ("J", (5.73913, 50.61, 3.301, 3.033), (1.547, 3.613)),
)


def read(path):
    return json.loads(path.read_text())


def save_once(path, value):
    if path.exists():
        assert read(path) == json.loads(json.dumps(value)), path
    else:
        write(path, value)


def register():
    old = read(PRIOR / "protocol.json")
    release = read(ROOT / "models/final_rl_controller.json")
    assert release["checkpoint"] == "ppo15" and old["checkpoint"] == release["policy"]["sha256"]
    for item in (release["policy"], release["actor_weights"], *release["runtime"]):
        assert hashfile(ROOT / item["file"]) == item["sha256"]
    matrix = ROOT / "results/final_three_matrix_20261201"
    designs = ROOT / "results/rl13_shared_omega_20261130/geometry_cases.json"
    previously_run = {}
    for manifest in (matrix/"protocol.json", matrix/"mirrored_pulse/protocol.json", matrix/"wave_exact/protocol.json"):
        previously_run.update({c["id"]: c for c in read(manifest)["scenes"]})
    assert len(previously_run) == 708
    geometry_archive = read(designs)
    used = {tuple(c[k] for k in ("R_m", "row_m", "spacing_m", "transition_m")) for c in geometry_archive}
    for c in [*previously_run.values(), *read(PILOT/"protocol.json")["scenes"], *old["scenes"]]:
        if c["path"] == "compound_omega" and all(k in c["geometry"] for k in GEOMETRY):
            used.add(tuple(c["geometry"][k] for k in GEOMETRY))
    assert all(shape not in used for _, shape, _ in DESIGNS)
    # Also require that these particular radii have no occurrence in the prior design manifests.
    manifests = set((ROOT/"results").glob("*/protocol.json"))
    for pattern in ("*/geometry_cases.json", "*/*/protocol.json", "*/native_geometry.json"):
        manifests.update((ROOT/"results").glob(pattern))
    manifests = sorted(p for p in manifests if OUT not in p.parents)
    patterns = [re.compile(r"(?<![\d.])"+re.escape(str(shape[0]))+r"0*(?![\d.])") for _,shape,_ in DESIGNS]
    for path in manifests:
        content = path.read_text()
        assert not any(pattern.search(content) for pattern in patterns), path
    scenes = []
    for i, (name, shape, phases) in enumerate(DESIGNS):
        for condition, force in (("steady", 0), ("wave", 3000)):
            scenes.append(dict(old["scenes"][0], id=name+"_"+condition, geometry=dict(zip(GEOMETRY, shape)),
                               ey_m=-.30*(-1)**i, heading_deg=5.*(-1)**i, seed=26120280+i,
                               force_n=force, slow_phase=phases[0], fast_phase=phases[1]))
    protocol = dict(date="2026-12-02", scenes=scenes, arms=ARMS, checkpoint=old["checkpoint"],
                    old_error=old["old_error"], preview=old["preview"], half=old["half"],
                    prior_unique_conditions=len(previously_run), prior_rl_geometry_records=len(geometry_archive),
                    compared_prior_geometry=len(used), checked_manifests=[str(p.relative_to(ROOT)) for p in manifests],
                    fraction=.8, approach_m=6., control_s=.2, exit_s=6., band_cm=5., minimum_hold_s=1.,
                    leads_s={"entry":0., "early":2., "exit_mhe":2.},
                    design="One native cold start and a single uninterrupted simulation through both turns per arm and condition. No policy fitting, selection, or restart between turns.",
                    treatment="Use original three-sample error weighting outside interventions. From the first valid measured station at turn start minus 6 m, use MHE alone until remaining distance to middle arc divided by measured forward speed (floor 0.1 m/s) is at most the assigned lead. Latch 80% RL to middle arc end. Resume original error weighting, updated throughout on own measurements. Only exit_mhe overrides again, for exactly 30 commands starting at the first control tick reaching the complete turn end. Preserve reference/health gates and physical limits.",
                    scoring="Header at 5 Hz. Startup first 6 s, stable straight excludes startup, turns and two 6 s exit windows. Four curvature sign-change transitions and two middle arcs are subsets of complete turns. Pool squared errors across both matching segments within condition, then equally weight complete paired conditions. Per-outlet recovery uses the final uninterrupted in-band run, at least 1.0 s through the observation endpoint. Unobserved and observed nonrecoveries are distinct.",
                    primary_figure="G_wave, first registered geometry with speed variation. Same two figures for all eight conditions.")
    save_once(OUT/"protocol.json", protocol)
    return protocol


def generate_runtime():
    """Keep the audited native plant and all wiring. Change only the allocation block and its logs."""
    runtime = OUT/"runtime"
    runtime.mkdir(parents=True, exist_ok=True)
    lock = read(PRIOR/"implementation.json")

    def derive(source, target, replacements):
        assert hashfile(source) == lock[str(source.relative_to(ROOT))]
        content = source.read_text()
        for old, new, n in replacements:
            assert content.count(old) == n, (source, old)
            content = content.replace(old, new)
        file = runtime/target
        if file.exists():
            assert file.read_text() == content, file
        else:
            file.write_text(content)

    pilot = ROOT/"tests/fusion13_pilot"
    derive(PILOT/"runtime/fusion13_runner.m", "continuous_runner.m", [
        ("function run = fusion13_runner(", "function run = continuous_runner(", 1),
        ("'fusion13_sfun'", "'continuous_sfun'", 2),
        ("numel(fusion13_trace_names())", "numel(continuous_trace_names())", 1),
        ("meta.allocation_rule=fusion.mode", "meta.allocation_rule=fusion.arm", 1),
    ])
    derive(pilot/"fusion13_sfun.m", "continuous_sfun.m", [
        ("function fusion13_sfun(b)", "function continuous_sfun(b)", 1),
        ("fusion13_trace_names()", "continuous_trace_names()", 1),
        ("Dimensions=14", "Dimensions=18", 1),
        ("h=zeros(14,1);", "h=zeros(18,1); h(17:18)=-1;", 1),
        ("=fusion13_step(", "=continuous_step(b.CurrentTime,", 1),
    ])
    derive(pilot/"fusion13_case.m", "continuous_case.m", [
        ("function fusion13_case(", "function continuous_case(", 1),
        ('["one","zero","error","half","preview"]', '["entry","early","exit_mhe"]', 1),
        ("'mode',mode,", "'mode',\"error\",'arm',mode,", 1),
        ("params=init_pfcs18_params();", """sg=d.path.segments;
cfg.approach=[sg([2,10]).s0]-p.approach_m;
cfg.arc_in=[sg([5,13]).s0]; cfg.arc_out=[sg([6,14]).s0];
cfg.turn_out=[sg([9,17]).s0]; cfg.lead=p.leads_s.(mode);
cfg.fraction=p.fraction; cfg.exit_s=p.exit_s; cfg.exit_mhe=(mode=="exit_mhe");
params=init_pfcs18_params();""", 1),
        ("fusion13_runner(", "continuous_runner(", 2),
        ("fusion13_trace_names()", "continuous_trace_names()", 2),
        ("observation=z(:,19:end);", "observation=z(:,19:40);", 1),
    ])
    derive(ROOT/"tests/fusion_handoff/handoff_worker.m", "continuous_worker.m", [
        ("function handoff_worker(", "function continuous_worker(", 1),
        ("addpath(root,", "addpath(fullfile(root,'tests','fusion_continuous'),root,", 1),
        ("handoff_case(job,policy,release,out);", "continuous_case(job,policy,release);", 1),
    ])
    files = [*sorted(runtime.glob("*.m")), CODE/"study.py", CODE/"continuous_step.m", CODE/"continuous_trace_names.m",
             OUT/"protocol.json", ROOT/"load_final_rl_controller.m", ROOT/"models/final_rl_controller.json",
             ROOT/"tests/rl13_speed_fluctuation/wave_force_input.m", ROOT/"src/reference_path_library.m"]
    files += [ROOT/k for k in lock if "fusion13" in k or k.startswith("src/") or "candidate.mat" in k or "final_matrix_case" in k]
    save_once(OUT/"implementation.json", {str(p.relative_to(ROOT)): hashfile(p) for p in files})


def dispatch(protocol):
    workers = fleet.workers(OUT)
    pending, active = [], {}
    lock = hashfile(OUT/"protocol.json")
    for arm in ("mhe", "entry", "early", "exit_mhe", "error", "fixed", "rl"):
        for scene in protocol["scenes"]:
            folder = OUT/"runs"/scene["id"]/arm
            job = dict(arm=arm, scene=scene, directory=str(folder), study_hash=lock,
                       base_directory=str(folder.parent/"mhe"))
            save_once(folder/"request.json", job)
            if (folder/"result.json").exists():
                result = read(folder/"result.json")
                assert (result["id"], result["arm"], result["study_hash"]) == (scene["id"], arm, lock)
            else:
                pending.append(job)
    while pending or active:
        for w in workers:
            if (w/"stop").exists() or (w.parent/"end.json").exists():
                raise RuntimeError(f"MATLAB worker exited: {w}")
            if w in active:
                job = active[w]
                ack = Path(job["ack"])
                if not ack.exists():
                    continue
                response = read(ack)
                if not response["ok"]:
                    raise RuntimeError((job["directory"], response))
                result = read(Path(job["directory"])/"result.json")
                print(result["id"], result["arm"], result["termination"], flush=True)
                del active[w]
            if (w/"next.json").exists():
                continue
            job = next((j for j in pending if j["arm"] in ("fixed","mhe","rl") or
                        (Path(j["base_directory"])/"result.json").exists()), None)
            if job is None:
                continue
            pending.remove(job)
            folder = Path(job["directory"])
            ack = folder/f"ack{1+len(list(folder.glob('ack*.json'))):02d}.json"
            active[w] = dict(job, ack=str(ack))
            write(w/"next.json", active[w])
        if pending or active:
            time.sleep(.4)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("action", choices=("register", "serve", "run", "stop"))
    action = cli.parse_args().action
    if action == "stop":
        fleet.halt(study=OUT)
    elif action == "serve":
        fleet.serve(6, study=OUT, code=OUT/"runtime", entry="continuous_worker", prepare=lambda: None)
    else:
        protocol = register()
        generate_runtime()
        if action == "run":
            dispatch(protocol)
            fleet.halt(study=OUT)
        else:
            print("Registered", len(protocol["scenes"]), "conditions;", len(protocol["checked_manifests"]), "prior manifests.")
