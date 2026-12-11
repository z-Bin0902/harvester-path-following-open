"""Register and dispatch frozen-controller comparisons and same-state turn replays."""
import json
import sys
import time
from pathlib import Path

CODE=Path(__file__).resolve().parent
ROOT=CODE.parents[1]
OUT=ROOT/"results/fusion_handoff_20261202"
PILOT=ROOT/"results/fusion13_pilot_20261202"
sys.path.insert(0,str(ROOT/"tests/final_three_matrix"))
from launch_final import fleet, hashfile, write

def read(p):
    return json.loads(p.read_text())

def register():
    old=read(PILOT/"protocol.json")
    priors=[]
    for f in ("protocol.json","mirrored_pulse/protocol.json","wave_exact/protocol.json"):
        priors+=read(ROOT/"results/final_three_matrix_20261201"/f)["scenes"]
    past={tuple(c["geometry"][k] for k in ("radius","length","rowSpacing","transitionLength"))
          for c in old["scenes"]+priors if c["path"]=="compound_omega" and "transitionLength" in c["geometry"]}
    actor_paths=read(ROOT/"results/rl13_shared_omega_20261130/geometry_cases.json")
    past.update(tuple(s[k] for k in ("R_m","row_m","spacing_m","transition_m")) for s in actor_paths)
    designs=[(5.3417,42.63,2.997,2.831),(5.4671,55.37,3.193,2.989),
             (5.6239,48.19,3.061,2.879),(5.7547,51.83,3.337,3.071)]
    phases=[(.815,2.457),(2.925,.447),(4.249,5.123),(1.673,3.495)]
    scenes=[]
    for j,(shape,phase) in enumerate(zip(designs,phases)):
        assert shape not in past
        geom=dict(zip(("radius","length","rowSpacing","transitionLength"),shape))
        sign=(-1)**j
        for tag,force in (("steady",0),("wave",3000)):
            scenes.append(dict(old["scenes"][3],id="CDEF"[j]+"_"+tag,geometry=geom,force_n=force,
                               ey_m=-.30*sign,heading_deg=5.*sign,seed=26120240+j,
                               slow_phase=phase[0],fast_phase=phase[1]))
    p=dict(date="2026-12-02",scenes=scenes,checkpoint=old["checkpoint"],old_error=old["old_error"],
           preview=old["preview"],half=old["half"],leads_s=[0.,.6,1.2,2.],
           native_baselines=["fixed","mhe","rl","error"],prior_cases=708,prior_rl_designs=len(actor_paths),
           fraction=.8,control_s=.2,band_cm=5.,exit_window_s=6.,
           donor="Continuous error-weighted cold start. Per turn, common operating point 0.05 s before the first control tick at turn-start minus 6 m in measured path station.",
           treatment="From the identical operating point, timing arms use MHE alone until estimated time to entry of the middle arc <= assigned lead. Estimate uses current measured path station and longitudinal speed, floored at 0.1 m/s. Latch at first hit, including at or after entry for lead=0. Apply RL fraction 0.8 through the middle arc until the first tick at or beyond its end. Then resume the original error-weight law, which updates in the background on each arm's own observations. Health and physical limits stay active. Diagonal arm follows error weighting throughout.",
           reporting="Primary matched 2 m/s. Four new geometries times two forcing levels; two independent turn checkpoints per condition. Reduce samples to turn RMS, pool both turns' squared errors and ticks within scenario, then average scenarios equally. Report first and second switches, their union, long arc, whole turn, exit 6 s, lasting 5 cm at least 1 s, and inlet abs error. Record failures in denominators. Paired effects against zero-lead and continuous error weighting. No selection or training.",
           fidelity="Compare full 18-state vehicle, sensor, previous command, MHE estimates and following trajectory vs uninterrupted donor. Same saved operating point for all arms of a turn. Deterministic full-prefix replay with verified equivalent complete state is available if native cross-process operating-point portability fails.",
           source_protocol_sha256=hashfile(PILOT/"protocol.json"))
    path=OUT/"protocol.json"
    if path.exists():assert read(path)==p
    else:write(path,p)
    return p

def run_queue(jobs):
    workers=fleet.workers(OUT); queue=[]; active={}
    for job in jobs:
        folder=Path(job["directory"]);manifest=folder/"request.json"
        if manifest.exists():assert read(manifest)==job
        else:write(manifest,job)
        if (folder/"result.json").exists():
            done=read(folder/"result.json")
            assert done["id"]==job["scene"]["id"] and done["arm"]==job["arm"] and done["study_hash"]==job["study_hash"]
        else:queue.append(dict(job,ack=str(folder/f'ack{1+len(list(folder.glob("ack*.json"))):02d}.json')))
    while queue or active:
        for worker in workers:
            if (worker/"stop").exists() or (worker.parent/"end.json").exists():
                raise RuntimeError("Native pool ended early: "+str(worker))
            if worker in active:
                j=active[worker];ack=Path(j["ack"])
                if not ack.exists():continue
                if not read(ack)["ok"]:raise RuntimeError(str(j["directory"])+" "+str(read(ack)))
                print(j["scene"]["id"],j["arm"],flush=True)
                del active[worker]
            dest=worker/"next.json"
            if queue and not dest.exists():
                job=queue.pop(0);write(dest,job);active[worker]=job
        if queue or active:time.sleep(.35)

def full_jobs(arms):
    p=register(); lock=hashfile(OUT/"protocol.json")
    for i,scene in enumerate(p["scenes"]):
        for a in arms:
            yield dict(scene=scene,arm=a,directory=str(OUT/"runs"/scene["id"]/a),
                       base_directory=str(OUT/"runs"/scene["id"]/"mhe"),study_hash=lock)

if __name__=="__main__":
    task=sys.argv[1]
    if task=="serve":fleet.serve(6,study=OUT,code=CODE,entry="handoff_worker",prepare=register)
    elif task=="register":print(len(register()["scenes"]),hashfile(OUT/"protocol.json"))
    elif task=="baselines":
        start=time.monotonic()
        while not (OUT/"workers/current.json").exists():
            if time.monotonic()-start>300:raise RuntimeError("Workers not ready")
            time.sleep(.5)
        run_queue(full_jobs(["mhe"]))
        run_queue(full_jobs(["error","fixed","rl"]))
    elif task=="stop":fleet.halt(study=OUT)
    else:raise ValueError(task)
