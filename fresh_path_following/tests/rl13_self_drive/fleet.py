"""Run native Simulink rollouts in independent persistent MATLAB processes."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import time

from design import CODE, OUT, ROOT, SOURCE, digest, read, register, save

sys.path.insert(0,str(ROOT/"tests/rl13_reward_ablation_90"))
from launch import JAVA, MATLAB


def quote(value):
    return "'"+str(value).replace("'","''")+"'"


def serve(n, *, study=OUT, code=CODE, entry="selfdrive_worker", prepare=register):
    prepare()
    parent=study/"workers";parent.mkdir(exist_ok=True)
    area=parent/f"session{len(list(parent.glob('session*')))+1:02d}"
    area.mkdir()
    jobs=[]
    try:
        for i in range(n):
            folder=area/f"w{i+1}";folder.mkdir()
            log=(folder/"console.log").open("wb")
            expr=f"addpath({quote(code)});{entry}({quote(ROOT)},{quote(study)},{quote(folder)});"
            proc=subprocess.Popen([MATLAB,"-singleCompThread","-batch",expr],cwd=folder,stdout=log,stderr=subprocess.STDOUT,
                env=dict(os.environ,MATLAB_JAVA=JAVA,OMP_NUM_THREADS="1",VECLIB_MAXIMUM_THREADS="1"))
            jobs.append((proc,folder,log))
            time.sleep(.45)
        until=time.monotonic()+210
        while not all((f/"ready.json").exists() for _,f,_ in jobs):
            if any(p.poll() is not None for p,_,_ in jobs) or time.monotonic()>until:
                raise RuntimeError("MATLAB startup failed. See "+str(area))
            time.sleep(.4)
        save(parent/"current.json",dict(folders=[str(f) for _,f,_ in jobs]))
        print("Native MATLAB workers ready",len(jobs),flush=True)
        while any(p.poll() is None for p,_,_ in jobs):
            for p,f,_ in jobs:
                if p.poll() is not None and not (f/"stop").exists():
                    raise RuntimeError("Unexpected MATLAB exit: "+str(f))
            time.sleep(.4)
        assert all(p.returncode==0 for p,_,_ in jobs)
    finally:
        for p,f,log in jobs:
            (f/"stop").touch()
            if p.poll() is None:
                try:p.wait(timeout=20)
                except subprocess.TimeoutExpired:p.terminate()
            log.close()
        save(area/"end.json",dict(codes=[p.poll() for p,_,_ in jobs]))


def workers(study=OUT):
    return [Path(v) for v in read(study/"workers/current.json")["folders"]]


def halt(study=OUT):
    for f in workers(study):(f/"stop").touch()


def task(phase,scene,network,directory,sigma=0,noise_seed=0,native=False, *, study=OUT):
    return dict(phase=phase,scene=scene,network=str(network),network_sha256=digest(network),directory=str(directory),
                protocol_sha256=digest(study/"protocol.json"),sigma=float(sigma),noise_seed=int(noise_seed),native=native)


def dispatch(tasks, *, study=OUT, timeout_s=600, handle_failure=None):
    pending=[]
    for j in tasks:
        directory=Path(j["directory"]); result=directory/"result.json" if j["phase"]!="export" else Path(j["destination"])
        if result.exists():
            if j["phase"]!="export":
                s=read(result)
                assert s["network_sha256"]==j["network_sha256"] and s["sigma"]==j["sigma"] and s["noise_seed"]==j["noise_seed"]
                assert read(directory/"request.json")==j
            continue
        directory.mkdir(exist_ok=True,parents=True)
        save(directory/"request.json",j)
        ack=directory/f"ack{len(list(directory.glob('ack*.json')))+1:02d}.json"
        pending.append(dict(j,ack=str(ack)))
    active={};failed=[];folders=workers(study)
    while pending or active:
        for f in folders:
            if f in active:
                j,start=active[f]
                if Path(j["ack"]).exists():
                    reply=read(j["ack"])
                    if not reply["ok"] and not (handle_failure and handle_failure(j,reply)):
                        failed.append((j["directory"],reply))
                    del active[f]
                elif (f.parent/"end.json").exists() or time.monotonic()-start>timeout_s:
                    raise RuntimeError("Worker did not return a rollout: "+j["directory"])
            if f not in active and pending and not failed:
                if (f/"next.json").exists() or (f/"stop").exists():
                    raise RuntimeError("Worker not available: "+str(f))
                j=pending.pop(0);save(f/"next.json",j);active[f]=(j,time.monotonic())
        if failed and not active:
            raise RuntimeError(str(failed))
        if pending or active:time.sleep(.2)


def preflight():
    p=register()
    original=next(c for c in p["regression"] if c["case_id"]=="R540_V115_large_away_R" and c["level"]=="steer")
    pilot=OUT/"pilot"
    tasks=[task("parity",original,SOURCE,pilot/"frozen",native=True),
           task("train",p["train"][0][0],SOURCE,pilot/"exploration_a",.29,71011,True),
           task("train",p["train"][0][0],SOURCE,pilot/"exploration_b",.29,71011,True)]
    tasks.extend(task("dev",c,SOURCE,OUT/"dev/base"/c["case_id"]) for c in p["dev"])
    dispatch(tasks)
    import numpy as np
    old=ROOT/"results/rl13_mismatch_90/runs/steer"/(original["case_id"]+"_r06")
    a=np.genfromtxt(old/"series.csv",names=True,delimiter=",")
    b=np.genfromtxt(pilot/"frozen/series.csv",names=True,delimiter=",")
    residual={k:float(np.max(np.abs(a[k]-b[k]))) for k in ("t_s","ey_truth_m","s_truth_m","delta_cmd_rad")}
    assert max(residual.values())<1e-8
    x=np.loadtxt(pilot/"exploration_a/trace.csv",delimiter=",")
    y=np.loadtxt(pilot/"exploration_b/trace.csv",delimiter=",")
    assert np.array_equal(x,y)
    save(pilot/"checks.json",dict(frozen_native_parity=residual,same_exploration_seed_reproducible=True,
         sensor_channels=x.shape[1]-4,starting_policy=digest(SOURCE)))
    print("Preflight and base development completed",flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser();cli.add_argument("action",choices=["serve","pilot","stop"]);cli.add_argument("--workers",type=int,default=6)
    args=cli.parse_args()
    if args.action=="serve":serve(args.workers)
    elif args.action=="pilot":preflight()
    else:halt()
