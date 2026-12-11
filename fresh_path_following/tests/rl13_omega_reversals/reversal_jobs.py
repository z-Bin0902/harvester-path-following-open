"""Dispatch native MATLAB driving episodes and check the unchanged controller interface."""
from pathlib import Path

import numpy as np

from reversal_plan import CODE, OUT, PREVIOUS, START, digest, read, save
from reversal_learning import measured, task_episode
import fleet
from omega_run import record_solver_failure


def job(phase,c,arm,net,folder,*,sigma=0.,seed=0,native=False):
    request=fleet.task(phase,c,net,folder,sigma,seed,native,study=OUT)
    request.update(arm=arm,measure_switches=arm not in ("mhe","fixed"))
    return request


def run(tasks):
    for request in tasks:
        folder=Path(request["directory"])
        if not (folder/"result.json").exists() and (folder/"request.json").exists() and read(folder/"request.json")==request:
            for ack in sorted(folder.glob("ack*.json")):
                reply=read(ack)
                if not reply["ok"] and record_solver_failure(request,reply):
                    break
    fleet.dispatch(tasks,study=OUT,timeout_s=7200,handle_failure=record_solver_failure)


def dev_jobs(p,name,net):
    return [job("dev",c,"rl",net,OUT/"development"/name/c["case_id"]) for c in p["development"]]


def calibration(p):
    old_plan=read(PREVIOUS/"effective_protocol.json")
    c=next(q for q in old_plan["test"] if q["case_id"]=="H2V4" and q["level"]=="aligned")
    replay=OUT/"pilot/replay";explore=OUT/"pilot/exploration"
    run([job("dev",c,"before",START,replay,native=True),
         job("train",p["ppo"][0][0],"rl",START,explore,sigma=.18,seed=29199037),
         *dev_jobs(p,"before",START)])
    a=np.genfromtxt(PREVIOUS/"test/aligned/H2V4/trained/series.csv",delimiter=",",names=True)
    b=np.genfromtxt(replay/"series.csv",delimiter=",",names=True)
    assert len(a)==len(b)
    errors={k:float(np.max(abs(a[k]-b[k]))) for k in ("t_s","s_truth_m","ey_truth_m","delta_cmd_rad")}
    assert max(errors.values())<1e-8,errors
    phase=np.loadtxt(replay/"phase_trace.csv",delimiter=",")
    assert np.max(abs(b["s_truth_m"]-phase[:,1]))<1e-7 and np.max(abs(b["ey_truth_m"]-phase[:,2]))<1e-7
    x,_,r,s=task_episode(explore)
    assert len(x)>0 and abs(r.sum()+s["cost"])<1e-6
    for j in dev_jobs(p,"before",START):
        assert measured(j["directory"])["safe"],j["scene"]["case_id"]
    save(OUT/"pilot/checks.json",dict(source_sha256=digest(START),replay=errors,
         development_safe=12,training_return=float(r.sum()),training_ticks=len(x)))
    print("Pilot reproduced previous high matched run and verified training reward.",flush=True)
