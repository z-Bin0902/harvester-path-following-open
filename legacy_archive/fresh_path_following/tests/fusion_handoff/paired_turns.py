"""Locate measured donor checkpoints, transport one complete state to all timing arms."""
import sys
import time
from pathlib import Path

import h5py
import numpy as np
from handoff_study import CODE,OUT,PILOT,ROOT,hashfile,read,register,run_queue,write

def windows(scene,source=None,probe=False):
    source=source or OUT
    donor=source/"runs"/scene["id"]/"error"
    summary=read(donor/"result.json")
    sg=np.loadtxt(donor/"segments.csv",delimiter=",")
    tr=np.genfromtxt(donor/"series.csv",names=True,delimiter=",",ndmin=1)
    with h5py.File(donor/"run.mat") as h:
        times=h["r/logs/controller/t"][()].ravel()
        diag=h["r/logs/controller/values"][()]
    windows=[]
    for turn,offset in ((1,0),(2,8)):
        if probe and turn==2:continue
        anchor=np.flatnonzero((diag[2]>=sg[1+offset,0]-6)&(times<=summary["logical_time_s"]+1e-8))
        if not len(anchor):continue
        cp=(times[anchor[0]]-.05) if not probe else 2.55
        last=np.flatnonzero(tr["t_s"]<cp)
        assert len(last) and cp<tr["t_s"][-1]
        crossed=np.flatnonzero(tr["s_truth_m"]>=sg[8+offset,0])
        horizon=(float(tr["t_s"][crossed[0]])+14 if len(crossed) else cp+49)
        if probe:horizon=4.2
        common=dict(scene=scene,study_hash=hashfile(OUT/"protocol.json"),base_directory=str(source/"runs"/scene["id"]/"mhe"),
                    donor_directory=str(donor),turn=turn,checkpoint_s=round(float(cp),7),
                    prior_station=float(tr["s_truth_m"][last[-1]]),stop_s=round(horizon,7))
        group=(OUT/"preflight" if probe else OUT/"branches"/scene["id"])/f"turn{turn}"
        common["checkpoint_file"]=str(group/"capture"/"operating_point.mat")
        windows.append((group,common))
    return windows

def jobs(data,arms):
    for group,item in data:
        for arm in arms:
            lead=int(arm[4:])/10 if arm.startswith("lead") else -1.
            scene=dict(item,arm=arm,directory=str(group/arm),lead_s=lead)
            if arm=="capture":scene["stop_s"]=scene["checkpoint_s"]
            else:scene["operating_point_sha256"]=hashfile(Path(item["checkpoint_file"]))
            yield scene

def check_diagonal(group,common,strict=True):
    folder=group/"replay";donor=Path(common["donor_directory"])
    a=np.genfromtxt(folder/"series.csv",names=True,delimiter=",",ndmin=1)
    b=np.genfromtxt(donor/"series.csv",names=True,delimiter=",",ndmin=1)
    ticks=np.rint(a["t_s"]/.2).astype(int)
    good=ticks<len(b);ticks=ticks[good];assert len(ticks)>=5
    assert np.max(abs(a["t_s"][good]-b["t_s"][ticks]))<1e-7
    diff={k:float(np.max(abs(a[k][good]-b[k][ticks]))) for k in ("ey_truth_m","epsi_truth_rad","s_truth_m","delta_cmd_rad")}
    selected={"truth":list(range(16))+[33,34],"sensor":list(range(12)),"mhe/estimate":None,"mhe/actuator":None,
              "applied":[0],"authority":list(range(16))}
    with h5py.File(folder/"run.mat") as resumed,h5py.File(donor/"run.mat") as uninterrupted:
        for chan,cols in selected.items():
            x=resumed["r/logs/"+chan];y=uninterrupted["r/logs/"+chan]
            def on_grid(block):
                t=block["t"][()].ravel();n=np.searchsorted(t,a["t_s"][good]+1e-8,side="right")-1
                assert np.max(abs(t[n]-a["t_s"][good]))<1e-7
                matrix=block["values"][()][:,n]
                return matrix[cols] if cols is not None else matrix
            lhs,rhs=on_grid(x),on_grid(y)
            assert np.array_equal(np.isfinite(lhs),np.isfinite(rhs)),(group,chan,"validity pattern")
            vals=lhs-rhs
            diff[chan]=float(np.max(abs(vals[np.isfinite(vals)]),initial=0))
    limits={"ey_truth_m":.0001,"epsi_truth_rad":.0001,"s_truth_m":.0002,"delta_cmd_rad":.0001,
            "truth":.005,"sensor":.005,"mhe/estimate":.01,"mhe/actuator":.01,"applied":.0001,"authority":.002}
    passed=all(diff[k]<=v for k,v in limits.items())
    record=dict(passed=passed,common_ticks=len(ticks),max_differences=diff,tolerance=limits,
                operating_point_sha256=hashfile(Path(common["checkpoint_file"])))
    write(group/"diagonal.json",record)
    if strict:assert passed,(group,record)
    return record

def main():
    plan=register()
    from handoff_study import fleet
    files=[CODE/n for n in ("handoff_step.m","handoff_schedule.m","handoff_case.m","handoff_trace_names.m","handoff_worker.m","build_handoff.py","handoff_study.py")]
    files+=[OUT/"runtime"/n for n in ("handoff_sfun.m","handoff_runner.m")]
    files+=[ROOT/f for f in read(PILOT/"implementation.json")]+[ROOT/"tests/final_three_matrix/final_matrix_case.m",OUT/"protocol.json"]
    lock={str(f.relative_to(ROOT)):hashfile(f) for f in files}
    if (OUT/"implementation.json").exists():assert read(OUT/"implementation.json")==lock
    else:write(OUT/"implementation.json",lock)
    pending=[OUT/"runs"/s["id"]/a/"result.json" for s in plan["scenes"] for a in plan["native_baselines"]]
    while not all(f.exists() for f in pending) or any((w/"next.json").exists() for w in fleet.workers(OUT)):
        if any((w.parent/"end.json").exists() for w in fleet.workers(OUT)):raise RuntimeError("Workers stopped during baseline collection")
        time.sleep(.6)
    cases=plan["scenes"];areas=[]
    for c in cases:areas.extend(windows(c))
    write(OUT/"turns.json",dict(expected=2*len(cases),available=len(areas),
         details=[dict(id=z["scene"]["id"],turn=z["turn"],checkpoint_s=z["checkpoint_s"],stop_s=z["stop_s"]) for g,z in areas]))
    run_queue(jobs(areas,["capture"]))
    run_queue(jobs(areas,["replay"]))
    for g,z in areas:check_diagonal(g,z)
    run_queue(jobs(areas,["lead00","lead06","lead12","lead20"]))
    print("Paired turn replays ended",len(areas),flush=True)
    fleet.halt(study=OUT)

if __name__=="__main__":main()
