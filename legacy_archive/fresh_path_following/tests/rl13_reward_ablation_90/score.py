"""Audit paired trajectories and compare true header tracking using four disjoint windows."""
import argparse
from collections import Counter
import csv
import hashlib
import math
from pathlib import Path
import sys

import numpy as np

from launch import ARMS, OUT, ROOT, read, register, save, sha

sys.path.insert(0, str(ROOT / "tests/dense_preview_90"))
from confirm_score import LIB, actor_check

PHASES = ("initial", "straight", "arc", "exit")
TS = .2


def rms(a):
    return float(np.sqrt(np.mean(np.square(a))))


def windows(time, curve):
    curved = np.flatnonzero(curve)
    if not len(curved):
        raise ValueError("No curved samples in complete turn")
    assert np.all(np.diff(curved) == 1)
    initial = time < 6
    exit_window = (time > time[curved[-1]]+1e-8) & (time <= time[curved[-1]]+6+1e-8)
    assert initial.sum() == exit_window.sum() == 30
    assert not np.any(initial & (curve | exit_window))
    return dict(initial=initial, straight=~(initial | curve | exit_window), arc=curve, exit=exit_window)


def series(folder):
    a = np.genfromtxt(folder / "series.csv", delimiter=",", names=True)
    return a


def fields(folder):
    keys = [f"/r/logs/{signal}/{leaf}" for signal in ("truth","controller","sensor","policy_trace","environment")
            for leaf in ("t","values")]
    keys += ["/r/analysis_meta/"+name for name in ["uMax","rateMax","deltaPhysicalMax","physicalRateMax","path_length"]]
    keys += ["/r/meta/truth_isolation_wiring_verified"]
    return {k:np.asarray(v) for k, v in LIB["read_mat_matrices"](folder / "run.mat", keys).items()}


def check_case(case, arm, plan, net):
    folder = OUT / "runs" / (case["case_id"]+"_"+arm)
    d = read(folder / "declaration.json")
    s = read(folder / "result.json")
    assert d["id"] == s["id"] == folder.name and d["arm"] == arm == s["arm"]
    assert d["path_id"] == s["path_id"] == case["case_id"] and d["level"] == case["posture"] and d["side"] == case["side"]
    assert d["initial_errors"]["s"] == case["start_s_m"] and d["initial_errors"]["ey"] == case["ey_m"]
    assert abs(d["initial_errors"]["ePsi"]-math.radians(case["heading_deg"])) < 1e-12
    assert (d["speed_mps"],d["radius_m"],d["lead_in_m"],d["lead_out_m"],d["random_seed"]) == tuple(case[k] for k in ("speed_mps","R_m","lead_in_m","lead_out_m","seed"))
    assert d["arc_angle_deg"] == 90 and d["rhoCalpha"] == 1.1 and d["sensor_profile_id"] == "SENS-IDEAL-SYNC"
    assert d["condition"] == "K0" and d["load_id"] == "empty" and d["payload_kg"] == d["force_n"] == 0
    assert all(f == 0 for f in d["forcing"]["lateral_force_n"]) and not d["run_context"]["training_exploration"]
    assert d["network_sha256"] == plan["frozen_weights"][arm]["network_sha256"]
    assert d["policy_file"] == plan["frozen_weights"][arm]["path"] and d["protocol_sha256"] == sha(OUT / "protocol.json")
    assert s["truth_isolation_verified"] and s["controller"] == "RL" and not s["mhe"]["enabled"]
    completed = s["path_completed"] and s["execution_status"] == "COMPLETED" and s["actual_termination"] == s["termination"] == "PATH_END_REACHED"
    row = dict(**case, arm=arm, id=folder.name, completed=bool(completed), termination=s["actual_termination"],
               operational_pass=s["operational_pass"], reward_cost=1000., source_mat_sha256=sha(folder/"run.mat"))
    for k in LIB["COUNTS"]:
        row[k] = s[k]
    if not completed:
        return row

    data = series(folder)
    t, station, cmd = (data[name] for name in ("t_s","s_truth_m","delta_cmd_rad"))
    assert np.allclose(t,np.arange(len(t))*TS,atol=1e-9,rtol=0)
    assert np.allclose(t,data["time_from_score_start_s"],atol=1e-9,rtol=0)
    assert abs(t[-1]-s["logical_time_s"]) < TS+1e-8
    mat = fields(folder)
    assert mat["/r/meta/truth_isolation_wiring_verified"].item() == 1
    truth = mat["/r/logs/truth/values"]; tt = mat["/r/logs/truth/t"].ravel()
    assert tt[0]==0
    row["initial_truth_sha256"]=hashlib.sha256(truth[:,0].astype("<f8").tobytes()).hexdigest()
    diag = mat["/r/logs/controller/values"]; tc = mat["/r/logs/controller/t"].ravel()
    env = mat["/r/logs/environment/values"]
    assert np.max(abs(env-np.array([case["speed_mps"],0,0,0,0,1,.64,.64])[:,None])) < 1e-10
    assert np.all(truth[37]==7800) and np.all(truth[42]==0) and np.max(np.diff(tt)) < .01000001
    assert np.allclose(tc[:len(t)],t,atol=1e-9,rtol=0) and np.all(diag[10,:len(t)]>.5)
    assert np.max(abs(diag[12,:len(t)]-cmd)) < 1e-9

    sg = 1 if case["side"] == "L" else -1
    radius, lead = case["R_m"], case["lead_in_m"]
    end = lead+np.pi*radius/2
    length = end+case["lead_out_m"]
    def curvature(st):
        return np.where((st>=lead)&(st<end),sg/radius,0.)
    angle = np.clip((station-lead)/radius,0,np.pi/2)
    yaw = sg*angle
    rx = np.minimum(station,lead)+radius*np.sin(angle)
    ry = sg*(radius*(1-np.cos(angle))+np.maximum(station-end,0))
    ref_err = max(np.max(abs(data[k]-v)) for k,v in (("ref_x_m",rx),("ref_y_m",ry),("ref_psi_rad",yaw),("kappa_per_m",curvature(station))))
    assert ref_err < 1e-9 and np.all(np.diff(station)>0) and abs(station[0]-case["start_s_m"])<1e-9
    assert abs(yaw[-1]-sg*np.pi/2)<1e-9 and abs(mat["/r/analysis_meta/path_length"].item()-length)<1e-9
    psi = np.interp(t,tt,np.unwrap(truth[2]))
    lever = s["control_point_x_m"]-np.interp(t,tt,truth[39])
    hx = np.interp(t,tt,truth[0])+lever*np.cos(psi)
    hy = np.interp(t,tt,truth[1])+lever*np.sin(psi)
    err = -(hx-rx)*np.sin(yaw)+(hy-ry)*np.cos(yaw)
    geo = float(np.max(abs(err-data["ey_truth_m"])))
    assert geo<1e-8 and abs(err[0]-case["ey_m"])<1e-9
    assert abs(np.rad2deg(data["epsi_truth_rad"][0])-case["heading_deg"])<1e-8
    assert abs(rms(err)-s["full_rmse_m"])<1e-8
    masks = windows(t,curvature(station)!=0)
    for name, mask in masks.items():
        assert mask.any()
        row[name+"_rms_cm"] = rms(100*err[mask])
        row[name+"_peak_cm"] = float(100*np.max(abs(err[mask])))
        row[name+"_ticks"] = int(mask.sum())
    for part, submask in (("approach_straight",station<lead),("late_straight",station>=end)):
        mask=masks["straight"] & submask
        assert mask.any()
        row[part+"_rms_cm"]=rms(100*err[mask])
        row[part+"_ticks"]=int(mask.sum())
    assert abs(row["arc_rms_cm"]/100-s["extra"]["curve"]["ey_rmse_m"])<1e-8
    row["bend_rms_cm"] = rms(100*err[masks["arc"]|masks["exit"]])

    limits = np.array([mat["/r/analysis_meta/"+k].item() for k in ("uMax","rateMax","deltaPhysicalMax","physicalRateMax")])
    assert np.allclose(np.rad2deg(limits),[32,16,33,16],atol=1e-9,rtol=0)
    frames = tt<=t[-1]+1e-8
    signals = [cmd,np.diff(cmd,prepend=0)/TS,truth[6,frames],truth[7,frames]]
    violations=[int(np.sum(abs(signal)>cap+1e-9)) for cap,signal in zip(limits,signals)]
    assert violations == [row[k] for k in LIB["COUNTS"][2:]]
    for column, name in [(9,"fault_count"),(29,"fallback_count")]:
        assert row[name] == int(np.sum(diag[column,:len(t)]>.5))
    row["max_command_deg"] = float(np.rad2deg(max(abs(cmd))))
    row["max_wheel_rate_deg_s"] = float(np.rad2deg(max(abs(truth[7,frames]))))
    # Both policies use the same archived 13-point mirror-inference implementation.
    points, preview_diff, replay = actor_check({"arm":"dense13"},mat,t,cmd,diag[:,:len(t)],curvature,length,net)
    row.update(preview_samples=points, max_preview_error_per_m=preview_diff, max_replay_error_deg=replay, max_header_rebuild_error_m=geo)
    # Match training/oneTrial: the objective is computed on the enabled sensor trace, independent of true-geometry scoring.
    ix = np.flatnonzero((tc<=s["logical_time_s"]+1e-8)&(diag[10]>.5))
    assert np.array_equal(ix,np.arange(len(t)))
    obs = mat["/r/logs/policy_trace/values"].T[ix]
    obs_err = obs[:,0]*200
    assert np.max(abs(obs_err-100*diag[0,ix])) < 1e-3
    measured = windows(tc[ix],abs(obs[:,6])>1e-7)
    for p in ("initial","straight"):
        row["sensor_"+p+"_rms_cm"] = rms(obs_err[measured[p]])
    row["sensor_bend_rms_cm"] = rms(obs_err[measured["arc"]|measured["exit"]])
    safe = np.all(diag[4,ix]>.5) and np.all(diag[9,ix]<.5) and np.all(diag[29,ix]<.5)
    safe = safe and all(np.max(abs(v)) <= lim+1e-8 for v,lim in zip(
        [cmd,np.diff(cmd,prepend=0),truth[6,frames],truth[7,frames]], [limits[0],TS*limits[1],limits[2],limits[3]]))
    row["reward_safe"] = bool(safe)
    if safe:
        row["reward_cost"] = row["sensor_bend_rms_cm"]+.32*row["sensor_straight_rms_cm"]+.018*row["sensor_initial_rms_cm"]
    return row


def summarize(pairs, key, tol):
    a = np.array([r["bc13_"+key] for r in pairs if r["bc13_"+key] is not None and r["r06_"+key] is not None])
    b = np.array([r["r06_"+key] for r in pairs if r["bc13_"+key] is not None and r["r06_"+key] is not None])
    if not len(a):
        return dict(n=0)
    delta = a-b
    return dict(n=len(a), bc13=float(a.mean()), r06=float(b.mean()), reduction=float(delta.mean()),
                reduction_pct=float(100*delta.mean()/a.mean()), improved=int((delta>tol).sum()),
                worse=int((delta< -tol).sum()), tied=int((abs(delta)<=tol).sum()),
                bc13_worst=float(max(a)), r06_worst=float(max(b)), min_reduction=float(min(delta)), max_reduction=float(max(delta)))


def aggregate(plan, rows):
    lookup = {(r["case_id"],r["arm"]):r for r in rows}
    assert len(lookup)==2*len(plan["cases"])==48
    tol = plan["scoring"]["tie_tolerance_cm"]
    keys = [p+"_rms_cm" for p in (*PHASES,"bend")]+["reward_cost"]
    pairs = []
    for c in plan["cases"]:
        pair = dict(c)
        b,r = (lookup[c["case_id"],arm] for arm in ARMS)
        declarations = [read(OUT/"runs"/x["id"]/"declaration.json") for x in (b,r)]
        assert {k for k in declarations[0] if declarations[0][k]!=declarations[1][k]} == {"id","arm","policy_file","network_sha256"}
        if b["completed"] and r["completed"]:
            assert b["initial_truth_sha256"]==r["initial_truth_sha256"]
        for key in keys:
            bv,rv = b.get(key),r.get(key)
            pair.update({f"bc13_{key}":bv,f"r06_{key}":rv,f"reduction_{key}":None if bv is None or rv is None else bv-rv})
        pairs.append(pair)
    def group(selected):
        g = {k:summarize(selected,k,tol) for k in keys}
        reward = g["reward_cost"]
        objective = {arm:.6*reward[arm]+.4*reward[arm+"_worst"] for arm in ARMS}
        objective["reduction_pct"] = 100*(objective["bc13"]-objective["r06"])/objective["bc13"]
        g["reward_objective"]=objective
        return g
    total = group(pairs)
    by_side = {s:group([r for r in pairs if r["side"]==s]) for s in ("L","R")}
    by_speed = {str(s):group([r for r in pairs if r["speed_mps"]==s]) for s in sorted({r["speed_mps"] for r in pairs})}
    by_geom = {f'{rad:.2f}_{speed:.2f}':group([r for r in pairs if r["R_m"]==rad and r["speed_mps"]==speed])
               for rad,speed in sorted({(r["R_m"],r["speed_mps"]) for r in pairs})}
    mirror={}
    for key in keys:
        idx={r["pair_number"]:r for r in pairs if r["side"]=="L"}
        ds=[abs(idx[r["pair_number"]]["reduction_"+key]-r["reduction_"+key]) for r in pairs if r["side"]=="R"
            and r["reduction_"+key] is not None and idx[r["pair_number"]]["reduction_"+key] is not None]
        mirror[key]=max(ds) if ds else None
    audit = dict(count=len(rows), completed=sum(r["completed"] for r in rows), operational_pass=sum(bool(r["operational_pass"]) for r in rows),
        terminations=dict(Counter(r["termination"] for r in rows)), **{k:sum(r[k] for r in rows) for k in LIB["COUNTS"]},
        actor_max_error_deg=max(r.get("max_replay_error_deg",0) for r in rows), preview_samples=sum(r.get("preview_samples",0) for r in rows),
        max_geometry_residual_m=max(r.get("max_header_rebuild_error_m",0) for r in rows), protocol_sha256=sha(OUT/"protocol.json"),
        mirror_max_difference_of_gain=mirror)
    out=dict(n_cases=len(pairs),mirror_pairs=len(pairs)//2,all=total,side=by_side,speed=by_speed,geometry=by_geom,audit=audit)
    write_table(OUT/"phase_scores.csv",rows)
    write_table(OUT/"paired_changes.csv",pairs)
    save(OUT/"summary.json",out)
    return out


def write_table(path, rows):
    columns = list(dict.fromkeys(k for r in rows for k in r))
    with path.open("w",newline="") as f:
        writer = csv.DictWriter(f,columns)
        writer.writeheader()
        writer.writerows(rows)


def score(partial=False):
    plan = register()
    rows = []
    nets = {}
    for arm in ARMS:
        net = read(Path(plan["frozen_weights"][arm]["network_path"]))
        nets[arm] = {k:np.asarray(v,dtype=np.float32) for k,v in net.items()}
    for c in plan["cases"]:
        for arm in ARMS:
            if partial and not (OUT/"runs"/(c["case_id"]+"_"+arm)/"result.json").exists():
                continue
            rows.append(check_case(c,arm,plan,nets[arm]))
    if not partial:
        result=aggregate(plan,rows)
        print(result["audit"])
    print("Audited",len(rows),"trajectories")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--partial",action="store_true")
    score(parser.parse_args().partial)
