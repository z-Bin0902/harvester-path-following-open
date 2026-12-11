"""Align the acquired preview and compare the actors on each identical logged observation."""
from pathlib import Path

import numpy as np

from paired_launch import OUT, read, register, save
from baseline_score import csv_rows, metrics, run_dir, series, write_table
from entry_score import ARMS, records


def main():
    plan=register();rows=[];paired=[]
    nets={a:{k:np.asarray(v,dtype=np.float32) for k,v in read(Path(plan["source_weights"][a]["network_path"])).items()} for a in ARMS}
    mirror=-np.ones(22,dtype=np.float32);mirror[2]=1
    def increment(net,z):
        evaluate=metrics.ACT["action"]
        return 1.6*(evaluate(net,z)-evaluate(net,z*mirror))
    for c in plan["cases"]:
        if c["speed_mps"]!=1.15: continue
        by_arm={};sg=1 if c["side"]=="L" else -1
        for arm in ARMS:
            folder=run_dir(c,arm);tr=series(folder)
            keys=["/r/logs/"+n+"/"+field for n in ("truth","policy_trace") for field in ("t","values")]
            data=records(folder/"run.mat",keys)
            o=data["/r/logs/policy_trace/values"].T;t=tr["t_s"];tt=data["/r/logs/truth/t"].ravel();truth=data["/r/logs/truth/values"]
            first=int(np.flatnonzero(np.any(abs(o[:,9:22])>1e-8,axis=1))[0]);enter=int(np.flatnonzero(abs(tr["kappa_per_m"])>0)[0])
            assert enter-first==13 and np.allclose(data["/r/logs/policy_trace/t"].ravel()[:len(t)],t,rtol=0,atol=1e-9)
            ids=np.arange(first,enter+1);z=o[ids,:22];by_arm[arm]=[]
            pred={a:increment(nets[a],z) for a in ARMS}
            assert np.max(abs(pred[arm]-3.2*o[ids,-2]))<2e-5
            for j,i in enumerate(ids):
                # Mirror directions so positive rear steer steers the vehicle into its intended turn.
                paired_inc=-sg*(pred["r06"][j]-pred["bc13"][j])
                row=dict(case_id=c["case_id"],side=c["side"],donor=arm,relative_tick=int(i-enter),t_rel_s=round(float(t[i]-t[enter]),3),
                         preview_points_nonzero=int(np.sum(abs(z[j,9:22])>1e-8)),
                         cmd_deg=-sg*float(np.rad2deg(tr["delta_cmd_rad"][i])),
                         wheel_deg=-sg*float(np.rad2deg(np.interp(t[i],tt,truth[6]))),
                         increment_deg=-sg*float(pred[arm][j]),
                         yaw_rate_deg_s=sg*float(np.rad2deg(np.interp(t[i],tt,truth[5]))),
                         ey_mm=sg*float(tr["ey_truth_m"][i])*1000,heading_deg=sg*float(np.rad2deg(tr["epsi_truth_rad"][i])),
                         prev_cmd_deg=-sg*float(np.rad2deg(tr["delta_cmd_rad"][i-1])),
                         same_obs_increment_r06_minus_bc_deg=float(paired_inc))
                rows.append(row);by_arm[arm].append(row)
        for b,r in zip(by_arm["bc13"],by_arm["r06"]):
            paired.append(dict(case_id=c["case_id"],t_rel_s=b["t_rel_s"],relative_tick=b["relative_tick"],
                **{k:r[k]-b[k] for k in ("cmd_deg","wheel_deg","increment_deg","yaw_rate_deg_s","ey_mm","heading_deg","prev_cmd_deg")},
                matched_bc_obs_deg=b["same_obs_increment_r06_minus_bc_deg"],matched_r06_obs_deg=r["same_obs_increment_r06_minus_bc_deg"]))
    summaries=[]
    for tick in range(-13,1):
        sel=[v for v in paired if v["relative_tick"]==tick];assert len(sel)==12
        summary=dict(relative_tick=tick,t_rel_s=tick*.2)
        for k in ("cmd_deg","wheel_deg","increment_deg","yaw_rate_deg_s","ey_mm","heading_deg","matched_bc_obs_deg","matched_r06_obs_deg"):
            vals=np.array([r[k] for r in sel])
            summary[k]=float(np.mean(vals));summary[k+"_min"]=float(min(vals));summary[k+"_max"]=float(max(vals));summary[k+"_negative"]=int(sum(vals<0))
        summaries.append(summary)
    write_table(OUT/"approach_ticks.csv",rows);write_table(OUT/"approach_paired_ticks.csv",paired);write_table(OUT/"approach_tick_summary.csv",summaries)

    # Identify fallback instants and repeat the right-turn comparison on the common clean-case subset.
    counts=csv_rows(OUT/"phase_scores.csv");diff=csv_rows(OUT/"paired_gains_mm.csv");incidents=[]
    for r in counts:
        if int(r["fallback_count"])==0:continue
        f=run_dir(r,r["arm"]);tr=series(f);v=records(f/"run.mat",["/r/logs/controller/t","/r/logs/controller/values"])
        t=v["/r/logs/controller/t"].ravel();a=v["/r/logs/controller/values"]
        for i in np.flatnonzero((t<=tr["t_s"][-1]+1e-8)&(a[29]>.5)):
            incidents.append(dict(case_id=r["case_id"],arm=r["arm"],time_s=float(t[i]),station_m=float(a[2,i]),curvature_per_m=float(a[3,i])))
    drop={r["case_id"] for r in incidents};sens={}
    for ph in ("initial","straight","arc","exit","bend","arc0_60"):
        x=[float(r["gain_mm"]) for r in diff if r["side"]=="R" and r["comparator"]=="fixed" and r["phase"]==ph and r["case_id"] not in drop]
        sens[ph]=dict(n=len(x),wins=sum(a>0 for a in x),r06_gain_mm=float(np.mean(x)))
    save(OUT/"fallback_sensitivity.json",dict(incidents=incidents,clean_right=sens))
    for s in summaries:
        print(round(s["t_rel_s"],1),*(round(s[k],3) for k in ("cmd_deg","wheel_deg","matched_bc_obs_deg","matched_r06_obs_deg")),
              *(s[k+"_negative"] for k in ("cmd_deg","wheel_deg","matched_bc_obs_deg","matched_r06_obs_deg")))


if __name__=="__main__":
    main()
