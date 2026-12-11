"""Rebuild header tracks from Plant truth, verify routing, and score complete paired windows."""
import csv
import hashlib
from pathlib import Path
import sys

import h5py
import numpy as np

from study import ARMS, OUT, ROOT, hashfile, read, write
from score_final import band, native_error, phase_masks, series, table
from verify_native_final import frozen_cost
sys.path.insert(0, str(ROOT/"tests/fusion13_pilot"))
from score_pilot import channel, policy_data

FUSIONS = ARMS[3:]
TIMED = ARMS[4:]
PHASES = ("initial", "straight", "switch", "middle", "turn", "exit", "whole",
          "switch1", "switch2", "switch3", "switch4", "turn1", "turn2", "exit1", "exit2")
LABEL = dict(fixed="Fixed-MPC", mhe="MHE-MPC", rl="独立 RL", error="原三拍误差加权",
             entry="入口交接", early="提前 2 s", exit_mhe="提前 2 s＋出弯 MHE 6 s")
IDS = (0, 1, 2, 3, 4, 5, 8, 9, 10, 11, 12, 13, 14, 15, 6, 7, 33, 34)


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def magnitude(a):
    return float(np.max(np.abs(a), initial=0.))


def first_time(t, mask):
    hits = np.flatnonzero(mask)
    return float(t[hits[0]]) if len(hits) else None


def crossed(t, s, station):
    hits = np.flatnonzero(s >= station)
    if not len(hits):
        return None
    i = hits[0]
    return float(t[i]) if i == 0 else float(np.interp(station, s[i-1:i+1], t[i-1:i+1]))


def lasting_return(t, error, start, window=6., band_cm=5., hold=1.):
    """Interpolate both window edges; time the last entry into the band in the observed window."""
    if start is None or start < t[0]-1e-9 or t[-1] < start+window-1e-9:
        return dict(exit_observed=False, retained_s=None, retained=None)
    end = start + window
    inside = (t > start+1e-9) & (t < end-1e-9)
    ts = np.r_[start, t[inside], end]
    e = np.r_[np.interp(start,t,error), error[inside], np.interp(end,t,error)]
    outside = np.flatnonzero(np.abs(e) > band_cm+1e-9)
    retained = None
    if not len(outside):
        retained = 0.
    elif outside[-1] < len(e)-1:
        i = outside[-1]
        edge = np.copysign(band_cm, e[i])
        last = ts[i]+(ts[i+1]-ts[i])*(edge-e[i])/(e[i+1]-e[i])
        if end-last >= hold-1e-9:
            retained = max(0., float(last-start))
    return dict(exit_observed=True, retained_s=retained, retained=retained is not None,
                at_turn_exit_cm=float(e[0]), at_window_end_cm=float(e[-1]))


def phase(score, phase, errors, mask, complete):
    score[phase+"_n"] = int(mask.sum())
    score[phase+"_observed"] = bool(complete and mask.any())
    if score[phase+"_observed"]:
        values = errors[mask]
        score[phase+"_rms_cm"] = float(np.sqrt(np.mean(values**2)))
        score[phase+"_peak_cm"] = magnitude(values)


def schedule(t, station, vx, valid, sg, lead, takeover, plan):
    """Reconstruct first-crossing events from the sensor and the unchanged route geometry."""
    stages = np.zeros((len(t),2), dtype=int)
    role = np.zeros(len(t), dtype=int)
    exit_ticks = np.full((len(t),2), -1.)
    details = []
    for j in range(2):
        turn, arc, arc_end, turn_end = sg[8*j+np.array([1,4,5,8]),0]
        armable = valid & (station >= turn-plan["approach_m"])
        pre = first_time(t, armable)
        hand = first_time(t, armable & ((arc-station)/np.maximum(.1,vx) <= lead+1e-10))
        leave = first_time(t, armable & (station >= arc_end))
        end = first_time(t, armable & (station >= turn_end))
        for level, tick in ((1,pre),(2,hand),(3,leave),(4,end)):
            if tick is not None:
                stages[t>=tick-1e-9,j] = level
        if end is not None:
            exit_ticks[t>=end-1e-9,j] = end
            stages[t>=end+plan["exit_s"]-1e-9,j] = 5
        for stage in (1,2):
            role[stages[:,j]==stage] = stage
        if takeover:
            role[stages[:,j]==4] = 3
        details.append(dict(approach_tick_s=pre, rl_handoff_tick_s=hand, arc_release_tick_s=leave,
                            turn_exit_tick_s=end,
                            exit_mhe_start_s=end if takeover else None,
                            exit_mhe_release_s=first_time(t,stages[:,j]==5) if takeover else None,
                            exit_mhe_command_count=int(np.sum(stages[:,j]==4)) if takeover else 0))
    return role, stages, exit_ticks, details


def fusion_audit(f, folder, arm, plan, t, sg, plant_cmd, sensor, diag):
    z = channel(f,"authority",t)
    stored = np.genfromtxt(folder/"authority.csv",names=True,delimiter=",",ndmin=1)
    np.testing.assert_allclose(t,stored["time_s"],atol=1e-9,rtol=0)
    np.testing.assert_allclose(z,np.column_stack([stored[k] for k in stored.dtype.names[1:]]),
                               atol=2e-12,rtol=1e-13,equal_nan=True)
    previous = np.r_[0., plant_cmd[:-1]]
    lo = np.maximum(-np.deg2rad(32), previous-np.deg2rad(3.2))
    hi = np.minimum( np.deg2rad(32), previous+np.deg2rad(3.2))
    feasible = np.clip(z[:,1],lo,hi)
    np.testing.assert_allclose(previous,z[:,0],atol=1e-12,rtol=0)
    np.testing.assert_allclose(feasible,z[:,2],atol=2e-12,rtol=0)
    enabled = sensor[:,0]>.5
    valid = z[:,10]>.5
    ref = z[:,13]>.5
    est = channel(f,"mhe/estimate",t)
    healthy = (enabled & valid & (diag[:,4]>.5) & (est[:,1]>.5) & (est[:,13]>.5) &
               (diag[:,6]==1) & (diag[:,9]<.5) & (diag[:,29]==0))
    assert np.array_equal(healthy,z[:,9]>.5)

    limits,weights = policy_data()
    p = f["r/path"]
    station = np.clip(diag[:,2,None]+np.maximum(0,sensor[:,4,None])*.2*np.arange(1,14),
                      0,p["totalLength"][()].item())
    preview = np.interp(station,p["samples/s"][()].ravel(),p["samples/kappa"][()].ravel())
    preview[station>=p["totalLength"][()].item()]=0.
    rate = np.diff(sensor[:,7],prepend=sensor[0,7])/.2
    rate[~np.r_[False,enabled[:-1]]]=0.
    obs = np.column_stack((diag[:,0]/limits["ey_m"],diag[:,1]/limits["epsi_rad"],
                           sensor[:,4]/limits["vx_m_s"],sensor[:,5]/limits["vy_m_s"],
                           sensor[:,6]/limits["yaw_rate_rad_s"],sensor[:,7]/limits["delta_rad"],
                           diag[:,3]/limits["kappa_m_inv"],previous/np.deg2rad(32),
                           rate/np.deg2rad(16),preview/limits["kappa_m_inv"]))
    obs_error = magnitude(obs[valid]-z[valid,18:40])
    def network(x):
        h = np.maximum(0,x@weights["w1"].T+weights["b1"])
        h = np.maximum(0,h@weights["w2"].T+weights["b2"])
        return np.tanh(h@weights["w3"].ravel()+weights["b3"].item())
    signs = -np.ones(22); signs[2]=1.
    action = (network(obs[valid])-network(obs[valid]*signs))/2
    actor_error = magnitude(action-z[valid,11])
    rl = np.clip(previous[valid]+np.deg2rad(3.2)*action,-np.deg2rad(32),np.deg2rad(32))
    assert obs_error<1e-8 and actor_error<2e-6 and magnitude(rl-z[valid,3])<2e-7

    old = plan["old_error"]
    history=[]; current=old["initial"]; original=np.zeros(len(t))
    for i in range(len(t)):
        if not healthy[i]:
            history=[]; current=0.; continue
        original[i]=current
        history.append(old["weights"][0]*diag[i,0]**2+old["weights"][1]*diag[i,1]**2)
        history=history[-old["window"]:]
        if len(history)==old["window"]:
            current=np.clip(current+old["eta"]*.5*np.tanh((old["threshold"]-np.sqrt(np.mean(history)))/2),
                            0,old["cap"])
    events=[{},{}]
    role=np.zeros(len(t),dtype=int)
    if arm in TIMED:
        role, stages, exit_ticks, events = schedule(t,diag[:,2],sensor[:,4],ref,sg,
                                plan["leads_s"][arm],arm=="exit_mhe",plan)
        np.testing.assert_array_equal(stages,z[:,40:42])
        np.testing.assert_allclose(exit_ticks,z[:,42:44],atol=1e-8,rtol=0)
        np.testing.assert_allclose(diag[:,2],z[:,44],atol=1e-9,rtol=0)
        np.testing.assert_allclose(original,z[:,45],atol=1e-8,rtol=0)
        np.testing.assert_array_equal(role,z[:,46])
        for j,detail in enumerate(events):
            m=(stages[:,j]==2)&(z[:,6]>0)
            detail.update(first_positive_rl_s=first_time(t,m),
                          first_command_change_s=first_time(t,m&(abs(z[:,2]-plant_cmd)>np.deg2rad(.001))),
                          scheduled_rl_ticks=int(np.sum(stages[:,j]==2)), rl80_ticks=int(m.sum()))
    expected=np.where(role==0,original,np.where((role==2)&healthy,plan["fraction"],0.))
    weight_error=magnitude(expected-z[:,6])
    reconstructed=np.where(ref,(1-z[:,6])*feasible+z[:,6]*z[:,3],np.clip(0,lo,hi))
    command_error=magnitude(reconstructed-plant_cmd)
    assert weight_error<1e-8 and command_error<2e-11 and magnitude(z[:,4]-plant_cmd)<1e-12
    mixed=(z[:,6]>0)&(z[:,6]<1)
    distinct=mixed&(np.abs(plant_cmd-feasible)>np.deg2rad(.001))&(np.abs(plant_cmd-z[:,3])>np.deg2rad(.001))
    return z,role,events,dict(fusion_ticks=len(t), mixed_ticks=int(np.sum(mixed)), distinct_mixed_ticks=int(np.sum(distinct)),
                              actor_actions=int(valid.sum()), weight_error=weight_error, observation_error=obs_error,
                              actor_error=actor_error, command_error_rad=command_error,
                              previous_error_rad=magnitude(previous-z[:,0]))


def analytic_actuator(command, shaping, dt):
    # Exact response of the plant command shaper to one held command (init_pfcs18_params).
    gap=command-shaping
    return shaping+np.sign(gap)*np.maximum(np.abs(gap)-np.deg2rad(.30),0)*(-np.expm1(-8.*dt))


def write_trace(path, columns):
    keys=list(columns)
    tmp=path.with_suffix(".partial")
    with tmp.open("w",encoding="utf-8",newline="") as out:
        w=csv.writer(out);w.writerow(keys)
        w.writerows(zip(*(columns[k] for k in keys)))
    tmp.replace(path)


def score_run(scene, arm, folder, plan, lock, trace_output):
    key=scene["id"]; res=read(folder/"result.json")
    assert read(folder/"request.json")["scene"]==scene
    assert (res["id"],res["arm"],res["study_hash"],res["policy_sha256"])==(key,arm,lock,plan["checkpoint"])
    summary=dict(id=key,arm=arm,complete=res["complete"],native_safe=res["safe"],termination=res["termination"],known=res["known"],
                 raw=f"runs/{key}/{arm}/run.mat",sha256=hashfile(folder/"run.mat"),
                 wall_s=res["wall_s"],logical_time_s=res["logical_time_s"])
    turns=[dict(id=key,arm=arm,turn=j+1,exit_observed=False,retained=None,retained_s=None) for j in range(2)]
    incidents=[]
    if not res["known"]:
        code,reason,stop=native_error(folder,res)
        summary.update(cause=code,detail=reason,reported_stop_s=stop)
        return summary,turns,[dict(id=key,arm=arm,event=code,time_s=stop,detail=reason)]
    sg=np.loadtxt(folder/"segments.csv",delimiter=",")
    assert sg.shape==(17,4)
    tr=series(folder);t=tr["t_s"];s=tr["s_truth_m"]
    np.testing.assert_allclose(t,.2*np.arange(len(t)),atol=1e-8,rtol=0)
    assert (res["termination"]=="PATH_END_REACHED")==res["complete"]
    with h5py.File(folder/"run.mat") as f:
        phys=channel(f,"truth",t);sensor=channel(f,"sensor",t);diag=channel(f,"controller",t)
        actual=channel(f,"applied",t)[:,0]
        np.testing.assert_allclose(actual,tr["delta_cmd_rad"],atol=1e-11,rtol=0)
        np.testing.assert_allclose(actual,diag[:,12],atol=1e-11,rtol=0)
        assert f["r/meta/truth_isolation_wiring_verified"][()].item()
        dims=[f["r/analysis_meta/"+k][()].item() for k in ("uMax","rateMax","deltaPhysicalMax","physicalRateMax")]
        np.testing.assert_allclose(np.rad2deg(dims),[32,16,33,16],atol=1e-7,rtol=0)
        if arm!="rl":
            meta=f["r/meta/controller_summary"]
            _,weights=frozen_cost("fixed" if arm=="fixed" else "mhe",False,0)
            assert all(meta["weights/"+k][()].item()==v for k,v in weights.items())
            assert not meta["runtime_truth_reads_allowed"][()].item()
        route = f["r/path/samples"]
        coords=np.column_stack([route[k][()].ravel() for k in ("s","X","Y","psi","kappa")])
        summary["path_sha256"]=hashlib.sha256(coords.tobytes()).hexdigest()
        summary["initial_state_sha256"]=hashlib.sha256(phys[0,list(IDS)].tobytes()).hexdigest()
        inp=f["decl/longitudinal_force"][()]
        summary["force_sha256"]=hashlib.sha256(inp.tobytes()).hexdigest()
        env=f["r/logs/environment/values"][()];te=f["r/logs/environment/t"][()].ravel()
        np.testing.assert_allclose(env[1],np.interp(te,inp[0],inp[1]),atol=1e-6,rtol=0)
        assert magnitude(env[0]-2.)<1e-8 and magnitude(env[2])<1e-8
        assert np.all(phys[:,42]==0)
        offset=f["r/refCfg/controlPointX"][()].item()-phys[:,39]
        hx=phys[:,0]+offset*np.cos(phys[:,2]); hy=phys[:,1]+offset*np.sin(phys[:,2])
        psi=tr["ref_psi_rad"]
        ey=100*(-(hx-tr["ref_x_m"])*np.sin(psi)+(hy-tr["ref_y_m"])*np.cos(psi))
        summary["header_error_m"]=magnitude(ey/100-tr["ey_truth_m"])
        assert summary["header_error_m"]<1e-8 and abs(ey[0]/100-scene["ey_m"])<1e-8
        assert abs(s[0]-scene["s0"])<1e-8 and abs(np.rad2deg(tr["epsi_truth_rad"][0])-scene["heading_deg"])<1e-8
        more={}; events=[{},{}]
        if arm in FUSIONS:
            z,role,events,audit=fusion_audit(f,folder,arm,plan,t,sg,actual,sensor,diag)
            summary.update(audit)
            between_turns=(s>=sg[8,0])&(s<sg[9,0])
            if between_turns.any():
                mhe_history=channel(f,"mhe/diagnostic",t[between_turns])
                window=f["r/meta/mhe_joint_config/Ne"][()].item()
                np.testing.assert_allclose(mhe_history[:,2],t[between_turns],atol=1e-8,rtol=0)
                summary.update(between_turns_samples=int(between_turns.sum()),mhe_window_intervals=int(window),
                               between_turns_min_history=int(mhe_history[:,3].min()),
                               between_turns_full_history_samples=int(np.count_nonzero(mhe_history[:,3]==window)))
            residual=analytic_actuator(actual[:-1],phys[:-1,33],np.diff(t))-phys[1:,33]
            summary["actuator_intervals"]=len(residual)
            summary["shaper_max_error_rad"]=magnitude(residual)
            more=dict(previous_cmd_rad=z[:,0],mpc_raw_rad=z[:,1],mpc_feasible_rad=z[:,2],
                      rl_candidate_rad=z[:,3],rl_weight_target=z[:,5],rl_weight=z[:,6],healthy=z[:,9],
                      allocation_code=role,original_rl_weight=z[:,45] if arm in TIMED else z[:,6])
        times=f["r/logs/truth/t"][()].ravel();sel=times<=res["logical_time_s"]+1e-8
        dense=f["r/logs/truth/values"][()][[6,7]][:,sel]
        command_step=np.diff(actual,prepend=0.)
        summary.update(command_peak_deg=np.rad2deg(magnitude(actual)),step_peak_deg=np.rad2deg(magnitude(command_step)),
                       wheel_peak_deg=np.rad2deg(magnitude(dense[0])),wheel_rate_peak_deg_s=np.rad2deg(magnitude(dense[1])),
                       speed_min_mps=float(phys[:,3].min()),speed_max_mps=float(phys[:,3].max()),
                       samples=len(t),plant_samples=int(sel.sum()),last_station_m=float(s[-1]),
                       fallback_ticks=int(np.count_nonzero(diag[:,29])),fault_ticks=int(np.count_nonzero(diag[:,9])))
        for code,count in zip(("cmd_angle","cmd_rate","wheel_angle","wheel_rate"),res["violations"]):
            summary["native_"+code+"_violations"]=count
        assert summary["fallback_ticks"]==res["fallback"] and summary["fault_ticks"]==res["faults"]
        for name,index in (("fallback",29),("fault",9)):
            for i in np.flatnonzero(diag[:,index]):
                incidents.append(dict(id=key,arm=arm,event=name,time_s=t[i],station_m=s[i],
                                      solver_exit=diag[i,6],fallback_code=diag[i,29],fault_code=diag[i,9]))
        for code,value,time,limit in (("cmd_angle",actual,t,dims[0]),("cmd_rate",command_step/.2,t,dims[1]),
                                       ("wheel_angle",dense[0],times[sel],dims[2]),("wheel_rate",dense[1],times[sel],dims[3])):
            exceeding=np.flatnonzero(np.abs(value)>limit+1e-9)
            summary[code+"_violations"]=len(exceeding)
            for i in exceeding:
                incidents.append(dict(id=key,arm=arm,event=code,time_s=time[i],station_m=np.interp(time[i],t,s),
                                      value_rad_or_rad_s=value[i],limit_rad_or_rad_s=limit))
        if not res["complete"]:
            incidents.append(dict(id=key,arm=arm,event=res["termination"],time_s=t[-1],station_m=s[-1]))
        columns=dict(t_s=t,s_truth_m=s,header_x_m=hx,header_y_m=hy,ref_x_m=tr["ref_x_m"],ref_y_m=tr["ref_y_m"],
                     ey_cm=ey,epsi_rad=tr["epsi_truth_rad"],measured_station_m=diag[:,2],speed_mps=phys[:,3],
                     **more,plant_command_rad=actual,actual_wheel_rad=phys[:,6],actual_wheel_rate_rad_s=phys[:,7],
                     actuator_shaper_rad=phys[:,33],solver_exit=diag[:,6],fallback_code=diag[:,29],fault_code=diag[:,9])
        if trace_output:
            write_trace(trace_output,columns)
    masks,observed=phase_masks(t,s,sg,res["complete"])
    for p in PHASES:
        phase(summary,p,ey,masks[p],observed[p])
    for j,row in enumerate(turns):
        base=8*j
        for p,index in (("turn_in",1),("arc_in",4),("arc_out",5),("turn_out",8)):
            station=sg[index+base,0]
            row[p+"_station_m"]=float(station);row[p+"_time_s"]=crossed(t,s,station)
        for ph in ("turn","exit"):
            source=ph+str(j+1)
            phase(row,ph,ey,masks[source],observed[source])
        for ph,a,b in (("switch_in",3,4),("arc",4,5),("switch_out",5,6)):
            lo,hi=sg[base+a,0],sg[base+b,0]
            phase(row,ph,ey,(s>=lo)&(s<hi),np.any(s>=hi))
        row.update(lasting_return(t,ey,row["turn_out_time_s"]))
        if row["exit_observed"]:
            sampled=ey[masks["exit"+str(j+1)]]
            row["sampled_retained_s"]=band(sampled)[1]
        for p in ("turn_in","arc_in","arc_out","turn_out"):
            at=row[p+"_time_s"]
            if at is not None: row[p+"_signed_cm"]=float(np.interp(at,t,ey))
        whole=masks["turn"+str(j+1)]
        if whole.any():
            k=np.flatnonzero(whole)[np.argmax(abs(ey[whole]))]
            row.update(peak_station_m=float(s[k]),peak_signed_cm=float(ey[k]))
        row.update(events[j])
        for event,field in (("rl_handoff","rl_handoff_tick_s"),("arc_release","arc_release_tick_s"),
                            ("turn_exit","turn_exit_tick_s"),("exit_mhe_release","exit_mhe_release_s")):
            tick=row.get(field)
            if tick is not None:
                row[event+"_measured_station_m"]=float(np.interp(tick,t,diag[:,2]))
                row[event+"_truth_station_m"]=float(np.interp(tick,t,s))
        if row.get("rl_handoff_tick_s") is not None and row["arc_in_time_s"] is not None:
            row["actual_lead_s"]=row["arc_in_time_s"]-row["rl_handoff_tick_s"]
        summary["exit"+str(j+1)+"_recovery_s"]=row["retained_s"]
        summary["exit"+str(j+1)+"_window_complete"]=row["exit_observed"]
    return summary,turns,incidents


def paired_tables(cases,turns):
    comparisons=(("early","entry"),("exit_mhe","early"),("early","error"),("exit_mhe","error"))
    deltas=[];recovery=[]
    for left,right in comparisons:
        for key in dict.fromkeys(r["id"] for r in cases):
            a,b=(next(r for r in cases if (r["id"],r["arm"])==(key,arm)) for arm in (left,right))
            base=dict(id=key,arm=left,versus=right)
            deltas.append(dict(base,**{p+"_delta_cm":a[p+"_rms_cm"]-b[p+"_rms_cm"] for p in PHASES
                                     if p+"_rms_cm" in a and p+"_rms_cm" in b}))
            for j in (1,2):
                a,b=(next(r for r in turns if (r["id"],r["arm"],r["turn"])==(key,arm,j)) for arm in (left,right))
                v=dict(base,turn=j,paired_window=a["exit_observed"] and b["exit_observed"])
                if v["paired_window"]:
                    v.update(retained=a["retained"],other_retained=b["retained"],seconds=a["retained_s"],
                             other_seconds=b["retained_s"],at_turn_in_cm=a["turn_in_signed_cm"],
                             other_turn_in_cm=b["turn_in_signed_cm"],at_turn_exit_cm=a["at_turn_exit_cm"],
                             other_turn_exit_cm=b["at_turn_exit_cm"])
                    if a["retained"] and b["retained"]:
                        v["seconds_delta"]=a["retained_s"]-b["retained_s"]
                recovery.append(v)
    table(OUT/"paired_cases.csv",deltas); table(OUT/"paired_recovery.csv",recovery)


def main():
    plan=read(OUT/"protocol.json");lock=hashfile(OUT/"protocol.json")
    for path,identity in read(OUT/"implementation.json").items():
        assert hashfile(ROOT/path)==identity,path
    cases=[];turns=[];incidents=[]
    for c in plan["scenes"]:
        matched=[]
        for arm in ARMS:
            folder=OUT/"runs"/c["id"]/arm
            r,part,issues=score_run(c,arm,folder,plan,lock,folder/"trajectory.csv")
            cases.append(r);turns.extend(part);incidents.extend(issues)
            if r["known"]: matched.append(r)
        for k in ("initial_state_sha256","path_sha256","force_sha256"):
            assert len({r[k] for r in matched})<=1,(c["id"],k)
    table(OUT/"case_scores.csv",cases);table(OUT/"turn_scores.csv",turns)
    fields=("id","arm","event","time_s","station_m","solver_exit","fallback_code","fault_code",
            "value_rad_or_rad_s","limit_rad_or_rad_s","detail")
    table(OUT/"incidents.csv",incidents,fields)
    paired_tables(cases,turns)
    fused=[r for r in cases if r["arm"] in FUSIONS and r["known"]]
    write(OUT/"verification.json",dict(runs=len(cases),completed=sum(r["complete"] for r in cases),
          planned_turns=len(turns),observed_6s_exits=sum(r["exit_observed"] for r in turns),
          native_fusion_runs=len(fused),fusion_ticks=sum(r["fusion_ticks"] for r in fused),
          mixed_ticks=sum(r["mixed_ticks"] for r in fused),
          distinct_mixed_ticks=sum(r["distinct_mixed_ticks"] for r in fused),
          actuator_intervals=sum(r["actuator_intervals"] for r in fused),
          worst_command_residual_rad=max((r["command_error_rad"] for r in fused),default=None),
          worst_actuator_shaper_residual_rad=max((r["shaper_max_error_rad"] for r in fused),default=None),
          max_header_residual_m=max((r["header_error_m"] for r in cases if r["known"]),default=None),
          max_weight_residual=max((r["weight_error"] for r in fused),default=None),
          max_actor_residual=max((r["actor_error"] for r in fused),default=None)))


if __name__=="__main__":
    main()
