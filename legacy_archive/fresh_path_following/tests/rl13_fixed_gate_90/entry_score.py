"""Reconstruct four closed-loop branches and attribute the measured arc error to state and actor."""
from pathlib import Path

import numpy as np

from paired_launch import OUT, SOURCE, read, register, save, sha
from baseline_score import LIB, SPLITS, csv_rows, metrics, rms, run_dir, series, write_table

ARMS=("bc13","r06")
STATES=[0,1,2,3,4,5,8,9,10,11,12,13,14,15,6,7,33,34]
PHASES=("arc0_60","arc0_30","arc30_60","arc60_90","arc","common_grid0_60")


def maxabs(a):
    return float(np.max(np.abs(a)))


def records(path,items):
    return {k:np.asarray(v) for k,v in LIB["read_mat_matrices"](path,items).items()}


def branch(c,donor,arm,net,native_source,archive):
    label=c["case_id"]+"_"+donor
    folder=OUT/"branches"/(label+"_to_"+arm)
    q=read(folder/"result.json")
    assert q["case_id"]==c["case_id"] and q["donor"]==donor and q["actor"]==arm and q["completed"]
    tr=series(folder);t=tr["t_s"];theta=(tr["s_truth_m"]-c["lead_in_m"])*180/(np.pi*c["R_m"])
    keys=["/r/logs/"+n+"/"+leaf for n in ("truth","sensor","controller","policy_trace","applied","environment") for leaf in ("t","values")]
    raw=records(folder/"run.mat",keys)
    vals=lambda sig:raw["/r/logs/"+sig+"/values"]
    times=lambda sig:raw["/r/logs/"+sig+"/t"].ravel()
    full=vals("truth");tt=times("truth");sense=vals("sensor");ctrl=vals("controller");obs=vals("policy_trace").T
    states0=full[STATES,0];ck=OUT/"checkpoints"/(label+".mat")
    checkpoint=records(ck,["/cp/x0","/cp/h","/cp/time","/cp/first_source_sensor"])
    cp_x=checkpoint["/cp/x0"].ravel();h=checkpoint["/cp/h"].ravel()
    assert np.array_equal(states0,cp_x) and maxabs(sense[:,0]-checkpoint["/cp/first_source_sensor"].ravel())<1e-10
    assert abs(t[0]-checkpoint["/cp/time"].item())<1e-8 and maxabs(t-np.arange(len(t))*.2-t[0])<1e-8
    for sig in ("sensor","controller","policy_trace","applied"):
        assert np.allclose(times(sig),t,atol=1e-8,rtol=0)
    assert np.max(np.diff(tt))<.01000001 and np.all(full[30]==1) and np.all(full[37]==7800) and np.all(full[42]==0)
    assert maxabs(vals("environment")-np.array([c["speed_mps"],0,0,0,0,1,.64,.64])[:,None])<1e-9
    src_t=native_source["/r/logs/truth/t"].ravel();src_v=native_source["/r/logs/truth/values"]
    it=np.flatnonzero(abs(src_t-t[0])<1e-9)[-1];assert np.array_equal(states0,src_v[STATES,it])
    ctl_t=native_source["/r/logs/controller/t"].ravel();i=np.flatnonzero(abs(ctl_t-t[0])<1e-9)[-1]
    src_obs=native_source["/r/logs/policy_trace/values"].T
    assert maxabs(obs[0,:22]-src_obs[i,:22])<1e-9
    idx=int(np.flatnonzero(abs(archive["kappa_per_m"])>1e-9)[0])
    assert idx==i and abs(archive["t_s"][idx]-t[0])<1e-9
    assert theta[0]>=0 and theta[-1]>90 and np.all(np.diff(theta)>0) and maxabs(t-tr["t_rel_s"]-t[0])<1e-8
    signs=-np.ones(22,dtype=np.float32);signs[2]=1
    z=obs[:,:22];infer=metrics.ACT["action"];a=(infer(net,z)-infer(net,z*signs))/2
    cmd=tr["delta_cmd_rad"]
    prior=np.r_[q["prev_cmd_rad"],cmd[:-1]]
    assert maxabs(prior-np.deg2rad(32)*z[:,7])<1e-10 and maxabs(obs[:,-1]-cmd)<1e-10
    replay=max(maxabs(3.2*(a-obs[:,-2])),maxabs(np.clip(np.rad2deg(prior)+3.2*a,-32,32)-np.rad2deg(cmd)))
    assert replay<2e-5
    gates=[int(np.sum(abs(x)>lim+1e-8)) for x,lim in [(np.rad2deg(cmd),32),(np.rad2deg(cmd-prior)/.2,16),
                                                        (np.rad2deg(full[6]),33),(np.rad2deg(full[7]),16)]]
    assert gates==q["limits_violated"]
    assert int(np.sum(ctrl[9]>.5))==q["faults"] and int(np.sum(ctrl[29]>.5))==q["fallbacks"]
    assert int(np.sum((ctrl[4]<.5)|(ctrl[10]<.5)))==q["invalid"]
    # Independent projection of the cutter-header centre on the analytical mirrored quarter-turn.
    sg=1 if c["side"]=="L" else -1;rad=c["R_m"];st=tr["s_truth_m"];lead=c["lead_in_m"]
    alpha=np.clip(np.deg2rad(theta),0,np.pi/2);rx=np.minimum(st,lead)+rad*np.sin(alpha)
    ry=sg*(rad*(1-np.cos(alpha))+np.maximum(st-lead-rad*np.pi/2,0))
    heading=np.interp(t,tt,np.unwrap(full[2]))
    ctrl_point=read(run_dir(c,donor)/"result.json")["control_point_x_m"];dr=ctrl_point-np.interp(t,tt,full[39])
    ex=np.interp(t,tt,full[0])+dr*np.cos(heading)-rx;ey=np.interp(t,tt,full[1])+dr*np.sin(heading)-ry
    error=100*(-ex*np.sin(sg*alpha)+ey*np.cos(sg*alpha));assert maxabs(error-100*tr["ey_truth_m"])<1e-6
    row=dict(case_id=c["case_id"],side=c["side"],posture=c["posture"],R_m=rad,donor=donor,actor=arm,
        t0=float(t[0]),first_angle_deg=float(theta[0]),faults=q["faults"],fallbacks=q["fallbacks"],invalid=q["invalid"],
        violations=sum(gates),max_replay_error_deg=replay,checkpoint_sha256=sha(ck))
    bands={"arc0_30":(0,30),"arc30_60":(30,60),"arc60_90":(60,90),"arc0_60":(0,60),"arc":(0,90)}
    for phase,(start,end) in bands.items():
        mask=(theta>=start)&(theta<end)
        row[phase+"_cm"]=rms(error[mask]);row[phase+"_ticks"]=int(mask.sum())
    if donor==arm:
        ii=idx+np.arange(len(t));assert maxabs(archive["t_s"][ii]-t)<1e-8
        row["self_ey_cm"]=maxabs(error-archive["ey_truth_m"][ii]*100)
        row["self_steer_deg"]=maxabs(np.rad2deg(cmd-archive["delta_cmd_rad"][ii]))
        row["self_wheel_deg"]=maxabs(np.rad2deg(tr["delta_rad"]-np.interp(t,src_t,src_v[6])))
        for k,field in [("self_ey_cm","self_peak_error_cm"),("self_steer_deg","self_peak_command_deg"),("self_wheel_deg","self_peak_wheel_deg")]:
            assert abs(row[k]-q[field])<1e-8
        orig_theta=np.rad2deg((archive["s_truth_m"]-lead)/rad);sel=(orig_theta>=0)&(orig_theta<60)
        row["self_front60_rms_diff_cm"]=abs(row["arc0_60_cm"]-rms(100*archive["ey_truth_m"][sel]))
    return row,states0,theta,error


def approach(c,donor,native,archive):
    ti=native["/r/logs/controller/t"].ravel();o=native["/r/logs/policy_trace/values"].T
    trig=int(np.flatnonzero(np.any(abs(o[:,9:22])>1e-8,axis=1))[0]);ix=int(np.flatnonzero(abs(archive["kappa_per_m"])>0)[0])
    sg=1 if c["side"]=="L" else -1; tt=native["/r/logs/truth/t"].ravel();tr=native["/r/logs/truth/values"]
    cmd=archive["delta_cmd_rad"];assert np.allclose(ti[:len(cmd)],archive["t_s"],rtol=0,atol=1e-9)
    data=[]
    for label,j in [("first_preview",trig),("pre_entry",ix-1),("first_arc",ix)]:
        dt=lambda ch:float(sg*np.rad2deg(np.interp(ti[j],tt,tr[ch])))
        data.append(dict(case_id=c["case_id"],side=c["side"],R_m=c["R_m"],posture=c["posture"],donor=donor,
            event=label,t_s=float(ti[j]),relative_to_first_arc_s=float(ti[j]-ti[ix]),
            signed_into_turn_ey_cm=sg*100*float(archive["ey_truth_m"][j]),signed_into_turn_heading_deg=sg*float(np.rad2deg(archive["epsi_truth_rad"][j])),
            signed_into_turn_prev_cmd_deg=sg*float(np.rad2deg(cmd[j-1])),signed_into_turn_cmd_deg=sg*float(np.rad2deg(cmd[j])),
            signed_into_turn_wheel_deg=dt(6),signed_into_turn_rate_deg_s=dt(7),signed_into_turn_yaw_rate_deg_s=dt(5)))
    return data


def main():
    plan=register();results=[];effects=[];pre=[];nets={}
    for a,w in plan["source_weights"].items():
        nets[a]={k:np.asarray(v,dtype=np.float32) for k,v in read(Path(w["network_path"])).items()}
    for c in plan["cases"]:
        if c["speed_mps"]!=1.15:continue
        scores={};curves={}
        for donor in ARMS:
            src=run_dir(c,donor);archive=series(src)
            native=records(src/"run.mat",["/r/logs/truth/t","/r/logs/truth/values","/r/logs/controller/t","/r/logs/policy_trace/values"])
            pre+=approach(c,donor,native,archive)
            state=None
            for arm in ARMS:
                row,x,theta,err=branch(c,donor,arm,nets[arm],native,archive)
                if state is not None:assert np.array_equal(state,x)
                state=x;results.append(row);scores[donor,arm]=row;curves[donor,arm]=(theta,err)
        lower=max(theta[0] for theta,err in curves.values())
        grid=np.arange(np.ceil(lower*2)/2,60,.5);assert len(grid)>100
        for k,(theta,err) in curves.items():
            scores[k]["common_grid0_60_cm"]=rms(np.interp(grid,theta,err))
        for p in PHASES:
            aa,ba,ab,bb=[scores[donor,arm][p+"_cm"] for donor in ARMS for arm in ARMS]
            on_bc=ba-aa;on_r06=bb-ab;action=(on_bc+on_r06)/2
            under_bc=ab-aa;under_r06=bb-ba;state=(under_bc+under_r06)/2
            assert abs(action+state-(bb-aa))<1e-10
            effects.append(dict(case_id=c["case_id"],pair_number=c["pair_number"],R_m=c["R_m"],side=c["side"],posture=c["posture"],phase=p,
                bc_state_bc_actor_cm=aa,bc_state_r06_actor_cm=ba,r06_state_bc_actor_cm=ab,r06_state_r06_actor_cm=bb,
                state_effect_mm=10*state,actor_effect_mm=10*action,interaction_mm=10*(on_r06-on_bc),
                actor_on_bc_state_mm=10*on_bc,actor_on_r06_state_mm=10*on_r06,total_mm=10*(bb-aa)))
    assert len(results)==48 and len(effects)==12*len(PHASES) and len(pre)==72
    summaries={}
    for p in PHASES:
        g=[r for r in effects if r["phase"]==p]
        avg={k:float(np.mean([r[k] for r in g])) for k in ("bc_state_bc_actor_cm","bc_state_r06_actor_cm","r06_state_bc_actor_cm","r06_state_r06_actor_cm",
            "state_effect_mm","actor_effect_mm","interaction_mm","total_mm","actor_on_bc_state_mm","actor_on_r06_state_mm")}
        avg.update(larger_action=sum(abs(r["actor_effect_mm"])>abs(r["state_effect_mm"]) for r in g),
            larger_state=sum(abs(r["state_effect_mm"])>abs(r["actor_effect_mm"]) for r in g),
            action_worse_on_bc_state=sum(r["actor_on_bc_state_mm"]>0 for r in g),action_worse_on_r06_state=sum(r["actor_on_r06_state_mm"]>0 for r in g))
        summaries[p]=avg
    diag=[r for r in results if r["actor"]==r["donor"]]
    audit=dict(branches=len(results),checkpoints=len(list((OUT/"checkpoints").glob("*.mat"))),self_replays=len(diag),
        **{k:sum(r[k] for r in results) for k in ("faults","fallbacks","invalid","violations")},
        **{k:max(row[k] for row in diag) for k in ("self_ey_cm","self_steer_deg","self_wheel_deg","self_front60_rms_diff_cm")},
        max_actor_replay_deg=max(r["max_replay_error_deg"] for r in results))
    write_table(OUT/"entry_branch_scores.csv",results);write_table(OUT/"entry_effects_mm.csv",effects);write_table(OUT/"approach_events.csv",pre)
    save(OUT/"entry_summary.json",dict(audit=audit,effects=summaries,effects_sha256=sha(OUT/"entry_effects_mm.csv")))
    print("first 60 degrees",summaries["arc0_60"],"audit",audit)


if __name__=="__main__":
    main()
