"""Score same-turn comparisons from native logs, with per-case equal weighting."""
import sys
from pathlib import Path

import h5py
import numpy as np

from handoff_study import OUT,ROOT,hashfile,read,write
from paired_turns import check_diagonal
from prefix_study import production_windows
from score_final import band,phase_masks,table
sys.path.append(str(ROOT/"tests/fusion13_pilot"))
from score_pilot import channel,policy_data

LEADS=("lead00","lead06","lead12","lead20")
EXPERTS=("fixed","mhe","rl","error")
ARMS=EXPERTS+LEADS
PHASES=("switch","switch_in","switch_out","arc","turn","exit")
CN={"fixed":"Fixed-MPC","mhe":"MHE-MPC","rl":"独立 RL","error":"三拍误差加权",
    "lead00":"到入口交接","lead06":"提前 0.6 s","lead12":"提前 1.2 s","lead20":"提前 2.0 s","replay":"误差加权同状态复跑"}
PN={"switch":"四次换向","switch_in":"进入长圆弧的两次换向","switch_out":"离开长圆弧的两次换向",
    "arc":"两段长圆弧","turn":"两个完整掉头","exit":"出弯后 6 s"}

def series(folder,file="series"):
    return np.genfromtxt(folder/(file+".csv"),delimiter=",",names=True,ndmin=1)

def crossing(s,x,station):
    idx=np.flatnonzero(s>=station)
    if not len(idx) or idx[0]==0:return None
    i=idx[0]
    return float(np.interp(station,s[i-1:i+1],x[i-1:i+1]))

def turn_data(scene,arm,turn,trace,sg):
    t=trace["t_s"];s=trace["s_truth_m"];ey=100*trace["ey_truth_m"];k=(turn-1)*8
    def inside(a,b):return (s>=sg[k+a,0])&(s<sg[k+b,0])
    first=inside(3,4);second=inside(5,6);middle=inside(4,5);whole=inside(1,8)
    mask=dict(switch_in=first,switch_out=second,switch=first|second,arc=middle,turn=whole)
    ends=dict(switch_in=4,switch_out=6,switch=6,arc=5,turn=8)
    xl=np.flatnonzero(s>=sg[k+8,0]);exitmask=np.zeros(len(s),bool)
    if len(xl):exitmask[xl[0]:xl[0]+30]=True
    if turn==1:exitmask &= s<sg[9,0]-1e-10
    mask["exit"]=exitmask
    record=dict(id=scene["id"],arm=arm,turn=turn)
    record["entry_lateral_cm"]=crossing(s,ey,sg[k+4,0])
    record["entry_heading_deg"]=crossing(s,np.rad2deg(trace["epsi_truth_rad"]),sg[k+4,0])
    record["entry_time_s"]=crossing(s,t,sg[k+4,0])
    record["end_arc_s"]=crossing(s,t,sg[k+5,0])
    for phase,m in mask.items():
        complete=(int(m.sum())==30) if phase=="exit" else (m.any() and np.any(s>=sg[k+ends[phase],0]))
        record[phase+"_n"]=int(m.sum()) if complete else 0
        if not complete:continue
        ss=float(np.dot(ey[m],ey[m]));record[phase+"_sse"]=ss
        record[phase+"_cm"]=float(np.sqrt(ss/m.sum()))
        record[phase+"_peak_cm"]=float(max(abs(ey[m])))
        if phase=="exit":
            first,retained,reexited=band(ey[m])
            record.update(first_band_s=first,retained_s=retained,reexited=reexited)
    return record

def verify_branch(folder,donor,common,checkpoint,angles):
    case=read(folder/"result.json");req=read(folder/"request.json");a=case["arm"]
    assert case["id"]==common["scene"]["id"] and case["study_hash"]==hashfile(OUT/"protocol.json")
    assert req["transport"]=="uninterrupted prefix" and req["checkpoint_s"]==common["checkpoint_s"]
    if a!="replay":assert req["operating_point_sha256"]==checkpoint
    tr=series(folder);z=series(folder,"authority")
    dtrace,dz,droot=donor;t=tr["t_s"];first_tick=round(t[0]/.2)
    assert np.max(abs(tr["t_s"]-z["time_s"]))<1e-9
    expected_prev=np.r_[dtrace["delta_cmd_rad"][first_tick-1],tr["delta_cmd_rad"][:-1]]
    assert np.max(abs(z["previous_rad"]-expected_prev))<2e-8
    with h5py.File(folder/"run.mat") as f:
        sensor=channel(f,"sensor",t);diag=channel(f,"controller",t)
        phys=channel(f,"truth",t);est=channel(f,"mhe/estimate",t)
        env=channel(f,"environment",t);actual=channel(f,"applied",t)[:,0]
        assert f["r/meta/truth_isolation_wiring_verified"][()].item()
        assert not f["r/meta/controller_summary/runtime_truth_reads_allowed"][()].item()
        inp=f["decl/longitudinal_force"][()];assert np.max(abs(np.interp(t,inp[0],inp[1])-env[:,1]))<1e-6
        assert max(abs(env[:,0]-2))<1e-9 and max(abs(env[:,2]))<1e-9
        path=f["r/path"];along=path["samples/s"][()].ravel();kappa=path["samples/kappa"][()].ravel()
        total=path["totalLength"][()].item()
        first_state=phys[0,[0,1,2,3,4,5,8,9,10,11,12,13,14,15,6,7,33,34]]
        first_hidden=np.r_[first_state,sensor[0],est[0],expected_prev[0],diag[0,0:4],z["rl_rad"][0],z["mpc_feasible_rad"][0]]
    with h5py.File(droot/"run.mat") as f:
        last=channel(f,"sensor",np.array([t[0]-.2]))[0,7]
        donor_diag=channel(f,"controller",dtrace["t_s"][max(0,first_tick-3):first_tick])
    scales,weights=policy_data()
    station=np.clip(diag[:,2,None]+np.maximum(0,sensor[:,4,None])*.2*np.arange(1,14),0,total)
    preview=np.interp(station,along,kappa);preview[station>=total]=0.
    rate=np.diff(sensor[:,7],prepend=last)/.2
    obs=np.column_stack([diag[:,0]/scales["ey_m"],diag[:,1]/scales["epsi_rad"],sensor[:,4]/scales["vx_m_s"],
        sensor[:,5]/scales["vy_m_s"],sensor[:,6]/scales["yaw_rate_rad_s"],sensor[:,7]/scales["delta_rad"],
        diag[:,3]/scales["kappa_m_inv"],expected_prev/np.deg2rad(32),rate/np.deg2rad(16),preview/scales["kappa_m_inv"]])
    valid=z["rl_valid"]>.5; mask=np.column_stack([z[f"obs{i:02d}"] for i in range(1,23)])
    obs_error=float(np.max(abs(obs[valid]-mask[valid])))
    assert obs_error<1e-6,(folder,obs_error)
    def actor(o):
        h=np.maximum(0,o@weights["w1"].T+weights["b1"])
        h=np.maximum(0,h@weights["w2"].T+weights["b2"])
        return np.tanh(h@weights["w3"].ravel()+weights["b3"].item())
    sign=-np.ones(22);sign[2]=1.
    action=(actor(obs[valid])-actor(obs[valid]*sign))/2
    action_error=float(max(abs(action-z["policy_action"][valid])))
    assert action_error<2e-6
    assert np.max(abs(np.clip(expected_prev[valid]+np.deg2rad(3.2)*action,-np.deg2rad(32),np.deg2rad(32))-z["rl_rad"][valid]))<2e-7
    ready=(sensor[:,0]>.5)&(est[:,1]>.5)&(est[:,13]>.5)&valid&(diag[:,4]>.5)&(diag[:,6]==1)&(diag[:,9]<.5)&(diag[:,29]==0)
    assert np.array_equal(ready,z["healthy"]>.5)
    history=[]
    for j,x in enumerate(donor_diag,start=max(0,first_tick-3)):
        if dz["healthy"][j]>.5:history.append(x[0]**2+4*x[1]**2)
        else:history=[]
    original=dz["alpha_target"][first_tick];stage=0;expected=[];max_original=0.
    arc_start,arc_end=angles
    eta=(arc_start-diag[:,2])/np.maximum(.1,sensor[:,4])
    assert np.max(abs(eta-z["estimated_time_to_arc_s"]))<1e-7
    for j in range(len(t)):
        use=original if ready[j] else 0.
        max_original=max(max_original,abs(use-z["error_rule_alpha"][j]))
        if a in LEADS and stage<2 and z["reference_valid"][j]>.5:
            if diag[j,2]>=arc_end:stage=2
            elif stage==0 and eta[j]<=req["lead_s"]+1e-10:stage=1
            if stage<2:use=.8*bool(ready[j] and stage==1)
        assert z["handoff_stage"][j]==stage
        expected.append(use)
        if not ready[j]:
            history=[];original=0.;continue
        history.append(diag[j,0]**2+4*diag[j,1]**2);history=history[-3:]
        if len(history)==3:original=np.clip(original+.05*np.tanh((.5-np.sqrt(np.mean(history)))/2),0,.8)
    alpha_err=float(np.max(abs(np.asarray(expected)-z["alpha"])))
    assert max_original<3e-6 and alpha_err<3e-6,(folder,max_original,alpha_err)
    lo=np.maximum(-np.deg2rad(32),expected_prev-np.deg2rad(3.2));hi=np.minimum(np.deg2rad(32),expected_prev+np.deg2rad(3.2))
    mpc=np.clip(z["mpc_raw_rad"],lo,hi)
    predicted=np.where(z["reference_valid"]>.5,(1-z["alpha"])*mpc+z["alpha"]*z["rl_rad"],np.clip(0,lo,hi))
    cmd_err=float(max(abs(predicted-actual)));assert cmd_err<2e-8
    ey=-(tr["header_x_m"]-tr["ref_x_m"])*np.sin(tr["ref_psi_rad"])+(tr["header_y_m"]-tr["ref_y_m"])*np.cos(tr["ref_psi_rad"])
    assert max(abs(ey-tr["ey_truth_m"]))<1e-7
    latched=np.flatnonzero(z["handoff_stage"]==1);used=np.flatnonzero((z["handoff_stage"]==1)&(z["alpha"]>1e-8))
    effective=np.flatnonzero((z["handoff_stage"]==1)&(abs(z["applied_rad"]-z["mpc_feasible_rad"])>np.deg2rad(.001)))
    audit=dict(id=case["id"],turn=case["turn"],arm=a,reference_operating_point_sha256=checkpoint,
               trial_operating_point_sha256=hashfile(folder/"native_operating_point.mat"),
               native_trajectory_sha256=hashfile(folder/"run.mat"),actions=int(valid.sum()),
               observation_error=obs_error,action_error=action_error,weight_error=alpha_err,original_weight_error=max_original,
               command_error_rad=cmd_err,max_step_deg=case["max_step_deg"],max_wheel_rate_deg_s=case["max_wheel_rate_deg_s"])
    def first(indices):return float(t[indices[0]]) if len(indices) else None
    detail=dict(handoff_tick_s=first(latched),first_RL_command_s=first(used),first_applied_change_s=first(effective),
                fallback_ticks=case["fallback_ticks"],fault_ticks=case["fault_ticks"],termination=case["termination"])
    m=(tr["s_truth_m"]>=arc_start)&(tr["s_truth_m"]<arc_end)
    both=(abs(abs(np.rad2deg(z["mpc_feasible_rad"]))-32)<1e-5)&(abs(np.rad2deg(z["mpc_feasible_rad"]-z["rl_rad"]))<1e-5)
    sq=(100*tr["ey_truth_m"])**2
    detail.update(arc_same_limit_ticks=int(np.sum(m&both)),arc_traversed_ticks=int(m.sum()),
                  arc_same_limit_sse=float(sq[m&both].sum()),arc_traversed_sse=float(sq[m].sum()))
    before=(z["handoff_stage"]==1)&(z["alpha"]>.0)&(diag[:,2]<arc_start)
    dm=np.rad2deg(z["mpc_feasible_rad"]-z["previous_rad"]);dr=np.rad2deg(z["rl_rad"]-z["previous_rad"])
    near_rate=((abs(dm-3.2)<=.01)&(abs(dr-3.2)<=.01))|((abs(dm+3.2)<=.01)&(abs(dr+3.2)<=.01))
    corr=abs(np.rad2deg(actual-z["mpc_feasible_rad"]))
    detail.update(pre_arc_mixed_ticks=int(before.sum()),pre_arc_common_rate_ticks=int(np.sum(before&near_rate)),
                  pre_arc_correction_sum_deg=float(corr[before].sum()),
                  pre_arc_peak_correction_deg=float(corr[before].max()) if before.any() else None)
    return audit,detail,first_hidden

def state_vector(folder):
    with h5py.File(folder/"fork_states.mat") as f:
        def string(ref):return "".join(chr(ch) for ch in f[ref][()].ravel())
        return ([string(r) for r in f["names"][()].ravel()],f["sizes"][()].ravel(),f["values"][()].ravel(),f["time"][()].item())

def verify_prefix(folder,ref,checkpoint_s,reference_states):
    names,sizes,x,when=state_vector(folder)
    rn,rs,rx,rtime=reference_states
    assert names==rn and np.array_equal(sizes,rs) and abs(when-rtime)<1e-10
    assert abs(when-checkpoint_s)<=.011 and np.array_equal(np.isfinite(x),np.isfinite(rx))
    state_diff=float(np.max(abs(x[np.isfinite(x)]-rx[np.isfinite(rx)]),initial=0))
    assert state_diff<1e-8,(folder,"public working-point state",state_diff)
    next_tick=np.ceil(checkpoint_s/.2)*.2
    history_diff=0.;count=0
    select={"truth":list(range(16))+[33,34],"sensor":list(range(12)),"applied":[0],
            "mhe/estimate":None,"mhe/actuator":None,"authority":list(range(40))}
    with h5py.File(folder/"run.mat") as h,h5py.File(ref/"run.mat") as orig:
        for name,cols in select.items():
            def seen(f):
                group=f["r/logs/"+name];tt=group["t"][()].ravel();n=int(np.searchsorted(tt,next_tick-1e-8))
                v=group["values"][:,:n];return tt[:n],v if cols is None else v[cols]
            ts,y=seen(h);rt,ry=seen(orig)
            assert ts.shape==rt.shape and np.max(abs(ts-rt),initial=0)<1e-9 and np.array_equal(np.isfinite(y),np.isfinite(ry)),(folder,name,"prefix times or masks")
            m=np.isfinite(y);history_diff=max(history_diff,float(np.max(np.abs(y[m]-ry[m]),initial=0)));count+=len(ts)
    assert history_diff<1e-8,(folder,"prefix values",history_diff)
    return dict(full_state_elements=len(x),state_blocks=len(names),stored_state_max_difference=state_diff,
                prefix_channel_samples=count,prefix_max_difference=history_diff,recorded_time_s=when)

def load_all():
    plan=read(OUT/"protocol.json");lock=read(OUT/"implementation.json")
    for m in (lock,read(OUT/"prefix_implementation.json")):
        assert all(hashfile(ROOT/k)==h for k,h in m.items())
    rows=[]; audits=[];states=[];native=[];startups=[]
    for c in plan["scenes"]:
        key=c["id"];base=OUT/"runs"/key;sg=np.loadtxt(base/"mhe/segments.csv",delimiter=",")
        for a in EXPERTS:
            folder=base/a;r=read(folder/"result.json");tr=series(folder)
            assert r["id"]==key and r["policy_sha256"]==plan["checkpoint"] and r["study_hash"]==hashfile(OUT/"protocol.json")
            with h5py.File(folder/"run.mat") as hf:
                t=hf["r/logs/truth/t"][()].ravel();actual_speed=hf["r/logs/truth/values"][3,:][t<=r["logical_time_s"]+1e-8]
            native.append(dict(id=key,arm=a,complete=r["complete"],reason=r["termination"],fallback=r["fallback"],
                               faults=r["faults"],violations=sum(r["violations"]),
                               min_speed_m_s=float(actual_speed.min()),max_speed_m_s=float(actual_speed.max())))
            masks,ended=phase_masks(tr["t_s"],tr["s_truth_m"],sg,r["complete"])
            for ph in ("initial","straight"):
                if ended[ph]:startups.append(dict(id=key,arm=a,phase=ph,cm=100*np.sqrt(np.mean(tr["ey_truth_m"][masks[ph]]**2))))
            for k in (1,2):rows.append(turn_data(c,a,k,tr,sg))
        donor=base/"error";prior=(series(donor),series(donor,"authority"),donor)
        for group,common in production_windows(c):
            k=common["turn"];off=8*(k-1);finger=hashfile(Path(common["checkpoint_file"]))
            diagonal=check_diagonal(group,common)
            assert diagonal["passed"] and diagonal["operating_point_sha256"]==finger
            init=[];memory=state_vector(group/"replay")
            for a in ("replay",)+LEADS:
                folder=group/a;tr=series(folder)
                row=turn_data(c,a,k,tr,sg)
                audit,detail,x=verify_branch(folder,prior,common,finger,(sg[4+off,0],sg[5+off,0]))
                audit.update(verify_prefix(folder,group/"replay",common["checkpoint_s"],memory))
                init.append(x);audits.append(audit);row.update(detail)
                for name,field in (("real_lead_s","handoff_tick_s"),("effective_lead_s","first_applied_change_s")):
                    if row["entry_time_s"] is not None and row[field] is not None:row[name]=row["entry_time_s"]-row[field]
                rows.append(row)
            delta=max(float(np.max(abs(x-init[0]))) for x in init)
            assert delta<1e-7,(key,k,delta)
            states.append(dict(id=key,turn=k,checkpoint_s=common["checkpoint_s"],sha256=finger,
                               first_state_sensor_estimate_command_max_diff=delta,
                               diagonal_lateral_cm=100*diagonal["max_differences"]["ey_truth_m"],
                               diagonal_command_deg=np.rad2deg(diagonal["max_differences"]["delta_cmd_rad"])))
    table(OUT/"turn_scores.csv",rows);table(OUT/"branch_audit.csv",audits);table(OUT/"common_states.csv",states)
    table(OUT/"baseline_runs.csv",native);table(OUT/"baseline_straights.csv",startups)
    return plan,rows,audits,states,native

def aggregate(plan,rows):
    idx={(r["id"],r["arm"],r["turn"]):r for r in rows};cases=[c["id"] for c in plan["scenes"]];data={}
    for arm in (*ARMS,"replay"):
        for key in cases:
            rr=[idx.get((key,arm,k)) for k in (1,2)]
            if not all(rr):continue
            v=dict(id=key,arm=arm)
            for ph in PHASES:
                if all(r[ph+"_n"] for r in rr):
                    n=sum(r[ph+"_n"] for r in rr)
                    v[ph]=float(np.sqrt(sum(r[ph+"_sse"] for r in rr)/n))
            if all(r["entry_lateral_cm"] is not None for r in rr):
                v["entry_cm"]=np.mean([abs(r["entry_lateral_cm"]) for r in rr])
            data[key,arm]=v
    table(OUT/"case_scores.csv",data.values())
    groups={"all":cases,"steady":[k for k in cases if k.endswith("steady")],"wave":[k for k in cases if k.endswith("wave")]}
    means=[];pairs=[]
    for gr,ids in groups.items():
        for label,arms in (("all_arms",ARMS),("same_state",("replay",)+LEADS),("frozen",EXPERTS)):
            for ph in (*PHASES,"entry_cm"):
                complete=[i for i in ids if all(ph in data.get((i,a),{}) for a in arms)]
                if complete:
                    means.append(dict(group=gr,comparison=label,phase=ph,n=len(complete),ids=" ".join(complete),
                                      **{a:np.mean([data[i,a][ph] for i in complete]) for a in arms}))
        for a in LEADS:
            for b in ("lead00","replay","mhe","fixed","rl"):
                if a==b:continue
                for ph in (*PHASES,"entry_cm"):
                    ok=[i for i in ids if ph in data.get((i,a),{}) and ph in data.get((i,b),{})]
                    if not ok:continue
                    d=np.array([data[i,a][ph]-data[i,b][ph] for i in ok])
                    pairs.append(dict(group=gr,phase=ph,arm=a,other=b,n=len(ok),delta_cm=d.mean(),
                                      wins=int((d < -1e-4).sum()),ties=int((abs(d)<=1e-4).sum()),
                                      minimum_delta_cm=d.min(),maximum_delta_cm=d.max()))
    table(OUT/"phase_means.csv",means);table(OUT/"paired_effects.csv",pairs)
    return idx,data,means,pairs
