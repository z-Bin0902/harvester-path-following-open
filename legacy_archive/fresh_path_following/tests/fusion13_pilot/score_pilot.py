"""Reconstruct phase scores, candidate observations and steering commands from native logs."""
from functools import lru_cache

import h5py
import numpy as np

from experiment import ARMS, MODES, OLD, OUT, ROOT, hashfile, read, write
from score_final import band, native_error, phase_masks, rmean, series, table
from verify_native_final import frozen_cost

PH = ("initial", "straight", "switch", "middle", "turn", "exit", "switch1", "switch2", "switch3", "switch4")
LABEL = dict(fixed="Fixed-MPC", mhe="MHE-MPC", rl="独立 RL", error="误差加权", half="固定各半", preview="预瞄加权")
PHNAME = dict(initial="上线", straight="稳定直线", switch="四次换向", middle="中间长圆弧",
              turn="完整转弯", exit="出弯后 6 s")


def groups(scenes):
    return {
        "all":[c["id"] for c in scenes],
        "low":[c["id"] for c in scenes if c["path"]=="compound_omega" and c["speed_mps"]<=1.25],
        "high":[c["id"] for c in scenes if c["id"].endswith(("V20","V20wave"))],
        "constant":[c["id"] for c in scenes if c["id"].endswith("V20")],
        "wave":[c["id"] for c in scenes if c["id"].endswith("wave")],
        "steer":[c["id"] for c in scenes if c["id"].endswith("steer")],
        "quarter":[c["id"] for c in scenes if c["id"].startswith("Q_")],
    }


@lru_cache(maxsize=1)
def policy_data():
    release=read(ROOT/"models/final_rl_controller.json")
    for item in [release["policy"],release["actor_weights"],*release["runtime"]]:
        assert hashfile(ROOT/item["file"])==item["sha256"]
    with h5py.File(ROOT/release["policy"]["file"]) as h:
        scal={k:v[()].item() for k,v in h["policy/cfg/scale"].items()}
    weights={k:np.asarray(v,dtype=float) for k,v in read(ROOT/release["actor_weights"]["file"]).items()}
    return scal,weights


def channel(h,name,t):
    data=h["r/logs/"+name]
    time=data["t"][()].ravel()
    # Simulink may log a repeated output at the final instant.
    idx=np.searchsorted(time,t+1e-9,side="right")-1
    assert np.all(idx>=0) and np.max(np.abs(time[idx]-t))<1e-8
    return data["values"][()].T[idx]


def replay_authority(h,folder,sg,t,cmd):
    csv=np.genfromtxt(folder/"authority.csv",names=True,delimiter=",",ndmin=1)
    z=channel(h,"authority",t)
    assert np.array_equal(t,csv["time_s"]) or np.max(np.abs(t-csv["time_s"]))<1e-9
    assert np.allclose(z,np.column_stack([csv[k] for k in csv.dtype.names[1:]]),atol=1e-12,rtol=1e-12,equal_nan=True)
    previous=np.r_[0.,cmd[:-1]]; assert np.max(abs(previous-z[:,0]))<1e-11
    assert np.max(abs(cmd-z[:,4]))<1e-11
    sens=channel(h,"sensor",t); diag=channel(h,"controller",t)
    scales,w=policy_data()
    rate=np.diff(sens[:,7],prepend=sens[0,7])/.2
    rate[~np.r_[False,sens[:-1,0]>.5]]=0.
    s=h["r/path"]
    station=np.clip(diag[:,2,None]+np.maximum(0,sens[:,4,None])*np.arange(1,14)*.2,0,s["totalLength"][()].item())
    if "samples" in s:
        arc=s["samples/s"][()].ravel(); k=s["samples/kappa"][()].ravel()
        preview=np.interp(station,arc,k)
    else:
        preview=sg[np.clip(np.searchsorted(sg[:,0],station,side="right")-1,0,len(sg)-1),2]
    preview[station>=s["totalLength"][()].item()]=0.
    obs=np.column_stack((diag[:,0]/scales["ey_m"],diag[:,1]/scales["epsi_rad"],
                         sens[:,4]/scales["vx_m_s"],sens[:,5]/scales["vy_m_s"],sens[:,6]/scales["yaw_rate_rad_s"],
                         sens[:,7]/scales["delta_rad"],diag[:,3]/scales["kappa_m_inv"],previous/np.deg2rad(32),
                         rate/np.deg2rad(16),preview/scales["kappa_m_inv"]))
    enabled=sens[:,0]>.5; obs[~enabled]=0.
    valid=z[:,10]>.5
    obs_error=float(np.max(np.abs(obs[valid]-z[valid,18:])))
    assert obs_error<1e-8, (folder,obs_error)
    def branch(x):
        hidden=np.maximum(x@w["w1"].T+w["b1"],0)
        hidden=np.maximum(hidden@w["w2"].T+w["b2"],0)
        return np.tanh(hidden@w["w3"].reshape(-1)+w["b3"].item())
    sign=-np.ones(22);sign[2]=1
    action=(branch(obs[valid])-branch(obs[valid]*sign))/2
    act_error=float(np.max(np.abs(action-z[valid,11])))
    assert act_error<2e-6
    rl=np.clip(previous[valid]+action*np.deg2rad(3.2),-np.deg2rad(32),np.deg2rad(32))
    assert np.max(np.abs(rl-z[valid,3]))<2e-7
    mode=read(folder/"result.json")["arm"]
    healthy=z[:,9]>.5; limit=read(OUT/"protocol.json"); a=z[:,6]
    if mode=="error":
        box=[]; old=limit["old_error"]; cur=old["initial"]; expected=[]
        for i in range(len(t)):
            expected.append(cur if healthy[i] else 0.)
            if not healthy[i]:
                box=[];cur=0.;continue
            box.append(diag[i,0]**2+4*diag[i,1]**2); box=box[-3:]
            if len(box)==3:
                cur=np.clip(cur+.1*(1/(1+np.exp(-(old["threshold"]-np.sqrt(np.mean(box)))))-.5),0.,old["cap"])
    elif mode=="half":
        expected=.5*healthy
    elif mode=="preview":
        conf=limit["preview"]
        curve=np.column_stack((obs[:,6],obs[:,9:])); peak=np.max(abs(curve),axis=1)
        fraction=np.maximum(0,np.min(np.sign(curve[:,0,None])*curve,axis=1))/np.maximum(peak,1e-12)
        speed=np.clip((sens[:,4]-conf["speed_low_mps"])/(conf["speed_high_mps"]-conf["speed_low_mps"]),0,1)
        target=conf["max_alpha"]*speed*fraction
        expected=[];cur=0
        for i,wanted in enumerate(target):
            cur=min(wanted,cur+conf["max_alpha"]/conf["preview_samples"]) if healthy[i] else 0.
            expected.append(cur)
    else:
        expected=np.full(len(t),mode=="one")
    alpha_error=float(np.max(np.abs(a-expected)))
    assert alpha_error<1e-8,(folder,alpha_error)
    gate=channel(h,"mhe/estimate",t)
    intended=(enabled & (diag[:,4]>.5) & valid & (gate[:,1]>.5) & (gate[:,13]>.5) &
              (diag[:,6]==1) & (diag[:,9]<.5) & (diag[:,29]==0))
    assert np.array_equal(healthy,intended)
    lower=np.maximum(-np.deg2rad(32),previous-np.deg2rad(3.2))
    upper=np.minimum(np.deg2rad(32),previous+np.deg2rad(3.2))
    bounded=np.clip(z[:,1],lower,upper)
    assert np.max(abs(bounded-z[:,2]))<2e-12
    if mode=="one":
        reconstructed=z[:,3]
    elif mode=="zero":
        reconstructed=z[:,1]
    else:
        reconstructed=np.where(z[:,13]>.5,(1-a)*bounded+a*z[:,3],np.clip(0.,lower,upper))
    actual=channel(h,"applied",t)[:,0]
    discrepancy=float(np.max(abs(reconstructed-actual)))
    assert discrepancy<2e-11 and np.max(abs(actual-cmd))<1e-11
    return z,dict(action_count=int(valid.sum()),max_observation_error=obs_error,max_action_error=act_error,
                  max_alpha_error=alpha_error,max_applied_error_rad=discrepancy)


def measure(c,arm,folder):
    result=read(folder/"result.json"); manifest=read(folder/"request.json")
    assert result["study_hash"]==hashfile(OUT/"protocol.json") and manifest["scene"]==c and result["arm"]==arm
    assert result["policy_sha256"]==read(OUT/"protocol.json")["checkpoint"]
    native=folder/"run.mat"; combo=arm in MODES or arm in ("zero","one")
    row=dict(id=c["id"],arm=arm,complete=result["complete"],known=result["known"],clean=result["safe"],
             reason=result["termination"],native_sha256=hashfile(native),faults=result.get("faults"),
             fallback=result.get("fallback"),violations=sum(result.get("violations",[])))
    if not result["known"]:
        cause,msg,time=native_error(folder,result)
        row.update(reason=cause,detail=msg,reported_time_s=time,violations=None)
        return row,{},[]
    tr=series(folder);t=tr["t_s"];s=tr["s_truth_m"];cmd=tr["delta_cmd_rad"]
    err=100*tr["ey_truth_m"];sg=np.loadtxt(folder/"segments.csv",delimiter=",",ndmin=2)
    assert np.max(np.abs(t-.2*np.arange(len(t))))<1e-8 and abs(err[0]-100*c["ey_m"])<1e-7
    with h5py.File(native) as h:
        env=h["r/logs/environment"]; te=env["t"][()].ravel(); e=env["values"][()]
        inp=h["decl/longitudinal_force"][()]
        assert np.max(abs(e[1]-np.interp(te,inp[0],inp[1])))<1e-6
        assert np.max(abs(e[0]-c["speed_mps"]))<1e-9 and np.max(abs(e[2]))<1e-8
        truth=h["r/logs/truth/values"][()];time=h["r/logs/truth/t"][()].ravel()
        assert np.max(abs(truth[42]-c["payload"]))<1e-7
        idx=[0,1,2,3,4,5,8,9,10,11,12,13,14,15,6,7,33,34]
        row["initial_state"]=truth[idx,0].tolist()
        psi=np.interp(t,time,np.unwrap(truth[2]));lever=h["r/refCfg/controlPointX"][()].item()-np.interp(t,time,truth[39])
        x=np.interp(t,time,truth[0])+lever*np.cos(psi); y=np.interp(t,time,truth[1])+lever*np.sin(psi)
        derived=-(x-tr["ref_x_m"])*np.sin(tr["ref_psi_rad"])+(y-tr["ref_y_m"])*np.cos(tr["ref_psi_rad"])
        row["header_error_m"]=float(np.max(abs(derived-tr["ey_truth_m"])))
        assert row["header_error_m"]<1e-7
        row["speed_min"]=float(truth[3].min());row["speed_max"]=float(truth[3].max())
        wheel=np.rad2deg(truth[6,time<=t[-1]+1e-8]);wrate=np.rad2deg(truth[7,time<=t[-1]+1e-8])
        row.update(wheel_peak_deg=float(np.max(abs(wheel))),wheel_rate_deg_s=float(np.max(abs(wrate))),
                   command_peak_deg=float(np.max(abs(np.rad2deg(cmd)))),
                   command_rate_deg_s=float(np.max(abs(np.rad2deg(np.diff(cmd,prepend=0)/.2)))))
        assert h["r/meta/truth_isolation_wiring_verified"][()].item()
        if combo or arm in ("mhe","fixed"):
            baseline="mhe" if combo else arm
            _,weights=frozen_cost(baseline,c["speed_mps"]<=1.25,0)
            actual=h["r/meta/controller_summary"]
            assert all(actual["weights/"+k][()].item()==v for k,v in weights.items())
            assert not actual["runtime_truth_reads_allowed"][()].item()
        if combo:
            z,audit=replay_authority(h,folder,sg,t,cmd);row.update(audit)
            row["max_mpc_projection_deg"]=np.rad2deg(np.max(abs(z[:,12]))).item()
    masks,ended=phase_masks(t,s,sg,result["complete"]);phases={};exits=[]
    segment_end=sg[-1,0]+sg[-1,1]
    row["last_station_m"]=float(s[-1]);row["last_time_s"]=float(t[-1])
    row["coverage_pct"]=float(np.clip(100*(s[-1]-c["s0"])/(segment_end-c["s0"]),0,100))
    ordered=("initial","switch1","switch2","switch3","switch4","middle","turn","exit","straight")
    row["last_phase"]=next((k for k in ordered if masks[k][-1]),"outside")
    if combo:
        row["alpha_max"]=float(z[:,6].max());row["active_ticks"]=int((z[:,6]>1e-8).sum())
        row["action_ticks"]=len(t)
    for name in PH:
        if not ended[name]:
            continue
        mask=masks[name]
        m=dict(n=int(mask.sum()),cm=rmean(err[mask]),peak_cm=float(np.max(abs(err[mask]))))
        if combo:
            corr=np.abs(np.rad2deg(z[:,4]-z[:,2]))
            m.update(alpha=float(z[mask,6].mean()),active_pct=float(100*(z[mask,6]>1e-8).mean()),
                     correction_deg=float(corr[mask].mean()),max_correction_deg=float(corr[mask].max()))
            mpc=np.rad2deg(z[:,2]);rl=np.rad2deg(z[:,3])
            # Equal full-angle requests cannot be separated by changing the convex weight.
            tol=1e-5
            full=((abs(mpc-32)<=tol)&(abs(rl-32)<=tol))|((abs(mpc+32)<=tol)&(abs(rl+32)<=tol))
            m["same_angle_bound_ticks"]=int(np.sum(full&mask))
            m["squared_error_cm2"]=float(np.sum(err[mask]**2))
            m["same_angle_bound_squared_cm2"]=float(np.sum(err[full&mask]**2))
        phases[name]=m
    for num in (1,2):
        if ended["exit"+str(num)]:
            first,kept,left=band(err[masks["exit"+str(num)]])
            exits.append(dict(id=c["id"],arm=arm,number=num,first=first,retained=kept,reexited=left))
    return row,phases,exits


def arc_entries(ids):
    records=[]
    for key in ids:
        for arm in ARMS:
            folder=OUT/"runs"/key/arm
            if not (folder/"series.csv").is_file():continue
            tr=series(folder);s=tr["s_truth_m"];sg=np.loadtxt(folder/"segments.csv",delimiter=",",ndmin=2)
            for turn,segment in enumerate((4,12),1):
                for label,fraction in (("entry",0.),("middle",.5),("end",1.)):
                    point=sg[segment,0]+fraction*sg[segment,1]
                    crossing=np.flatnonzero(s>=point)
                    if not len(crossing):continue
                    k=crossing[0];assert k>0 and s[k-1]<point and s[k]>s[k-1]
                    def at_station(x):
                        return float(np.interp(point,s[k-1:k+1],x[k-1:k+1]))
                    records.append(dict(id=key,arm=arm,turn=turn,mark=label,station_m=point,
                                        lateral_cm=100*at_station(tr["ey_truth_m"]),
                                        heading_deg=np.rad2deg(at_station(tr["epsi_truth_rad"])),
                                        command_deg=np.rad2deg(tr["delta_cmd_rad"][k-1])))
    table(OUT/"middle_entry_states.csv",records)
    return records


def summarize():
    p=read(OUT/"protocol.json"); lock=read(OUT/"implementation.json")
    assert all(hashfile(ROOT/f)==h for f,h in lock.items())
    previous={}
    for manifest in (OLD/"protocol.json",OLD/"mirrored_pulse/protocol.json",OLD/"wave_exact/protocol.json"):
        previous.update({c["id"]:c for c in read(manifest)["scenes"]})
    assert len(previous)==708 and all(
        (c["path"],c["geometry"])!=(v["path"],v["geometry"]) for c in p["scenes"] for v in previous.values())
    designs=read(ROOT/"results/rl13_shared_omega_20261130/geometry_cases.json")
    geometry_fields=("radius","length","rowSpacing","transitionLength")
    prior_geometries={tuple(v[k] for k in ("R_m","row_m","spacing_m","transition_m")) for v in designs}
    assert all(tuple(c["geometry"][k] for k in geometry_fields) not in prior_geometries
               for c in p["scenes"] if c["path"]=="compound_omega")
    all_rows=[]; score={}; exits={}; details=[]
    for c in p["scenes"]:
        initial=[]
        for arm in ARMS:
            row,ph,records=measure(c,arm,OUT/"runs"/c["id"]/arm)
            if row["known"]:initial.append(row.pop("initial_state"))
            all_rows.append(row)
            for k,v in ph.items():
                score[c["id"],arm,k]=v
                details.append(dict(id=c["id"],arm=arm,phase=k,**v))
            for e in records:exits[e["id"],arm,e["number"]]=e
        assert initial and all(np.max(abs(np.asarray(x)-initial[0]))<1e-10 for x in initial)
    table(OUT/"runs.csv",all_rows);table(OUT/"phase_scores.csv",details)
    table(OUT/"exit_events.csv",exits.values())
    same=[]
    for c in p["scenes"]:
        key=c["id"]; a=OUT/"runs"/key/"preview"; b=OUT/"runs"/key/"mhe"
        if not (a/"series.csv").exists() or not (b/"series.csv").exists():continue
        x,y=series(a),series(b);n=min(len(x),len(y))
        assert np.max(abs(x["t_s"][:n]-y["t_s"][:n]))<1e-8
        same.append(dict(id=key,same_grid=len(x)==len(y),common_ticks=n,
                         max_common_lateral_diff_cm=float(100*np.max(abs(x["ey_truth_m"][:n]-y["ey_truth_m"][:n]))),
                         max_common_command_diff_deg=float(np.rad2deg(np.max(abs(x["delta_cmd_rad"][:n]-y["delta_cmd_rad"][:n]))))))
    table(OUT/"preview_mhe_traces.csv",same)
    group=groups(p["scenes"]); common=[]; paired=[]; recovery=[]; complete=[]
    for name,ids in group.items():
        windows=[(i,e) for i in ids for e in (1,2) if all((i,a,e) in exits for a in ARMS)]
        for a in ARMS:
            rr=[r for r in all_rows if r["arm"]==a and r["id"] in ids]
            complete.append(dict(group=name,arm=a,n=len(rr),complete=sum(x["complete"] for x in rr),
                                 clean=sum(x["clean"] for x in rr),known=sum(x["known"] for x in rr),
                                 fallback_runs=sum(bool(x["fallback"]) for x in rr),
                                 constraint_runs=sum(bool(x["violations"]) for x in rr)))
            recovery.append(dict(group=name,arm=a,common_exits=len(windows),
                                 retained=sum(exits[i,a,e]["retained"] is not None for i,e in windows)))
        for phase in PH:
            use=[i for i in ids if all((i,a,phase) in score for a in ARMS)]
            if use:
                common.append(dict(group=name,phase=phase,n=len(use),**{
                    a:np.mean([score[i,a,phase]["cm"] for i in use]) for a in ARMS}))
            for a in MODES:
                for b in ("fixed","mhe","rl","half","error"):
                    if a==b:continue
                    use2=[i for i in ids if (i,a,phase) in score and (i,b,phase) in score]
                    if not use2:continue
                    first=np.array([score[i,a,phase]["cm"] for i in use2])
                    other=np.array([score[i,b,phase]["cm"] for i in use2])
                    paired.append(dict(group=name,phase=phase,arm=a,baseline=b,n=len(use2),
                                       candidate_cm=first.mean(),baseline_cm=other.mean(),delta_cm=(first-other).mean(),
                                       wins=int((first<other-1e-6).sum()),ties=int((abs(first-other)<=1e-6).sum())))
    for f,rows in [("phase_means",common),("paired",paired),("completion",complete),("recovery",recovery)]:
        table(OUT/(f+".csv"),rows)
    vals=[r for r in all_rows if "action_count" in r]
    assert len({r["native_sha256"] for r in all_rows})==len(all_rows)==84
    write(OUT/"verification.json",dict(cases=len(p["scenes"]),runs=len(all_rows),usable=sum(r["known"] for r in all_rows),
          previous_cases_checked=len(previous),previous_policy_geometries_checked=len(designs),
          phase_scores=len(details),same_initial_states=True,implementation_sha256=hashfile(OUT/"implementation.json"),
          verified_actions=sum(r["action_count"] for r in vals),
          max_action_error=max(r["max_action_error"] for r in vals),max_observation_error=max(r["max_observation_error"] for r in vals),
          max_alpha_error=max(r["max_alpha_error"] for r in vals),
          max_applied_error_rad=max(r["max_applied_error_rad"] for r in vals),
          max_header_reconstruction_m=max(r.get("header_error_m",0) for r in all_rows)))
    return all_rows,score,exits,common,paired,complete,recovery


if __name__=="__main__":
    summarize()
