"""Score full phase windows, preserve every failure, and independently verify plant/actor signals."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
from pathlib import Path

import numpy as np

from mismatch_launch import ARMS, BASE, LEVELS, OUT, folder, historical, read, register, save, sha
from score import LIB, rms, series, write_table
from confirm_score import actor_check, metrics

PHASES=("initial","straight","arc","exit")
EXTRAS=("front60","last30")
ORDER=(*PHASES,*EXTRAS)


def tables(path):
    with path.open() as f:return list(csv.DictReader(f))


def numeric_log(path,keys):
    return {k:np.asarray(v) for k,v in LIB["read_mat_matrices"](path,keys).items()}


def verify_actuator(tt,truth,tend):
    use=tt<=tend+1e-8
    t=tt[use]; wheel=truth[6,use];rate=truth[7,use];hyst=truth[33,use]
    # Estimate the linear dynamics during the first excitation, before any angle/rate
    # limit can affect the response. Logged seconds after a limit transition can
    # include solver interpolation through the projected nonlinear regime.
    limit_approach=np.flatnonzero((abs(rate)>=np.deg2rad(12))|(abs(wheel)>=np.deg2rad(28)))
    if len(limit_approach):
        t,wheel,rate,hyst=(v[:limit_approach[0]] for v in (t,wheel,rate,hyst))
    if len(t)<4:
        return None,None
    dt=np.diff(t);mid=lambda v:(v[:-1]+v[1:])*.5
    mask=(dt>1e-4)&(abs(mid(wheel))<np.deg2rad(32))&(abs(mid(rate))<np.deg2rad(15))
    a=np.column_stack([mid(hyst-wheel),-mid(rate)])[mask]
    y=np.diff(rate)[mask]/dt[mask];w=np.sqrt(dt[mask])
    c,_,rank,_=np.linalg.lstsq(a*w[:,None],y*w,rcond=None)
    if rank<2 or c[0]<=0:return None,None
    wn=np.sqrt(c[0])
    return float(wn),float(c[1]/(2*wn))


def phase_windows(c,t,st,k,complete):
    lead=c["lead_in_m"];rad=c["R_m"];angle=np.rad2deg((st-lead)/rad)
    curved=abs(k)>1e-9;sel=np.flatnonzero(curved);post=st>=lead+rad*np.pi/2
    assert np.all(np.diff(st)>=-1e-8) and np.all(np.diff(sel)==1)
    # A reference-invalid stop can occur within a phase. Its partial RMS is never treated as a complete phase.
    exit_window=np.zeros(len(t),dtype=bool)
    if np.any(post) and len(sel):
        last=sel[-1];exit_window=(t>t[last]+1e-8)&(t<=t[last]+6+1e-8)&(~curved)
    early=t<6
    masks=dict(initial=early,arc=curved,exit=exit_window,straight=~(early|curved|exit_window),
               front60=curved&(angle<60),last30=curved&(angle>=60))
    assert not np.any(early & (curved|exit_window))
    entire=dict(initial=int(early.sum())==30,straight=complete,arc=bool(len(sel) and post.any()),
                exit=int(exit_window.sum())==30,front60=bool(len(sel) and np.any(angle>=60)),last30=bool(len(sel) and post.any()))
    return masks,entire


def audit_one(c,arm,lvl,plan,nets,archive):
    f=folder(c,arm,lvl);s=read(f/"result.json");d=read(f/"declaration.json")
    existing=lvl=="k0" and historical(c,arm) is not None
    payload,rho,wn,zeta=LEVELS[lvl]
    assert d["random_seed"]==c["seed"] and d["arc_angle_deg"]==90 and d["sensor_profile_id"]=="SENS-IDEAL-SYNC"
    assert d["initial_errors"]["s"]==2 and d["initial_errors"]["ey"]==c["ey_m"] and abs(np.rad2deg(d["initial_errors"]["ePsi"])-c["heading_deg"])<1e-9
    assert d["radius_m"]==c["R_m"] and d["speed_mps"]==c["speed_mps"] and d["payload_kg"]==payload and d["rhoCalpha"]==rho
    assert d["arm"]==arm and (existing or d["condition"]==lvl) and d["force_n"]==0
    assert all(v==0 for v in d["forcing"]["lateral_force_n"])
    term=s.get("native_termination",s.get("actual_termination",s.get("termination")))
    complete=bool(s["path_completed"] and s["execution_status"]=="COMPLETED" and term=="PATH_END_REACHED")
    row=dict(case_id=c["case_id"],pair_number=c["pair_number"],side=c["side"],speed_mps=c["speed_mps"],R_m=c["R_m"],posture=c["posture"],
             arm=arm,level=lvl,completed=complete,termination=term,execution_status=s["execution_status"],
             operational_pass=bool(s.get("operational_pass",False)),completion_percent=s.get("completion_percent",0),
             **{k:s.get(k) for k in LIB["COUNTS"]},source=str(f))
    if not (f/"series.csv").is_file():
        return row
    assert s["truth_isolation_verified"] and s["controller"]==({"fixed":"A","mhe":"D"}.get(arm,"RL"))
    if not existing:
        assert s["binding_verified"] and s["physical_wn"]==wn and s["physical_zeta"]==zeta
        if arm in ("fixed","mhe"):
            assert s["prior"]["nominal_mass_kg"]==7800 and np.allclose(s["prior"]["actuator"][:2],[2.217,.565],atol=1e-12)
            row["prior_steer_wn"],row["prior_steer_zeta"]=s["prior"]["actuator"][:2]
        row["mhe_enabled"]=s["mhe"]["enabled"]
    assert s["mhe"]["enabled"]==(arm=="mhe")
    tr=series(f);t=tr["t_s"];st=tr["s_truth_m"];cmd=tr["delta_cmd_rad"];k=tr["kappa_per_m"]
    assert np.allclose(t,np.arange(len(t))*.2,atol=1e-8,rtol=0)
    keys=["/r/logs/"+n+"/"+leaf for n in ("truth","controller","environment") for leaf in ("t","values")]
    if arm not in ("fixed","mhe"):
        keys += ["/r/logs/"+n+"/"+leaf for n in ("sensor","policy_trace") for leaf in ("t","values")]
    if arm=="mhe":
        keys+=["/r/logs/mhe/actuator/t","/r/logs/mhe/actuator/values"]
    limkeys=["uMax","rateMax","deltaPhysicalMax","physicalRateMax"]
    keys+=["/r/analysis_meta/"+n for n in limkeys]+["/r/meta/plant_summary/calpha0_n_per_rad","/r/meta/truth_isolation_wiring_verified"]
    ds=numeric_log(f/"run.mat",keys)
    tt=ds["/r/logs/truth/t"].ravel();truth=ds["/r/logs/truth/values"];diag=ds["/r/logs/controller/values"];tc=ds["/r/logs/controller/t"].ravel()
    assert ds["/r/meta/truth_isolation_wiring_verified"].item()==1
    assert np.max(abs(ds["/r/logs/environment/values"]-np.array([c["speed_mps"],0,0,0,0,1,.64,.64])[:,None]))<1e-9
    assert np.all(truth[37]==7800+payload) and np.all(truth[42]==payload)
    assert np.max(np.diff(tt))<=.01000001 and np.allclose(t,tc[:len(t)],rtol=0,atol=1e-8)
    assert np.max(abs(diag[12,:len(t)]-cmd))<1e-8
    sg=1 if c["side"]=="L" else -1
    lead,rad=c["lead_in_m"],c["R_m"];end=lead+np.pi*rad/2;length=end+c["lead_out_m"]
    def curvature(station):
        return np.where((station>=lead)&(station<end),sg/rad,0.)
    theta=np.clip((st-lead)/rad,0,np.pi/2);yaw=sg*theta
    rx=np.minimum(st,lead)+rad*np.sin(theta);ry=sg*(rad*(1-np.cos(theta))+np.maximum(st-end,0))
    assert max(np.max(abs(v-tr[n])) for n,v in [("ref_x_m",rx),("ref_y_m",ry),("ref_psi_rad",yaw),("kappa_per_m",curvature(st))])<1e-8
    psi=np.interp(t,tt,np.unwrap(truth[2])); lever=s["control_point_x_m"]-np.interp(t,tt,truth[39])
    hx=np.interp(t,tt,truth[0])+lever*np.cos(psi);hy=np.interp(t,tt,truth[1])+lever*np.sin(psi)
    err=-(hx-rx)*np.sin(yaw)+(hy-ry)*np.cos(yaw)
    row["rebuild_m"]=float(np.max(abs(err-tr["ey_truth_m"])))
    assert row["rebuild_m"]<1e-8 and abs(err[0]-c["ey_m"])<1e-8
    masks,full=phase_windows(c,t,st,k,complete)
    for name,sel in masks.items():
        row[name+"_cm"]=rms(100*err[sel]) if full[name] and sel.any() else None
        row[name+"_ticks"]=int(sel.sum())
    if full["initial"]:
        window=masks["initial"]
        measured_wheel=np.interp(t[window],tt,truth[6])
        row["initial_cmd_wheel_gap_rms_deg"]=rms(np.rad2deg(cmd[window]-measured_wheel))
    if s["mhe"]["enabled"]:
        row["mhe_attempt_count"]=s["mhe"]["attempt_count"]
        row["mhe_usable_count"]=s["mhe"]["usable_count"]
        assert d["shadow"]["actuator_identification"] and d["shadow"]["mpc_actuator_source"]=="mhe"
        tt_est=ds["/r/logs/mhe/actuator/t"].ravel()
        est=ds["/r/logs/mhe/actuator/values"]
        valid=(tt_est<=t[-1]+1e-8)&(est[1]>.5)
        assert np.all(est[0]==4201) and np.allclose(est[2:4,0],[2.217,.565],rtol=0,atol=1e-12)
        if valid.any():
            row["estimator_first_valid_s"]=float(tt_est[valid][0])
            row["estimated_final_wn"]=float(est[2,valid][-1])
            row["estimated_final_zeta"]=float(est[3,valid][-1])
            row["actuator_updates"]=int(est[9,valid][-1])
    row.update(peak_to_stop_cm=float(np.max(abs(err))*100),last_ey_cm=float(err[-1]*100),stop_time_s=float(t[-1]),last_station_m=float(st[-1]))
    row["terminal_reference_valid"]=bool(diag[4,len(t)-1]>.5)
    row["terminal_phase"]="initial" if t[-1]<6 else "arc" if abs(k[-1])>1e-9 else "exit" if masks["exit"][-1] else "straight"
    limits=np.array([ds["/r/analysis_meta/"+a].item() for a in limkeys]);assert np.allclose(np.rad2deg(limits),[32,16,33,16],atol=1e-8,rtol=0)
    it=tt<=t[-1]+1e-8;enabled=(tc<=t[-1]+1e-8)&(diag[10]>.5)
    signals=[cmd,np.diff(cmd,prepend=0)/.2,truth[6,it],truth[7,it]]
    counts=[int(np.sum(abs(v)>cap+1e-9)) for v,cap in zip(signals,limits)]
    assert counts==[s[k] for k in LIB["COUNTS"][2:]],(f,counts,[s[k] for k in LIB["COUNTS"][2:]])
    row["max_cmd_rate_deg_s"]=float(np.rad2deg(np.max(abs(signals[1]))))
    if counts[1]:
        offending=np.flatnonzero(abs(signals[1])>limits[1]+1e-9)
        row["invalid_terminal_rate_ticks"]=int(np.sum((offending==len(t)-1)&(diag[4,offending]<.5)))
        row["last_cmd_deg"]=float(np.rad2deg(cmd[-1]))
        row["previous_cmd_deg"]=float(np.rad2deg(cmd[-2]))
    for j,kc in [(9,"fault_count"),(29,"fallback_count")]:
        assert len(np.unique(tc[enabled&(diag[j]>.5)]))==s[kc],(f,kc)
    if arm in nets:
        # The reference-invalid terminal tick can contain the prescribed hold action. Audit valid policy decisions only.
        bad=np.flatnonzero((diag[4,:len(t)]<.5)|(diag[10,:len(t)]<.5)|(diag[9,:len(t)]>.5))
        n=int(bad[0]) if len(bad) else len(t)
        assert n>0
        _,_,dis=actor_check({"arm":"raw3" if arm=="m_s04" else "dense13"},ds,t[:n],cmd[:n],diag[:,:n],curvature,length,nets[arm])
        row["replay_error_deg"]=dis;row["verified_policy_ticks"]=n
    w,z=verify_actuator(tt,truth,t[-1]);row["fitted_wn"]=w;row["fitted_zeta"]=z
    assert w is not None and abs(w-wn)<.02 and abs(z-zeta)<.01,(f,w,z,wn,zeta)
    ca=ds["/r/meta/plant_summary/calpha0_n_per_rad"].ravel()
    row["calpha_front"]=float(ca[0]);row["calpha_rear"]=float(ca[2])
    assert len(ca)==4 and np.isclose(ca[0],ca[1]) and np.isclose(ca[2],ca[3])
    row["mass_kg"]=float(truth[37,0]);row["lr_m"]=float(truth[39,0])
    row["initial_state_sha256"]=hashlib.sha256(truth[[0,1,2,3,4,5,8,9,10,11,12,13,14,15,6,7,33,34],0].astype("<f8").tobytes()).hexdigest()
    if existing:
        previous=archive[c["case_id"],arm]
        assert sha(f/"run.mat")==previous["native_sha256"]
        assert max(abs(row[k+"_cm"]-float(previous[k+"_cm"])) for k in PHASES)<1e-8
    return row


def summarize(pairs):
    if not pairs:return dict(n=0)
    ref=np.array([a for a,b in pairs]);after=np.array([b for a,b in pairs]);diff=after-ref
    return dict(n=len(pairs),reference_cm=float(ref.mean()),tested_cm=float(after.mean()),change_cm=float(diff.mean()),
                change_pct=float(100*diff.mean()/ref.mean()), lower=int(np.sum(diff<0)),higher=int(np.sum(diff>0)))


def compare_completions(plan, by):
    matches=[]
    goals=[]
    mirrors=[]
    scene_pair=defaultdict(dict)
    for c in plan["cases"]:
        scene_pair[c["pair_number"]][c["side"]]=c["case_id"]
    for level in LEVELS:
        for arm in ARMS:
            for pair,scene in scene_pair.items():
                left=by[scene["L"],arm,level]
                right=by[scene["R"],arm,level]
                mirrors.append(dict(level=level,arm=arm,pair_number=pair,left_complete=left["completed"],
                    right_complete=right["completed"],left_case=scene["L"],right_case=scene["R"],
                    **{p+"_right_minus_left_mm":10*(right[p+"_cm"]-left[p+"_cm"])
                       if left.get(p+"_cm") is not None and right.get(p+"_cm") is not None else None for p in PHASES}))
        for other in ("bc13","m_s04","fixed","mhe"):
            for side in ("L","R","both"):
                group=[c for c in plan["cases"] if side=="both" or c["side"]==side]
                outcomes=Counter((by[c["case_id"],"r06",level]["completed"],by[c["case_id"],other,level]["completed"]) for c in group)
                matches.append(dict(level=level,reference=other,side=side,n=len(group),
                    both_complete=outcomes[True,True],r06_only=outcomes[True,False],
                    reference_only=outcomes[False,True],neither=outcomes[False,False]))
        for c in plan["cases"]:
            other="fixed" if c["side"]=="R" else "m_s04"
            rl=by[c["case_id"],"r06",level]
            ref=by[c["case_id"],other,level]
            for phase in ("arc","exit"):
                y=rl.get(phase+"_cm")
                baseline=ref.get(phase+"_cm")
                eligible=(y is not None and baseline is not None)
                goals.append(dict(level=level,pair_number=c["pair_number"],case_id=c["case_id"],side=c["side"],
                    phase=phase,reference=other,r06_completed=rl["completed"],reference_completed=ref["completed"],
                    comparable=eligible,r06_cm=y,reference_cm=baseline,
                    goal_met=(y<baseline if c["side"]=="R" else y<=baseline) if eligible else None))
    write_table(OUT/"paired_completions.csv",matches)
    write_table(OUT/"direction_goals.csv",goals)
    write_table(OUT/"matched_left_right.csv",mirrors)


def aggregate(plan,rows):
    by={(r["case_id"],r["arm"],r["level"]):r for r in rows}
    assert len(by)==len(rows)==600
    for c in plan["cases"]:
        for level,params in LEVELS.items():
            present=[by[c["case_id"],a,level] for a in ARMS if "initial_state_sha256" in by[c["case_id"],a,level]]
            for r in present:
                base=by[c["case_id"],r["arm"],"k0"]
                assert all(abs(r[key]/base[key]-params[1]/1.1)<1e-10 for key in ("calpha_front","calpha_rear"))
            assert len({r["initial_state_sha256"] for r in present})<=1,(c["case_id"],level)
    totals=[];own=[];paired=[];common=[];scenes=[]
    for level in LEVELS:
        for a in ARMS:
            sel=[r for r in rows if r["arm"]==a and r["level"]==level]
            totals.append(dict(level=level,arm=a,n=len(sel),completed=sum(r["completed"] for r in sel),operational_pass=sum(r["operational_pass"] for r in sel),
               reasons=dict(Counter(r["termination"] for r in sel)),fallback_runs=sum(bool(r["fallback_count"]) for r in sel),
               **{k:sum(r[k] or 0 for r in sel) for k in LIB["COUNTS"]}))
            for p in ORDER:
                k=p+"_cm";vs=[(by[r["case_id"],a,"k0"].get(k),r.get(k)) for r in sel]
                g=summarize([(a,b) for a,b in vs if a is not None and b is not None])
                own.append(dict(level=level,arm=a,phase=p,**g))
        for p in ORDER:
            k=p+"_cm"
            co=[c for c in plan["cases"] if all(by[c["case_id"],a,level].get(k) is not None for a in ARMS)]
            common.append(dict(level=level,phase=p,n=len(co),**{a:float(np.mean([by[c["case_id"],a,level][k] for c in co])) if co else None for a in ARMS}))
            for b in ("bc13","fixed","mhe","m_s04"):
                for side in ("L","R","both"):
                    select=[c for c in plan["cases"] if side=="both" or side==c["side"]]
                    candidates=[(by[c["case_id"],b,level],by[c["case_id"],"r06",level]) for c in select]
                    for clean in (False,True):
                        subset=[(v[k],w[k]) for v,w in candidates if v.get(k) is not None and w.get(k) is not None and
                            (not clean or (v["operational_pass"] and w["operational_pass"]))]
                        paired.append(dict(level=level,side=side,reference=b,phase=p,clean=clean,**summarize(subset)))
        for c in plan["cases"]:
            for a in ARMS:
                r=by[c["case_id"],a,level];b=by[c["case_id"],a,"k0"]
                scenes.append(dict(case_id=c["case_id"],level=level,side=c["side"],arm=a,completed=r["completed"],nominal_completed=b["completed"],
                  **{p+"_change_cm":r[p+"_cm"]-b[p+"_cm"] if r.get(p+"_cm") is not None and b.get(p+"_cm") is not None else None for p in ORDER}))
    write_table(OUT/"phase_scores.csv",rows);write_table(OUT/"within_controller_changes.csv",own)
    write_table(OUT/"paired_r06_vs_others.csv",paired);write_table(OUT/"all_controllers_common_windows.csv",common);write_table(OUT/"scene_changes.csv",scenes)
    compare_completions(plan,by)
    quality={}
    for l,v in LEVELS.items():
        match=[r for r in rows if r["level"]==l and r.get("fitted_wn") is not None]
        if match:quality[l]=dict(n=len(match),max_wn_error=max(abs(r["fitted_wn"]-v[2]) for r in match),max_zeta_error=max(abs(r["fitted_zeta"]-v[3]) for r in match))
    allfails=[r for r in rows if not r["completed"]]
    write_table(OUT/"incomplete_paths.csv",allfails)
    audit=dict(n=len(rows),new=516,archived=84,parity=read(OUT/"pilot_audit.json"),totals=totals,physical_steering_check=quality,
       max_actor_replay_deg=max(r.get("replay_error_deg",0) for r in rows),
       verified_policy_ticks=sum(r.get("verified_policy_ticks",0) for r in rows),
       max_header_reconstruction_m=max(r.get("rebuild_m",0) for r in rows),n_failed=len(allfails))
    save(OUT/"summary.json",audit)
    print("Complete-path counts",[(v["level"],v["arm"],v["completed"]) for v in totals])


def score(partial=False):
    plan=register();previous={(r["case_id"],r["arm"]):r for r in tables(BASE/"phase_scores.csv")}
    nets={"m_s04":metrics.ACT["frozen_network"]()}
    for a,q in plan["source_weights"].items():
        nets[a]={k:np.asarray(v,dtype=np.float32) for k,v in read(Path(q["network_path"])).items()}
    rows=[]
    for l in LEVELS:
        for c in plan["cases"]:
            for a in ARMS:
                if partial and not (folder(c,a,l)/"result.json").exists():continue
                rows.append(audit_one(c,a,l,plan,nets,previous))
    if not partial:aggregate(plan,rows)
    print("Audited",len(rows))


if __name__=="__main__":
    ap=argparse.ArgumentParser();ap.add_argument("--partial",action="store_true");score(ap.parse_args().partial)
