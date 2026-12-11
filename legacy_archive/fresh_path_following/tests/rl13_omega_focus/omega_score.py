"""Audit the two MPCs and the frozen RLs on full or explicitly completed double-Omega phases."""
import argparse
import csv
import hashlib
from pathlib import Path
import sys
import numpy as np

from omega_plan import LEVELS, OUT, ROOT, START, digest, read, save
sys.path.insert(0,str(ROOT/"tests/rl13_mismatch_90"))
from mismatch_score import actor_check, numeric_log, rms, series, verify_actuator, write_table

PRIMARY=("fixed","mhe","trained")
ARMS=(*PRIMARY,"before")
PHASES=("initial","straight","omega1","omega2","turns","switch","other_turn","exit1","exit2","exit",
        "switch1","switch2","switch3","switch4")
COUNTS=("fault_count","fallback_count","command_angle_violations","command_rate_violations","wheel_angle_violations","wheel_rate_violations")


def table(path):
    with path.open() as f:return list(csv.DictReader(f))


def true_windows(t,st,seg,complete):
    # Station boundaries include the continuous ramps through zero curvature inside each Omega.
    start=seg[:,0];a,b=start[1],start[8];c,d=start[9],start[16]
    assert len(start)==17 and np.all(np.diff(st)>=-1e-7)
    masks={"initial":t<6,"omega1":(st>=a)&(st<b),"omega2":(st>=c)&(st<d)}
    full={"initial":masks["initial"].sum()==30,"omega1":bool((st>=b).any()),"omega2":bool((st>=d).any())}
    for i,end in enumerate((b,d),1):
        ids=np.flatnonzero(st>=end)
        window=np.zeros(len(st),dtype=bool)
        if len(ids):
            k=ids[0];window[k:k+30]=True
        masks["exit"+str(i)]=window;full["exit"+str(i)]=bool(window.sum()==30)
    masks["turns"]=masks["omega1"]|masks["omega2"];full["turns"]=full["omega1"] and full["omega2"]
    masks["exit"]=masks["exit1"]|masks["exit2"];full["exit"]=full["exit1"] and full["exit2"]
    masks["straight"]=~(masks["initial"]|masks["turns"]|masks["exit"]);full["straight"]=complete
    idx=(3,5,11,13)
    for j,i in enumerate(idx,1):
        masks[f"switch{j}"]=(st>=start[i])&(st<start[i]+seg[i,1])
        full[f"switch{j}"]=bool((st>=start[i]+seg[i,1]).any())
    masks["switch"]=np.logical_or.reduce([masks[f"switch{j}"] for j in range(1,5)])
    full["switch"]=bool((st>=start[idx[-1]]+seg[idx[-1],1]).any())
    masks["other_turn"]=masks["turns"]&~masks["switch"];full["other_turn"]=full["turns"]
    assert not np.any((masks["turns"]&masks["exit"]) | (masks["initial"]&(masks["turns"]|masks["exit"])))
    assert not np.any(masks["switch"]&~masks["turns"])
    return masks,full


def audit(c,arm,nets,*,study=OUT,environment_at=None):
    f=study/"test"/c["level"]/c["case_id"]/arm
    s=read(f/"result.json");req=read(f/"request.json");is_mpc=arm in ("fixed","mhe")
    assert req["scene"]==c and req["arm"]==s["arm"]==arm and req["native"] and req["sigma"]==0
    assert req["protocol_sha256"]==digest(study/"protocol.json")
    if not is_mpc:assert req["network_sha256"]==s["network_sha256"]==nets[arm][1]
    if s.get("native_trajectory") is False:
        assert not s["complete"] and s["termination"]=="NUMERICAL_NONCONVERGENCE" and not (f/"series.csv").exists()
        row=dict(sample=c["kind"],level=c["level"],case_id=c["case_id"],speed=c["speed_mps"],arm=arm,
                 completed=False,safe=False,termination=s["termination"],source=str(f),known_diagnostics=False,
                 stop_s=s["reported_time_s"],peak_to_stop_cm=None)
        row.update({k:None for k in COUNTS})
        row.update({p+suffix:None for p in PHASES for suffix in ("_cm","_peak_cm","_yaw_deg","_within5_pct","_ticks")})
        return row
    tr=series(f);t,st,cmd=(tr[k] for k in ("t_s","s_truth_m","delta_cmd_rad"))
    seg=np.loadtxt(f/"segments.csv",delimiter=",",ndmin=2)
    assert seg.shape==(17,4) and np.max(abs(seg[1:,0]-seg[:-1,0]-seg[:-1,1]))<2e-9
    assert np.allclose(seg[[0,8,16],1],c["row_m"]) and abs(np.max(abs(seg[:,2:]))-1/c["R_m"])<1e-10
    assert np.max(abs(seg[[3,5,11,13],1]-2*c["transition_m"]))<1e-9
    keys=["/r/logs/"+n+"/"+q for n in ("truth","controller","environment") for q in ("t","values")]
    if not is_mpc:keys+=["/r/logs/"+n+"/"+q for n in ("sensor","policy_trace") for q in ("t","values")]
    if arm=="mhe":keys+=["/r/logs/mhe/diagnostic/"+q for q in ("t","values")]
    keys+=["/r/path/samples/"+n for n in ("s","X","Y","psi","kappa")]
    limits=("uMax","rateMax","deltaPhysicalMax","physicalRateMax")
    keys+=["/r/analysis_meta/"+n for n in limits]+["/r/meta/truth_isolation_wiring_verified"]
    keys+=["/r/meta/plant_summary/"+n for n in ("calpha0_n_per_rad","mass_kg","yaw_inertia_kg_m2","lf_m","lr_m")]
    ds=numeric_log(f/"run.mat",keys);path={k:ds["/r/path/samples/"+k].ravel() for k in ("s","X","Y","psi","kappa")}
    station=path["s"];length=station[-1]
    assert abs(length-(seg[-1,0]+seg[-1,1]))<1e-8 and np.max(np.diff(station))<=.02000001
    assert abs(path["Y"][-1]-2*c["spacing_m"])<1e-7 and abs(path["X"][-1]-c["row_m"])<1e-7
    assert abs(np.interp(seg[8,0],station,path["Y"])-c["spacing_m"])<1e-7
    def curvature(sval):return np.interp(sval,station,path["kappa"],left=0.,right=0.)
    psi_ref=np.interp(st,station,path["psi"])
    rx=np.interp(st,station,path["X"])+np.maximum(st-length,0)*np.cos(path["psi"][-1])+np.minimum(st,0)*np.cos(path["psi"][0])
    ry=np.interp(st,station,path["Y"])+np.maximum(st-length,0)*np.sin(path["psi"][-1])+np.minimum(st,0)*np.sin(path["psi"][0])
    assert max(np.max(abs(v-tr[k])) for v,k in ((curvature(st),"kappa_per_m"),(rx,"ref_x_m"),(ry,"ref_y_m"),(psi_ref,"ref_psi_rad")))<2e-8
    truth=ds["/r/logs/truth/values"];tt=ds["/r/logs/truth/t"].ravel();d=ds["/r/logs/controller/values"][:,:len(t)]
    assert ds["/r/meta/truth_isolation_wiring_verified"].item()==1 and np.max(np.diff(tt))<=.01000001
    assert np.allclose(t,np.arange(len(t))*.2,atol=1e-8,rtol=0) and len(t)==s["ticks"]
    assert np.allclose(d[12],cmd,atol=1e-9,rtol=0) and np.all(truth[37]==7800+c["payload"])
    env=np.array([c["speed_mps"],0,0,0,0,1,.64,.64])[:,None]
    if environment_at is not None:
        env=environment_at(ds["/r/logs/environment/t"].ravel())
        assert env.shape==ds["/r/logs/environment/values"].shape and np.isfinite(env).all()
    assert np.max(abs(ds["/r/logs/environment/values"]-env))<1e-8 and np.all(truth[42]==c["payload"])
    psi=np.interp(t,tt,np.unwrap(truth[2]));lever=4.-np.interp(t,tt,truth[39])
    x=np.interp(t,tt,truth[0])+lever*np.cos(psi);y=np.interp(t,tt,truth[1])+lever*np.sin(psi)
    err=-(x-rx)*np.sin(psi_ref)+(y-ry)*np.cos(psi_ref);rebuild=float(np.max(abs(err-tr["ey_truth_m"])))
    assert rebuild<1e-8 and abs(err[0]-c["ey_m"])<1e-8 and abs(np.rad2deg(tr["epsi_truth_rad"][0])-c["heading_deg"])<1e-8
    complete=s["complete"];assert complete==(s["termination"]=="PATH_END_REACHED")
    row=dict(sample=c["kind"],level=c["level"],case_id=c["case_id"],speed=c["speed_mps"],arm=arm,
             completed=complete,safe=s["safe"],termination=s["termination"],stop_s=float(t[-1]),peak_to_stop_cm=float(100*np.max(abs(err))),
             source=str(f),header_reconstruction_m=rebuild,known_diagnostics=True)
    masks,full=true_windows(t,st,seg,complete)
    wheel=np.interp(t,tt,truth[6]);rate=np.r_[cmd[0]/.2,np.diff(cmd)/np.diff(t)]
    cmd_rate=np.rad2deg(rate)
    for phase in PHASES:
        mask=masks[phase];eligible=full[phase] and mask.any()
        row[phase+"_cm"]=rms(100*err[mask]) if eligible else None
        row[phase+"_peak_cm"]=float(np.max(abs(100*err[mask]))) if eligible else None
        row[phase+"_yaw_deg"]=rms(np.rad2deg(tr["epsi_truth_rad"][mask])) if eligible else None
        row[phase+"_within5_pct"]=float(100*np.mean(abs(err[mask])<=.05)) if eligible else None
        row[phase+"_ticks"]=int(mask.sum())
        if phase in ("turns","switch"):
            row[phase+"_cmd_wheel_rms_deg"]=rms(np.rad2deg(cmd[mask]-wheel[mask])) if eligible else None
            row[phase+"_at_command_rate_limit_pct"]=float(100*np.mean(abs(cmd_rate[mask])>=16.-1e-5)) if eligible else None
            row[phase+"_mean_abs_command_rate_deg_s"]=float(np.mean(abs(cmd_rate[mask]))) if eligible else None
            row[phase+"_peak_abs_command_rate_deg_s"]=float(np.max(abs(cmd_rate[mask]))) if eligible else None
    caps=[ds["/r/analysis_meta/"+k].item() for k in limits];assert np.allclose(np.rad2deg(caps),[32,16,33,16],atol=1e-7,rtol=0)
    keep=tt<=t[-1]+1e-8
    counts=[int(np.sum(abs(sig)>cap+1e-9)) for sig,cap in zip((cmd,rate,truth[6,keep],truth[7,keep]),caps)]
    assert counts==s["violations"]
    row.update(zip(COUNTS[2:],counts));active=d[10]>.5
    for h,ch in (("fault_count",9),("fallback_count",29)):
        row[h]=int(np.sum(active&(d[ch]>.5)));assert row[h]==s[h]
    assert row["safe"]==bool(complete and (d[4,active]>.5).all() and not any(row[h] for h in COUNTS))
    indices=[0,1,2,3,4,5,8,9,10,11,12,13,14,15,6,7,33,34]
    row["state_sha256"]=hashlib.sha256(truth[indices,0].astype("<f8").tobytes()).hexdigest()
    row["path_sha256"]=hashlib.sha256(np.array([station,path["X"],path["Y"],path["psi"],path["kappa"]],dtype="<f8").tobytes()).hexdigest()
    wn,zeta=verify_actuator(tt,truth,t[-1]);assert wn is not None and abs(wn-c["wn"])<.02 and abs(zeta-c["zeta"])<.01,(f,wn,zeta)
    row["physical_wn"]=wn;row["physical_zeta"]=zeta
    stiffness=ds["/r/meta/plant_summary/calpha0_n_per_rad"].ravel()
    row["tire_check"]=float(stiffness[0]/c["tire"])
    if not is_mpc:
        good=(d[4]>.5)&(d[10]>.5)&(d[9]<.5)
        n=int(good.sum());assert n>0 and np.array_equal(good,np.arange(len(t))<n)
        _,_,replay=actor_check({"arm":"dense13"},ds,t[:n],cmd[:n],d[:,:n],curvature,length,nets[arm][0])
        row["actor_replay_deg"]=replay;row["policy_ticks"]=n
    else:
        assert s["prior"]["nominal_mass_kg"]==7800 and np.allclose(s["prior"]["actuator"][:2],[2.217,.565])
        if c["level"] in ("k0","aligned"):
            for key in ("mass_kg","yaw_inertia_kg_m2","lf_m","lr_m"):
                assert abs(ds["/r/meta/plant_summary/"+key].item()-s["prior"]["nominal_"+key])<1e-8
            assert np.allclose([stiffness[:2].sum(),stiffness[2:].sum()],
                               [s["prior"]["nominal_cf_n_per_rad"],s["prior"]["nominal_cr_n_per_rad"]],rtol=0,atol=1e-6)
        assert s["mhe_enabled"]==(arm=="mhe")
        if arm=="mhe":
            md=ds["/r/logs/mhe/diagnostic/values"];mt=ds["/r/logs/mhe/diagnostic/t"].ravel()
            attempted=(mt<=t[-1]+1e-8)&(md[3]>=1)&(md[4]>=8)&(md[21]>.5)
            row["mhe_attempted"]=int(attempted.sum());row["mhe_usable"]=int((attempted&(md[1]>.5)).sum())
    return row


def aggregate(rows):
    by={(r["level"],r["case_id"],r["arm"]):r for r in rows}
    summary=[];pairs=[];outcomes=[];own=[]
    for sample,levels in (("blind",LEVELS),("canonical",("k0",))):
        for level in levels:
            allcases=[r for r in rows if r["sample"]==sample and r["level"]==level and r["arm"]=="trained"]
            for speed in ["all"]+sorted({r["speed"] for r in allcases}):
                scenes=[r["case_id"] for r in allcases if speed=="all" or speed==r["speed"]]
                for arm in ARMS:
                    this=[by[level,c,arm] for c in scenes]
                    outcomes.append(dict(sample=sample,level=level,speed=speed,arm=arm,total=len(this),complete=sum(r["completed"] for r in this),
                                      safe=sum(r["safe"] for r in this),unknown_diagnostics=sum(not r["known_diagnostics"] for r in this),
                                      **{h:sum(r[h] or 0 for r in this) for h in COUNTS}))
                    for phase in PHASES:
                        vals=[r[phase+"_cm"] for r in this if r[phase+"_cm"] is not None]
                        own.append(dict(sample=sample,level=level,speed=speed,phase=phase,arm=arm,n=len(vals),total=len(this),
                                        mean_cm=float(np.mean(vals)) if vals else None,worst_rms_cm=max(vals,default=None)))
                for phase in PHASES:
                    h=phase+"_cm";co=[c for c in scenes if all(by[level,c,a][h] is not None for a in PRIMARY)]
                    record=dict(sample=sample,level=level,speed=speed,phase=phase,n=len(co),total=len(scenes))
                    for arm in PRIMARY:
                        vals=[by[level,c,arm][h] for c in co]
                        record[arm+"_cm"]=float(np.mean(vals)) if vals else None
                        record[arm+"_worst_peak_cm"]=max((by[level,c,arm][phase+"_peak_cm"] for c in co),default=None)
                        record[arm+"_within5_pct"]=float(np.mean([by[level,c,arm][phase+"_within5_pct"] for c in co])) if co else None
                    for ref in ("fixed","mhe"):
                        record["wins_vs_"+ref]=sum(by[level,c,"trained"][h]<by[level,c,ref][h] for c in co)
                    record["wins_vs_both"]=sum(all(by[level,c,"trained"][h]<by[level,c,a][h] for a in ("fixed","mhe")) for c in co)
                    clean=[c for c in co if all(by[level,c,a]["safe"] for a in PRIMARY)]
                    record["clean_n"]=len(clean)
                    for a in PRIMARY:record["clean_"+a+"_cm"]=float(np.mean([by[level,c,a][h] for c in clean])) if clean else None
                    summary.append(record)
                    for ref in ("fixed","mhe","before"):
                        valid=[c for c in scenes if all(by[level,c,a][h] is not None for a in (ref,"trained"))]
                        base=np.array([by[level,c,ref][h] for c in valid]);rl=np.array([by[level,c,"trained"][h] for c in valid])
                        pairs.append(dict(sample=sample,level=level,speed=speed,phase=phase,ref=ref,n=len(valid),total=len(scenes),
                                    ref_cm=float(base.mean()) if len(valid) else None,rl_cm=float(rl.mean()) if len(valid) else None,
                                    wins=int((rl<base).sum()),change_cm=float((rl-base).mean()) if len(valid) else None))
    return summary,pairs,outcomes,own


def network(p):
    return {k:np.asarray(v,dtype=np.float32) for k,v in read(p).items()},digest(p)


def main(pilot):
    p=read(OUT/"protocol.json");nets={"before":network(START)}
    cases=p["canonical"]+p["test"]
    if pilot:
        c=p["canonical"][-1]
        for a in ("before","fixed","mhe"):
            if (OUT/"test/k0"/c["case_id"]/a/"result.json").exists():
                r=audit(c,a,nets);print(a,r["omega1_cm"],r["omega2_cm"],r["switch_cm"])
        return
    lock=read(OUT/"lock.json");done=read(OUT/"done.json");nets["trained"]=network(Path(lock["challenger"]["network"]))
    plan=read(OUT/"effective_protocol.json")
    train_scenes=[c for group in ("search","ppo") for batch in plan[group] for c in batch]
    geom_keys=("R_m","row_m","spacing_m","transition_m")
    training_geometry={tuple(c[k] for k in geom_keys) for c in train_scenes}
    eval_scenes=plan["canonical"]+plan["test"]+plan["development"]
    assert training_geometry.isdisjoint(tuple(c[k] for k in geom_keys) for c in eval_scenes)
    assert set(c["seed"] for c in train_scenes).isdisjoint(c["seed"] for c in eval_scenes)
    assert done["lock_sha256"]==digest(OUT/"lock.json") and done["mat_sha256"]==digest(OUT/"candidate.mat")
    rows=[]
    for c in cases:
        group=[audit(c,a,nets) for a in ARMS];rows+=group
        logged=[r for r in group if r["known_diagnostics"]]
        assert len({r["path_sha256"] for r in logged})==len({r["state_sha256"] for r in logged})<=1
    logged=[r for r in rows if r["known_diagnostics"]]
    assert len(rows)==done["native_test_records"] and np.ptp([r["tire_check"] for r in logged])<1e-6
    common,paired,completion,own=aggregate(rows)
    for name,data in (("phase_scores",rows),("three_controllers",common),("paired",paired),("completion",completion),("individual",own)):
        write_table(OUT/(name+".csv"),data)
    archive=[]
    for i,c in enumerate(p["canonical"],13):
        for a,tag in (("fixed","fg" if i<16 else "f"),("mhe","mpg" if i<16 else "mp5h")):
            previous=ROOT/"results/mpc_confirm_c1_20261028/matrix"/f"{tag}_k0_s{i}"
            source=OUT/"test/k0"/c["case_id"]/a
            old,new=series(previous),series(source)
            same_grid=len(old)==len(new) and np.allclose(old["t_s"],new["t_s"],atol=1e-9,rtol=0)
            rec=dict(case_id=c["case_id"],arm=a,old_ticks=len(old),new_ticks=len(new),same_grid=same_grid)
            if same_grid:
                rec.update(max_ey_difference_m=float(np.max(abs(old["ey_truth_m"]-new["ey_truth_m"]))),
                           max_cmd_difference_rad=float(np.max(abs(old["delta_cmd_rad"]-new["delta_cmd_rad"]))))
            archive.append(rec)
    write_table(OUT/"canonical_mpc_replay.csv",archive)
    save(OUT/"audit.json",dict(test_records=len(rows),new_test_geometries=3,distinct_training_geometries=len(training_geometry),
          training_evaluation_geometry_and_seed_disjoint=True,
          verified_policy_actions=sum(r.get("policy_ticks",0) for r in rows),
          max_actor_replay_deg=max(r.get("actor_replay_deg",0) for r in rows),
          max_header_rebuild_m=max(r["header_reconstruction_m"] for r in logged),numerical_stops_without_trajectory=len(rows)-len(logged),
          paths_with_any_fallback=sum(r["fallback_count"]>0 for r in logged),
          prior_nominal_wheel=[2.217,.565],paired_states_and_paths=True,canonical_replay=archive))
    print("Verified",len(rows),"native records.",flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser();cli.add_argument("--pilot",action="store_true");main(cli.parse_args().pilot)
