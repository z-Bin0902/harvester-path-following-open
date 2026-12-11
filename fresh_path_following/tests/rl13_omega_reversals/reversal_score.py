"""Independently audit the four frozen controllers and retain matched denominators."""
from collections import Counter
from pathlib import Path

import numpy as np

from reversal_plan import OUT, PREVIOUS, SPEEDS, START, digest, geometry, read, save
from reversal_learning import measured
from omega_score import COUNTS, audit, network, series, write_table

ARMS=("before","trained","fixed","mhe")
REPORTED=("initial","straight","omega1","omega2","turns","other_turn","switch",
          "switch1","switch2","switch3","switch4","exit1","exit2","exit")
EPS=1e-6


def crossings(t,angle,direction,continuous):
    # For the held command the change takes effect on its publication tick.
    # Physical wheel angle is continuous and sampled at the plant rate.
    nonzero=np.flatnonzero(abs(angle)>1e-10)
    if len(nonzero)<2:return np.array([])
    a,b=nonzero[:-1],nonzero[1:]
    use=(np.sign(angle[a])==-direction)&(np.sign(angle[b])==direction)
    a,b=a[use],b[use]
    at=t[b].copy()
    adjacent=b==a+1
    at[~adjacent]=t[a[~adjacent]+1]
    if continuous:
        i,j=a[adjacent],b[adjacent]
        at[adjacent]=t[i]+(t[j]-t[i])*(-angle[i])/(angle[j]-angle[i])
    return at


def reversal_timing(rows):
    output=[]
    for r in rows:
        if r["speed"]!=2. or not r["known_diagnostics"]:continue
        directory=Path(r["source"]);seg=np.loadtxt(directory/"segments.csv",delimiter=",")
        tr=series(directory);t,st,cmd=(tr[k] for k in ("t_s","s_truth_m","delta_cmd_rad"))
        truth=np.genfromtxt(directory/"truth.csv",delimiter=",",names=True)
        keep=truth["t_s"]<=t[-1]+1e-8
        for j,k in enumerate((3,5,11,13),1):
            if r[f"switch{j}_cm"] is None:continue
            start,length,k0,k1=seg[k]
            t0,tz,t1=np.interp([start,start+length/2,start+length],st,t)
            # Rear steering changes sign opposite to the reference curvature.
            direction=-np.sign(k1-k0)
            rec=dict(case_id=r["case_id"],arm=r["arm"],window=j,start_s=float(t0),
                     curvature_zero_s=float(tz),end_s=float(t1),wheel_direction=int(direction))
            for name,ts,angle,cont in (("command",t,cmd,False),("wheel",truth["t_s"][keep],truth["delta_rad"][keep],True)):
                event=crossings(ts,angle,direction,cont)
                inside=event[(event>=t0)&(event<t1)]
                rec[name+"_events"]=len(inside)
                rec[name+"_delay_s"]=float(inside[0]-tz) if len(inside)==1 else None
            output.append(rec)
    return output


def mean(rows,key):
    return float(np.mean([r[key] for r in rows])) if rows else None


def compare(p,rows):
    by={(r["case_id"],r["arm"]):r for r in rows}
    four,paired,completion=[],[],[]
    for speed in (*SPEEDS,"low","all"):
        scenes=[c["case_id"] for c in p["test"] if speed=="all" or speed==c["speed_mps"] or (speed=="low" and c["speed_mps"]<2)]
        for arm in ARMS:
            own=[by[c,arm] for c in scenes]
            completion.append(dict(speed=speed,arm=arm,n=len(own),completed=sum(r["completed"] for r in own),
                   clean=sum(r["safe"] for r in own),unknown=sum(not r["known_diagnostics"] for r in own),
                   paths_with_fallback=sum(bool(r["fallback_count"]) for r in own),
                   **{k:sum(r[k] or 0 for r in own) for k in COUNTS}))
        for ph in REPORTED:
            field=ph+"_cm"
            ok=[c for c in scenes if all(by[c,a][field] is not None for a in ARMS)]
            clean=[c for c in ok if all(by[c,a]["safe"] for a in ARMS)]
            entry=dict(speed=speed,phase=ph,n=len(ok),total=len(scenes),clean_n=len(clean))
            for a in ARMS:
                group=[by[c,a] for c in ok]
                entry[a+"_cm"]=mean(group,field)
                entry[a+"_worst_rms_cm"]=max((r[field] for r in group),default=None)
                entry[a+"_peak_cm"]=max((r[ph+"_peak_cm"] for r in group),default=None)
                entry[a+"_within5_pct"]=mean(group,ph+"_within5_pct")
                entry[a+"_clean_cm"]=mean([by[c,a] for c in clean],field)
            four.append(entry)
            for ref in ("before","fixed","mhe"):
                ids=[c for c in scenes if all(by[c,a][field] is not None for a in ("trained",ref))]
                delta=np.array([by[c,"trained"][field]-by[c,ref][field] for c in ids])
                paired.append(dict(speed=speed,phase=ph,reference=ref,n=len(ids),total=len(scenes),
                          before_or_mpc_cm=mean([by[c,ref] for c in ids],field),
                          trained_cm=mean([by[c,"trained"] for c in ids],field),
                          mean_delta_cm=float(delta.mean()) if len(ids) else None,
                          worst_delta_cm=float(delta.max()) if len(ids) else None,
                          wins=int((delta < -EPS).sum()),ties=int((abs(delta)<=EPS).sum()),
                          worse=int((delta > EPS).sum()),
                          lost_completions=sum(by[c,ref]["completed"] and not by[c,"trained"]["completed"] for c in scenes),
                          gained_completions=sum(not by[c,ref]["completed"] and by[c,"trained"]["completed"] for c in scenes)))
    return four,paired,completion


def training_counts(p):
    search=[f for f in (OUT/"search").glob("u*/a*/*/result.json")]
    ppo=list((OUT/"ppo").glob("u*/*/result.json"))
    ref=list((OUT/"search").glob("u*/retention_before/*/result.json"))
    expected=sum(len(b)*7 for b in p["search"])
    assert len(search)==expected and len(ppo)==sum(map(len,p["ppo"])) and len(ref)==9
    results=[read(f) for f in search+ppo]
    requests=[read(f.parent/"request.json") for f in search+ppo]
    assert all(q["arm"]=="rl" and q["phase"] in ("search","train") for q in requests)
    counts=Counter(q["scene"]["speed_mps"] for q in requests)
    updates=[read(f) for f in (OUT/"ppo").glob("u*/update.json")]
    assert len(updates)==len(p["ppo"])
    return dict(search=len(search),ppo=len(ppo),total=len(results),speeds={str(v):counts[v] for v in SPEEDS},
                complete=sum(r["complete"] for r in results),safe=sum(r["safe"] for r in results),
                terminations=dict(Counter(r["termination"] for r in results)),
                original_low_reference_runs=len(ref),gradient_updates=sum(not u["skipped"] for u in updates),
                ppo_valid_actions=sum(u["ticks"] for u in updates),imitation_updates=0)


def main():
    p=read(OUT/"protocol.json");lock=read(OUT/"lock.json");done=read(OUT/"done.json")
    assert lock["protocol_sha256"]==digest(OUT/"protocol.json") and done["lock_sha256"]==digest(OUT/"lock.json")
    assert done["mat_sha256"]==digest(OUT/"candidate.mat") and digest(PREVIOUS/"candidate.mat")==p["source_mat_sha256"]
    nets={"before":network(START),"trained":network(Path(lock["test_trained"]["network"]))}
    assert nets["before"][1]==p["source_sha256"] and nets["trained"][1]==done["network_sha256"]
    train=[c for k in ("search","ppo") for b in p[k] for c in b]
    train_g,dev_g,test_g=({geometry(c) for c in group} for group in (train,p["development"],p["test"]))
    assert train_g.isdisjoint(dev_g|test_g) and test_g.isdisjoint(dev_g)
    assert len(test_g)==6 and len(dev_g)==3 and len(train_g)==237
    old=read(PREVIOUS/"effective_protocol.json")
    old_cases=old["canonical"]+old["test"]+old["development"]+[c for k in ("search","ppo") for b in old[k] for c in b]
    assert test_g.isdisjoint(geometry(c) for c in old_cases)
    freeze_time=(OUT/"lock.json").stat().st_mtime
    tests=list((OUT/"test").glob("*/*/*/request.json"))
    assert len(tests)==96 and min(f.stat().st_mtime for f in tests)>=freeze_time-2.
    for g in test_g:
        matches=[c for c in p["test"] if geometry(c)==g]
        assert {c["speed_mps"] for c in matches}==set(SPEEDS)
        assert len({(c["ey_m"],c["heading_deg"]) for c in matches})==1
    rows=[];phase_errors=[]
    for c in p["test"]:
        result=[audit(c,a,nets,study=OUT) for a in ARMS]
        logged=[r for r in result if r["known_diagnostics"]]
        assert len({r["path_sha256"] for r in logged})==len({r["state_sha256"] for r in logged})<=1
        for r in result:
            r.update(radius_m=c["R_m"],row_m=c["row_m"],spacing_m=c["spacing_m"],transition_m=c["transition_m"],
                     initial_ey_cm=100*c["ey_m"],initial_heading_deg=c["heading_deg"])
            if r["arm"] in ("before","trained") and r["safe"]:
                m=measured(Path(r["source"]))
                diffs=[abs(m[k]-r[k+"_cm"]) for k in ("switch","turns")]
                diffs+=[abs(v-r[f"switch{i}_cm"]) for i,v in enumerate(m["segments"],1)]
                assert max(diffs)<1e-6,(r["source"],diffs)
                phase_errors.extend(diffs)
        rows.extend(result)
    assert len(rows)==done["runs"]==96
    logged=[r for r in rows if r["known_diagnostics"]]
    assert np.ptp([r["tire_check"] for r in logged])<1e-6
    group,paired,completed=compare(p,rows)
    write_table(OUT/"phase_scores.csv",rows);write_table(OUT/"four_controllers.csv",group)
    write_table(OUT/"paired.csv",paired);write_table(OUT/"completion.csv",completed)
    write_table(OUT/"reversal_timing.csv",reversal_timing(rows))
    retention=[]
    for v in SPEEDS[:3]:
        q=[r for r in paired if r["speed"]==v and r["reference"]=="before" and r["phase"] in ("turns","switch")]
        assert len(q)==2
        full=all(r["n"]==r["total"] and r["lost_completions"]==0 for r in q)
        retention.append(dict(speed=v,complete_coverage=full,
             retained=bool(full and all(r["mean_delta_cm"]<=EPS for r in q)),
             improved_on_every_path=bool(full and all(r["worse"]==0 for r in q)),
             by_metric={r["phase"]:{k:r[k] for k in ("n","total","mean_delta_cm","worst_delta_cm","wins","ties","worse")} for r in q}))
    verify=read(OUT/"verification/result.json")
    assert verify["network_sha256"]==nets["trained"][1] and verify["traces"]==sum(r["arm"]=="trained" for r in logged)
    stats=dict(native_test_records=len(rows),logged=len(logged),geometries=len(test_g),training_geometries=len(train_g),
            development_geometries=len(dev_g),paired_start_and_path=True,clean_low_speed_retention=retention,
            max_truth_rebuild_m=max(r["header_reconstruction_m"] for r in logged),
            max_training_vs_ground_truth_phase_rms_difference_cm=max(phase_errors,default=None),
            verified_rl_actions=sum(r.get("policy_ticks",0) for r in rows),export_verification=verify,
            training=training_counts(p),distinct_splits=True,reference_and_state_match=True)
    save(OUT/"audit.json",stats)
    print("Audited",len(rows),"four-controller test records",flush=True)


if __name__=="__main__":
    main()
