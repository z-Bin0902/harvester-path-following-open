"""Compare the 84 trajectories at matched phase, side, speed and projected arc angle."""
from collections import Counter
import csv
from pathlib import Path

import numpy as np

from paired_launch import OUT, SOURCE, read, register, save, sha
from score import LIB, PHASES, actor_check, rms, series, windows, write_table
from confirm_score import metrics

SPLITS=("arc0_30","arc30_60","arc60_90","arc0_60")
KEYS=(*PHASES,"bend",*SPLITS)
ACTORS=("bc13","r06","fixed","m_s04")


def csv_rows(file):
    with file.open() as stream:
        return list(csv.DictReader(stream))


def run_dir(case,arm):
    folder=SOURCE if arm in ("bc13","r06") else OUT
    return folder/"runs"/(case["case_id"]+"_"+arm)


def score_one(c,arm,plan,net,previous):
    folder=run_dir(c,arm);d=read(folder/"declaration.json");s=read(folder/"result.json")
    original=read(run_dir(c,"r06")/"declaration.json")
    for k in ("condition","sensor_profile_id","arc_angle_deg","initial_errors","path_id","speed_mps","rhoCalpha","load_id",
              "payload_kg","forcing","force_n","phase","radius_m","lead_in_m","lead_out_m","random_seed","requested_duration_s"):
        assert d[k]==original[k],(folder,k)
    assert s["arm"]==d["arm"]==arm and d["id"]==s["id"]==folder.name
    assert s["truth_isolation_verified"] and s["controller"]==("A" if arm=="fixed" else "RL")
    if arm=="fixed":
        assert d["run_context"]==plan["fixed_context"] and d["shadow"]==plan["fixed_actuator_configuration"]
    if arm=="m_s04":
        assert d["policy_file"]==plan["m_s04_file"] and d["run_context"]==original["run_context"]
    raw_sha=sha(folder/"run.mat")
    if previous:
        assert raw_sha==previous["source_mat_sha256"]
    completed=s["path_completed"] and s["actual_termination"]==s["termination"]=="PATH_END_REACHED" and s["execution_status"]=="COMPLETED"
    row=dict(**c,arm=arm,completed=bool(completed),operational_pass=s["operational_pass"],termination=s["actual_termination"],
             native_sha256=raw_sha,**{k:s[k] for k in LIB["COUNTS"]})
    if not completed:
        return row,None
    logged=series(folder);t=logged["t_s"];station=logged["s_truth_m"];cmd=logged["delta_cmd_rad"]
    assert np.allclose(t,np.arange(len(t))*.2,atol=1e-9,rtol=0) and np.all(np.diff(station)>0)
    paths=["/r/logs/"+sig+"/"+v for sig in ("truth","controller","environment") for v in ("t","values")]
    if arm!="fixed":
        paths += ["/r/logs/"+sig+"/"+v for sig in ("sensor","policy_trace") for v in ("t","values")]
    fields=("uMax","rateMax","deltaPhysicalMax","physicalRateMax","path_length")
    paths+=["/r/analysis_meta/"+k for k in fields]+["/r/meta/truth_isolation_wiring_verified"]
    mat={k:np.asarray(v) for k,v in LIB["read_mat_matrices"](folder/"run.mat",paths).items()}
    truth=mat["/r/logs/truth/values"];tt=mat["/r/logs/truth/t"].ravel()
    diag=mat["/r/logs/controller/values"]; tc=mat["/r/logs/controller/t"].ravel()
    env=mat["/r/logs/environment/values"];assert mat["/r/meta/truth_isolation_wiring_verified"].item()==1
    assert np.allclose(tc[:len(t)],t,atol=1e-9,rtol=0) and np.max(abs(diag[12,:len(t)]-cmd))<1e-9
    assert np.all(truth[37]==7800) and np.all(truth[42]==0) and np.max(np.diff(tt))<.01000001
    assert np.max(abs(env-np.array([c["speed_mps"],0,0,0,0,1,.64,.64])[:,None]))<1e-9
    sg=1 if c["side"]=="L" else -1;radius=c["R_m"]; lead=c["lead_in_m"];end=lead+np.pi*radius/2
    length=end+c["lead_out_m"]
    def curv(u):
        return np.where((u>=lead)&(u<end),sg/radius,0)
    a=np.clip((station-lead)/radius,0,np.pi/2)
    rx=np.minimum(station,lead)+radius*np.sin(a);ry=sg*(radius*(1-np.cos(a))+np.maximum(station-end,0))
    assert max(np.max(abs(actual-logged[name])) for name,actual in [("ref_x_m",rx),("ref_y_m",ry),("ref_psi_rad",sg*a),("kappa_per_m",curv(station))])<1e-8
    assert abs(mat["/r/analysis_meta/path_length"].item()-length)<1e-9
    psi=np.interp(t,tt,np.unwrap(truth[2]));dr=s["control_point_x_m"]-np.interp(t,tt,truth[39])
    ex=np.interp(t,tt,truth[0])+dr*np.cos(psi)-rx; ey=np.interp(t,tt,truth[1])+dr*np.sin(psi)-ry
    error=-ex*np.sin(sg*a)+ey*np.cos(sg*a)
    row["reconstruction_error_m"]=float(np.max(abs(error-logged["ey_truth_m"])))
    assert row["reconstruction_error_m"]<1e-8 and abs(error[0]-c["ey_m"])<1e-8
    assert abs(np.rad2deg(logged["epsi_truth_rad"][0])-c["heading_deg"])<1e-8
    assert abs(rms(error)-s["full_rmse_m"])<1e-8
    angle=np.rad2deg((station-lead)/radius)
    masks=windows(t,curv(station)!=0);masks["bend"]=masks["arc"]|masks["exit"]
    for p,(lo,hi) in zip(SPLITS,((0,30),(30,60),(60,90),(0,60))):
        masks[p]=(angle>=lo)&(angle<hi)
    for p,mask in masks.items():
        assert np.any(mask)
        row[p+"_cm"]=rms(error[mask]*100);row[p+"_n"]=int(mask.sum())
    assert abs(row["arc_cm"]/100-s["extra"]["curve"]["ey_rmse_m"])<1e-8
    if previous:
        assert max(abs(row[p+"_cm"]-float(previous[p+"_rms_cm"])) for p in (*PHASES,"bend"))<1e-8
    limits=np.asarray([mat["/r/analysis_meta/"+f].item() for f in fields[:4]])
    assert np.allclose(np.rad2deg(limits),[32,16,33,16],atol=1e-8,rtol=0)
    retained=tt<=t[-1]+1e-8
    signals=[cmd,np.diff(cmd,prepend=0)/.2,truth[6,retained],truth[7,retained]]
    assert [int(np.sum(abs(v)>cap+1e-9)) for v,cap in zip(signals,limits)]==[s[k] for k in LIB["COUNTS"][2:]]
    assert np.all(diag[[4,10],:len(t)]>.5)
    for ch,k in ((9,"fault_count"),(29,"fallback_count")):
        assert int(np.sum(diag[ch,:len(t)]>.5))==s[k]
    if arm!="fixed":
        _,_,replay=actor_check({"arm":"raw3" if arm=="m_s04" else "dense13"},mat,t,cmd,diag[:,:len(t)],curv,length,net)
        row["actor_error_deg"]=replay
    return row,truth[:,0]


def report_group(pairs,side,arm,phase):
    sel=[r for r in pairs if r["side"]==side and r["comparator"]==arm and r["phase"]==phase]
    if not sel:
        return dict(n=0)
    delta=np.array([r["gain_mm"] for r in sel])
    return dict(n=len(sel),reference_cm=float(np.mean([r["reference_cm"] for r in sel])),
                r06_cm=float(np.mean([r["r06_cm"] for r in sel])),gain_mm=float(np.mean(delta)),
                wins=int(np.sum(delta>0)),ties=int(np.sum(delta==0)),
                min_mm=float(min(delta)),max_mm=float(max(delta)))


def main():
    plan=register();prev={(r["case_id"],r["arm"]):r for r in csv_rows(SOURCE/"phase_scores.csv")}
    nets={"m_s04":metrics.ACT["frozen_network"]()}
    for a,items in plan["source_weights"].items():
        nets[a]={k:np.asarray(v,dtype=np.float32) for k,v in read(Path(items["network_path"])).items()}
    runs=[];paired=[]
    for c in plan["cases"]:
        local={};initial=None
        for arm in ACTORS:
            if arm=="m_s04" and c["side"]=="R":
                continue
            row,x=score_one(c,arm,plan,nets.get(arm),prev.get((c["case_id"],arm)))
            runs.append(row);local[arm]=row
            if x is not None:
                if initial is not None: assert np.max(abs(initial-x))<1e-10,(c["case_id"],arm,np.max(abs(initial-x)))
                initial=x
        for a,b in local.items():
            if a=="r06" or not (b["completed"] and local["r06"]["completed"]):continue
            for p in KEYS:
                val=b[p+"_cm"];r=local["r06"][p+"_cm"]
                paired.append(dict(**c,comparator=a,phase=p,reference_cm=val,r06_cm=r,gain_mm=10*(val-r)))
    assert len(runs)==84
    g={};groups={}
    for side in ("L","R"):
        groups[side]={a:{p:report_group(paired,side,a,p) for p in KEYS} for a in ACTORS if a!="r06" and (a!="m_s04" or side=="L")}
        subset=[r for r in paired if r["speed_mps"]==1.15]
        g[side]=report_group(subset,side,"fixed","arc0_60")
    joint={}
    for p in KEYS:
        rights={r["pair_number"]:r["gain_mm"] for r in paired if r["phase"]==p and r["side"]=="R" and r["comparator"]=="fixed"}
        lefts={r["pair_number"]:r["gain_mm"] for r in paired if r["phase"]==p and r["side"]=="L" and r["comparator"]=="m_s04"}
        joint[p]=sum(rights[i]>0 and lefts[i]>=0 for i in rights.keys()&lefts.keys())
    by_arm={arm:dict(total=len(a),completed=sum(x["completed"] for x in a),operational_pass=sum(bool(x["operational_pass"]) for x in a),
        **{k:sum(x[k] for x in a) for k in LIB["COUNTS"]}) for arm in ACTORS if (a:=[r for r in runs if r["arm"]==arm])}
    write_table(OUT/"phase_scores.csv",runs);write_table(OUT/"paired_gains_mm.csv",paired)
    result=dict(n=len(runs),by_arm=by_arm,by_side=groups,paired_both=joint,gates=g,
                trigger_entry=any(x["n"] and x["gain_mm"]<0 for x in g.values()),protocol_sha256=sha(OUT/"protocol.json"),
                source_scores_sha256=sha(OUT/"phase_scores.csv"),paired_sha256=sha(OUT/"paired_gains_mm.csv"),
                max_actor_error_deg=max(r.get("actor_error_deg",0) for r in runs),terminations=dict(Counter(r["termination"] for r in runs)))
    save(OUT/"baseline_summary.json",result)
    print("Gates",g,"joint",joint,"audited",by_arm)


if __name__=="__main__":
    main()
