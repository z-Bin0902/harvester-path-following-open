"""Check scenario pairing, noise controls, carried policy state and immutable inputs."""
import csv
import hashlib
from itertools import product

import h5py
import numpy as np
from analyze import ARMS, OUT, ROOT, channel, hashfile, maximum, read, table, write

def main():
    p=read(OUT/"protocol.json"); metrics=read(OUT/"scores/scored.json")["runs"]
    index={(r["id"],r["arm"]):r for r in metrics};rows=[]; events=[]; checks=[]
    assert len(metrics)==96 and len(p["scenes"])==12
    for file,digest in read(OUT/"implementation.json").items():assert hashfile(ROOT/file)==digest
    for item in (p["starting_policy"],p["actor"]):assert hashfile(ROOT/item["file"])==item["sha256"]
    radii={c["geometry"]["radius"] for c in p["scenes"]};assert len(radii)==6
    for c in p["scenes"]:
        group=OUT/"runs"/c["id"];sg=np.loadtxt(group/"fixed/segments.csv",delimiter=",",ndmin=2)
        states=[];prior=[];paired=True
        for a in ARMS:
            folder=group/a;q=index[c["id"],a];d=read(folder/"result.json")
            assert read(folder/"request.json")["scene"]==c
            assert np.allclose(np.loadtxt(folder/"segments.csv",delimiter=",",ndmin=2),sg)
            with h5py.File(folder/"run.mat") as f:
                if not d["known"]:
                    events.append(dict(id=c["id"],arm=a,time_s=q.get("solver_stop_s"),event=q["reason"],value=q.get("detail")))
                    continue
                states.append(d["initial_state"])
                tr=np.genfromtxt(folder/"tracking.csv",names=True,delimiter=",",ndmin=1)
                tt=f["r/logs/truth/t"][()].ravel(); truth=f["r/logs/truth/values"][()];t=tr["time_s"]
                end=f["r/path/totalLength"][()].item()/c["speed_mps"]+30; knots=np.array(p["load_fraction"])*end
                assert maximum(np.interp(t,tt,truth[42])-np.interp(t,knots,c["loads"]))<1e-4
                env=channel(f,"environment",t)
                assert maximum(env[:,2]-np.interp(t,np.array(p["side_fraction"])*end,np.array(p["side_shape"])*c["side_n"]))<1e-4
                fx=f["decl/longitudinal_force"][()]
                assert maximum(env[:,1]-np.interp(t,fx[0],fx[1]))<1e-5
                if a not in ("rl_frozen","rl_probe","rl_online"):
                    nom=d["mpc_prior"]; k=c["controller_level"]
                    design=[1.5 if k in (2,4) else 2.217,.9 if k in (2,4) else .565,
                            np.deg2rad(1.5) if k in (3,4) else 0,np.deg2rad(16)]
                    assert maximum(np.array(nom["actuator"])-design)<1e-10
                    prior.append(nom["theta0"])
                if not d["complete"]:
                    events.append(dict(id=c["id"],arm=a,time_s=float(t[-1]),event=d["termination"],value=q["progress_m"]))
                diag=channel(f,"controller",t)
                for flag,idx in (("fallback",29),("fault",9)):
                    hit=np.flatnonzero(diag[:,idx])
                    assert len(hit)==d["fallback" if flag=="fallback" else "faults"]
                    for k in hit:
                        events.append(dict(id=c["id"],arm=a,time_s=float(t[k]),event=flag,value=float(diag[k,idx]),
                            station_m=float(tr["truth_station_m"][k]),solver_exit=float(diag[k,6])))
                cmd=channel(f,"applied",t)[:,0];sel=tt<=d["logical_time_s"]+1e-9
                metrics_to_test=(("command_angle","uMax",t,cmd),("command_rate","rateMax",t,np.diff(cmd,prepend=0)/.2),
                    ("actual_angle","deltaPhysicalMax",tt[sel],truth[6,sel]),("actual_rate","physicalRateMax",tt[sel],truth[7,sel]))
                for (name,key,time,values),expected_count in zip(metrics_to_test,d["violations"]):
                    limit=f["r/analysis_meta/"+key][()].item()
                    bad=np.flatnonzero(abs(values)>limit+1e-9)
                    assert len(bad)==expected_count,(c["id"],a,name,len(bad),expected_count)
                    for k in bad:
                        events.append(dict(id=c["id"],arm=a,time_s=float(time[k]),event=name,value=float(values[k]),
                            limit_rad_or_rad_s=limit,station_m=float(np.interp(time[k],t,tr["truth_station_m"]))))
            if a.endswith("_online") and len(sg)==17:
                l=np.genfromtxt(folder/"learning.csv",names=True,delimiter=",",ndmin=1)
                def ver(k):
                    idx=np.flatnonzero(l["measured_station_m"]>=sg[k,0]);return int(l["policy_version"][idx[0]]) if len(idx) else None
                v1,v2=ver(8),ver(9)
                if v1 is not None and v2 is not None:assert v2>=v1>0
                checks.append(dict(id=c["id"],arm=a,version_first_exit=v1,version_second_entry=v2))
        assert maximum(np.ptp(np.array(states),axis=0))<1e-7
        if prior:assert maximum(np.ptp(np.array(prior),axis=0))<1e-7
        for fam in ("rl","fusion"):
            pa=group/(fam+"_online");pb=group/(fam+"_probe")
            A=np.genfromtxt(pa/"learning.csv",names=True,delimiter=",",ndmin=1)
            B=np.genfromtxt(pb/"learning.csv",names=True,delimiter=",",ndmin=1)
            n=min(len(A),len(B));first=np.flatnonzero(A["policy_version"][:n]>0)
            pre=int(first[0]) if len(first) else n
            assert n and pre and maximum(A["exploration"][:n]-B["exploration"][:n])<1e-10
            delta=maximum(A["issued_rad"][:pre]-B["issued_rad"][:pre])
            assert delta<1e-7,(c["id"],fam,delta)
            same=maximum(A["measured_error_m"][:pre]-B["measured_error_m"][:pre])
            assert same<1e-7,(c["id"],fam,same)
            rows.append(dict(id=c["id"],arm=fam,shared_noise_ticks=n,identical_preupdate_ticks=pre,
                             preupdate_command_max_rad=delta,preupdate_error_max_m=same))
    for a in ARMS:
        byroute={(c["route"],c["condition"]):c for c in p["scenes"]}
        for route in sorted({c["route"] for c in p["scenes"]}):
            b,g=byroute[route,"nom"],byroute[route,"gap"]
            assert all(b[k]==g[k] for k in ("geometry","path","seed","noise_seed","ey_m","heading_deg","s0","speed_mps","sensor"))
            assert all(b[k]!=g[k] for k in ("tire","wn","zeta","nom_tire","controller_level","loads","side_n","force_n"))
    out=OUT/"scores";table(out/"paired_noise_audit.csv",rows)
    table(out/"turn_policy_versions.csv",checks)
    table(out/"incidents.csv",events,fields=["id","arm","time_s","event","value","limit_rad_or_rad_s","station_m","solver_exit"])
    write(OUT/"verification.json",dict(runs=len(metrics),distinct_routes=6,rounds=3,gate_pairs=len(rows),
        checkpoint_sha256=p["starting_policy"]["sha256"],protocol_sha256=hashfile(OUT/"protocol.json"),
        worst_preupdate_command_rad=max(r["preupdate_command_max_rad"] for r in rows),
        worst_preupdate_sensor_error_m=max(r["preupdate_error_max_m"] for r in rows),
        native_replayed=sum(q.get("peak_replay_error_rad") is not None for q in metrics),
        worst_actuator_command_replay_rad=max(q.get("peak_replay_error_rad",0) for q in metrics),
        native_fusion_replayed=sum(q.get("max_mix_error_rad") is not None for q in metrics),
        max_mix_replay_rad=max(q.get("max_mix_error_rad",0) for q in metrics),
        max_replayed_reward_error=max(q.get("reward_replay_max",0) for q in metrics),
        max_replayed_head_weight_error=max(q.get("head_replay_max",0) for q in metrics),
        carried_second_turn=sum(q["version_second_entry"] is not None for q in checks),
        logged_updates=sum(q["updates"] for q in metrics),total_effective_steering_ticks=sum(q.get("changed_issued_ticks") or 0 for q in metrics)))
    print("Verified matched design, causal updates, gating and actuator commands")
if __name__=="__main__":main()
