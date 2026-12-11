"""Paired assessment from native sensor, estimator, actuator and analysis-only truth."""
import argparse
import csv
import hashlib
import itertools
from pathlib import Path
import sys

import h5py
import numpy as np

from study import ARMS, CODE, OUT, ROOT, hashfile, read, write
from score_final import native_error, phase_masks, series, table

LABELS=dict(fixed="Fixed-MPC",mhe="MHE-MPC",rl_frozen="独立 RL · 冻结",rl_probe="独立 RL · 仅探索",
            rl_online="独立 RL · 在线",fusion_frozen="融合 · 冻结",fusion_probe="融合 · 仅探索",fusion_online="融合 · 在线")
PHASES=("whole","initial","straight","turn","middle","switch","exit","turn1","turn2","exit1","exit2","switch1","switch2","switch3","switch4")
def maximum(x): return float(np.max(np.abs(x),initial=0.))
def rms(x): return float(np.sqrt(np.mean(x*x)))
def average(x): return float(np.mean(x)) if len(x) else None

def clock_indices(arr,t):
    times=np.asarray(arr).ravel(); t=np.asarray(t)
    j=np.searchsorted(times,t+1e-9,side="right")-1
    assert np.all(j>=0) and maximum(times[j]-t)<1e-7
    return j

def channel(f,name,t):
    node=f["r/logs/"+name]
    idx=clock_indices(node["t"][()],t)
    return np.asarray(node["values"][()]).reshape(-1,node["t"].size).T[idx]

def crossing(t,s,bound):
    ix=np.flatnonzero(s>=bound)
    if not len(ix):return None
    i=ix[0]
    return float(t[i] if i==0 else np.interp(bound,s[i-1:i+1],t[i-1:i+1]))

def recovery(t,e,start):
    if start is None or t[-1]<start+6-1e-9:return None,None
    end=start+6; keep=(t>start+1e-9)&(t<end-1e-9)
    tt=np.r_[start,t[keep],end]; ee=np.interp(tt,t,e)
    out=np.flatnonzero(abs(ee)>5+1e-9)
    if not len(out):return True,0.
    i=out[-1]
    if i==len(ee)-1:return False,None
    entry=tt[i]+(tt[i+1]-tt[i])*(np.copysign(5,ee[i])-ee[i])/(ee[i+1]-ee[i])
    return (True,float(entry-start)) if end-entry>=1-1e-9 else (False,None)

def bounds(sg):
    if len(sg)==17:return [(sg[i,0],sg[i+7,0]) for i in (1,9)]
    return [(x[0],x[0]+x[1]) for x in sg if np.any(abs(x[2:])>1e-10)]

def measured_cost(times,valid,st,error_m,sg,c,p):
    turn=np.zeros(len(st),bool); ex=turn.copy()
    for start,end in bounds(sg):
        turn |= (st>=start)&(st<end)
        arrived=np.flatnonzero(valid & (st>=end))
        if len(arrived):
            first=times[arrived[0]];ex|=(times>=first)&(times<first+6-1e-9)
    ex &= ~turn
    sw=np.zeros((len(st),4),bool)
    if len(sg)==17:
        for j,idx in enumerate((3,5,11,13)):sw[:,j]=(st>=sg[idx,0])&(st<sg[idx,:2].sum())
    m=np.column_stack((times<6-1e-9,(times>=6-1e-9)&~turn&~ex,turn,ex,turn|ex,sw.any(axis=1),sw))&valid[:,None]
    cm=100*error_m
    v=np.sqrt(np.cumsum(np.where(m,cm[:,None]**2,0),axis=0)/np.maximum(1,np.cumsum(m,axis=0)))
    if c["speed_mps"]==2:
        cost=.48*v[:,6:].mean(axis=1)+.17*v[:,6:].max(axis=1)+.24*v[:,3]+.08*v[:,2]+.02*v[:,1]+.01*v[:,0]
    else:cost=.62*v[:,4]+.25*v[:,3]+.08*v[:,5]+.04*v[:,1]+.01*v[:,0]
    return cost*p["scales"][str(c["speed_mps"])]

def replay_learning(ticks,moves,P,N,heads,c,p,folder,curve=None,anchor=None):
    sg=np.loadtxt(folder/"segments.csv",delimiter=",",ndmin=2)
    times=ticks["time_s"]; valid=ticks["valid"]>.5
    cost=measured_cost(times,valid,ticks["measured_station_m"],ticks["measured_error_m"],sg,c,p)
    if anchor is None:anchor=heads[0]
    reward=-np.diff(np.r_[0.,cost]);reward_diff=maximum(reward-ticks["reward_since_last_tick"])
    assert reward_diff<1e-7,(folder,reward_diff)
    cfg=p["learner"]; sigma=cfg["sigma"]
    worst=0.
    for time,first,last,n,step,kl,version in moves:
        j=clock_indices(times,[time])[0];ix=np.arange(j-cfg["window"],j);ver=int(version)-1
        returns=np.zeros(len(ix));g=0.
        for k in reversed(range(len(ix))):
            i=ix[k];g=reward[i+1]+cfg["gamma"]*g if valid[i] and valid[i+1] else 0.
            returns[k]=g
        sel=valid[ix]&valid[ix+1]&(ticks["alpha"][ix]>1e-12)&(ticks["policy_version"][ix]==ver)
        x=ix[sel];assert len(x)==int(n)
        adv=returns[sel];adv=(adv-adv.mean())/np.std(adv)
        h=heads[ver].copy();behavior=ticks["learned_mu"][x];sample=ticks["sample_before_clip"][x]
        def mean(head):return .5*(np.tanh(P[x]@head)-np.tanh(N[x]@head))
        off=behavior-mean(h)
        for _ in range(cfg["epochs"]):
            a=np.tanh(P[x]@h);b=np.tanh(N[x]@h);mu=.5*(a-b)+off
            ratio=np.exp(np.clip(((sample-behavior)**2-(sample-mu)**2)/(2*sigma*sigma),-30,30))
            active=~(((adv>0)&(ratio>1+cfg["clip"]))|((adv<0)&(ratio<1-cfg["clip"])))
            jac=.5*(P[x]*(1-a*a)[:,None]-N[x]*(1-b*b)[:,None])
            grad=jac.T@(active*ratio*adv*(sample-mu)/(sigma*sigma))/len(x)
            dh=cfg["learning_rate"]*grad/max(1,np.linalg.norm(grad))
            for k in range(12):
                proposal=h+dh/(2**k); d=proposal-anchor
                proposal=anchor+d*min(1,cfg["max_head_norm"]/max(np.linalg.norm(d),1e-16))
                if np.mean((mean(proposal)+off-behavior)**2)/(2*sigma*sigma)<=cfg["max_kl"]:
                    h=proposal;break
        worst=max(worst,maximum(h-heads[ver+1]))
        if curve is not None:
            stored_mu=mean(heads[ver+1])+off
            log_ratio=((sample-behavior)**2-(sample-stored_mu)**2)/(2*sigma*sigma)
            ratio=np.exp(np.clip(log_ratio,-30,30))
            clipped=np.clip(ratio,1-cfg["clip"],1+cfg["clip"])
            checked_kl=np.mean((stored_mu-behavior)**2)/(2*sigma*sigma)
            assert abs(checked_kl-kl)<1e-8
            curve.append(dict(version=int(version),time_s=time,first_action_s=first,last_action_s=last,
                              eligible_actions=int(n),actor_loss_before=-adv.mean(),
                              actor_loss_after=-np.minimum(ratio*adv,clipped*adv).mean(),
                              mean_observed_window_return=returns[sel].mean(),kl=checked_kl))
    assert worst<2e-7,(folder,worst)
    return reward_diff,worst

def audit_learning(f,folder,arm,t,cmd,authority,plan,curve=None,expected_head=None):
    ticks=np.genfromtxt(folder/"learning.csv",delimiter=",",names=True,ndmin=1)
    i=clock_indices(t,ticks["time_s"]); valid=ticks["valid"]>.5; alpha=ticks["alpha"]
    assert maximum(ticks["issued_rad"]-cmd[i])<1e-9
    assert maximum(ticks["previous_rad"]-np.r_[0.,cmd[:-1]][i])<1e-9
    th=np.asarray(f["learned/heads"][()]).reshape(-1,65); original=plan["weights"]
    w={k:np.asarray(v) for k,v in original.items()}; initial=np.r_[w["w3"].ravel(),w["b3"].item()]
    assert maximum(th[0]-(initial if expected_head is None else expected_head))<1e-12
    if authority is None:
        obs=channel(f,"policy_trace",ticks["time_s"])[:,:22]
    else:
        obs=authority[i,18:40]
        assert maximum(alpha-authority[i,6])<1e-12
    def features(obs):
        h=np.maximum(0,obs@w["w1"].T+w["b1"].ravel())
        return np.column_stack((np.maximum(0,h@w["w2"].T+w["b2"].ravel()),np.ones(len(obs))))
    signs=-np.ones(22);signs[2]=1
    pos=features(obs);neg=features(obs*signs);version=ticks["policy_version"].astype(int)
    base=(np.tanh(pos@initial)-np.tanh(neg@initial))*.5
    mu=(np.tanh(np.sum(pos*th[version],axis=1))-np.tanh(np.sum(neg*th[version],axis=1)))*.5
    assert maximum(base[valid]-ticks["released_mu"][valid])<2e-6
    assert maximum((mu-base)[valid]-(ticks["learned_mu"]-ticks["released_mu"])[valid])<1e-8
    moves=np.loadtxt(folder/"updates.csv",delimiter=",",skiprows=1,ndmin=2) if np.any(ticks["updated_after_command"]) else np.empty((0,7))
    if len(moves):
        assert np.all(moves[:,2]<moves[:,0]) and np.all(moves[:,3]>=plan["learner"]["min_samples"])
        assert np.all(moves[:,5]<=plan["learner"]["max_kl"]+1e-9)
        for time,first,last,n,step,kl,ver in moves:
            accepted=(ticks["time_s"]>=first-1e-9)&(ticks["time_s"]<=last+1e-9)&valid&(alpha>0)&(version==int(ver)-1)
            assert np.count_nonzero(accepted)>=n
            uj=clock_indices(ticks["time_s"],[time])[0]
            assert version[uj]==int(ver)-1 and ticks["updated_after_command"][uj]==int(ver)
            if uj+1<len(ticks):assert version[uj+1]==int(ver)
    if not arm.endswith("_online"):
        assert not len(moves) and np.max(version)==0
    if arm.endswith("_frozen"):assert maximum(ticks["exploration"])==0.
    reward_err,head_err=replay_learning(ticks,moves,pos,neg,th,read(folder/"request.json")["scene"],plan,folder,curve,initial)
    limit=np.deg2rad(32);inc=np.deg2rad(3.2);prev=ticks["previous_rad"]
    old_a=np.clip(ticks["released_mu"]+ticks["exploration"],-1,1)*valid
    new_a=np.clip(ticks["learned_mu"]+ticks["exploration"],-1,1)*valid
    assert maximum(new_a-ticks["action"])<1e-10
    old_rl=np.clip(prev+inc*old_a,-limit,limit); new_rl=np.clip(prev+inc*new_a,-limit,limit)
    if authority is None:
        actual=new_rl;counterfactual=old_rl
    else:
        active=alpha>0
        assert maximum(new_rl-authority[i,3])<1e-10
        actual=np.where(active,(1-alpha)*authority[i,2]+alpha*new_rl,cmd[i])
        counterfactual=np.where(active,(1-alpha)*authority[i,2]+alpha*old_rl,cmd[i])
    assert maximum(actual-cmd[i])<1e-9
    delta=np.abs(counterfactual-actual); changed=(delta>1e-8)
    return dict(learn_ticks=len(ticks),updates=len(moves),first_update_s=float(moves[0,0]) if len(moves) else None,
                active_ticks=int(np.count_nonzero(alpha>0)),changed_issued_ticks=int(np.sum(changed)),
                max_change_same_state_deg=float(np.rad2deg(maximum(delta))),
                max_head_l2=float(np.max(ticks["head_delta_l2"])),max_kl=maximum(moves[:,5]),
                used_samples=int(moves[:,3].sum()),peak_replay_error_rad=maximum(actual-cmd[i]),
                reward_replay_max=reward_err,head_replay_max=head_err)

def score(c,arm,plan,*,folder=None,curve=None,expected_head=None):
    if folder is None:folder=OUT/"runs"/c["id"]/arm
    summary=read(folder/"result.json")
    assert read(folder/"request.json")["scene"]==c and summary["study_hash"]==plan["hash"]
    assert summary["policy_sha256"]==plan["starting_policy"]["sha256"]
    sg=np.loadtxt(folder/"segments.csv",delimiter=",",ndmin=2)
    turns=bounds(sg)
    q=dict(id=c["id"],route=c["route"],round=c["round"],condition=c["condition"],arm=arm,path=c["path"],
           speed=c["speed_mps"],known=summary["known"],complete=summary["complete"],clean=summary["safe"],
           reason=summary["termination"],faults=summary.get("faults"),fallback=summary.get("fallback"),
           angle_rate_violations=sum(summary["violations"]) if "violations" in summary else None,
           clock_s=summary["wall_s"],planned_exits=len(turns),observed_exits=0,retained=0,updates=summary["updates"],
           changed_issued_ticks=None,partial_cm=None,whole_cm=None,whole_peak_cm=None,turn_cm=None,exit_cm=None)
    ex=[dict(id=c["id"],route=c["route"],condition=c["condition"],arm=arm,turn=j+1,
             turn_start_m=x,turn_end_m=y,arc_in_m=float(sg[4+8*j,0]) if len(sg)==17 else None,
             arc_out_m=float(sg[5+8*j,0]) if len(sg)==17 else None,turn_rms_cm=None,peak_cm=None,
             exit_rms_cm=None,exit_start_s=None,observed=False,retained=False,return_s=None) for j,(x,y) in enumerate(turns)]
    if not q["known"]:
        cause,msg,stop=native_error(folder,summary);q.update(reason=cause,detail=msg,solver_stop_s=stop)
        return q,ex,[]
    ser=series(folder); t=ser["t_s"]; s=ser["s_truth_m"]; ey=ser["ey_truth_m"]*100; cmd=ser["delta_cmd_rad"]
    assert np.allclose(t,np.arange(len(t))*.2,atol=1e-8,rtol=0)
    assert abs(ey[0]-100*c["ey_m"])<1e-6
    masks,ended=phase_masks(t,s,sg,q["complete"])
    phases=[]
    for phase in PHASES:
        if not ended[phase] or not masks[phase].any():continue
        vals=ey[masks[phase]]; rr=rms(vals);pk=maximum(vals)
        q[phase+"_cm"]=rr;q[phase+"_peak_cm"]=pk
        phases.append(dict(id=c["id"],route=c["route"],condition=c["condition"],arm=arm,phase=phase,
                           ticks=len(vals),rms_cm=rr,peak_cm=pk,within5_pct=100*float(np.mean(abs(vals)<=5))))
    for j,v in enumerate(ex,1):
        start=crossing(t,s,v["turn_end_m"]); recovered,delay=recovery(t,ey,start)
        v.update(turn_rms_cm=q.get(f"turn{j}_cm"),peak_cm=q.get(f"turn{j}_peak_cm"),exit_rms_cm=q.get(f"exit{j}_cm"),
                 exit_start_s=start,observed=recovered is not None,retained=recovered is True,return_s=delay)
        q["observed_exits"]+=int(v["observed"]);q["retained"]+=int(v["retained"])
    q.update(partial_cm=rms(ey),logical_end_s=float(t[-1]),progress_m=float(s[-1]),length_m=float(sum(sg[:,1])))
    with h5py.File(folder/"run.mat") as f:
        tt=f["r/logs/truth/t"][()].ravel(); tru=f["r/logs/truth/values"][()]
        psi=np.interp(t,tt,np.unwrap(tru[2])); lever=f["r/refCfg/controlPointX"][()].item()-np.interp(t,tt,tru[39])
        hx=np.interp(t,tt,tru[0])+lever*np.cos(psi);hy=np.interp(t,tt,tru[1])+lever*np.sin(psi)
        signed=-(hx-ser["ref_x_m"])*np.sin(ser["ref_psi_rad"])+(hy-ser["ref_y_m"])*np.cos(ser["ref_psi_rad"])
        assert maximum(100*signed-ey)<1e-5
        plant=channel(f,"applied",t)[:,0];diag=channel(f,"controller",t)
        assert maximum(plant-cmd)<1e-9 and maximum(plant-diag[:,12])<1e-9
        extra=[];additional=[]
        if arm.startswith("fusion"):
            z=channel(f,"authority",t);aw=z[:,6]; assert maximum(z[:,4]-cmd)<1e-9
            valid=z[:,13]>.5;assert maximum((1-aw[valid])*z[valid,2]+aw[valid]*z[valid,3]-cmd[valid])<1e-9
            q["max_mix_error_rad"]=maximum((1-aw[valid])*z[valid,2]+aw[valid]*z[valid,3]-cmd[valid])
            extra=["mpc_bounded_rad","rl_candidate_rad","rl_weight","handoff_stage"];additional=[z[:,2],z[:,3],aw,z[:,-1]]
        else:z=None
        if arm not in ("fixed","mhe"):q.update(audit_learning(f,folder,arm,t,cmd,z,plan,curve,expected_head))
        wheel=np.interp(t,tt,tru[6])
        cols=["time_s","truth_station_m","header_x_m","header_y_m","ref_x_m","ref_y_m","signed_error_cm","issued_rad","actual_rear_rad",*extra]
        rows=[t,s,hx,hy,ser["ref_x_m"],ser["ref_y_m"],ey,cmd,wheel,*additional]
        np.savetxt(folder/"tracking.csv",np.column_stack(rows),delimiter=",",header=",".join(cols),comments="",fmt="%.12g")
        q["actuator_rms_deg"]=rms(np.rad2deg(cmd-wheel))
    return q,ex,phases

def compare(runs):
    lookup={(x["id"],x["arm"]):x for x in runs}; pairs=[]
    for condition in ("gap","nom"):
        for family in ("rl","fusion"):
            for control in ("frozen","probe"):
                a=family+"_online"; b=family+"_"+control
                for field in ("whole_cm","turn_cm","exit_cm","whole_peak_cm","middle_cm","straight_cm"):
                    paired=[(x,lookup.get((x["id"],b))) for x in runs if x["condition"]==condition and x["arm"]==a]
                    paired=[(x,y) for x,y in paired if y and x.get(field) is not None and y.get(field) is not None]
                    d=[x[field]-y[field] for x,y in paired]
                    pairs.append(dict(condition=condition,online=a,control=b,metric=field,n=len(d),
                        online_mean=average([x[field] for x,y in paired]),base_mean=average([y[field] for x,y in paired]),
                        delta_cm=average(d),wins=sum(v<-.000001 for v in d),routes=" ".join(x["route"] for x,y in paired)))
    return pairs

def main(partial=False):
    p=read(OUT/"protocol.json");p.update(hash=hashfile(OUT/"protocol.json"),weights=read(ROOT/p["actor"]["file"]))
    runs=[];exits=[];ph=[]
    for c in p["scenes"]:
        for a in ARMS:
            if partial and not (OUT/"runs"/c["id"]/a/"result.json").exists():continue
            q,e,ps=score(c,a,p); runs.append(q);exits.extend(e);ph.extend(ps)
    dest=OUT/("interim" if partial else "scores");dest.mkdir(exist_ok=True)
    table(dest/"runs.csv",runs);table(dest/"exits.csv",exits);table(dest/"phases.csv",ph)
    pairs=compare(runs);table(dest/"paired_learning.csv",pairs)
    if not partial: assert len(runs)==96 and len(exits)==160
    write(dest/"scored.json",dict(runs=runs,exits=exits,paired=pairs))
    print(f"Audited {len(runs)} native runs",flush=True)

if __name__=="__main__":
    a=argparse.ArgumentParser();a.add_argument("--partial",action="store_true")
    main(a.parse_args().partial)
