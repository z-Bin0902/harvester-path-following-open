"""Drive full native double-Omega episodes, freeze on development, then test all arms."""
import argparse
import fcntl
from pathlib import Path
import re
import numpy as np

from omega_plan import CODE, OUT, PPO_ROUNDS, PRIOR, ROOT, SEARCH_ROUNDS, START, digest, read, register, save
import fleet
from learn import episode, fit, pack, unpack


def job(phase,c,arm,net,folder,sigma=0,noise=0,native=False):
    return dict(fleet.task(phase,c,net,folder,sigma,noise,native,study=OUT),arm=arm)


def record_solver_failure(j,reply):
    message=reply.get("error","")
    if reply.get("identifier")!="Simulink:Solver:Error" or "Nonlinear iteration is not converging" not in message:
        return False
    if j["phase"] not in ("search","train","dev","test"):return False
    folder=Path(j["directory"]);match=re.search(r"at time\s+([\d.eE+-]+)",message)
    reported=match.group(1).rstrip(".") if match else None
    row=dict(phase=j["phase"],arm=j["arm"],case_id=j["scene"]["case_id"],level=j["scene"]["level"],
        safe=False,complete=False,cost=1000,ticks=0,execution_status="SOLVER_ERROR",
        termination="NUMERICAL_NONCONVERGENCE",native_trajectory=False,reported_time_s=float(reported) if reported else None,
        network_sha256=j["network_sha256"],sigma=j["sigma"],noise_seed=j["noise_seed"],
        fault_count=None,fallback_count=None,violations=None,original_error=message)
    save(folder/"result.json",row)
    return True


def run(tasks):
    for j in tasks:
        f=Path(j["directory"])
        if not (f/"result.json").exists() and (f/"request.json").is_file() and read(f/"request.json")==j:
            for ack in sorted(f.glob("ack*.json")):
                reply=read(ack)
                if not reply["ok"] and record_solver_failure(j,reply):break
    fleet.dispatch(tasks,study=OUT,timeout_s=7200,handle_failure=record_solver_failure)


def test_job(c,arm,net):
    return job("test",c,arm,net,OUT/"test"/c["level"]/c["case_id"]/arm,native=True)


def calibration(p):
    c=p["canonical"][-1];drive=p["ppo"][0][0]
    run([test_job(c,a,START) for a in ("mhe","fixed","before")]+
        [job("train",drive,"rl",START,OUT/"pilot"/"exploration",.20,2081941)])
    _,_,reward,s=episode(OUT/"pilot"/"exploration")
    assert abs(reward.sum()+s["cost"])<1e-6
    checks={}
    for arm,prefix in (("mhe","mp5h"),("fixed","f")):
        old=ROOT/"results/mpc_confirm_c1_20261028/matrix"/(prefix+"_k0_s16")
        new=OUT/"test/k0"/c["case_id"]/arm
        a,b=[np.genfromtxt(f/"series.csv",names=True,delimiter=",") for f in (old,new)]
        assert len(a)==len(b),(arm,len(a),len(b))
        checks[arm]={k:float(np.max(abs(a[k]-b[k]))) for k in ("t_s","s_truth_m","ey_truth_m","delta_cmd_rad")}
        # The new wrapper uses the separately-bound nominal plant with the same physics and control options.
        assert checks[arm]["t_s"]<1e-8 and checks[arm]["ey_truth_m"]<2e-4 and checks[arm]["delta_cmd_rad"]<2e-4,checks
    save(OUT/"pilot/checks.json",dict(canonical_replay=checks,training_reward_sum=float(reward.sum()),ticks=len(reward)))
    print("Canonical two-MPC replay verified",checks,flush=True)


def aggregate(cost):
    return .60*float(np.mean(cost))+.40*float(np.max(cost))


def validate(p,name,net):
    base=OUT/"development"/name
    run([job("dev",c,"rl",net,base/c["case_id"]) for c in p["development"]])
    results=[read(base/c["case_id"]/"result.json") for c in p["development"]]
    groups=[[r for r in results if (r["level"]=="k0")==primary] for primary in (True,False)]
    record=dict(name=name,network=str(net),sha256=digest(net),
                nominal_safe=sum(r["safe"] for r in groups[0]),other_safe=sum(r["safe"] for r in groups[1]),
                cost=aggregate([r["cost"] for r in groups[0]]),other_cost=aggregate([r["cost"] for r in groups[1]]),
                costs=[r["cost"] for r in results])
    save(base/"checkpoint.json",record)
    print("Validation",name,record["nominal_safe"],round(record["cost"],3),record["other_safe"],flush=True)
    return record


def rank(item):
    return -item["nominal_safe"],item["cost"],-item["other_safe"],item["other_cost"]


def rescale(gains):
    w=unpack(read(START))
    groups=((0,),(1,),(3,4),(5,7,8),(6,),range(9,13),range(13,18),range(18,22))
    for gain,channels in zip(gains,groups):
        w[0][:,list(channels)]*=np.exp(gain)
    w[4]*=np.exp(gains[-1]);w[5]*=np.exp(gains[-1])
    return pack(w)


def train(p):
    policy=dict(native_error="Simulink:Solver:Error with nonlinear iteration nonconvergence",action="Keep the error and simulator time. Apply original incomplete cost 1000. No solver changes or replay. If PPO lacks any trajectory skip that entire batch; if testing lacks a trajectory retain the condition in completion totals and omit unavailable phases.",
                first_occurrence="search/u02/a1/S02_2",decided_before_ppo_and_blind_testing=True)
    path=OUT/"numerical_handling.json"
    if path.exists():assert read(path)==policy
    else:save(path,policy)
    checkpoints=[validate(p,"initial",START)]
    center=np.zeros(9);net=START;rng=np.random.default_rng(2811338)
    for rnd,batch in enumerate(p["search"],1):
        folder=OUT/"search"/f"u{rnd:02d}"
        scale=.24 if rnd<=4 else .16 if rnd<=8 else .10
        alternatives=[center.copy()]
        for direction in rng.choice([-1.,1.],size=(2,len(center))):
            alternatives.extend([np.clip(center+sign*scale*direction,-.75,.75) for sign in (-1,1)])
        actors=[net]
        for j,gains in enumerate(alternatives[1:],1):
            path=folder/f"actor{j}.json";proposal=rescale(gains)
            if path.exists():assert read(path)==proposal
            else:save(path,proposal)
            actors.append(path)
        run([job("search",c,"rl",actor,folder/f"a{j}"/c["case_id"])
             for c in batch for j,actor in enumerate(actors)])
        costs=[aggregate([read(folder/f"a{j}"/c["case_id"]/"result.json")["cost"] for c in batch]) for j in range(len(actors))]
        best=int(np.argmin(costs))
        if costs[best]>=costs[0]*.998:best=0
        net=actors[best];center=alternatives[best]
        save(folder/"update.json",dict(chosen=best,costs=costs,gains=center.tolist(),network=str(net),sha256=digest(net)))
        if rnd%3==0:checkpoints.append(validate(p,f"search{rnd:02d}",net))
        print("Search",rnd,best,round(costs[best],2),flush=True)
    seed=min(checkpoints,key=rank);net=Path(seed["network"])
    for rnd,batch in enumerate(p["ppo"],1):
        folder=OUT/"ppo"/f"u{rnd:02d}"
        dirs=[folder/c["case_id"] for c in batch]
        sigma=.20 if rnd<=8 else .12
        run([job("train",c,"rl",net,f,sigma,2811339+rnd*100+j) for j,(c,f) in enumerate(zip(batch,dirs))])
        missing=[f.name for f in dirs if read(f/"result.json").get("native_trajectory") is False]
        if missing:
            proposed=read(net);stats=dict(skipped=True,reason="missing native trajectory after numerical nonconvergence",
                missing=missing,complete=sum(read(f/"result.json")["complete"] for f in dirs),ticks=0,episodes=len(dirs))
        else:
            proposed,stats=fit(read(net),dirs,2811339+rnd,sigma)
            stats["skipped"]=False
        next_net=folder/"actor.json"
        if next_net.exists():assert read(next_net)==proposed
        else:save(next_net,proposed)
        stats.update(input_sha256=digest(net),output_sha256=digest(next_net))
        save(folder/"update.json",stats);net=next_net
        if rnd%4==0:checkpoints.append(validate(p,f"ppo{rnd:02d}",net))
        print("PPO",rnd,stats["complete"],flush=True)
    best=min(checkpoints,key=rank)
    changed=[q for q in checkpoints if q["sha256"]!=digest(START)]
    challenger=min(changed,key=rank) if changed else best
    lock=dict(selected=best,challenger=challenger,source_sha256=digest(START),ppo_start=seed["name"],
              search_episodes=SEARCH_ROUNDS*10,ppo_episodes=PPO_ROUNDS*8,imitation_updates=0,
              checkpoints=checkpoints,protocol_sha256=digest(OUT/"protocol.json"),effective_protocol_sha256=digest(OUT/"effective_protocol.json"),
              numerical_handling_sha256=digest(OUT/"numerical_handling.json"))
    save(OUT/"lock.json",lock);print("Locked",best["name"],"trained contender",challenger["name"],flush=True)
    return lock


def final(p,lock):
    chosen=lock["challenger"];net=Path(chosen["network"])
    assert digest(net)==chosen["sha256"] and digest(OUT/"protocol.json")==lock["protocol_sha256"]
    assert digest(OUT/"effective_protocol.json")==lock["effective_protocol_sha256"]
    request=job("export",p["development"][0],"rl",net,OUT/"export")
    request["destination"]=str(OUT/"candidate.mat");run([request])
    tasks=[]
    for c in p["canonical"]+p["test"]:
        for arm in ("mhe","fixed","trained","before"):
            tasks.append(test_job(c,arm,net if arm=="trained" else START))
    run(tasks)
    verify=job("verify",p["development"][0],"rl",net,OUT/"verification")
    verify["expected"]=sum(read(Path(q["directory"])/"result.json").get("native_trajectory",True) for q in tasks if q["arm"]=="trained")
    run([verify])
    save(OUT/"done.json",dict(native_test_records=len(tasks),fresh_conditions=len(p["test"]),
         canonical_conditions=len(p["canonical"]),selected_sha256=digest(net),mat_sha256=digest(OUT/"candidate.mat"),
         lock_sha256=digest(OUT/"lock.json")))


if __name__=="__main__":
    parser=argparse.ArgumentParser();parser.add_argument("mode",choices=("pilot","all","stop"));mode=parser.parse_args().mode
    p=register()
    if mode=="stop":fleet.halt(OUT)
    else:
        with (OUT/"coordinator.lock").open("a") as guard:
            fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
            if not (OUT/"pilot/checks.json").exists():calibration(p)
            if mode=="all":
                lock=read(OUT/"lock.json") if (OUT/"lock.json").exists() else train(p)
                final(p,lock)
