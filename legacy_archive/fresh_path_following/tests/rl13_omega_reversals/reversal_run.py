"""Train a single frozen actor, lock with development data, then dispatch four-way testing."""
import argparse
import fcntl
from pathlib import Path

import numpy as np

from reversal_jobs import calibration, dev_jobs, job, run
from reversal_learning import measured, task_episode, transform
from reversal_plan import OUT, PREVIOUS, SEARCH_DIRECTIONS, SEEDS, SPEEDS, START, digest, read, register, save
from learn import fit, pack, unpack
import fleet


def persist_network(path, weights):
    if path.exists():
        assert read(path)==weights,path
    else:
        save(path,weights)
    return path


def validation(p,name,net,baseline=None):
    jobs=dev_jobs(p,name,net)
    run(jobs)
    rows=[measured(j["directory"]) for j in jobs]
    def number(r,key):
        return r[key] if r["safe"] else 1000.
    means={}
    for v in SPEEDS:
        group=[r for r in rows if r["speed"]==v]
        assert len(group)==3
        means[str(v)]={k:float(np.mean([number(r,k) for r in group])) for k in ("switch","turns")}
    high=[r for r in rows if r["speed"]==2.]
    individual=[float(np.mean([r["segments"][i] if r["safe"] else 1000. for r in high])) for i in range(4)]
    target=.75*means["2.0"]["switch"]+.25*max(individual)
    guard=[]
    for v in SPEEDS:
        for key in (("turns",) if v==2. else ("turns","switch")):
            value=means[str(v)][key]
            old=baseline["means"][str(v)][key] if baseline is not None else value
            guard.append(dict(speed=v,metric=key,mean_cm=value,before_cm=old,delta_cm=value-old,
                              relative=(value-old)/max(old,1e-6)))
    clean=sum(r["safe"] for r in rows)
    record=dict(name=name,network=str(net),sha256=digest(net),clean=clean,total=len(rows),means=means,
                high_by_window=individual,high_target=target,guard=guard,
                eligible=bool(clean==len(rows) and max(g["delta_cm"] for g in guard)<=1e-6),
                max_guard_regression=max(0.,max(g["relative"] for g in guard)))
    save(OUT/"development"/name/"checkpoint.json",record)
    print(f"Development {name}: clean {clean}/12, high reversals {means['2.0']['switch']:.3f} cm, guard {record['eligible']}",flush=True)
    return record


def rank(q):
    return (-q["clean"],not q["eligible"],0. if q["eligible"] else q["max_guard_regression"],q["high_target"])


def search(p,base):
    rng=np.random.default_rng(SEEDS["search"])
    records=[];center=np.zeros(10);network=START
    assert transform(center)==read(START)
    for update,cases in enumerate(p["search"],1):
        area=OUT/"search"/f"u{update:02d}"
        steps=np.array([.25,.23,.20,.24,.24,.23,.22,.30,.48,.37])
        steps*=1. if update<=6 else .70 if update<=12 else .46
        directions=rng.choice([-1.,1.],size=(SEARCH_DIRECTIONS,10))
        if update==1:
            directions=np.eye(10)[[7,8,9]]
        else:
            directions[0]=np.eye(10)[(update-2)%10]
        trial=[center]
        for direction in directions:
            trial.extend(np.clip(center+sign*steps*direction,-1.20,1.20) for sign in (-1,1))
        nets=[network]+[persist_network(area/f"actor{j}.json",transform(x)) for j,x in enumerate(trial[1:],1)]
        requests=[job("search",c,"rl",net,area/f"a{j}"/c["case_id"])
                  for c in cases for j,net in enumerate(nets)]
        anchor=None
        if cases[-1]["speed_mps"]<2:
            c=cases[-1]
            anchor=job("search",c,"rl",START,area/"retention_before"/c["case_id"])
            requests.append(anchor)
        run(requests)
        reference=measured(anchor["directory"]) if anchor is not None else None
        objectives=[]
        for j in range(len(nets)):
            scores=[measured(area/f"a{j}"/c["case_id"]) for c in cases]
            high=[r["cost"] for r in scores if r["speed"]==2.]
            value=.7*np.mean(high)+.3*max(high)
            if reference:
                low=scores[-1]
                if not low["safe"] or not reference["safe"]:
                    value+=1000. if not low["safe"] else .18*low["base_cost"]
                else:
                    value+=(.18*low["base_cost"]+3.*max(0.,low["turns"]-reference["turns"])
                            +1.5*max(0.,low["switch"]-reference["switch"]))
            objectives.append(float(value))
        selected=int(np.argmin(objectives))
        if objectives[selected]>=.998*objectives[0]:
            selected=0
        center=trial[selected];network=nets[selected]
        save(area/"update.json",dict(selected=selected,scores=objectives,center=center.tolist(),
             network=str(network),sha256=digest(network),anchor_cost=reference["base_cost"] if reference else None))
        if update in p["schedule"]["search_checks"]:
            records.append(validation(p,f"search{update:02d}",network,base))
        print("Search",update,selected,round(objectives[selected],3),flush=True)
    return records


def ppo(p,base,seed_policy):
    records=[];network=Path(seed_policy["network"])
    for update,cases in enumerate(p["ppo"],1):
        area=OUT/"ppo"/f"u{update:02d}"
        folders=[area/c["case_id"] for c in cases]
        sigma=p["schedule"]["sigma"][(update-1)//8]
        requests=[job("train",c,"rl",network,d,sigma=sigma,seed=SEEDS["exploration"]+update*100+j) for j,(c,d) in enumerate(zip(cases,folders))]
        run(requests)
        missing=[f.name for f in folders if read(f/"result.json").get("native_trajectory") is False]
        if missing:
            weights=read(network);stats=dict(skipped=True,missing=missing,ticks=0)
        else:
            weights,stats=fit(read(network),folders,SEEDS["ppo"]+update,sigma,episode_loader=task_episode)
            stats["skipped"]=False
        next_policy=persist_network(area/"actor.json",weights)
        stats.update(input_sha256=digest(network),output_sha256=digest(next_policy))
        save(area/"update.json",stats);network=next_policy
        if update in p["schedule"]["ppo_checks"]:
            records.append(validation(p,f"ppo{update:02d}",network,base))
        print("PPO",update,stats["ticks"],flush=True)
    return records


def train(p):
    base=validation(p,"before",START)
    all_checks=[base,*search(p,base)]
    ppo_start=min(all_checks,key=rank)
    all_checks.extend(ppo(p,base,ppo_start))
    changed=[q for q in all_checks if q["sha256"]!=digest(START)]
    assert changed
    fastest=min(changed,key=lambda q:(-q["clean"],q["high_target"]))
    old=unpack(read(START));new=unpack(read(fastest["network"]))
    for frac in (.25,.50,.75):
        name=f"blend{int(100*frac):02d}"
        weights=pack([a+frac*(b-a) for a,b in zip(old,new)])
        file=persist_network(OUT/"blends"/(name+".json"),weights)
        all_checks.append(validation(p,name,file,base))
    winner=min(all_checks,key=rank)
    trained=min((q for q in all_checks if q["sha256"]!=digest(START)),key=rank)
    lock=dict(selected=winner,test_trained=trained,source_sha256=digest(START),ppo_start=ppo_start["name"],
              blend_parent=fastest["name"],checkpoints=all_checks,protocol_sha256=digest(OUT/"protocol.json"),
              imitation_updates=0,training_rollouts=sum(len(b)*(1+2*SEARCH_DIRECTIONS) for b in p["search"])+sum(map(len,p["ppo"])),
              separate_low_reference_rollouts=sum(b[-1]["speed_mps"]<2 for b in p["search"]))
    save(OUT/"lock.json",lock)
    print("Lock",winner["name"],trained["name"],trained["sha256"],flush=True)
    return lock


def test(p,lock):
    where=OUT/"test"
    assert lock["protocol_sha256"]==digest(OUT/"protocol.json") and lock["source_sha256"]==digest(START)
    net=Path(lock["test_trained"]["network"])
    assert digest(net)==lock["test_trained"]["sha256"]
    export=job("export",p["development"][0],"rl",net,OUT/"export")
    export["destination"]=str(OUT/"candidate.mat");run([export])
    requests=[]
    # Low-speed MHE runs take longest. Interleave them with the three shorter arms.
    cases=sorted(p["test"],key=lambda c:(c["speed_mps"],c["case_id"]))
    for c in cases:
        for arm in ("mhe","fixed","before","trained"):
            requests.append(job("test",c,arm,net if arm=="trained" else START,
                                where/c["level"]/c["case_id"]/arm,native=True))
    run(requests)
    check=job("verify",p["development"][0],"rl",net,OUT/"verification")
    check["expected"]=sum(read(Path(r["directory"])/"result.json").get("native_trajectory",True)
                          for r in requests if r["arm"]=="trained")
    run([check])
    save(OUT/"done.json",dict(conditions=len(cases),runs=len(requests),lock_sha256=digest(OUT/"lock.json"),
         mat_sha256=digest(OUT/"candidate.mat"),network_sha256=digest(net),source_mat_sha256=digest(PREVIOUS/"candidate.mat")))


if __name__=="__main__":
    args=argparse.ArgumentParser();args.add_argument("mode",choices=("all","stop"));mode=args.parse_args().mode
    p=register()
    if mode=="stop":
        fleet.halt(OUT)
    else:
        with (OUT/"coordinator.lock").open("a") as guard:
            fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
            native_check=read(OUT/"native_geometry.json")
            assert native_check["protocol_sha256"]==digest(OUT/"protocol.json") and native_check["count"]==len(read(OUT/"geometry_cases.json"))
            if not (OUT/"pilot/checks.json").exists():
                calibration(p)
            lock=read(OUT/"lock.json") if (OUT/"lock.json").exists() else train(p)
            test(p,lock)
