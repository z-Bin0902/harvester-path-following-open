"""Train independent PPO policies from R06, freeze on development, then run blind."""
import argparse
import fcntl
from pathlib import Path
import numpy as np

from design import CHECK, EPISODES, MAX_UPDATES, MIN_UPDATES, OUT, R06, SEEDS, SOURCE, digest, read, register, save
from fleet import dispatch, task
from learn import backward, episode, fit, forward, unpack


def weights(seed,rnd):
    return SOURCE if rnd==0 else OUT/"policies"/f"s{seed}_u{rnd:02d}.json"


def checkpoint_dir(seed,rnd):
    return OUT/"dev"/("base" if rnd==0 else f"s{seed}_u{rnd:02d}")


def evaluate_development(plan,rnd):
    jobs=[]
    seeds=SEEDS if rnd else (0,)
    for c in plan["dev"]:
        for seed in seeds:
            jobs.append(task("dev",c,weights(seed,rnd),checkpoint_dir(seed,rnd)/c["case_id"]))
    dispatch(jobs)
    scores=[]
    for seed in seeds:
        items=[read(checkpoint_dir(seed,rnd)/c["case_id"]/"result.json") for c in plan["dev"]]
        costs=[r["cost"] for r in items]
        scores.append(dict(seed=seed,update=rnd,cost=.6*float(np.mean(costs))+.4*max(costs),
            complete=sum(s["complete"] for s in items),safe=sum(s["safe"] for s in items),
            nominal_safe=all(s["safe"] for s in items if s["level"]=="k0"),
            nominal_mean=float(np.mean([s["cost"] for s in items if s["level"]=="k0"])),costs=costs,
            network=str(weights(seed,rnd)),sha256=digest(weights(seed,rnd))))
    save(OUT/"development"/f"u{rnd:02d}.json",scores)
    print("Development",[(s["seed"],s["update"],s["safe"],round(s["cost"],3)) for s in scores],flush=True)
    return scores


def key(s):
    return (not s["nominal_safe"],s["cost"],s["update"],s["seed"])


def verify_gradient():
    f=OUT/"pilot/exploration_a"
    x,a,_,_=episode(f)
    x=x[::11];base=unpack(read(SOURCE));mu,tape=forward(x,base)
    rng=np.random.default_rng(6031);target=rng.normal(size=len(x))/len(x);g=backward(tape,base,target)
    direction=[rng.normal(size=v.shape)*.08 for v in base];epsilon=1e-6
    left=forward(x,[w-epsilon*d for w,d in zip(base,direction)])[0]
    right=forward(x,[w+epsilon*d for w,d in zip(base,direction)])[0]
    ref=float(target@(right-left)/(2*epsilon));computed=float(sum(np.sum(v*d) for v,d in zip(g,direction)))
    assert abs(ref-computed)<2e-5,(ref,computed)
    eval_x=np.loadtxt(OUT/"pilot/frozen/trace.csv",delimiter=",",ndmin=2)
    valid=eval_x[:,-1]>.5
    replay_error=float(np.max(abs(forward(eval_x[valid,1:23],base)[0]-eval_x[valid,23])))
    assert replay_error<2e-6
    save(OUT/"pilot/ppo_audit.json",dict(gradient_fd=ref,gradient_analytic=computed,source_actor_error=replay_error))


def train(plan):
    assert (OUT/"pilot/checks.json").is_file()
    assert digest(SOURCE)==read(R06/"candidate_lock.json")["network_sha256"]
    verify_gradient()
    scores=evaluate_development(plan,0)
    histories=[min(scores,key=key)]
    reason="update_budget"
    for rnd in range(1,MAX_UPDATES+1):
        sigma=.32 if rnd<=16 else .24 if rnd<=32 else .18
        jobs=[];by_seed={s:[] for s in SEEDS}
        for j,c in enumerate(plan["train"][rnd-1]):
            for seed in SEEDS:
                folder=OUT/"train"/f"u{rnd:02d}"/f"s{seed}"/c["case_id"]
                by_seed[seed].append(folder)
                jobs.append(task("train",c,weights(seed,rnd-1),folder,sigma,seed*100000+rnd*100+j))
        dispatch(jobs)
        for seed in SEEDS:
            stat_path=OUT/"updates"/f"s{seed}_u{rnd:02d}.json"
            if stat_path.exists():
                assert digest(weights(seed,rnd))==read(stat_path)["output_sha256"]
                continue
            before=weights(seed,rnd-1)
            learned,stats=fit(read(before),by_seed[seed],seed*1000+rnd,sigma)
            save(weights(seed,rnd),learned)
            stats.update(seed=seed,update=rnd,input_sha256=digest(before),output_sha256=digest(weights(seed,rnd)))
            save(stat_path,stats)
        print("Update",rnd,[(s,read(OUT/"updates"/f"s{s}_u{rnd:02d}.json")["complete"]) for s in SEEDS],flush=True)
        if rnd%CHECK:continue
        scores.extend(evaluate_development(plan,rnd))
        best=min(scores,key=key);histories.append(best)
        if rnd>=MIN_UPDATES and best["safe"]==len(plan["dev"]):
            old=histories[-4]["cost"]
            if (old-best["cost"])/max(old,1e-9)<.01:
                reason="development_plateau";break
    selected=min(scores,key=key);challenger=min((s for s in scores if s["update"]),key=key)
    decision=dict(selected=selected,challenger=challenger,stop=reason,updates=rnd,imitation_updates=0,
        training_rollouts=len(SEEDS)*EPISODES*rnd,development_rollouts=len(plan["dev"])*(1+len(SEEDS)*(rnd//CHECK)),
        source_sha256=digest(SOURCE),protocol_sha256=digest(OUT/"protocol.json"))
    save(OUT/"lock.json",decision)
    print("Frozen",selected["seed"],selected["update"],selected["cost"],flush=True)
    return decision


def final(plan,lock):
    # Evaluate the best genuinely trained policy even if validation retained the baseline.
    chosen=lock["challenger"];net=Path(chosen["network"])
    assert digest(net)==chosen["sha256"] and digest(OUT/"protocol.json")==lock["protocol_sha256"]
    export=OUT/"export";export.mkdir(exist_ok=True)
    job=task("export",plan["dev"][0],net,export)
    job["destination"]=str(OUT/"candidate.mat")
    dispatch([job])
    tasks=[]
    for c in plan["fresh"]:
        for label,network in (("r06",SOURCE),("trained",net)):
            tasks.append(task("fresh",c,network,OUT/"fresh"/c["level"]/(c["case_id"]+"_"+label),native=True))
    for c in plan["regression"]:
        tasks.append(task("regression",c,net,OUT/"regression"/c["level"]/c["case_id"],native=True))
    dispatch(tasks)
    save(OUT/"evaluation_done.json",dict(rollouts=len(tasks),fresh=2*len(plan["fresh"]),regression=len(plan["regression"]),
        candidate_mat_sha256=digest(OUT/"candidate.mat"),lock_sha256=digest(OUT/"lock.json")))


if __name__=="__main__":
    parser=argparse.ArgumentParser();parser.add_argument("mode",choices=("all","train","final"));arg=parser.parse_args()
    plan=register()
    with (OUT/"coordinator.lock").open("a") as guard:
        fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
        lock=read(OUT/"lock.json") if (OUT/"lock.json").exists() else None
        if not lock and arg.mode!="final":lock=train(plan)
        if arg.mode!="train":
            assert lock is not None;final(plan,lock)
