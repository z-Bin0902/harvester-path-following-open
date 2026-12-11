"""Reconstruct scores, actuator commands and checkpoint inheritance from native logs."""
import argparse
from pathlib import Path
import sys

import h5py
import numpy as np

from cumulative import OUT, ROOT, FAMILIES, SEEDS, hashfile, inherited, origin, read, write
sys.path.insert(0, str(ROOT/"tests/joint_mismatch_online"))
from analyze import bounds, channel, clock_indices, maximum, measured_cost, score
from score_final import series, table

def observed_return(folder, j, q, p):
    if j["arm"] == "mhe":
        if not q["known"]:
            return 0., 0
        t = series(folder)["t_s"]
        sg = np.loadtxt(folder/"segments.csv", delimiter=",", ndmin=2)
        with h5py.File(folder/"run.mat") as f:
            diag = channel(f, "controller", t)
        cost = measured_cost(t, diag[:,4]>.5, diag[:,2], diag[:,0], sg, j["scene"], p)
        return -float(cost[-1]), len(t)
    ticks = np.genfromtxt(folder/"learning.csv", delimiter=",", names=True, ndmin=1)
    if not len(ticks):
        return 0., 0
    reward = float(sum(ticks["reward_since_last_tick"]))
    assert abs(reward+ticks["prefix_cost"][-1]) < 1e-8
    return reward, len(ticks)

def gradient_check(folder, job, p):
    """Compare the initial PPO objective derivative with centered finite differences."""
    ticks = np.genfromtxt(folder/"learning.csv", delimiter=",", names=True, ndmin=1)
    first = np.flatnonzero(ticks["updated_after_command"])
    if not len(first):
        return None
    end = first[0]
    ix = np.arange(end-p["learner"]["window"],end)
    valid = ticks["valid"]>.5
    G = np.zeros(len(ix))
    future = 0.
    for k in reversed(range(len(ix))):
        i = ix[k]
        future = ticks["reward_since_last_tick"][i+1]+p["learner"]["gamma"]*future if valid[i] and valid[i+1] else 0.
        G[k] = future
    use = valid[ix] & valid[ix+1] & (ticks["alpha"][ix]>1e-12) & (ticks["policy_version"][ix]==0)
    action = ticks["sample_before_clip"][ix[use]]
    behavior = ticks["learned_mu"][ix[use]]
    adv = G[use]
    adv = (adv-adv.mean())/adv.std()
    times = ticks["time_s"][ix[use]]
    with h5py.File(folder/"run.mat") as f:
        if job["arm"].startswith("fusion"):
            obs = channel(f,"authority",times)[:,18:40]
        else:
            obs = channel(f,"policy_trace",times)[:,:22]
    w = {k:np.asarray(v) for k,v in p["weights"].items()}
    head = np.asarray(job["head"])
    def features(x):
        h = np.maximum(0,x@w["w1"].T+w["b1"].ravel())
        return np.column_stack((np.maximum(0,h@w["w2"].T+w["b2"].ravel()),np.ones(len(x))))
    signs = -np.ones(22)
    signs[2] = 1
    pos,neg = features(obs),features(obs*signs)
    def mu(h):
        return .5*(np.tanh(pos@h)-np.tanh(neg@h))
    offset = behavior-mu(head)
    var = p["learner"]["sigma"]**2
    def objective(h):
        ratio = np.exp(((action-behavior)**2-(action-(mu(h)+offset))**2)/(2*var))
        return np.minimum(ratio*adv, np.clip(ratio,1-p["learner"]["clip"],1+p["learner"]["clip"])*adv).mean()
    jac = .5*(pos*(1-np.tanh(pos@head)**2)[:,None]-neg*(1-np.tanh(neg@head)**2)[:,None])
    analytical = jac.T@(adv*(action-behavior)/var)/len(adv)
    # Check all 65 coordinates, including the bias.
    eps = 1.e-6
    steps = np.eye(len(head))*eps
    numerical = np.array([(objective(head+d)-objective(head-d))/(2*eps) for d in steps])
    error = maximum(analytical-numerical)
    assert error < 1e-6, (folder, error)
    return error

def audit(folder, p):
    j = read(folder/"request.json")
    rel = str(folder.relative_to(OUT))
    kind = j["arm"].split("_")[0]
    train = j["arm"].endswith("_online")
    stage = j["checkpoint"]
    assert j["study_hash"] == hashfile(OUT/"protocol.json")
    design = dict(p["scenes"][j["scene"]["id"]])
    if train:
        assert j["scene"]["id"] == p["train"][stage-1] and j["chain_seed"] in p["seeds"]
        design["noise_seed"] = j["chain_seed"]+100003*stage
    else:
        assert j["scene"]["id"] in p["evaluation"] and stage in p["checkpoints"]
    assert j["scene"] == design
    if j["parent"] not in ("PPO15","MHE"):
        parent_folder = OUT/j["parent"]
        parent = read(parent_folder/"checkpoint.json")
        assert parent["cumulative_steps"] == j["training_steps"] and parent["head"] == j["head"]
        parent_job = read(parent_folder/"request.json")
        assert parent_job["chain_seed"]==j["chain_seed"] and parent_job["arm"]==kind+"_online"
        assert parent_job["checkpoint"]==stage-int(train)
    elif j["arm"]!="mhe":
        assert j["head"] == origin(p) and j["training_steps"]==0
    updates = []
    q, exits, phases = score(j["scene"],j["arm"],p,folder=folder,curve=updates,expected_head=j["head"])
    raw,n = observed_return(folder,j,q,p)
    penalty = 0. if q["complete"] else 1000*p["scales"][str(design["speed_mps"])]
    q.update(run=rel,role="train" if train else "evaluation",family=kind,seed=j["chain_seed"],
             checkpoint=stage,steps_before=j["training_steps"],parent=j["parent"],raw_return=raw,
             scored_ticks=n,terminal_penalty=penalty,episode_score=raw-penalty)
    q["steps_after"] = q["steps_before"]
    if train:
        end_head,steps = inherited(folder,j)
        own = read(folder/"checkpoint.json") if (folder/"checkpoint.json").exists() else None
        q["steps_after"] += steps
        if own:
            assert own["head"]==end_head and own["cumulative_steps"]==q["steps_after"]
        if q["known"]:
            q["gradient_max_abs_error"] = gradient_check(folder,j,p)
        q["carried_updates"] = q["updates"] if q["known"] else 0
        q["head_change_l2"] = float(np.linalg.norm(np.asarray(end_head)-np.asarray(j["head"])))
    elif kind!="mhe":
        assert not q["updates"]
        with h5py.File(folder/"run.mat") as f:
            heads = np.asarray(f["learned/heads"]).reshape(-1,65)
            assert len(heads)==1 and maximum(heads[0]-j["head"])<1e-12
    for rows in (exits,phases,updates):
        for row in rows:
            row.update(run=rel,family=kind,seed=j["chain_seed"],checkpoint=stage)
    return q,exits,phases,updates

def grouped(runs,p):
    evals = [q for q in runs if q["role"]=="evaluation"]
    cells = []
    for kind in (*FAMILIES,"mhe"):
        for k in ([0] if kind=="mhe" else p["checkpoints"]):
            for cid in p["evaluation"]:
                rows = [q for q in evals if (q["family"],q["checkpoint"],q["id"])==(kind,k,cid)]
                assert len(rows)==(1 if k==0 else len(SEEDS))
                values = np.array([q["episode_score"] for q in rows])
                steps = [q["steps_before"] for q in rows]
                rms = [q["whole_cm"] for q in rows if q["whole_cm"] is not None]
                cells.append(dict(family=kind,checkpoint=k,scene=cid,n=len(rows),steps_min=min(steps),
                    steps_max=max(steps),steps_mean=float(np.mean(steps)),score_mean=float(np.mean(values)),
                    score_sd=float(np.std(values,ddof=1)) if len(values)>1 else None,
                    complete=sum(q["complete"] for q in rows),clean=sum(q["clean"] for q in rows),
                    rms_n=len(rms),rms_mean_cm=float(np.mean(rms)) if rms else None,
                    rms_sd_cm=float(np.std(rms,ddof=1)) if len(rms)>1 else None,
                    retained=sum(q["retained"] for q in rows),planned_exits=sum(q["planned_exits"] for q in rows),
                    observed_exits=sum(q["observed_exits"] for q in rows),known=sum(q["known"] for q in rows),
                    fallback=sum(q["fallback"] or 0 for q in rows),faults=sum(q["faults"] or 0 for q in rows),
                    violations=sum(q["angle_rate_violations"] or 0 for q in rows)))
    return cells

def main(partial):
    p = read(OUT/"protocol.json")
    p.update(hash=hashfile(OUT/"protocol.json"),weights=read(ROOT/p["actor"]["file"]))
    for name,sha in read(OUT/"implementation.json").items():
        assert hashfile(ROOT/name)==sha
    runs,exits,phases,updates = [],[],[],[]
    for result in sorted((OUT/"runs").rglob("result.json")):
        q,e,z,u = audit(result.parent,p)
        runs.append(q);exits.extend(e);phases.extend(z);updates.extend(u)
    if partial:
        print(f"Verified {len(runs)} completed simulations",flush=True)
        return
    cells = grouped(runs,p)
    train = [q for q in runs if q["role"]=="train"]
    assert len(train)==len(p["train"])*len(SEEDS)*len(FAMILIES) and len(runs)==86
    assert all((OUT/q["run"]/"checkpoint.json").is_file() for q in train)
    for kind in FAMILIES:
        for seed in SEEDS:
            chain = sorted([q for q in train if (q["family"],q["seed"])==(kind,seed)],key=lambda q:q["checkpoint"])
            assert [q["id"] for q in chain]==p["train"]
            assert all(a["steps_after"]==b["steps_before"] for a,b in zip(chain,chain[1:]))
    dest=OUT/"scores";dest.mkdir(exist_ok=True)
    for name,rows in (("runs",runs),("exits",exits),("phases",phases),("updates",updates),("checkpoints",cells)):
        table(dest/(name+".csv"),rows)
    evidence=dict(runs=len(runs),train=len(train),eval=len(runs)-len(train),updates=sum(q["updates"] for q in train),
        changes_used_in_chain=sum(q["carried_updates"] for q in train),verified_native_runs=sum(q["known"] for q in runs),
        total_training_transitions=sum(q["steps_after"]-q["steps_before"] for q in train),
        actor_batches_with_gradient_check=sum(q.get("gradient_max_abs_error") is not None for q in train),
        max_gradient_error=max((q.get("gradient_max_abs_error") or 0. for q in train),default=0.),
        max_head_replay_error=max((q.get("head_replay_max",0.) for q in runs),default=0.),
        max_reward_replay_error=max((q.get("reward_replay_max",0.) for q in runs),default=0.),
        max_actuator_replay_rad=max((q.get("peak_replay_error_rad",0.) for q in runs),default=0.),
        max_fusion_mix_rad=max((q.get("max_mix_error_rad",0.) for q in runs),default=0.),
        protocol_sha256=p["hash"])
    write(OUT/"verification.json",evidence)
    write(dest/"summary.json",dict(cells=cells,runs=runs))
    print(evidence,flush=True)

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--partial",action="store_true")
    main(parser.parse_args().partial)
