"""Reconstruct training diagnostics for the released PPO and its within-run variants."""
import csv
import gzip
from pathlib import Path
import sys

import h5py
import numpy as np

from analyze import OUT, ROOT, audit_learning, channel, hashfile, read, series
from learning_plots import render

sys.path.insert(0, str(ROOT / "tests/rl13_shared_omega"))
import shared_learning as pretrain

PRE = pretrain.OUT
LEARN = pretrain.learn
DEST = OUT / "learning_curves"
ARMS = ("rl_online", "fusion_online")


def write_rows(path, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def offline_value(episodes):
    """Rebuild the six leave-one-rollout-out ridge baselines that generate the GAE."""
    features, rewards, targets = [], [], []
    costs = np.array([ep[3]["cost"] for ep in episodes])
    for i, (obs, _, reward, _) in enumerate(episodes):
        risk_reward = .6 * reward.copy()
        risk_reward[-1] -= .4 * len(episodes) * max(0., costs[i] - np.max(np.delete(costs, i)))
        features.append(LEARN.values(obs, np.arange(len(obs))*.2))
        rewards.append(risk_reward)
        targets.append(LEARN._backsum(risk_reward, 1.))
    grams = [x.T @ x / len(x) for x in features]
    cross = [x.T @ y / len(x) for x, y in zip(features, targets)]
    ridge = np.eye(features[0].shape[1])*.09
    ridge[0, 0] = .003
    predicted, residual_advantages, fit_losses, test_mses = [], [], [], []
    for i, (x, reward) in enumerate(zip(features, rewards)):
        beta = np.linalg.solve(sum(grams) - grams[i] + ridge, sum(cross) - cross[i])
        v = x @ beta
        predicted.append(v)
        residual_advantages.extend(LEARN._backsum(reward + np.r_[v[1:], 0.] - v, .98))
        train_sse = sum(np.mean((f @ beta - target)**2)
                        for j, (f, target) in enumerate(zip(features, targets)) if j != i)
        # Divide the actual ridge objective by the number of fitting trajectories.
        fit_losses.append((train_sse + beta @ ridge @ beta) / (len(episodes)-1))
        test_mses.append(np.mean((v - targets[i])**2))
    raw = np.asarray(residual_advantages)
    advantage = (raw - raw.mean()) / max(raw.std(), 1e-8)
    np.testing.assert_allclose(advantage, LEARN.advantages(episodes), atol=1e-10, rtol=1e-10)
    return predicted, targets, advantage, fit_losses, test_mses


def offline_data():
    protocol = read(PRE / "protocol.json")
    scales = read(PRE / "learning_basis.json")["scales"]
    parent = read(PRE / "development" / (read(PRE / "ppo_parent.json")["name"]+".json"))
    previous = PRE.joinpath(*Path(parent["actor"]).parts[-3:])
    assert hashfile(previous) == parent["sha256"]
    summary, per_episode = [], []
    example = {}
    with gzip.open(DEST/"离线逐拍价值.csv.gz", "wt", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("update_round","case_id","time_s","critic_value","risk_adjusted_return_to_go"))
        for k, cases in enumerate(protocol["ppo"], 1):
            folder = PRE / "ppo" / f"u{k:02d}"
            record = read(folder/"update.json")
            current = folder/"actor.json"
            assert record["input_hash"] == hashfile(previous) and record["output_hash"] == hashfile(current)
            episodes = [pretrain.normalized_episode(folder/c["case_id"],scales) for c in cases]
            assert len(episodes) == record["episodes"] == 6 and record["update_applied"]
            assert all(ep[3]["network_sha256"] == record["input_hash"] for ep in episodes)
            np.testing.assert_allclose([ep[3]["cost"] for ep in episodes],record["costs"],atol=1e-9,rtol=0)
            preds, targets, adv, train, held = offline_value(episodes)
            obs=np.concatenate([ep[0] for ep in episodes]); actions=np.concatenate([ep[1] for ep in episodes])
            assert len(obs) == record["ticks"]
            old_mu = LEARN.forward(obs,LEARN.unpack(read(previous)))[0]
            new_mu = LEARN.forward(obs,LEARN.unpack(read(current)))[0]
            sigma=record["sigma"]
            old_lp=LEARN._censored(actions,old_mu,sigma)[0]
            new_lp=LEARN._censored(actions,new_mu,sigma)[0]
            ratio=np.exp(np.clip(new_lp-old_lp,-30,30))
            before=-np.mean(adv)
            after=-np.mean(np.minimum(ratio*adv,np.clip(ratio,.8,1.2)*adv))
            assert abs(before-after-record["objective_gain"])<1e-9
            kl=.5*np.mean(((new_mu-old_mu)/sigma)**2)
            assert abs(kl-record["kl"])<1e-9
            for c, ep, v, g, fitted, mse in zip(cases, episodes, preds, targets, train, held):
                case=c["case_id"]; time=np.arange(len(v))*.2
                writer.writerows(zip([k]*len(v),[case]*len(v),time,v,g))
                per_episode.append(dict(update_round=k,case_id=case,ticks=len(v),complete=ep[3]["complete"],
                    safe=ep[3]["safe"],episode_return=-ep[3]["cost"],critic_start_value=v[0],
                    realized_start_target=g[0],critic_regularized_fit_loss=fitted,critic_holdout_mse=mse,
                    speed_mps=c["speed_mps"],wave=c["wave"],termination=ep[3]["termination"]))
                if k==15 and c==cases[0]:
                    example=dict(case=case,t=time,value=v,target=g)
            summary.append(dict(update_round=k,ticks=len(obs),rollouts=len(episodes),complete=record["complete"],
                actor_loss_before=before,actor_loss_after=after,critic_regularized_fit_loss=np.mean(train),
                critic_holdout_mse=np.mean(held),critic_start_value=np.mean([v[0] for v in preds]),
                realized_start_target=np.mean([g[0] for g in targets]),mean_episode_return=-np.mean(record["costs"]),
                logged_objective_gain=record["objective_gain"],kl=kl))
            previous=current
    release=read(ROOT/"models/final_rl_controller.json")
    assert hashfile(PRE/"ppo/u15/actor.json")==release["actor_weights"]["sha256"]
    assert len(summary)==20 and len(per_episode)==120 and sum(s["ticks"] for s in summary)==101124
    return summary,per_episode,example


def development_returns():
    """Score the same registered development scenes at every archived PPO evaluation."""
    protocol = read(PRE / "protocol.json")
    protocol_hash = hashfile(PRE / "protocol.json")
    assert protocol_hash == read(PRE / "lock.json")["protocol_sha256"]
    cases = protocol["development"]
    assert len(cases) == len({c["case_id"] for c in cases}) == 36
    scales = read(PRE / "learning_basis.json")["scales"]
    parent = read(PRE / "ppo_parent.json")
    assert parent["sha256"] == read(PRE / "ppo/u01/update.json")["input_hash"]
    rows = []
    for step in (0, 5, 10, 15, 20):
        name = parent["name"] if step == 0 else f"ppo{step:02d}"
        checkpoint = read(PRE / "development" / (name + ".json"))
        trained_hash = parent["sha256"] if step == 0 else hashfile(PRE / "ppo" / f"u{step:02d}" / "actor.json")
        assert checkpoint["sha256"] == trained_hash and checkpoint["total"] == len(cases)
        for case in cases:
            folder = PRE / "dev" / name / case["case_id"]
            request = read(folder / "request.json")
            result = read(folder / "result.json")
            metrics = read(folder / "sensor_metrics.json")
            assert request["scene"] == case and request["protocol_sha256"] == protocol_hash
            assert request["sigma"] == result["sigma"] == 0
            assert trained_hash == request["network_sha256"] == result["network_sha256"] == metrics["network_sha256"]
            assert case["case_id"] == result["case_id"] == metrics["case_id"]
            assert case["speed_mps"] == metrics["speed"] and result["safe"] == metrics["safe"]
            scale = scales[str(case["speed_mps"])]
            error, valid = np.loadtxt(folder / "phase_trace.csv", delimiter=",", usecols=(2,3), ndmin=2).T
            assert len(error) == result["ticks"]
            observed = 100 * error[valid > .5]
            assert np.all(np.isfinite(observed))
            whole_rms = np.sqrt(np.mean(observed**2)) if result["complete"] and len(observed) else None
            rows.append(dict(update_round=step, checkpoint=name, case_id=case["case_id"],
                             seed=case["seed"], speed_mps=case["speed_mps"], wave=case["wave"],
                             complete=result["complete"], safe=result["safe"], termination=result["termination"],
                             sensor_cost=metrics["cost"], speed_scale=scale, task_return=-scale*metrics["cost"],
                             whole_sensor_rms_cm=whole_rms, valid_sensor_ticks=len(observed),
                             raw_directory=folder.relative_to(ROOT).as_posix()))
    return rows


def online_data():
    plan=read(OUT/"protocol.json"); verification=read(OUT/"verification.json")
    assert hashfile(OUT/"protocol.json")==verification["protocol_sha256"]
    weights=ROOT/plan["actor"]["file"]
    assert hashfile(weights)==plan["actor"]["sha256"]
    plan["weights"]=read(weights)
    points=[]; ends={}
    for scene in plan["scenes"]:
        for arm in ARMS:
            folder=OUT/"runs"/scene["id"]/arm
            result=read(folder/"result.json")
            assert result["study_hash"]==verification["protocol_sha256"] and result["known"]
            ends[scene["id"],arm]=result
            observed=[]; t=series(folder)["t_s"]
            with h5py.File(folder/"run.mat") as f:
                cmd=channel(f,"applied",t)[:,0]
                z=channel(f,"authority",t) if arm=="fusion_online" else None
                check=audit_learning(f,folder,arm,t,cmd,z,plan,curve=observed)
            assert len(observed)==check["updates"]==result["updates"]
            for row in observed:
                assert row["time_s"]<=result["logical_time_s"]+1e-9
                points.append(dict(scene=scene["id"],route=scene["route"],condition=scene["condition"],arm=arm,
                    complete=result["complete"],logical_end_s=result["logical_time_s"],**row))
    assert len(ends)==24 and len(points)==verification["logged_updates"]==337
    return plan,points,ends


def main():
    DEST.mkdir(exist_ok=True)
    rounds,episodes,example=offline_data()
    plan,points,ends=online_data()
    development=development_returns()
    write_rows(DEST/"离线逐轮.csv",rounds)
    write_rows(DEST/"离线逐趟.csv",episodes)
    write_rows(DEST/"作业内逐次更新.csv",points)
    write_rows(DEST/"固定选模工况.csv",development)
    render(DEST,rounds,example,plan,points,ends,development,episodes)
    print(f"Replayed {len(rounds)} PPO rounds, {len(episodes)} training rollouts, "
          f"{len(development)} development returns and {len(points)} within-run updates.")


if __name__=="__main__":
    main()
