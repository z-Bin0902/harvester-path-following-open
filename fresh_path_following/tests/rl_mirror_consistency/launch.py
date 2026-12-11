"""Run the matched M-s04 soft-mirror experiment on its cumulative MATLAB budget."""
import argparse
import csv
import fcntl
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import statistics

import numpy as np

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
PREV_CODE = CODE.parent / "rl_hidden_closed_loop"
PREV = ROOT / "results/rl_hidden_closed_loop_20261124"
OUT = ROOT / "results/rl_mirror_consistency_20261125"
SEEDS = [2026112423, 2026112422]
ROUNDS = 8
LIMIT = 54000
RESERVE = 65
PRIOR_SECONDS = 47813.76620768766


def module(name, file):
    spec = importlib.util.spec_from_file_location(name, file)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# The old runner already implements a process-safe cumulative clock, atomic
# case output, startup timeout, confirmed solver-failure handling and resume.
runner = module("hidden_batch_runtime", PREV_CODE / "launch.py")
mirror = module("local_mirror_learner", CODE / "learn.py")
load, save, sha = runner.load, runner.save, runner.sha
runner.OUT = OUT
runner.PRIOR = PRIOR_SECONDS
runner.TOTAL = LIMIT
runner.RESERVE = RESERVE
runner.WORKERS = 2
ORIGINAL = runner.helpers["shared"]["SOURCE"]


def source_protocol():
    return load(PREV / "protocol.json")


def make_protocol(old):
    assert old["rounds"] >= ROUNDS and ROUNDS in old["checkpoint_rounds"]
    assert load(PREV / "summary.json")["combined_matlab_s"] == PRIOR_SECONDS
    return dict(
        study="MHE 自适应控制系统／核心系统补齐；低中速弯道镜像动作一致性短对照",
        seeds=SEEDS, seeds_reason="Previously locked representative and a weaker prior seed; purposive development replication.",
        rounds=ROUNDS, checkpoints=[ROUNDS], trainable_parameters=4225, sigma=runner.SIGMA,
        mirror_weight=mirror.MIRROR_WEIGHT, algorithm="Same measured PPO update plus weight 0.03 times the squared sum of mirrored actor means divided by sigma squared. No mirrored plant transitions.",
        prior_matlab_s=PRIOR_SECONDS, combined_limit_s=LIMIT, reserve_s=RESERVE,
        source_protocol_sha256=sha(PREV / "protocol.json"),
        sets={k:old["sets"][k] for k in ("train","dev")},
        train_batches={str(seed):old["batches"][str(seed)][:ROUNDS] for seed in SEEDS},
        first_batch="Reuse the 8 on-policy trajectories per seed at identical initial M-s04, both random seeds and scene. Verify lambda=0 reproduces the old first update.",
        counts=dict(new_train=112, reused_train=16, new_dev=96, blind=0),
        reference="Previous same-seed round 8 unregularized policy, unmodified M-s04 and frozen Fixed-MPC. The 48 development geometries match exactly.",
        gates=["48 of 48 safe paired development scenarios", "36 low/mid segment mean of paired candidate / FG - 1 < 0",
               "9 low/mid compound omega segment mean of paired candidate / original M-s04 - 1 <= 0"],
        selection="Display candidate ordered by failed pairs, failed omega non-degradation criterion, low/mid gap to FG, then numeric seed. Save an exploratory snapshot even when thresholds fail.",
        interval="Measured lateral RMS from first to last nonzero measured reference curvature inclusive; absolute curvature threshold 1e-8.",
        fallback="A verified nonlinear solver failure with no saved trace consumes its original run. That seed holds weights for that round. No replacement or tolerance change.",
        scope="Plant-Known development study only; the previously reserved blind set remains unopened.", conclusion_allowed=False)


def weight(seed, rnd):
    return OUT / "weights" / f"s{seed}_u{rnd:02d}.json"


def train_cases(old, scenes, seed, rnd, previous=False):
    index = old["seeds"].index(seed)
    file = (PREV / "weights" / f"s{seed}_u{rnd-1:02d}.json") if previous else weight(seed,rnd-1)
    return [runner.case("train","RL",scenes[sid],f"train_{seed}_{rnd:02d}",file,
                        2026200000 + 100000*index + 100*rnd + i)
            for i,sid in enumerate(old["batches"][str(seed)][rnd-1])]


def evaluate_cases(scenes, seed, previous=False):
    file = PREV / "weights" / f"s{seed}_u08.json" if previous else weight(seed, ROUNDS)
    return [runner.case("dev","RL",s,f"dev_{seed}_08",file) for s in scenes]


def read_case(directory, c):
    folder = directory / "runs" / c["id"]
    if load(folder/"declaration.json") != c:
        raise ValueError(f"Source declaration does not match: {folder}")
    s = load(folder/"score.json")
    assert (s["id"],s["phase"],s["scene"],s["arm"]) == (c["id"],c["phase"],c["scene"]["id"],c["arm"])
    return s


def inputs(old):
    # Immutable evidence for source-code, reference and cached rollout identity.
    paths = [CODE/"launch.py", CODE/"learn.py", PREV_CODE/"launch.py", PREV_CODE/"learn.py",
             PREV_CODE/"run_hidden_batch.m", runner.NETWORK, ORIGINAL,
             ROOT/"tests/rl_speed_scheduled_search/launch.py", ROOT/"tests/rl_closed_loop_search/launch.py",
             PREV/"protocol.json", PREV/"summary.json", PREV/"preflight/reference_scores.json",
             PREV/"candidate_lock.json", PREV/"preflight/solver_failure_recovery.json"]
    cached = load(PREV/"preflight/reference_scores.json")
    prior_source = load(PREV/"preflight/solver_failure_recovery.json")["source_after"]
    for k,path in [("source_policy_sha256",ORIGINAL),("learner_sha256",PREV_CODE/"learn.py"),
                   ("matlab_entry_sha256",PREV_CODE/"run_hidden_batch.m"),("launcher_sha256",PREV_CODE/"launch.py"),
                   ("network_sha256",runner.NETWORK),("reference_scores_sha256",PREV/"preflight/reference_scores.json")]:
        assert sha(path)==prior_source[k], path
    for split in ("train","dev"):
        for s in old["sets"][split]:
            ref=cached[split][s["id"]]
            folder=runner.LAST/"runs"/f"{split}_FG_{s['id']}"
            assert ref["scene"]==s==load(folder/"declaration.json")["scene"]
            for k,filename in [("source_sha256","rollout.mat"),("source_declaration_sha256","declaration.json"),("source_score_sha256","score.json")]:
                assert sha(folder/filename)==ref[k]
            if split=="dev":
                assert ref["safe"] and runner.safe(load(folder/"score.json"))
    scenarios={s["id"]:s for s in old["sets"]["train"]}
    for seed in SEEDS:
        for rnd in [0,1,8]:
            paths.append(PREV/"weights"/f"s{seed}_u{rnd:02d}.json")
        for c in train_cases(old,scenarios,seed,1,previous=True):
            row=read_case(PREV,c)
            assert row["explore_seed"]==c["explore_seed"] and row["exploration_sigma"]==.12 and row["complete"]
            folder=PREV/"runs"/c["id"]
            paths.extend(folder/name for name in ("score.json","declaration.json","features.csv","rollout.mat"))
        for c in evaluate_cases(old["sets"]["dev"],seed,previous=True):
            assert runner.safe(read_case(PREV,c))
            paths.extend(PREV/"runs"/c["id"]/name for name in ("declaration.json","score.json"))
    for s in old["sets"]["dev"]:
        c=runner.case("baseline","M04",s,"baseline_M04")
        assert runner.safe(read_case(PREV,c))
        paths.extend(PREV/"runs"/c["id"]/name for name in ("declaration.json","score.json"))
    return {str(f.relative_to(ROOT)):sha(f) for f in paths}


def episodes(directory, cases, refs):
    data=[]
    lost=[]
    for c in cases:
        s=read_case(directory,c)
        if s.get("recoverable_solver_failure"):
            assert s["termination"]=="SOLVER_NONCONVERGENCE" and s["ticks"]==0 and not s["complete"]
            lost.append(s["id"])
            continue
        assert s["truth_isolated"] and s["ticks"]>0 and s["explore_seed"]==c["explore_seed"] and s["exploration_sigma"]==runner.SIGMA
        ref=refs[s["scene"]]
        data.append(dict(features=str(directory/"runs"/c["id"]/"features.csv"),phase="train",complete=s["complete"],
                         speed_mps=s["speed_mps"],reference_full_cm=ref["measured_cm"],reference_segment_cm=ref["segment_cm"]))
    return data,lost


def validate_first(network, initial, samples, seed):
    # Check entire stored request and publication traces against this actor's
    # forward model, and the interior exploration amplitude against sigma.
    layers=mirror._base["_layers"](initial)
    w1=np.asarray(network["w1"]); b1=np.asarray(network["b1"])
    centered=[]; max_command_error=0.
    for ep in samples:
        data=np.loadtxt(ep["features"],delimiter=",",ndmin=2)
        x=data[:,1:13]; a=data[:,13]; u=data[:,14]
        pred=np.deg2rad(np.clip(32*x[:,7]+3.2*a,-32,32))
        max_command_error=max(max_command_error,float(np.max(np.abs(pred-u))))
        _,mu=mirror._base["_forward"](np.maximum(x@w1.T+b1,0),layers)
        interior=np.abs(mu)<.45
        centered.extend((a-mu)[interior])
    noise=float(np.sqrt(np.mean(np.square(centered))))
    assert max_command_error<1e-7 and abs(noise-runner.SIGMA)<.2*runner.SIGMA
    zero,diag=mirror.update(network,initial,samples,seed+100,runner.SIGMA,mirror_weight=0.)
    historical=load(PREV/"weights"/f"s{seed}_u01.json")
    assert zero==historical, f"Old first weight update failed replay for seed {seed}"
    return dict(old_u01_exact=True,rows=len(centered),noise_interior_rms=noise,max_publication_error_rad=max_command_error,
                ticks=diag["ticks"])


def train(old, refs):
    net=load(runner.NETWORK)
    first=mirror._base["initial_weights"](net)
    scenes={s["id"]:s for s in old["sets"]["train"]}
    for seed in SEEDS:
        assert first==load(PREV/"weights"/f"s{seed}_u00.json")
        save(weight(seed,0), first)
    for rnd in range(1,ROUNDS+1):
        cached=rnd==1
        directory=PREV if cached else OUT
        batches={seed:train_cases(old,scenes,seed,rnd,previous=cached) for seed in SEEDS}
        if not cached:
            runner.wave(f"train_{rnd:02d}",[c for row in zip(*batches.values()) for c in row])
        for seed,cases in batches.items():
            prior,updated=weight(seed,rnd-1),weight(seed,rnd)
            record=OUT/"updates"/f"s{seed}_u{rnd:02d}.json"
            samples,lost=episodes(directory,cases,refs)
            if cached:
                assert not lost
                save(OUT/"preflight"/f"replay_s{seed}.json",validate_first(net,first,samples,seed))
            if updated.is_file() and record.is_file():
                meta=load(record)
                assert meta["weight_sha256"]==sha(updated) and meta["old_weight_sha256"]==sha(prior)
                continue
            if lost:
                values=load(prior); diag=dict(update_skipped=True,solver_failures=lost)
            else:
                values,diag=mirror.update(net,load(prior),samples,seed+100*rnd,runner.SIGMA)
            save(updated,values)
            save(record,dict(old_weight_sha256=sha(prior),weight_sha256=sha(updated),seed=seed,round=rnd,
                reused_original_batch=cached,case_ids=[c["id"] for c in cases],diagnostics=diag))


def valid_ref(ref):
    return bool(ref.get("safe") and all(ref.get(k) is not None and math.isfinite(ref[k]) and ref[k]>0
                                       for k in ("segment_cm","measured_cm")))


def summarize(rows, original, m04, fg):
    def group(sub):
        good=[]
        for x in sub:
            key=x["scene"]
            if runner.safe(x) and valid_ref(x) and all(valid_ref(src[key]) for src in (original,m04,fg)):
                good.append((x,original[key],m04[key],fg[key]))
        result=dict(total=len(sub),valid=len(good),completed=sum(x["complete"] for x in sub),
                    faults=sum(x["fault"] or 0 for x in sub),fallbacks=sum(x["fallback"] or 0 for x in sub),
                    violations=sum(x["violations"] or 0 for x in sub))
        for label,field in (("segment","segment_cm"),("full","measured_cm")):
            means={name:(statistics.mean(v[i][field] for v in good) if good else None)
                   for i,name in enumerate(("mirror_cm","no_mirror_cm","M04_cm","FG_cm"))}
            for i,key in enumerate(("no_mirror","M04","FG"),1):
                means[f"vs_{key}_pct"]=100*statistics.mean(v[0][field]/v[i][field]-1 for v in good) if good else None
                means[f"wins_vs_{key}"]=sum(v[0][field]<v[i][field] for v in good)
            result[label]=means
        return result
    low=[v for v in rows if v["speed_mps"]<=1.25]
    high=[v for v in rows if v["speed_mps"]==2]
    return dict(all=group(rows),low_mid=group(low),high=group(high),
                low_mid_by_path={k:group([v for v in low if v["path"]==k]) for k in sorted({v["path"] for v in low})},
                low_mid_by_condition={k:group([v for v in low if v["condition"]==k]) for k in sorted({v["condition"] for v in low})})


def evaluate(old, fg):
    scenes=old["sets"]["dev"]
    m04={s["id"]:read_case(PREV,runner.case("baseline","M04",s,"baseline_M04")) for s in scenes}
    batches={seed:evaluate_cases(scenes,seed) for seed in SEEDS}
    runner.wave("dev08",[c for row in zip(*batches.values()) for c in row])
    summaries={}; gates={}
    for seed,cases in batches.items():
        original={c["scene"]["id"]:read_case(PREV,c) for c in evaluate_cases(scenes,seed,True)}
        summaries[str(seed)]=s=summarize([read_case(OUT,c) for c in cases],original,m04,fg)
        omnibus=s["low_mid"]; omega=s["low_mid_by_path"]["compound_omega"]
        safe=s["all"]["valid"]==48
        better=omnibus["valid"]==36 and omnibus["segment"]["vs_FG_pct"]<0
        protected=omega["valid"]==9 and omega["segment"]["vs_M04_pct"]<=0
        gates[str(seed)]=dict(safe_48=safe,low_mid_better_than_FG=better,omega_not_worse_than_M04=protected,
                              all_development_gates=safe and better and protected)
    def rank(seed):
        s=summaries[str(seed)]; gap=s["low_mid"]["segment"]["vs_FG_pct"]
        return (48-s["all"]["valid"],not gates[str(seed)]["omega_not_worse_than_M04"],
                gap if gap is not None else math.inf,seed)
    chosen=min(SEEDS,key=rank)
    pick=dict(selected_seed=chosen,round=ROUNDS,all_seeds=summaries,gates=gates,blind_opened=False)
    save(OUT/"selection.json",pick)
    file=weight(chosen,ROUNDS)
    runner.job("candidate_lock","lock",weight_file=str(file))
    save(OUT/"candidate_lock.json",dict(seed=chosen,round=ROUNDS,weights_sha256=sha(file),
         policy_sha256=sha(OUT/"candidate.mat"),selection_sha256=sha(OUT/"selection.json"),
         protocol_sha256=sha(OUT/"protocol.json"),development_gate=gates[str(chosen)]["all_development_gates"]))
    return pick


def finish(p,pick):
    rows=runner.export_scores()
    actual={k:sum(x["phase"]==k for x in rows) for k in ("train","dev","blind")}
    assert actual==dict(train=112,dev=96,blind=0)
    assert len(rows)==len(list((OUT/"runs").glob("*/started.json")))==208
    used=runner.usage()
    assert used<=LIMIT
    updates=[load(f) for f in sorted((OUT/"updates").glob("*.json"))]
    assert len(updates)==16 and sum(u["reused_original_batch"] for u in updates)==2
    lock=load(OUT/"candidate_lock.json")
    assert sha(OUT/"candidate.mat")==lock["policy_sha256"]
    result=dict(counts=actual,total=len(rows),training_episodes_including_reuse=128,reused_train=16,
                completed_updates=sum(not v["diagnostics"].get("update_skipped",False) for v in updates),
                previous_matlab_s=PRIOR_SECONDS,new_matlab_s=used-PRIOR_SECONDS,combined_matlab_s=used,
                limit_s=LIMIT,remaining_matlab_s=LIMIT-used,exploratory_candidate_seed=pick["selected_seed"],
                gates=pick["gates"],blind_opened=False,conclusion_allowed=False)
    save(OUT/"summary.json",result)
    lines=["# 闭环策略的软镜像一致性对照","","在相同的初始化、训练场景、探索随机数和八轮更新下，将两种子的镜像候选分别与历史同种子第八轮权重配对。额外损失只用 actor 在真实训练观测和该观测左右镜像上的输出。","",
           "| 种子 | 开发子集 | 有效配对 | 镜像候选 cm | 同种子无惩罚 cm | M-s04 cm | FG cm | 较无惩罚 % | 较 M-s04 % | 较 FG % |",
           "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    def n(v): return "—" if v is None else f"{v:.3f}"
    for seed,rec in pick["all_seeds"].items():
        for title,g in [("低中速全组",rec["low_mid"]),("低中速双 Ω",rec["low_mid_by_path"]["compound_omega"]),
                        ("低中速右弯",rec["low_mid_by_path"]["turn_right"]),("高速全组",rec["high"])]:
            d=g["segment"]; metrics=[n(d[k]) for k in ("mirror_cm","no_mirror_cm","M04_cm","FG_cm","vs_no_mirror_pct","vs_M04_pct","vs_FG_pct")]
            lines.append(f"| {seed} | {title} | {g['valid']}/{g['total']} | "+" | ".join(metrics)+" |")
    lines+=["","弯段含首弯至末弯之间的直线。厘米值为场景 RMS 的算术均值，百分比先按场景计算 RMS 比值减一，再等权平均。","",
            "| 种子 | 48 场安全 | 36 场低中速优于 FG | 9 场双 Ω 不弱于 M-s04 |","|---|---|---|---|"]
    for seed,g in pick["gates"].items():
        lines.append("| "+seed+" | "+" | ".join("通过" if g[k] else "未通过" for k in ("safe_48","low_mid_better_than_FG","omega_not_worse_than_M04"))+" |")
    lines+=["",f"按预登记次序保存种子 {pick['selected_seed']} 的实验权重。独立终验未启用。仅包含两个指定种子的开发比较。","",
            f"新闭环试跑 {len(rows)} 次，包括训练 112 次与开发评价 96 次。另复用首轮训练的 16 条轨迹，第一个无惩罚更新逐项复现两个旧权重。MATLAB 本轮新增 {(used-PRIOR_SECONDS)/3600:.3f} 小时，四轮累计 {used/3600:.3f} 小时，上限 15 小时。","",
            "[源文件与配对输入核验](frozen_inputs.json) · [逐场成绩](scores.csv) · [分组指标](selection.json) · [实验权重](candidate.mat)"]
    tmp=OUT/"REPORT.md.partial"; tmp.write_text("\n".join(lines)+"\n",encoding="utf8"); os.replace(tmp,OUT/"REPORT.md")


def prepare(old):
    p=make_protocol(old)
    save(OUT/"protocol.json",p)
    save(OUT/"frozen_inputs.json",inputs(old))
    return p


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("action",choices=["prepare","run","status"])
    args=parser.parse_args()
    if args.action=="status":
        runner.status()
        return
    OUT.mkdir(exist_ok=True,parents=True)
    with (OUT/"coordinator.lock").open("a+") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        signal.signal(signal.SIGTERM,lambda *args: (_ for _ in ()).throw(KeyboardInterrupt()))
        old=source_protocol(); p=prepare(old)
        if args.action=="prepare": return
        if (OUT/"summary.json").exists() and (OUT/"REPORT.md").exists(): return
        refs=load(PREV/"preflight/reference_scores.json")
        runner.clock_init()
        train(old,refs["train"])
        pick=evaluate(old,refs["dev"])
        finish(p,pick)


if __name__=="__main__":
    main()
