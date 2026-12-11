"""Preregister and run the hidden-layer closed-loop experiment."""
import argparse
import concurrent.futures
import csv
import fcntl
import json
import math
import os
from pathlib import Path
import random
import runpy
import signal
import statistics
import subprocess
import threading
import time

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / "results/rl_hidden_closed_loop_20261124"
LAST = ROOT / "results/rl_speed_scheduled_search_20261124"
OLD = ROOT / "results/rl_closed_loop_search_20261124"
NETWORK = OLD / "network.json"
helpers = runpy.run_path(str(ROOT / "tests/rl_speed_scheduled_search/launch.py"))
load, save, sha = (helpers[k] for k in ("load", "save", "sha"))
MATLAB, JAVA = (helpers["shared"][k] for k in ("MATLAB","JAVA"))
SEEDS = [2026112421,2026112422,2026112423]
CHECKPOINTS = [8,20,32]
TOTAL, RESERVE, WORKERS, SIGMA = 54000, 70, 3, .12
PRIOR = load(LAST / "summary.json")["combined_matlab_s"]
assert abs(PRIOR - 20749.94282376823) < 1e-5
ACTIVE = {}
CLOCK = threading.Lock()
BOOT = threading.Lock()
STOP = threading.Event()
CLOSED = 0.

def protocol():
    previous = load(LAST / "protocol.json")
    sets = previous["sets"]
    assert not load(LAST/"candidate_lock.json")["blind_authorized"]
    schedule = {}
    for seed in SEEDS:
        rng = random.Random(seed)
        valid = [v for v in sets["train"] if v["condition"] in ("K0","P1B")]
        low = [s["id"] for s in valid if s["speed"]<2]
        high = [s["id"] for s in valid if s["speed"]==2]
        assert len(low)==24 and len(high)==8
        rounds=[]
        for _ in range(8):
            rng.shuffle(low)
            rng.shuffle(high)
            for k in range(4):
                batch = low[6*k:6*k+6] + high[2*k:2*k+2]
                rng.shuffle(batch)
                rounds.append(batch)
        schedule[str(seed)] = rounds
    return dict(sets=sets,source_protocol_sha256=sha(LAST/"protocol.json"),
        previous_combined_matlab_s=PRIOR,combined_limit_s=TOTAL,shutdown_reserve_s=RESERVE,
        seeds=SEEDS,rounds=32,batches=schedule,checkpoint_rounds=CHECKPOINTS,
        trainable_parameters=4225,inputs="Same M-s04 sensor/preview/actuator interface",
        algorithm="Gaussian on-policy actor update; sigma 0.12 in normalized-increment units. "
                  "Freeze hidden1, update hidden2 and output. Training logs only. "
                  "Separate scene RNG and exploration RNG; no exploration during evaluation.",
        train_conditions="K0 and P1B only because the frozen mismatch Plant runner disallows exploration. "
                         "All three conditions including P2 enter deterministic development and eligible blind evaluation.",
        counts=dict(baseline=48,train=768,dev=432,conditional_blind=144),
        loss="Train with measured lateral errors and paired TRAIN FG scalar errors. "
             "Primary metric is RMS between the first and last nonzero measured curvature control tick (inclusive, "
             "abs(kappa)>1e-8), compared to same-scene FG. Full trajectory is secondary.",
        selection="Among checkpoints 8/20/32 rank per seed by total unsafe/missing of 48 paired scenes, "
                  "then equal-weight mean of per-scene segment RMS / FG segment RMS -1 over 36 low/mid cells. "
                  "Earliest round breaks ties. Freeze the median of the three selected seeds by this ranking "
                  "(seed ID breaks ties). Baseline M-s04 is evaluated separately on all 48 cells. "
                  "Open blind only with 48 safe candidate/FG pairs, safe baseline for comparison, "
                  "mean low/mid segment gap to FG <0 and no worse mean paired ratio to FG than M-s04.",
        holdout="One locked policy against fresh FG + M04 on 48 preregistered holdout scenes, after development gate. "
                "Primary success is zero fault/fallback/violation and completion on all 48, and negative "
                "mean paired low/mid segment RMS gap to FG for all 36 primary cells.",
        conclusion_allowed=False)

def prepare():
    p=protocol()
    save(OUT/"protocol.json",p)
    return p

def clock_init():
    global CLOSED
    CLOSED=sum(float(load(f)["matlab_seconds"]) for f in (OUT/"preflight").glob("*_ledger.json"))
    for f in (OUT/"jobs").glob("*/attempt*/start.json"):
        end=f.with_name("end.json")
        if not end.exists():
            raise RuntimeError(f"Unclosed MATLAB ledger: {f}")
        CLOSED+=load(end)["seconds"]

def usage():
    with CLOCK:
        return PRIOR+CLOSED+sum(time.monotonic()-t for t in ACTIVE.values())

def guard():
    if STOP.is_set():
        raise InterruptedError("Stopping workers")
    if usage()>=TOTAL-RESERVE:
        STOP.set()
        raise TimeoutError("Combined MATLAB budget reached shutdown reserve")

def score_file(case):
    return OUT/"runs"/case["id"]/"score.json"

def recover_solver_failure(case):
    folder=score_file(case).parent
    if score_file(case).exists() or not (folder/"started.json").exists() or (folder/"rollout.mat").exists():
        return
    if (folder/"rollout.partial.mat").exists() or load(folder/"declaration.json")!=case:
        raise RuntimeError(f"Unverified interrupted simulation at {folder}")
    errors=list(folder.glob("error_*.json"))
    if len(errors)!=1:
        raise RuntimeError(f"Cannot confirm cause of interrupted trial {folder}")
    error=load(errors[0])
    message=" ".join(error.get("detail","").lower().split())
    nonconverging="nonlinear iteration is not converging" in message or "非线性迭代不收敛" in message
    if error.get("identifier")!="Simulink:Solver:Error" or "hmin" not in message or not nonconverging:
        raise RuntimeError(f"Interrupted trial lacks verified hmin nonconvergence: {folder}")
    scene=case["scene"]
    row=dict(id=case["id"],phase=case["phase"],scene=scene["id"],arm=case["arm"],
        condition=scene["condition"],path=scene["path"],speed_mps=scene["speed"],complete=False,
        observer_ok=False,truth_isolated=False,truth_isolation_status="UNKNOWN_NO_ROLLOUT",
        ticks=0,segment_ticks=0,measured_cm=None,segment_cm=None,full_cm=None,wall_s=None,
        safe=False,fault=None,fallback=None,violations=None,termination="SOLVER_NONCONVERGENCE",
        runner_status="FAILED",exploration_sigma=case["sigma"],recoverable_solver_failure=True,
        error_identifier=error["identifier"],error_message=error["message"],error_detail_file=errors[0].name,
        error_sha256=sha(errors[0]))
    if case["sigma"]>0:
        row["explore_seed"]=case["explore_seed"]
    save(score_file(case),row)

def job(name,mode,**fields):
    global CLOSED
    folder=OUT/"jobs"/name
    spec=folder/"job.json"
    save(spec,dict(root=str(ROOT),out=str(OUT),mode=mode,**fields))
    cases=fields.get("cases",[])
    expected=[score_file(c) for c in cases] if cases else [OUT/("candidate.mat" if mode=="lock" else "check.json")]
    for c in cases:
        recover_solver_failure(c)
    if all(f.is_file() for f in expected):
        save(folder/"done.json",dict(ok=True))
        return
    for _ in range(3):
        att=folder/f"attempt{len(list(folder.glob('attempt*')))+1:02d}"
        att.mkdir()
        entered=att/"matlab_entered.json"
        expr=f"addpath({helpers['quote'](CODE)});run_hidden_batch({helpers['quote'](spec)});"
        proc=None
        start=None
        timed_out=False
        try:
            with (att/"console.log").open("wb") as log:
                with BOOT:
                    guard()
                    save(att/"start.json",dict(unix=time.time()))
                    start=time.monotonic()
                    with CLOCK:
                        ACTIVE[str(att)]=start
                    proc=subprocess.Popen([MATLAB,"-singleCompThread","-batch",expr],cwd=att,
                        env=dict(os.environ,MATLAB_JAVA=JAVA,OMP_NUM_THREADS="1",VECLIB_MAXIMUM_THREADS="1"),
                        start_new_session=True,stdout=log,stderr=subprocess.STDOUT)
                    save(att/"pid.json",dict(pid=proc.pid))
                    while proc.poll() is None and not entered.exists():
                        guard()
                        if time.monotonic()-start>110:
                            timed_out=True
                            break
                        time.sleep(.35)
                while not timed_out and proc.poll() is None:
                    guard()
                    time.sleep(.65)
                if not timed_out and (proc.returncode or not all(f.is_file() for f in expected)):
                    raise RuntimeError(f"MATLAB failed: {att/'console.log'}")
        finally:
            helpers["stop_group"](proc)
            if start is not None:
                duration=time.monotonic()-start
                save(att/"end.json",dict(seconds=duration,entered=entered.exists()))
                with CLOCK:
                    ACTIVE.pop(str(att))
                    CLOSED+=duration
        if not timed_out:
            save(folder/"done.json",dict(ok=True))
            print(f"{name} complete; combined MATLAB {usage()/3600:.3f} h",flush=True)
            return
    raise RuntimeError(f"Three MATLAB startup timeouts: {name}")

def wave(name,cases):
    with concurrent.futures.ThreadPoolExecutor(max_workers=WORKERS) as pool:
        futures=[pool.submit(job,f"{name}_{i+1}","cases",cases=cases[i::WORKERS]) for i in range(min(len(cases),WORKERS))]
        try:
            for f in concurrent.futures.as_completed(futures):
                f.result()
        except (KeyboardInterrupt,TimeoutError,InterruptedError):
            STOP.set()
            raise

def case(phase,arm,scene,label,weight=None,noise_seed=0):
    return dict(id=f"{label}_{scene['id']}",phase=phase,arm=arm,scene=scene,
                weight_file=str(weight) if weight else "",sigma=SIGMA if phase=="train" else 0.,
                explore_seed=noise_seed)

def baseline(p):
    job("check","check")
    assert load(OUT/"check.json")["passed"]
    batch=[case("baseline","M04",s,"baseline_M04") for s in p["sets"]["dev"]]
    wave("baseline",batch)
    return [load(score_file(c)) for c in batch]

def run_cli():
    parser=argparse.ArgumentParser()
    parser.add_argument("action",choices=["baseline","prepare","status","run"],nargs="?",default="run")
    parser.add_argument("--prepare",action="store_true")
    opts=parser.parse_args()
    if opts.action=="status":
        return status()
    OUT.mkdir(exist_ok=True,parents=True)
    with (OUT/"coordinator.lock").open("a+") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        signal.signal(signal.SIGTERM,lambda *args: (_ for _ in ()).throw(KeyboardInterrupt()))
        p=prepare()
        if opts.action=="prepare" or opts.prepare:
            return
        clock_init()
        initial=baseline(p)
        if opts.action=="run":
            run_training(p,initial)

def status():
    dur=PRIOR+sum(load(f)["matlab_seconds"] for f in (OUT/"preflight").glob("*_ledger.json"))
    live=[]
    for f in (OUT/"jobs").glob("*/attempt*/start.json"):
        end=f.with_name("end.json")
        if end.is_file():
            dur+=load(end)["seconds"]
        else:
            live.append(str(f.parent.relative_to(OUT)))
            dur+=time.time()-load(f)["unix"]
    scored={}
    for f in (OUT/"runs").glob("*/score.json"):
        phase=load(f)["phase"]
        scored[phase]=scored.get(phase,0)+1
    print(json.dumps(dict(combined_matlab_s=dur,live=live,scored=scored)))

def checked_score(c):
    f=score_file(c)
    declared=load(f.parent/"declaration.json")
    if declared!=c:
        raise ValueError(f"Scenario declaration differs: {c['id']}")
    row=load(f)
    if (row["id"],row["scene"],row["arm"],row["phase"])!=(c["id"],c["scene"]["id"],c["arm"],c["phase"]):
        raise ValueError(f"Score identity differs: {f}")
    return row

def safe(row):
    return bool(row["safe"] and row["complete"] and row["observer_ok"] and row["truth_isolated"]
            and all(row[k]==0 for k in ("fault","fallback","violations")))

def references(p):
    path=OUT/"preflight/reference_scores.json"
    refs=load(path)
    for phase in ("train","dev"):
        expected={s["id"]:s for s in p["sets"][phase]}
        assert set(refs[phase])==set(expected)
        for sid,scene in expected.items():
            row=refs[phase][sid]
            folder=LAST/"runs"/f"{phase}_FG_{sid}"
            declaration=load(folder/"declaration.json")
            assert row["scene"]==scene==declaration["scene"] and declaration["arm"]=="FG"
            for key,fn in [("source_sha256","rollout.mat"),("source_score_sha256","score.json"),
                            ("source_declaration_sha256","declaration.json")]:
                assert sha(folder/fn)==row[key]
            assert all(math.isfinite(row[k]) and row[k]>0 for k in ("segment_cm","measured_cm"))
            if phase=="dev":
                assert row["safe"] and safe(load(folder/"score.json"))
    return refs

def weight_file(seed,k):
    return OUT/"weights"/f"s{seed}_u{k:02d}.json"

def weight_checkpoint(network,r,seed,oldfile,episodes,learner):
    path=weight_file(seed,r)
    record=OUT/"updates"/f"s{seed}_u{r:02d}.json"
    if path.exists() and record.exists():
        prev=load(record)
        assert prev["weight_sha256"]==sha(path) and prev["old_weight_sha256"]==sha(oldfile)
        return
    updated,diagnostics=learner.update(network,load(oldfile),episodes,seed+r*100,SIGMA)
    save(path,updated)
    save(record,dict(round=r,seed=seed,old_weight_sha256=sha(oldfile),weight_sha256=sha(path),
         diagnostics=diagnostics,case_ids=[Path(e["features"]).parent.name for e in episodes]))

def training(p,reference,learner):
    network=load(NETWORK)
    initial=learner.initial_weights(network)
    for seed in SEEDS:
        save(weight_file(seed,0),initial)
    scenes={s["id"]:s for s in p["sets"]["train"]}
    for r in range(1,p["rounds"]+1):
        by_seed={}
        for si,seed in enumerate(SEEDS):
            ids=p["batches"][str(seed)][r-1]
            by_seed[seed]=[case("train","RL",scenes[sid],f"train_{seed}_{r:02d}",
                weight_file(seed,r-1),2026200000+100000*si+100*r+i) for i,sid in enumerate(ids)]
        requests=[c for row in zip(*by_seed.values()) for c in row]
        wave(f"train_{r:02d}",requests)
        for seed in SEEDS:
            episodes=[]
            failures=[]
            for c in by_seed[seed]:
                sc=checked_score(c)
                ref=reference[c["scene"]["id"]]
                if sc.get("recoverable_solver_failure"):
                    assert sc["ticks"]==0 and sc["termination"]=="SOLVER_NONCONVERGENCE" and not sc["complete"]
                    failures.append(dict(case_id=c["id"],reason=sc["termination"],error=sc["error_identifier"],
                                         diagnostic=sc["error_detail_file"]))
                    continue
                if not sc["truth_isolated"] or sc["ticks"]<=0:
                    raise RuntimeError(f"Training trace missing from {c['id']}, cannot assign measured rewards")
                features=score_file(c).parent/"features.csv"
                if not features.exists():
                    raise FileNotFoundError(features)
                assert sc["explore_seed"]==c["explore_seed"] and sc["exploration_sigma"]==SIGMA
                episodes.append(dict(features=str(features),phase="train",complete=sc["complete"],
                    speed_mps=c["scene"]["speed"],reference_full_cm=ref["measured_cm"],
                    reference_segment_cm=ref["segment_cm"]))
            oldfile=weight_file(seed,r-1)
            if failures:
                newfile=weight_file(seed,r)
                save(newfile,load(oldfile))
                assert sha(newfile)==sha(oldfile)
                save(OUT/"updates"/f"s{seed}_u{r:02d}.json",dict(round=r,seed=seed,
                     old_weight_sha256=sha(oldfile),weight_sha256=sha(newfile),
                     case_ids=[c["id"] for c in by_seed[seed]],
                     diagnostics=dict(update_skipped=True,reason="entire on-policy batch held for missing solver trajectory",
                                      solver_failures=failures,available_trajectories=len(episodes))))
            else:
                weight_checkpoint(network,r,seed,oldfile,episodes,learner)

def paired_summary(rows,reference):
    samples=[]
    for x in rows:
        b=reference[x["scene"]]
        eligible=safe(x) and bool(b["safe"]) and all(x.get(k) is not None and math.isfinite(x[k])
            and b.get(k) is not None and math.isfinite(b[k]) and b[k]>0 for k in ("segment_cm","measured_cm"))
        samples.append((x,b,eligible))
    def group(samples):
        good=[(x,b) for x,b,ok in samples if ok]
        result=dict(total=len(samples),valid=len(good),completed=sum(x["complete"] for x,b,ok in samples),
                    faults=sum((x["fault"] or 0) for x,b,ok in samples),
                    fallbacks=sum((x["fallback"] or 0) for x,b,ok in samples),
                    violations=sum((x["violations"] or 0) for x,b,ok in samples))
        for key,field in (("segment","segment_cm"),("full","measured_cm")):
            result[key]=dict(rl_mean_cm=None,fg_mean_cm=None,paired_pct=None,wins=0)
            if good:
                result[key]=dict(rl_mean_cm=statistics.mean(x[field] for x,b in good),
                    fg_mean_cm=statistics.mean(b[field] for x,b in good),
                    paired_pct=100*statistics.mean(x[field]/b[field]-1 for x,b in good),
                    wins=sum(x[field]<b[field] for x,b in good))
        return result
    answer={"all":group(samples),"low_mid":group([v for v in samples if v[0]["speed_mps"]<2]),
            "high":group([v for v in samples if v[0]["speed_mps"]==2])}
    for k in ("speed_mps","condition","path"):
        answer[k]={str(key):group([v for v in samples if v[0][k]==key]) for key in sorted({v[0][k] for v in samples})}
    return answer

def rank(summary):
    pct=summary["low_mid"]["segment"]["paired_pct"]
    return (summary["all"]["total"]-summary["all"]["valid"], pct if pct is not None else math.inf)

def evaluate(p,baseline_rows,refs):
    initial=paired_summary(baseline_rows,refs)
    records={}
    for r in CHECKPOINTS:
        by_seed={seed:[case("dev","RL",scene,f"dev_{seed}_{r:02d}",weight_file(seed,r))
                            for scene in p["sets"]["dev"]] for seed in SEEDS}
        # Distribute speeds, loads and seeds across workers.
        requests=[c for row in zip(*by_seed.values()) for c in row]
        wave(f"dev_{r:02d}",requests)
        for seed,cases in by_seed.items():
            records[seed,r]=paired_summary([checked_score(c) for c in cases],refs)
    winners={s:min(CHECKPOINTS,key=lambda r:(*rank(records[s,r]),r)) for s in SEEDS}
    median=sorted(SEEDS,key=lambda s:(*rank(records[s,winners[s]]),s))[1]
    chosen=winners[median]
    selected=records[median,chosen]
    failures,pct=rank(selected)
    base_failures,base_pct=rank(initial)
    opened=bool(failures==0 and base_failures==0 and pct<0 and pct<=base_pct)
    pick=dict(checkpoints={f"{seed}_{r:02d}":v for (seed,r),v in records.items()},initial=initial,
              winner_per_seed=winners,selected_seed=median,selected_round=chosen,
              selected=selected,open_blind=opened)
    # save/load immutability uses native string keys.
    pick["winner_per_seed"]={str(k):v for k,v in winners.items()}
    save(OUT/"selection.json",pick)
    weights=weight_file(median,chosen)
    job("lock","lock",weight_file=str(weights))
    save(OUT/"candidate_lock.json",dict(seed=median,round=chosen,open_blind=opened,
         policy_sha256=sha(OUT/"candidate.mat"),weights_sha256=sha(weights),
         protocol_sha256=sha(OUT/"protocol.json"),selection_sha256=sha(OUT/"selection.json")))
    return pick,weights

def blind(p,weights):
    arms={}
    for arm in ("FG","M04","RL"):
        arms[arm]=[case("blind",arm,s,f"blind_{arm}",weights if arm=="RL" else None) for s in p["sets"]["blind"]]
    wave("blind",[c for row in zip(*arms.values()) for c in row])
    refs={}
    for c in arms["FG"]:
        sc=checked_score(c)
        refs[sc["scene"]]=dict(sc,safe=safe(sc))
    return {arm:paired_summary([checked_score(c) for c in arms[arm]],refs) for arm in ("M04","RL")}

def export_scores():
    rows=[load(f) for f in sorted((OUT/"runs").glob("*/score.json"))]
    cols=["id","phase","arm","scene","condition","speed_mps","path","ticks","segment_ticks","complete",
          "observer_ok","truth_isolated","segment_cm","measured_cm","full_cm","safe","fault","fallback",
          "violations","termination","wall_s","exploration_sigma","explore_seed","error_identifier","recoverable_solver_failure"]
    tmp=OUT/"scores.csv.partial"
    with tmp.open("w",encoding="utf8",newline="") as f:
        wr=csv.DictWriter(f,fieldnames=cols,extrasaction="ignore")
        wr.writeheader()
        wr.writerows(rows)
    os.replace(tmp,OUT/"scores.csv")
    return rows

def finish(p,pick,test):
    rows=export_scores()
    counts={k:sum(s["phase"]==k for s in rows) for k in ("baseline","train","dev","blind")}
    assert counts==dict(baseline=48,train=768,dev=432,blind=144 if test else 0)
    assert len(rows)==len(list((OUT/"runs").glob("*/started.json")))
    checksum=load(OUT/"candidate_lock.json")["policy_sha256"]
    assert sha(OUT/"candidate.mat")==checksum
    combined=usage()
    assert combined<=TOTAL
    result=dict(counts=counts,total=sum(counts.values()),prior_matlab_s=PRIOR,
        new_matlab_s=combined-PRIOR,combined_matlab_s=combined,limit_s=TOTAL,
        solver_failures=[row["id"] for row in rows if row.get("recoverable_solver_failure")],
        updates_held=[f.stem for f in sorted((OUT/"updates").glob("*.json")) if load(f)["diagnostics"].get("update_skipped")],
        development_gate=pick["open_blind"],blind=test,
        blind_target_met=bool(test and rank(test["RL"])[0]==0 and rank(test["RL"])[1]<0),
        candidate_sha256=checksum,conclusion_allowed=False)
    save(OUT/"summary.json",result)
    lines=["# 开放末隐藏层的独立 RL 闭环训练","",
        "同场评估以 0.8、1.0、1.25 m/s 的 36 个场景为主。弯段从参考曲率首次至最后一次非零的有效控制拍，包含弯间直线。相对差为逐场横向 RMS 除以同场 Fixed-MPC 数值再减一，然后在场景间等权平均。","","| 开发集策略 | 有效全场景 | 低中速弯段 RMS（cm） | FG 弯段 RMS（cm） | 弯段逐场差（%） | 低中速全程逐场差（%） | 高速全程逐场差（%） |","|---|---:|---:|---:|---:|---:|---:|"]
    def entry(label,s):
        def n(v): return "—" if v is None else f"{v:.3f}"
        a=s["low_mid"]; b=a["segment"]
        return f"| {label} | {s['all']['valid']}/48 | {n(b['rl_mean_cm'])} | {n(b['fg_mean_cm'])} | {n(b['paired_pct'])} | {n(a['full']['paired_pct'])} | {n(s['high']['full']['paired_pct'])} |"
    lines.append(entry("M-s04",pick["initial"]))
    for seed in SEEDS:
        for r in CHECKPOINTS:
            lines.append(entry(f"{seed} · 更新 {r}",pick["checkpoints"][f"{seed}_{r:02d}"]))
    lines.extend(["",f"按预定规则锁定种子 {pick['selected_seed']} 的第 {pick['selected_round']} 次更新。"])
    if test:
        t=test["RL"]["low_mid"]
        lines+=["",f"独立终验的 36 对低中速场景中，弯段 RMS 有效配对 {t['valid']} 对，逐场相对差为 {t['segment']['paired_pct']}%。"]
    else:
        lines+=["","开发集未达到开启独立终验的条件，预登记的 48 个终验场景试跑 0 次。"]
    if result["solver_failures"]:
        lines+=["",f"物理积分器不收敛且没有返回轨迹的试跑共 {len(result['solver_failures'])} 次，均已计入次数。"
                    f"其中有 {len(result['updates_held'])} 个种子批次保留进入该批时的权重。见 [恢复记录](preflight/solver_failure_recovery.json)。"]
    lines+=["",f"本轮完成 {len(rows)} 次闭环仿真，MATLAB 新增 {result['new_matlab_s']/3600:.3f} 小时，三轮累计 {combined/3600:.3f} 小时。","",
        "首层权重冻结，末隐藏层与输出层合计开放 4,225 个参数。随机探索限名义、软胎两种工况，满载参加确定性评价。",
        "","[训练协议](protocol.json) · [各检查点结果](selection.json) · [逐场成绩](scores.csv) · [候选策略](candidate.mat)"]
    tmp=OUT/"REPORT.md.partial"
    tmp.write_text("\n".join(lines)+"\n",encoding="utf8")
    os.replace(tmp,OUT/"REPORT.md")

def run_training(p,baseline_rows):
    if (OUT/"REPORT.md").is_file() and (OUT/"summary.json").is_file():
        return
    import learn
    refs=references(p)
    # Assert each newly measured baseline used exactly the historical FG scene and raw adopted policy.
    cases=[case("baseline","M04",s,"baseline_M04") for s in p["sets"]["dev"]]
    initial=[checked_score(c) for c in cases]
    assert initial==baseline_rows
    for c in cases:
        assert c["scene"]==refs["dev"][c["scene"]["id"]]["scene"] and not c["weight_file"]
    save(OUT/"baseline_comparison.json",paired_summary(initial,refs["dev"]))
    inputs=dict(learner_sha256=sha(CODE/"learn.py"),
         matlab_entry_sha256=sha(CODE/"run_hidden_batch.m"),launcher_sha256=sha(CODE/"launch.py"),
         network_sha256=sha(NETWORK),reference_scores_sha256=sha(OUT/"preflight/reference_scores.json"),
         source_policy_sha256=sha(helpers["shared"]["SOURCE"]))
    recorded=OUT/"training_inputs.json"
    if not recorded.exists():
        save(recorded,inputs)
    original=load(recorded)
    if inputs!=original:
        for key in inputs.keys()-{"launcher_sha256","matlab_entry_sha256"}:
            if original[key]!=inputs[key]:
                raise RuntimeError(f"Frozen training input changed: {key}")
        registered=load(OUT/"preflight/training_registration.json")["files"]
        protocol_key=str((OUT/"protocol.json").relative_to(ROOT))
        assert registered[protocol_key]==sha(OUT/"protocol.json")
        for key,filename in (("launcher_sha256","launch.py"),("matlab_entry_sha256","run_hidden_batch.m"),
                             ("learner_sha256","learn.py")):
            assert registered[str((CODE/filename).relative_to(ROOT))]==original[key]
        save(OUT/"preflight/solver_failure_recovery.json",dict(
            prior_training_inputs_sha256=sha(recorded),source_before=original,source_after=inputs,
            frozen_protocol_sha256=registered[protocol_key],
            policy="Only confirmed Simulink nonlinear integration nonconvergence at hmin without a saved trajectory "
                   "is counted as failed. Each such seed/round keeps its old weights; all eight trials remain "
                   "in training records. Safety and selection criteria are unchanged."))
    assert sha(helpers["shared"]["SOURCE"])==helpers["shared"]["EXPECTED"]
    training(p,refs["train"],learn)
    pick,weights=evaluate(p,initial,refs["dev"])
    test=blind(p,weights) if pick["open_blind"] else {}
    finish(p,pick,test)

if __name__=="__main__":
    run_cli()
