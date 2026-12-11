"""Run the speed-scheduled on-policy output-head experiment. Default action resumes it."""
import argparse
import concurrent.futures
import csv
import fcntl
import hashlib
import json
import math
import os
import random
import signal
import subprocess
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / "results/rl_speed_scheduled_search_20261124"
PREVIOUS = ROOT / "results/rl_closed_loop_search_20261124"
PREVIOUS_CODE = ROOT / "tests/rl_closed_loop_search/launch.py"
# Reuse the established input inventory and causal calibration basis. Both helpers only read.
shared = dict(__file__=str(PREVIOUS_CODE), __name__="prior_search_readonly")
exec(compile(PREVIOUS_CODE.read_bytes(), str(PREVIOUS_CODE), "exec"), shared)
SPEEDS, PATHS, CONDITIONS = shared["SPEEDS"], shared["PATHS"], shared["CONDS"]
SEEDS = [2026112421, 2026112422, 2026112423]
SPLITS = ["train", "dev", "blind"]
TOTAL = 54000.
WORKERS = 3
MARGIN = 70.
ACTIVE = {}
MUTEX = threading.Lock()
BOOT = threading.Lock()
STOP = threading.Event()
PRIOR = None
CLOSED = None

def load(path):
    return json.loads(Path(path).read_bytes())

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def save(path, obj):
    path = Path(path)
    path.parent.mkdir(exist_ok=True, parents=True)
    if path.exists():
        if load(path) != obj:
            raise RuntimeError(f"Different immutable record at {path}")
        return
    tmp = path.with_name(path.name + f".{os.getpid()}.{threading.get_ident()}.partial")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, allow_nan=False, indent=2) + "\n", encoding="utf8")
    os.replace(tmp, path)

def stamp():
    return datetime.now(timezone.utc).isoformat()

def protocol():
    grid = [(s, p, c) for s in range(4) for p in range(4) for c in range(3)]
    sets = {}
    for j, phase in enumerate(SPLITS):
        rng = random.Random(2026112411 + j)
        radii = [round(5.201 + .004 * (3*i+j), 3) for i in range(48)]
        rng.shuffle(radii)
        scenes = []
        for i, (s, p, c) in enumerate(grid):
            lead = round(rng.uniform(16,24), 3)
            arc = rng.uniform(*[(95,119),(61,85),(75,102),(75,102)][p])
            sign = (-1)**(s+p+c+j)
            scenes.append(dict(id=f"{'TVH'[j]}{i+1:02d}", template=4*p+s+1,
                path=PATHS[p], speed=SPEEDS[s], condition=CONDITIONS[c], radius=radii[i],
                ey=round(sign*rng.uniform(.21,.30),4), psi=round(sign*rng.uniform(3,6),4),
                angle=round(arc,3), lead=lead, tail=round(40-lead,3),
                insert=round(rng.uniform(12,16),3), line=round(rng.uniform(52,58),3),
                order=7000+100*j+i, seed=2026114000+j*100+i))
        sets[phase] = scenes
    old = load(PREVIOUS / "protocol.json")
    used = {s["radius"] for k in ("training","selection","holdout") for s in old[k]} | {5.8}
    radii = {s["radius"] for gs in sets.values() for s in gs}
    assert len(radii)==144 and not used.intersection(radii) and min(radii)>=5.2 and max(radii)<=5.8
    schedules = {}
    for seed in SEEDS:
        rng = random.Random(seed)
        # Each batch spans all three plants and several speeds and all eight batches cover each cell once.
        buckets = [[i for i, (_,_,plant) in enumerate(grid) if plant==c] for c in range(3)]
        for b in buckets:
            rng.shuffle(b)
        rounds = []
        for k in range(8):
            batch = [i for b in buckets for i in b[2*k:2*k+2]]
            rng.shuffle(batch)
            rounds.append(batch)
        assert sorted(sum(rounds,[]))==list(range(48))
        schedules[str(seed)] = rounds
    return dict(sets=sets, seeds=SEEDS, rounds_zero_based=schedules, rounds_per_seed=8,
        prior_seconds=load(PREVIOUS/"summary.json")["matlab_seconds"], combined_limit_s=TOTAL,
        max_rollouts=1104, planned_rollouts={"training_frozen_FG":48,"training_A_B":576,
            "development_FG_A_B":336,"conditional_blind_FG_A_B":144},
        controller="Original M-s04 sensor interface, frozen hidden features and M-s04 logit. "
            "A adds d.h. B adds tanh((measured_vx_mps-1.55)/0.25)*d.h. Both train 65 residual weights.",
        calibration="Frozen original network and eight previously collected M-s04 training observation files only. "
            "Straight-preserving covariance-scaled directions; no test observations or teacher actions.",
        optimizer="8 on-policy antithetic updates per paired seed and arm. Each uses 6 training geometries, "
            "one signed pair per geometry, measured RMS / same-scene FG. Failed trials cost 8; valid ratios capped at 6 "
            "for updates only. Linear step of 0.85*radius*clip(loss_difference/0.035,-1,1); "
            "radii [0.055,0.040,0.035,0.040,0.030,0.030,0.027,0.025] measured in calibrated logit scale. "
            "Directions: projected speed-emphasized policy output, lateral error, preview contrast, heading error, speed-weighted lateral, "
            "speed-weighted preview, speed-weighted heading, projected speed-emphasized policy output. Each direction mixes a paired "
            "seeded 10% whitened component. No development decisions during training.",
        selection="48 dev cells equally weighted. For each arm rank seeds by failed pairs then mean measured relative "
            "RMS then seed ID. Freeze median-ranked seed. Pick the better of the two representatives by the same ranking; "
            "A breaks exact ties. Open blind only if selected representative has 48/48 safe valid pairs and measured mean "
            "relative RMS below zero. Nonwinning arm evaluated as secondary only. One final checkpoint per seed.",
        safety="Both arms in every accepted pair reach path end, valid observations and isolated truth, "
            "operational pass, no faults/fallbacks/angle or rate violations.",
        blind_test="48 fresh matched cases. Primary test: all 48 selected-policy/FG pairs safe, mean of "
            "(candidate full lateral RMS / FG full lateral RMS - 1) < 0; Truth only in offline analysis.",
        scope="Exploratory Plant-Known. Frozen FG with F at 2.0 m/s.", conclusion_allowed=False)

def inventory():
    files = shared["guard"]()
    for f in [PREVIOUS_CODE, PREVIOUS/"network.json", PREVIOUS/"protocol.json", PREVIOUS/"summary.json",
              *[PREVIOUS/f"runs/base_T{i:02d}/observations.csv" for i in range(1,9)]]:
        files[str(f.relative_to(ROOT))] = sha(f)
    return files

def prepare():
    p = protocol()
    assert sha(shared["SOURCE"]) == shared["EXPECTED"]
    save(OUT/"protocol.json", p)
    base = OUT/"protected_before.json"
    if not base.exists():
        save(base, inventory())
    save(OUT/"authorization.json", dict(approval="批准实施并运行",prior_seconds=p["prior_seconds"],
          limit_combined_seconds=TOTAL, max_simulations=1104, tests="Plant-Known exploratory only"))
    return p

def init_clock():
    global CLOSED, PRIOR
    PRIOR = load(PREVIOUS/"summary.json")["matlab_seconds"]
    CLOSED = sum(load(f)["matlab_seconds"] for f in (OUT/"preflight").glob("*_ledger.json"))
    for start in (OUT/"jobs").glob("*/attempt*/start.json"):
        fin = start.with_name("end.json")
        if not fin.exists():
            raise RuntimeError(f"Unclosed MATLAB process ledger. Reconcile process before resuming: {start}")
        CLOSED += load(fin)["seconds"]

def usage():
    with MUTEX:
        now = time.monotonic()
        return PRIOR + CLOSED + sum(now-start for start in ACTIVE.values())

def quote(path):
    return "'" + str(path).replace("'", "''") + "'"

def stop_group(proc):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid,signal.SIGTERM)
        proc.wait(timeout=3)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid,signal.SIGKILL)
        proc.wait()
    except ProcessLookupError:
        pass

def guard_budget():
    if STOP.is_set():
        raise InterruptedError("Run interrupted")
    if usage() >= TOTAL-MARGIN:
        STOP.set()
        raise TimeoutError("Cumulative MATLAB budget reached its shutdown reserve")

def score_path(c):
    return OUT/"runs"/c["id"]/"score.json"

def run_job(name, mode, **fields):
    global CLOSED
    job = OUT/"jobs"/name
    spec = job/"job.json"
    save(spec,dict(root=str(ROOT),out=str(OUT),mode=mode,**fields))
    done = job/"done.json"
    cases = fields.get("cases",[])
    if done.exists():
        return
    if cases:
        for c in cases:
            path=score_path(c)
            if (path.parent/"started.json").exists() and not path.exists() and not (path.parent/"rollout.mat").exists():
                raise RuntimeError(f"Interrupted trial {c['id']}; refusing an unaccounted extra simulation")
        expected=[score_path(c) for c in cases]
    elif mode=="lock":
        expected=[OUT/"candidate_A.mat",OUT/"candidate_B.mat"]
    else:
        expected=[OUT/"check.json"]
    if all(f.is_file() for f in expected):
        save(done,{"ok":True})
        return
    for attempt in range(3):
        att=job/f"attempt{len(list(job.glob('attempt*')))+1:02d}"
        att.mkdir()
        expr=f"addpath({quote(CODE)});run_speed_search({quote(spec)});"
        env=dict(os.environ,MATLAB_JAVA=shared["JAVA"],OMP_NUM_THREADS="1",VECLIB_MAXIMUM_THREADS="1")
        entered=att/"matlab_entered.json"
        proc=None
        started=None
        startup_failure=False
        try:
            with (att/"console.log").open("wb") as io:
                with BOOT:
                    guard_budget()
                    save(att/"start.json",{"unix":time.time()})
                    started=time.monotonic()
                    with MUTEX:
                        ACTIVE[str(att)]=started
                    proc=subprocess.Popen([shared["MATLAB"],"-singleCompThread","-batch",expr],
                        stdout=io,stderr=subprocess.STDOUT,cwd=att,env=env,start_new_session=True)
                    save(att/"pid.json",{"pid":proc.pid})
                    while proc.poll() is None and not entered.exists():
                        guard_budget()
                        if time.monotonic()-started>110:
                            startup_failure=True
                            break
                        time.sleep(.4)
                while not startup_failure and proc.poll() is None:
                    guard_budget()
                    time.sleep(.75)
                if not startup_failure and (proc.returncode!=0 or not all(f.is_file() for f in expected)):
                    raise RuntimeError(f"MATLAB job {name} failed, see {att/'console.log'}")
        finally:
            stop_group(proc)
            if started is not None:
                seconds=time.monotonic()-started
                save(att/"end.json",dict(seconds=seconds,entered=entered.exists()))
                with MUTEX:
                    ACTIVE.pop(str(att))
                    CLOSED+=seconds
        if not startup_failure:
            save(done,dict(ok=True))
            print(f"{name} complete; cumulative {usage()/3600:.2f} MATLAB hours",flush=True)
            return
    raise RuntimeError(f"MATLAB startup failed three times: {job}")

def wave(name,cases):
    # Jobs stay independent and alternate arms/conditions within every process.
    with concurrent.futures.ThreadPoolExecutor(max_workers=WORKERS) as pool:
        futures=[pool.submit(run_job,f"{name}_{w+1}","cases",cases=cases[w::WORKERS])
                 for w in range(min(len(cases),WORKERS))]
        try:
            for future in concurrent.futures.as_completed(futures):
                future.result()
        except (TimeoutError,InterruptedError,KeyboardInterrupt):
            STOP.set()
            raise

def case(phase,scene,arm,key,delta):
    return dict(id=f"{key}_{scene['id']}",arm=arm,phase=phase,scene=scene,
        delta=np.asarray(delta,dtype=np.float32).astype(float).tolist())

def score(c):
    s=load(score_path(c))
    if (s["id"],s["scene"],s["phase"],s["arm"]) != (c["id"],c["scene"]["id"],c["phase"],c["arm"]):
        raise ValueError(f"Score identity mismatch in {c['id']}")
    return s

def measured(s):
    x=s.get("measured_cm")
    return bool(s.get("complete") and s.get("observer_ok") and s.get("truth_isolated")
                and x is not None and math.isfinite(x) and x>0)

def safe(s):
    return measured(s) and s.get("safe") and all(s.get(k)==0 for k in ("fault","fallback","violations"))

def directions(p):
    old=load(PREVIOUS/"protocol.json")
    net=load(PREVIOUS/"network.json")
    head=np.r_[np.ravel(net["w3"]),np.ravel(net["b3"])]
    axes,whiten,scale=shared["straight_preserving_axes"](net,old,head)
    # Axis 6 is output gain with measured speed emphasis, including low-speed feedback.
    ordered=[axes[k] for k in (6,2,0,4,3,1,5,6)]
    result={}
    for seed in p["seeds"]:
        rng=np.random.default_rng(seed)
        result[seed]=[scale(axis + .1*scale(whiten@rng.standard_normal(whiten.shape[1]))) for axis in ordered]
    return result

def train(p):
    zero=np.zeros(65)
    scenes=p["sets"]["train"]
    fg_cases=[case("train",s,"FG","train_FG",zero) for s in scenes]
    wave("train_fg",fg_cases)
    baselines=[score(c) for c in fg_cases]
    if not all(measured(v) for v in baselines):
        raise RuntimeError("Training FG reference incomplete; paired objective unavailable")
    axes=directions(p)
    centers={(a,seed):zero.copy() for a in ("A","B") for seed in SEEDS}
    for k,radius in enumerate((.055,.040,.035,.040,.030,.030,.027,.025)):
        requests=[]
        pairs={}
        for seed in SEEDS:
            indices=p["rounds_zero_based"][str(seed)][k]
            for i in indices:
                for a in ("A","B"):
                    d=centers[a,seed]
                    for sign,tag in ((1,"p"),(-1,"m")):
                        c=case("train",scenes[i],a,f"r{k+1}_{seed}_{a}{tag}",d+sign*radius*axes[seed][k])
                        requests.append(c)
                        pairs[a,seed,i,tag]=c
        wave(f"r{k+1:02d}",requests)
        for a,seed in centers:
            costs=[]
            fail=[]
            for tag in ("p","m"):
                ratios=[]
                for i in p["rounds_zero_based"][str(seed)][k]:
                    s=score(pairs[a,seed,i,tag])
                    ratios.append(min(6.,s["measured_cm"]/baselines[i]["measured_cm"]) if measured(s) else 8.)
                costs.append(float(np.mean(ratios)))
                fail.append(sum(v==8. for v in ratios))
            factor=.85*radius*float(np.clip((costs[1]-costs[0])/.035,-1,1))
            centers[a,seed]=np.asarray(centers[a,seed]+factor*axes[seed][k],dtype=np.float32).astype(float)
            save(OUT/"checkpoints"/f"{a}_{seed}_r{k+1}.json",dict(seed=seed,arm=a,round=k+1,
                delta=centers[a,seed].tolist(),mean_cost_plus_minus=costs,failures_plus_minus=fail,step=factor))
    return centers

def paired(candidates,references,metric):
    values=[]
    for c,b in zip(candidates,references,strict=True):
        assert c["scene"]==b["scene"] and c["phase"]==b["phase"] and b["arm"]=="FG"
        ok=bool(safe(c) and safe(b))
        x,y=c.get(metric),b.get(metric)
        comparable=ok and x is not None and y is not None and math.isfinite(x) and math.isfinite(y) and y>0
        if comparable:
            values.append((x,y))
    n=len(values)
    return dict(total=len(candidates),valid=n,failures=len(candidates)-n,
        mean_relative_pct=float(100*np.mean([x/y-1 for x,y in values])) if n else None,
        mean_rl_cm=float(np.mean([x for x,y in values])) if n else None,
        mean_fg_cm=float(np.mean([y for x,y in values])) if n else None,
        wins=sum(x<y for x,y in values),candidate_completed=sum(bool(s.get("complete")) for s in candidates),
        candidate_fault=sum(s.get("fault") or 0 for s in candidates),candidate_fallback=sum(s.get("fallback") or 0 for s in candidates),
        candidate_violations=sum(s.get("violations") or 0 for s in candidates))

def rank(row):
    gap=row["mean_relative_pct"]
    return row["failures"],(gap if gap is not None else math.inf),row["seed"]

def comparison_wave(phase,scenes,policies):
    groups={}
    fixed=[case(phase,s,"FG",f"{phase}_FG",np.zeros(65)) for s in scenes]
    for (a,seed),delta in policies.items():
        groups[a,seed]=[case(phase,s,a,f"{phase}_{a}_{seed}",delta) for s in scenes]
    requests=[c for row in zip(fixed,*groups.values(),strict=True) for c in row]
    wave(phase,requests)
    return [score(c) for c in fixed], {key:[score(c) for c in cs] for key,cs in groups.items()}

def select(p,centers):
    fg,groups=comparison_wave("dev",p["sets"]["dev"],centers)
    rows=[dict(arm=a,seed=seed,**paired(cs,fg,"measured_cm")) for (a,seed),cs in groups.items()]
    reps={a:sorted([r for r in rows if r["arm"]==a],key=rank)[1] for a in ("A","B")}
    selected=min(reps,key=lambda a:(*rank(reps[a])[:2],a))
    winner=reps[selected]
    opened=winner["valid"]==48 and winner["mean_relative_pct"]<0
    pick=dict(all_seeds=rows,representatives=reps,primary_arm=selected,open_blind=opened)
    save(OUT/"selection.json",pick)
    policies={(a,rep["seed"]):centers[a,rep["seed"]] for a,rep in reps.items()}
    run_job("lock","lock",heads={a:v.tolist() for (a,seed),v in policies.items()})
    locks={a:sha(OUT/f"candidate_{a}.mat") for a in ("A","B")}
    save(OUT/"candidate_lock.json",dict(hashes=locks,primary_arm=selected,representatives={a:r["seed"] for a,r in reps.items()},
        selection_sha256=sha(OUT/"selection.json"),protocol_sha256=sha(OUT/"protocol.json"),blind_authorized=opened))
    return pick,policies

def write_csv():
    rows=[load(f) for f in sorted((OUT/"runs").glob("*/score.json"))]
    keys=["id","phase","scene","arm","condition","path","speed_mps","complete","observer_ok","truth_isolated",
        "measured_cm","full_cm","safe","fault","fallback","violations","termination","wall_s"]
    tmp=OUT/"scores.csv.partial"
    with tmp.open("w",newline="",encoding="utf8") as file:
        writer=csv.DictWriter(file,fieldnames=keys,extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    os.replace(tmp,OUT/"scores.csv")
    return rows

def fmt(value):
    return f"{value:.3f}" if value is not None else "—"

def finish(p,pick,blind):
    for a,checksum in load(OUT/"candidate_lock.json")["hashes"].items():
        assert sha(OUT/f"candidate_{a}.mat")==checksum
    before=load(OUT/"protected_before.json")
    # Validate each exact file by path, including MATLAB packages on network volumes.
    changed=[rel for rel,sig in before.items() if not (ROOT/rel).is_file() or sha(ROOT/rel)!=sig]
    save(OUT/"protected_check.json",dict(registered=len(before),mismatch=changed))
    if changed:
        raise RuntimeError(f"Changed protected inputs: {changed}")
    rows=write_csv()
    expected=1104 if pick["open_blind"] else 960
    assert len(rows)==expected
    summary=dict(count=len(rows),phases={phase:sum(r["phase"]==phase for r in rows) for phase in SPLITS},
        selection=pick,blind=blind,prior_matlab_s=PRIOR,combined_matlab_s=usage(),conclusion_allowed=False,
        experiment_target_met=bool(blind and blind[pick["primary_arm"]]["valid"]==48 and
            blind[pick["primary_arm"]]["mean_relative_pct"]<0))
    save(OUT/"summary.json",summary)
    lines=["# 独立转向策略的闭环训练","",
        "M-s04 提供初始网络。A 学习共享转向修正，B 以实测车速平滑调节同一个修正项。两组均训练 65 个参数。"
        "训练只使用本策略闭环产生的测量误差，每个训练场景用同场固定 MPC（FG）的测量 RMS 归一化。",
        "","## 开发集","",
        "| 方案 | 训练种子 | 有效配对 | 策略横向 RMS（cm） | FG 横向 RMS（cm） | 平均逐场相对差（%） | 胜场 |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for r in sorted(pick["all_seeds"],key=lambda r:(r["arm"],r["seed"])):
        lines.append(f"| {r['arm']} | {r['seed']} | {r['valid']}/48 | {fmt(r['mean_rl_cm'])} | "
            f"{fmt(r['mean_fg_cm'])} | {fmt(r['mean_relative_pct'])} | {r['wins']} |")
    a=pick["primary_arm"]
    lines+=["",f"每组按三个种子的开发集排名锁定居中的种子。预先选中的方案为 {a}，种子 {pick['representatives'][a]['seed']}。"]
    if blind:
        lines+=["","## 独立终验","","| 方案 | 有效配对 | 策略横向 RMS（cm） | FG 横向 RMS（cm） | 平均逐场相对差（%） | 胜场 |",
            "|---|---:|---:|---:|---:|---:|"]
        for arm,r in blind.items():
            lines.append(f"| {arm} | {r['valid']}/48 | {fmt(r['mean_rl_cm'])} | {fmt(r['mean_fg_cm'])} | {fmt(r['mean_relative_pct'])} | {r['wins']} |")
        lines+=["",f"预选方案独立终验目标{'已达成' if summary['experiment_target_met'] else '未达成'}。"]
    else:
        lines+=["","开发集未达到开启独立终验的预注册条件。48 个终验场景尚未试跑。"]
    lines+=["",f"完成 {len(rows)} 次本轮闭环试跑。两轮累计 MATLAB 用时 {summary['combined_matlab_s']/3600:.3f} 小时，"
        f"上限 15 小时。已按 SHA-256 复核 {len(before)} 个受保护输入。",
        "","证据范围为 Plant-Known 探索性仿真。现用策略为 M-s04。","",
        "[逐场成绩](scores.csv) · [运行协议](protocol.json) · [候选锁定](candidate_lock.json)"]
    tmp=OUT/"REPORT.md.partial"
    tmp.write_text("\n".join(lines)+"\n",encoding="utf8")
    os.replace(tmp,OUT/"REPORT.md")

def run(p):
    if (OUT/"summary.json").is_file() and (OUT/"REPORT.md").is_file():
        return
    init_clock()
    run_job("check","check")
    centers=train(p)
    pick,policies=select(p,centers)
    blind={}
    if pick["open_blind"]:
        fg,groups=comparison_wave("blind",p["sets"]["blind"],policies)
        blind={a:paired(cs,fg,"full_cm") for (a,seed),cs in groups.items()}
    finish(p,pick,blind)

def status():
    jobs=OUT/"jobs"
    archived_seconds=sum(load(f)["matlab_seconds"] for f in (OUT/"preflight").glob("*_ledger.json"))
    live=[]
    for f in jobs.glob("*/attempt*/start.json"):
        end=f.with_name("end.json")
        if end.exists():
            archived_seconds+=load(end)["seconds"]
        else:
            live.append(str(f.parent.relative_to(OUT)))
            archived_seconds+=max(0,time.time()-load(f)["unix"])
    cnt={s:0 for s in SPLITS}
    for f in (OUT/"runs").glob("*/score.json"):
        cnt[load(f)["phase"]]+=1
    print(json.dumps(dict(counts=cnt,current_jobs=live,current_matlab_s=archived_seconds,
                          cumulative_s=archived_seconds+load(PREVIOUS/"summary.json")["matlab_seconds"],
                          report_ready=(OUT/"REPORT.md").exists()),ensure_ascii=False))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action",nargs="?",choices=["run","prepare","status"],default="run")
    parser.add_argument("--protocol-only",action="store_true")
    args=parser.parse_args()
    if args.action=="status":
        status()
        return
    OUT.mkdir(parents=True,exist_ok=True)
    with (OUT/"coordinator.lock").open("a+") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        def shutdown(signum,frame):
            STOP.set()
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM,shutdown)
        proto=prepare()
        if not args.protocol_only and args.action=="run":
            try:
                run(proto)
            except (TimeoutError,InterruptedError):
                write_csv()
                status()
                raise
if __name__=="__main__":
    main()
