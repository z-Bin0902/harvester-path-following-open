"""Predeclare and evaluate physical parameter mismatch on the 24 frozen 90-degree scenes."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import fcntl
import os
from pathlib import Path
import subprocess
import sys
import time

CODE=Path(__file__).resolve().parent
ROOT=CODE.parents[1]
sys.path.insert(0,str(ROOT/"tests/rl13_reward_ablation_90"))
from launch import JAVA,MATLAB,TEMPLATE,read,save,sha

OUT=ROOT/"results/rl13_mismatch_90"
DENSE=ROOT/"results/rl13_reward_ablation_90"
BASE=ROOT/"results/rl13_fixed_gate_90"
HEAD=ROOT/"results/headland_90_20261127/runs"
ARMS=("bc13","r06","m_s04","fixed","mhe")
LEVELS={
    "k0":(0,1.10,2.671,.503),
    "tire":(0,.94,2.671,.503),
    "load":(2300,1.10,2.671,.503),
    "steer":(0,1.10,1.5,.9),
    "combined":(2300,.94,1.5,.9)}


def historical(c,a):
    if a in ("bc13","r06"):
        return DENSE/"runs"/(c["case_id"]+"_"+a)
    if a=="fixed" or (a=="m_s04" and c["side"]=="L"):
        return BASE/"runs"/(c["case_id"]+"_"+a)
    return None


def folder(c,a,level):
    if level=="k0" and (f:=historical(c,a)):
        return f
    return OUT/"runs"/level/(c["case_id"]+"_"+a)


def register():
    prior=read(BASE/"protocol.json")
    assert read(BASE/"baseline_summary.json")["protocol_sha256"]==sha(BASE/"protocol.json")
    for a,v in prior["source_weights"].items():
        assert sha(Path(v["path"]))==v["sha256"] and sha(Path(v["network_path"]))==v["network_sha256"]
    assert sha(TEMPLATE)==prior["m_s04_sha256"]
    src=ROOT/"src/fixed_mpc_scenario_runner.m"
    code=src.read_text()
    changes=[("function run = fixed_mpc_scenario_runner(","function run = mismatch90_mpc_runner("),
             ("=pfcs_mismatch_plant_bind(plantVariant,tEnd);","=mismatch90_bind(plantVariant,tEnd);")]
    for old,new in changes:
        assert code.count(old)==1
        code=code.replace(old,new)
    rt=OUT/"runtime";rt.mkdir(parents=True,exist_ok=True);copy=rt/"mismatch90_mpc_runner.m"
    if copy.exists():
        assert copy.read_text()==code
    else:
        copy.write_text(code)
    levels={k:dict(payload_kg=z[0],rho_calpha=z[1],physical_wn=z[2],physical_zeta=z[3]) for k,z in LEVELS.items()}
    plan=dict(cases=prior["cases"],arms=ARMS,levels=levels,source_weights=prior["source_weights"],
        m_s04_path=str(TEMPLATE),m_s04_sha256=sha(TEMPLATE),source_plan=sha(BASE/"protocol.json"),
        archived_score_sha256=sha(BASE/"phase_scores.csv"),controls=prior["controls"],
        scenario="24 matched mirrored quarter turns: two radii, two speeds, three offset-heading starts. No applied force. Each level is compared with the same controller/scene at K0.",
        mismatch="Vehicle-only variation; tire scale .94/1.10, +2300 kg constant payload, slower second-order physical steering (1.5 rad/s, .9). Combined applies all three. No steering offset or friction change.",
        actuator_provenance="K0 true plant 2.671 rad/s, .503. Slow physical stress values borrowed from C1 K2 as an engineering test, not a measured loaded actuator. K0 MPC effective predictor starts at 2.217 rad/s, .565.",
        controller="Same fixed numerical MPC and MHE priors in every level. MHE continues normal online estimation. A study-local runner copy changes only the variant-binding call and entry name. Both physical and K0 configurations are separately validated by the original binder.",
        scoring="5 Hz true cutter-header lateral RMS per scene, then equal-case averages. Acquisition t<6 s; circular arc; first 30 post-arc ticks; remaining straight. Also 0–60 and 60–90 deg. Record completion, fault, fallback, both steering magnitude/rate checks; report paired coverage and clean sensitivity.",
        comparisons="Absolute per-phase error and each arm relative to its own matched K0. Right R06 vs Fixed, left R06 vs M-s04, R06 vs BC and MHE. For signed differences label which direction is better.",
        code=dict(original_mpc_runner_sha256=sha(src),study_runner_sha256=sha(copy),
                  split_binder_sha256=sha(CODE/"mismatch90_bind.m"),
                  native_binder_sha256=sha(ROOT/"src/pfcs_mismatch_plant_bind.m"),
                  native_physics_sha256=sha(ROOT/"src/plant_known_18state_sfun.m")))
    plan["arms"]=list(ARMS)
    dst=OUT/"protocol.json"
    if dst.exists():
        assert read(dst)==plan
    else:
        save(dst,plan)
    return plan


def task(c,a,lvl,parity=False):
    return dict(case_id=c["case_id"],side=c["side"],arm=a,level=lvl,parity=parity,
                directory=str(OUT/("parity" if parity else "runs")/lvl/(c["case_id"]+"_"+a)))


def work(plan):
    return [task(c,a,lvl) for lvl in LEVELS for c in plan["cases"] for a in ARMS
            if not (lvl=="k0" and historical(c,a))]


def pilot(plan):
    c=next(c for c in plan["cases"] if c["side"]=="R" and c["speed_mps"]==1.15 and c["posture"]=="large_away")
    return [task(c,a,"combined") for a in ARMS]+[task(c,"mhe","k0"),task(c,"fixed","k0",True),task(c,"mhe","k0",True)]


def run_group(plan,rows,stage,idx):
    pending=[r for r in rows if not (Path(r["directory"])/"result.json").exists()]
    if not pending:return
    worker=OUT/"jobs"/(stage+str(idx+1))
    job=worker/f"attempt{len(list(worker.glob('attempt*')))+1:02d}";job.mkdir(parents=True)
    for r in pending:
        loc=Path(r["directory"])
        if loc.exists():
            loc.rename(job/(r["level"]+"_"+loc.name+"_partial"))
    req=job/"request.json"
    save(req,dict(root=str(ROOT),out=str(OUT),archive=str(DENSE/"runs"),head=str(HEAD),
                  plan=str(OUT/"protocol.json"),tasks=pending))
    def quote(f):
        return "'"+str(f).replace("'","''")+"'"
    expr=f"addpath({quote(CODE)});mismatch90_batch({quote(req)});"
    start=time.monotonic()
    with (job/"console.log").open("w") as log:
        rc=subprocess.run([MATLAB,"-singleCompThread","-batch",expr],cwd=job,stdout=log,stderr=subprocess.STDOUT,
            env=dict(os.environ,MATLAB_JAVA=JAVA,OMP_NUM_THREADS="1",VECLIB_MAXIMUM_THREADS="1")).returncode
    save(job/"end.json",dict(exit_status=rc,elapsed_s=time.monotonic()-start))
    if rc:raise RuntimeError((job/"console.log").read_text()[-2200:])


def verify_pilot(plan):
    for r in pilot(plan):
        s=read(Path(r["directory"])/"result.json")
        assert s["binding_verified"] and s["native_termination"],(r,s)
        if r["level"]=="k0":
            assert s["path_completed"] and s["native_termination"]=="PATH_END_REACHED",(r,s)
    errors={}
    for r in [x for x in pilot(plan) if x["parity"]]:
        c=next(c for c in plan["cases"] if c["case_id"]==r["case_id"])
        path=folder(c,r["arm"],"k0")
        def trace(f):
            with (f/"series.csv").open() as stream: return list(csv.DictReader(stream))
        left,right=trace(path),trace(Path(r["directory"]))
        assert len(left)==len(right)
        q={k:max(abs(float(a[k])-float(b[k])) for a,b in zip(left,right)) for k in ("t_s","ey_truth_m","epsi_truth_rad","s_truth_m","delta_cmd_rad")}
        assert max(q.values())<1e-8,(r,q)
        errors[r["arm"]]=q
    save(OUT/"pilot_audit.json",dict(n=len(pilot(plan)),parity_errors=errors,protocol_sha256=sha(OUT/"protocol.json")))
    print("Nominal parity",errors,flush=True)


def execute(plan,stage,rows,n):
    # Distribute expensive MHE runs evenly, along with fast policies. Sessions are isolated.
    assignments=[[] for _ in range(n)];cost=[0]*n
    for r in sorted(rows,key=lambda r: -{"mhe":40,"fixed":13}.get(r["arm"],7)):
        if (Path(r["directory"])/"result.json").exists():continue
        i=min(range(n),key=lambda ix:cost[ix])
        assignments[i].append(r);cost[i]+={"mhe":40,"fixed":13}.get(r["arm"],7)
    # Interleave costly and inexpensive arms and stress levels in each worker.
    for g in assignments:
        g.sort(key=lambda r:(r["case_id"],r["level"],r["arm"]))
    with ThreadPoolExecutor(n) as pool:
        futures=[pool.submit(run_group,plan,g,stage,i) for i,g in enumerate(assignments)]
        for f in futures:f.result()


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("mode",choices=["register","pilot","matrix","all"]);p.add_argument("--workers",type=int,default=5)
    args=p.parse_args();plan=register();print("600 scored trajectories, 84 archived, 516 new plus 2 parity runs.",flush=True)
    if args.mode=="register":sys.exit()
    with (OUT/"study.lock").open("a") as guard:
        fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.mode in ("pilot","all"):
            execute(plan,"pilot",pilot(plan),min(args.workers,4));verify_pilot(plan)
        if args.mode in ("matrix","all"):
            verify_pilot(plan);execute(plan,"matrix",work(plan),args.workers)
