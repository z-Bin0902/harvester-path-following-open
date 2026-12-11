"""Run the predeclared new geometries independently of training and selection."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import fcntl
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

CODE=Path(__file__).resolve().parent
ROOT=CODE.parents[1]
STUDY=ROOT/"results/dense_preview_90"
OUT=STUDY/"confirmation"
MATLAB="/Applications/MATLAB_R2026b.app/bin/matlab"
JAVA=(os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def save(p,data):
    p.write_text(json.dumps(data,indent=2,ensure_ascii=False)+"\n")

def scenes(arms):
    plan=json.loads((STUDY/"protocol.json").read_text())
    policies={"fixed":None,"raw3":ROOT/"results/rl_bc_coverage_r4_20261112/bc_M_s04/bc_policy.mat",
              "matched3":ROOT/"results/symmetric_rl_90/training/candidate.mat",
              "dense13":STUDY/"training/candidate.mat"}
    rows=[]
    for geometry in plan["new_confirmation"]["geometry"]:
        for side in ("L","R"):
            for attitude in ("toward","away"):
                for arm in arms:
                    name=geometry["name"]
                    p=policies[arm]
                    if arm=="dense13":
                        lock=json.loads((STUDY/"training/candidate_lock.json").read_text())
                        assert sha(p)==lock["candidate_sha256"]
                    if arm=="matched3":
                        assert sha(p)=="104fc027813e7bac786bcc6057b4b241aabad8445ee0128941a951cf9316e0fa"
                    if arm=="raw3":
                        assert sha(p)=="3820c71852a3b6bab39a8ea5a28ab5251a873c3fb75c8c3f8009f4949c82f6a8"
                    row=dict(geometry= name, **geometry,side=side,attitude=attitude,arm=arm,
                             id=f"{name}_{attitude}_{side}_{arm}",policy=str(p) if p else "",
                             policy_sha=sha(p) if p else "")
                    rows.append(row)
    return rows

def batch(group,stage,i):
    remaining=[c for c in group if not (OUT/"runs"/c["id"]/"summary.json").is_file()]
    if not remaining:return
    parent=OUT/"jobs"/f"{stage}_{i}";job=parent/f"attempt{len(list(parent.glob('attempt*')))+1:02d}";job.mkdir(parents=True)
    for c in remaining:
        partial=OUT/"runs"/c["id"]
        if partial.exists():partial.rename(job/("incomplete_"+c["id"]))
    q=lambda p:"'"+str(p).replace("'","''")+"'"
    req=job/"request.json";save(req,dict(root=str(ROOT),output=str(OUT),cases=remaining,plan_sha=sha(STUDY/"protocol.json")))
    expr=f"addpath({q(CODE)});confirm_batch({q(req)});"
    before=time.monotonic()
    with (job/"console.log").open("w") as f:
        rc=subprocess.run([MATLAB,"-singleCompThread","-batch",expr],cwd=job,stdout=f,stderr=subprocess.STDOUT,
            env=dict(os.environ,MATLAB_JAVA=JAVA,OMP_NUM_THREADS="1",VECLIB_MAXIMUM_THREADS="1")).returncode
    save(job/"end.json",dict(exit_status=rc,seconds=time.monotonic()-before))
    if rc:raise RuntimeError((job/"console.log").read_text()[-1800:])

if __name__ == "__main__":
    parser=argparse.ArgumentParser();parser.add_argument("stage",choices=["baseline","dense"]);parser.add_argument("--workers",type=int,default=2)
    parser.add_argument("--wait-lock", action="store_true")
    args=parser.parse_args()
    OUT.mkdir(parents=True,exist_ok=True)
    with (OUT/(args.stage+".lock")).open("a") as guard:
        fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.stage=="dense" and args.wait_lock:
            while not (STUDY/"training/candidate_lock.json").is_file():
                time.sleep(1)
        rows=scenes(("raw3","matched3","fixed") if args.stage=="baseline" else ("dense13",))
        with ThreadPoolExecutor(args.workers) as pool:
            results=[pool.submit(batch,rows[i::args.workers],args.stage,i) for i in range(args.workers)]
            for r in results:r.result()
