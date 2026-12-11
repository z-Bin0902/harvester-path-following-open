"""Run the frozen baselines and, when warranted by the paired data, entry crossovers."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import fcntl
import os
from pathlib import Path
import subprocess
import sys
import time

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
sys.path.insert(0, str(ROOT/"tests/rl13_reward_ablation_90"))
from launch import JAVA, MATLAB, TEMPLATE, read, save, sha

SOURCE = ROOT/"results/rl13_reward_ablation_90"
OUT = ROOT/"results/rl13_fixed_gate_90"
ORIG = ROOT/"results/headland_90_20261127/runs"
DONORS = ("bc13","r06")


def register():
    prior = read(SOURCE/"protocol.json")
    manifest = read(SOURCE/"summary.json")["audit"]
    assert sha(SOURCE/"protocol.json") == manifest["protocol_sha256"]
    assert sha(TEMPLATE) == prior["template_sha256"]
    for v in prior["frozen_weights"].values():
        assert sha(Path(v["path"]))==v["sha256"] and sha(Path(v["network_path"]))==v["network_sha256"]
    fixed = [read(ORIG/f"away_{side}_FG/declaration.json") for side in ("L","R")]
    for k in ("run_context","shadow"):
        assert fixed[0][k]==fixed[1][k]
    assert fixed[0]["run_context"]["candidate_id"]=="gentle_tracking_g2"
    plan = dict(cases=prior["cases"], controls=prior["controls"], source_protocol_sha256=manifest["protocol_sha256"],
                source_scores_sha256=sha(SOURCE/"phase_scores.csv"), source_weights=prior["frozen_weights"],
                m_s04_file=str(TEMPLATE), m_s04_sha256=sha(TEMPLATE), fixed_context=fixed[0]["run_context"],
                fixed_actuator_configuration=fixed[0]["shadow"], cases_by_arm={"fixed":24,"m_s04_left":12,"bc13_archived":24,"r06_archived":24},
                comparisons="Right R06 strictly smaller than Fixed; left R06 no larger than original M-s04. Primary: pure arc; also report arc plus six seconds per historical contract. Compare all four phases in mm. No retuning.",
                windows=prior["scoring"], arc_angle_windows_deg=[[0,30],[30,60],[60,90],[0,60]],
                conditional="Use the 12 cases at 1.15 m/s. For each direction separately, compare equal-case mean RMS from the first 60 degrees. If Fixed is lower than R06 on either direction, branch BOTH frozen 13-point actors at the first curved tick of BOTH donors in all twelve cases (48 branches).",
                entry_design="Full paired 2-by-2 branch; restore plant and all control/sensor histories. Primary within-branch score: same true 0–60 deg arc samples; separately 0–30, 30–60, 60–90. Compare self-replays to original native samples. If needed report boundary sensitivity separately.")
    OUT.mkdir(parents=True,exist_ok=True)
    dest=OUT/"protocol.json"
    if dest.exists():
        assert read(dest)==plan
    else:
        save(dest,plan)
    return plan


def job_group(plan,stage,idx,tasks):
    base=OUT/("runs" if stage=="baseline" else "branches")
    if stage=="baseline":
        pending=[r for r in tasks if not (base/r["name"]/"result.json").is_file()]
    else:
        pending=[r for r in tasks if not all((base/(r["name"]+"_to_"+a)/"result.json").is_file() for a in DONORS)]
    if not pending:
        return
    loc=OUT/"jobs"/(stage+str(idx+1))
    job=loc/f"attempt{len(list(loc.glob('attempt*')))+1:02d}"
    job.mkdir(parents=True)
    for r in pending:
        names=[r["name"]] if stage=="baseline" else [r["name"]+"_to_"+a for a in DONORS]
        for n in names:
            past=base/n
            if past.exists() and not (past/"result.json").is_file():
                past.rename(job/("incomplete_"+n))
    req=job/"request.json"
    save(req,dict(root=str(ROOT),out=str(OUT),source=str(SOURCE/"runs"),original=str(ORIG),
                  policy=str(TEMPLATE),policies=plan["source_weights"],cases=pending,plan_sha256=sha(OUT/"protocol.json")))
    def quote(p):
        return "'"+str(p).replace("'","''")+"'"
    name="paired_baselines" if stage=="baseline" else "paired_entry"
    expr=f"addpath({quote(CODE)});{name}({quote(req)});"
    start=time.monotonic()
    with (job/"console.log").open("w") as log:
        result=subprocess.run([MATLAB,"-singleCompThread","-batch",expr],cwd=job,stdout=log,stderr=subprocess.STDOUT,
                              env=dict(os.environ,MATLAB_JAVA=JAVA,OMP_NUM_THREADS="1",VECLIB_MAXIMUM_THREADS="1"))
    save(job/"end.json",dict(exit_status=result.returncode,elapsed_s=time.monotonic()-start))
    if result.returncode:
        raise RuntimeError((job/"console.log").read_text()[-2400:])


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("stage",choices=["register","baseline","cross"])
    stage=parser.parse_args().stage
    plan=register()
    if stage=="register":
        print(sha(OUT/"protocol.json"))
        sys.exit()
    if stage=="baseline":
        tasks=[dict(c,arm=a,name=c["case_id"]+"_"+a) for c in plan["cases"] for a in ("fixed","m_s04") if a=="fixed" or c["side"]=="L"]
        assert len(tasks)==36
    else:
        gate=read(OUT/"baseline_summary.json")
        assert gate["protocol_sha256"]==sha(OUT/"protocol.json") and gate["trigger_entry"]
        tasks=[dict(c,arm=a,name=c["case_id"]+"_"+a) for c in plan["cases"] if c["speed_mps"]==1.15 for a in DONORS]
        assert len(tasks)==24
    with (OUT/(stage+".lock")).open("a") as lock, ThreadPoolExecutor(3) as pool:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        futures=[pool.submit(job_group,plan,stage,i,tasks[i::3]) for i in range(3)]
        for f in futures:
            f.result()
