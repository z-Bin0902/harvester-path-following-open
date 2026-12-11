"""Frozen design for reward-only driving with a range of physical steering responses."""
import hashlib
import json
from pathlib import Path

import numpy as np

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / "results/rl13_self_drive_20261128"
PREVIOUS = ROOT / "results/rl13_mismatch_90"
R06 = ROOT / "results/dense_preview_90/training"
SOURCE = R06 / "candidate_network.json"
HARNESS = ROOT / "results/dense_preview_90/runtime/harness/dense_runtime_runner.m"
SEEDS = (271, 605, 913)
CHECK = 8
MAX_UPDATES = 48
MIN_UPDATES = 32
EPISODES = 8


def read(path):
    return json.loads(Path(path).read_text())


def save(path, obj):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name+".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, allow_nan=False, indent=2)+"\n")
    tmp.replace(path)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def scene(name, side, radius, speed, lead, tail, ey, heading, seed, level, wn, zeta, tire=1.1, payload=0):
    return dict(case_id=name, side=side, R_m=float(radius), speed_mps=float(speed), lead_in_m=float(lead),
                lead_out_m=float(tail), ey_m=float(ey), heading_deg=float(heading), seed=int(seed),
                level=level, wn=float(wn), zeta=float(zeta), tire=float(tire), payload=float(payload))


def matched(name, radius, speed, lead, tail, ey, heading, seed, level, physical, side):
    sign=1 if side=="L" else -1
    return scene(name+"_"+side, side, radius, speed, lead, tail, ey*sign, heading*sign, seed,
                 level,*physical)


def make_plan():
    lock=read(R06/"candidate_lock.json")
    assert digest(SOURCE)==lock["network_sha256"] and digest(R06/"candidate.mat")==lock["candidate_sha256"]
    previous=read(PREVIOUS/"protocol.json")
    levels={"k0":(2.671,.503,1.10,0),"tire":(2.671,.503,.94,0),"load":(2.671,.503,1.10,2300),
            "steer":(1.50,.90,1.10,0),"combined":(1.50,.90,.94,2300)}
    regression=[scene(c["case_id"], c["side"],c["R_m"],c["speed_mps"],c["lead_in_m"],c["lead_out_m"],
                      c["ey_m"],c["heading_deg"],c["seed"],l,*vehicle)
                for l,vehicle in levels.items() for c in previous["cases"]]
    # Different radii, approach/departure lengths and parameter combinations in development and blind tests.
    dev_sets=[(5.382,1.14,.60,10,"k0",levels["k0"]), (5.744,.93,.30,-5,"k0",levels["k0"]),
              (5.518,1.09,.60,-10,"medium",(1.93,.74,1.025,950)),
              (5.627,1.17,.60,10,"steer",levels["steer"]), (5.763,.92,.60,-10,"steer",levels["steer"]),
              (5.451,1.14,.60,10,"combined",levels["combined"])]
    dev=[]
    for i,(radius,speed,ey,hd,l,physical) in enumerate(dev_sets):
        for side in ("L","R"):
            dev.append(matched(f"D{i+1}",radius,speed,18.75+.17*i,19.22+.13*i,ey,hd,453000+i,l,physical,side))
    fresh=[]
    for i,(rad,v,lead,tail) in enumerate(((5.483,1.16,19.43,18.63),(5.707,.94,18.84,20.27))):
        for j,(ey,heading) in enumerate(((.30,-5),(.60,-10),(.60,10))):
            for side in ("L","R"):
                for l,physical in (("k0",levels["k0"]),("medium",(1.74,.81,1.02,1150)),("combined",levels["combined"])):
                    fresh.append(matched(f"H{i+1}{j+1}",rad,v,lead,tail,ey,heading,853000+10*i+j,l,physical,side))
    held_radii={x["R_m"] for x in regression+fresh+dev}
    train=[]
    rng=np.random.default_rng(112806)
    for rnd in range(1,MAX_UPDATES+1):
        batch=[]
        for j in range(EPISODES):
            rad=round(rng.uniform(5.27,5.79),4)
            while rad in held_radii:
                rad=round(rng.uniform(5.27,5.79),4)
            side="L" if (j+rnd)%2==0 else "R"
            sign=1 if side=="L" else -1
            ey,hd=((.30,-5),(.60,-10),(.60,10),(.60,10))[(rnd+j//2+j%2)%4]
            v=round(rng.uniform(.87,1.01) if (j+rnd)%3==0 else rng.uniform(1.04,1.21),4)
            if j<2:
                l="nominal"; physical=(2.671,.503,1.10,0)
            elif j<4:
                l="medium"; physical=(rng.uniform(1.80,2.55),rng.uniform(.55,.78),rng.uniform(.94,1.1),rng.uniform(0,2300))
            else:
                l="slow"; physical=(rng.uniform(1.44,1.74),rng.uniform(.79,.94),1.10,0)
                if j>=6:
                    l="slow_loaded";physical=(*physical[:2],rng.uniform(.94,1.04),rng.uniform(1400,2300))
            params=[round(float(z),5) for z in physical]
            c=scene(f"T{rnd:02d}_{j+1}",side,rad,v,round(rng.uniform(16.6,21.5),3),round(rng.uniform(17,21),3),
                    ey*sign,hd*sign,105000+rnd*16+j,l,*params)
            batch.append(c)
        train.append(batch)
    p=dict(start_network=str(SOURCE),start_sha256=digest(SOURCE),start_policy=str(R06/"candidate.mat"),
           start_policy_sha256=lock["candidate_sha256"],previous_protocol_sha256=digest(PREVIOUS/"protocol.json"),
           training_seeds=list(SEEDS),train=train,dev=dev,fresh=fresh,regression=regression,
           training="All actor weights trainable, odd-projected 22-64-64-1 MLP. On-policy clipped PPO. Stochastic training only. No teacher labels, imitation optimizer, MPC commands, or precollected replay used in any policy update.",
           reward="Original R06 episodic measured error cost: RMS(arc+6s)+.32*RMS(other straights)+.018*RMS(first 6s), in cm; invalid, unsafe or incomplete costs 1000. Batch risk .60 mean + .40 maximum. Reward distributed across ticks with identical episode total.",
           limits=dict(period_s=.2,command_deg=32,command_rate_deg_s=16,wheel_deg=33,wheel_rate_deg_s=16,force_N=0),
           selection="Check all seeds on fixed development set every 8 updates; include starting R06. Prefer candidates completing nominal development and satisfying hard limits; then smallest original aggregate development cost. Ties prefer earlier update, then first seed. No test outcomes enter selection.",
           stopping="At least 32, at most 48 on-policy updates per seed; after 32 stop if the best feasible development cost improved less than 1% over the last three check intervals and all 12 development cases complete for the incumbent. A budget stop is reported distinctly.",
           review="Previous 24 geometries/starts are a known regression benchmark (five conditions). Fresh confirmation uses 12 distinct starts/turns per condition on untouched geometries, nominal, intermediate partly loaded and combined slow. Frozen comparison against original R06. Four phases, true header errors; incomplete phases omitted with coverage. No promotion by default.")
    return p


def register():
    OUT.mkdir(parents=True,exist_ok=True)
    plan=make_plan()
    dst=OUT/"protocol.json"
    if dst.exists():
        assert read(dst)==plan
    else:
        save(dst,plan)
    rt=OUT/"runtime"; rt.mkdir(exist_ok=True)
    code=HARNESS.read_text()
    old="assert(~runContext.training_exploration,'PFCS:MismatchPlant:Exploration','Mismatch evaluation requires a frozen policy without exploration.');"
    changes=[("function run = dense_runtime_runner(","function run = selfdrive_training_runner("),
             (old,"assert(runContext.training_exploration && runContext.study_purpose==\"SELF_DRIVE_ON_POLICY\", 'Self-drive training runner requires a tagged exploration episode.');")]
    for before,after in changes:
        assert code.count(before)==1
        code=code.replace(before,after)
    target=rt/"selfdrive_training_runner.m"
    if target.exists(): assert target.read_text()==code
    else: target.write_text(code)
    return plan


if __name__=="__main__":
    p=register(); print(len(p["train"]),len(p["dev"]),len(p["fresh"]),len(p["regression"]))
