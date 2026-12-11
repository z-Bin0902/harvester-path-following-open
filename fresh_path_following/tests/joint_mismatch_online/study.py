"""Register paired routes, derive audited Simulink blocks and run the fixed matrix."""
import argparse
import fcntl
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
import time

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / "results/joint_mismatch_online_20261207"
sys.path.insert(0, str(ROOT / "tests/final_three_matrix"))
from launch_final import fleet, hashfile, write

ARMS = ("fixed", "mhe", "rl_frozen", "rl_probe", "rl_online",
        "fusion_frozen", "fusion_probe", "fusion_online")
# Each row is one independent route and one joint physical mismatch.
# radius, lengths, load kg, actual tire/wn/zeta, nominal tire/calibration, fy/fx.
DESIGNS = [
    ("R1_L", "turn_left", 1.25, 5.431879, (17.4, 20.6), (420, 760, 1030, 1380), (1.04, 2.04, .64), (1.08, 1), (480, 1400)),
    ("R1_O", "compound_omega", 2., 5.542813, (33.61,3.081,2.924), (640, 1000, 1050, 1490), (1.02, 1.98, .69), (1.115, 1), (-560, 1800)),
    ("R2_S", "s_bend", 1., 5.627319, (16.3, 16.8, 19.2), (820, 1140, 1430, 1760), (.975, 1.80, .74), (1.12, 2), (-660, 1800)),
    ("R2_R", "turn_right", 2., 5.504923, (18.1, 22.1), (910, 1310, 1340, 1820), (1.012, 1.86, .73), (1.09, 2), (710, 2000)),
    ("R3_O", "compound_omega", 2., 5.693271, (37.47,3.232,2.988), (1170, 1560, 1880, 2220), (.948, 1.58, .84), (1.14, 3), (840, 2400)),
    ("R3_S", "s_bend", .8, 5.372917, (17.2, 14.9, 21.3), (1260, 1680, 1980, 2300), (.962, 1.63, .83), (1.13, 4), (-880, 2300)),
]

def read(p):
    return json.loads(p.read_text())

def register():
    OUT.mkdir(exist_ok=True)
    release=read(ROOT/"models/final_rl_controller.json")
    for item in [release["policy"], release["actor_weights"], *release["runtime"]]:
        assert hashfile(ROOT/item["file"]) == item["sha256"]
    sources={f for pattern in ("*/protocol.json", "*/*/protocol.json","*/native_geometry.json","*/geometry_cases.json")
             for f in (ROOT/"results").glob(pattern) if OUT not in f.parents}
    patterns=[re.compile(r"(?<![\d.])"+re.escape(str(d[3]))+r"0*(?![\d.])") for d in DESIGNS]
    for f in sources:
        content=f.read_text()
        assert not any(p.search(content) for p in patterns), f
    scenes=[]
    for j,(route,path,v,radius,lengths,loads,actual,nominal,forces) in enumerate(DESIGNS):
        keys={"compound_omega":["length","rowSpacing","transitionLength"],"turn_left":["leadIn","leadOut"],
              "turn_right":["leadIn","leadOut"],"s_bend":["leadIn","insert","leadOut"]}[path]
        geometry=dict(radius=radius,**dict(zip(keys,lengths)))
        for gap in (False,True):
            suffix="gap" if gap else "nom"
            scenes.append(dict(id=route+"_"+suffix,route=route,round=int(route[1]),condition=suffix,
                path=path,geometry=geometry,speed_mps=v,s0=2.,ey_m=(-1)**(j+1)*(.21+.012*j),
                heading_deg=(-1)**j*(3.7+.22*j),sensor="SENS-IDEAL-SYNC",seed=26120731+j,
                noise_seed=32612071+j,nom_tire=nominal[0] if gap else 1.1,controller_level=nominal[1] if gap else 0,
                tire=actual[0] if gap else 1.1,wn=actual[1] if gap else 2.217,zeta=actual[2] if gap else .565,
                loads=list(loads) if gap else [0]*4,side_n=forces[0] if gap else 0,force_n=forces[1] if gap else 0,
                slow_phase=.37+j*.83,fast_phase=1.52+j*.69))
    prior=read(ROOT/"results/fusion_continuous_20261202/protocol.json")
    p=dict(arms=ARMS,scenes=scenes,starting_policy=release["policy"],actor=release["actor_weights"],
        geometry_manifests=[str(f.relative_to(ROOT)) for f in sorted(sources)],
        scales=read(ROOT/"results/rl13_shared_omega_20261130/learning_basis.json")["scales"],
        old_error=prior["old_error"],preview=prior["preview"],half=prior["half"],
        learner=dict(window=20,min_samples=4,gamma=.97,sigma=.07,epochs=3,clip=.2,learning_rate=.004,max_kl=.018,max_head_norm=.12),
        design="Three rounds, six held-out routes; each has a calibration-matched reference and a joint mismatch. Same pose, sensor, seeds, route, limits and disturbance history across arms. Each run starts PPO15 and has no reset at turns. All runs, exits and failures stay in denominators.",
        reward="Increment of causal signed-negative prefix costs based on measured stage RMS in cm, with released per-speed scale and stage weights. Absent stages contribute zero. Inference never reads analysis truth. Finite-window returns; terminal failure stays a separate endpoint. No cross-episode fitting.",
        rule="On double Omega use 2 s early / 80% RL until middle-arc exit and 6 s MHE after complete turn; three-error weighting on other path types.",
        analysis="Primary: finish, safety, matched full and turn RMSE and sustained +/-5 cm through 6 s exit with >=1 s hold. Compare online to frozen and equal-noise no-update arms, and joint to matched for same arm and route. No tuning on these routes.",
        plot_route="R1_O",load_fraction=[0,.30,.68,1],side_fraction=[0,.16,.23,.34,.49,.67,.81,1],side_shape=[0,0,1,.35,-.72,.58,0,0])
    path=OUT/"protocol.json"
    if path.exists(): assert read(path)==json.loads(json.dumps(p))
    else: write(path,p)
    return p

def derive():
    runtime=OUT/"runtime"; runtime.mkdir(exist_ok=True)
    old=ROOT/"results/fusion_continuous_20261202/runtime"
    rl=ROOT/"results/rl13_speed_fluctuation_20261130/runtime"
    def make(src,dst,edits):
        body=src.read_text()
        for before,after,n in edits:
            assert body.count(before)==n,(src,before,body.count(before))
            body=body.replace(before,after)
        target=runtime/dst
        if target.exists(): assert target.read_text()==body
        else: target.write_text(body)
    make(old/"continuous_runner.m","joint_fusion_runner.m",[("function run = continuous_runner(","function run = joint_fusion_runner(",1),("'continuous_sfun'","'joint_fusion_sfun'",2)])
    make(rl/"wave_rl_runner.m","joint_rl_runner.m",[("function run = wave_rl_runner(","function run = joint_rl_runner(",1),("dense_runtime_controller","joint_rl_sfun",2)])
    dense=ROOT/"results/dense_preview_90/runtime/harness/dense_runtime_controller.m"
    body=dense.read_text()
    start=body.index("    a = 0;"); end=body.index("    diag = zeros",start)
    insert="""    valid=enabled && ref.refValid>.5;
    native=0; watch=tic;
    if valid, native=double(extractdata(predict(policy.actor,dlarray(single(obs),'CB')))); end
    learner=joint_learner();
    a=learner.request(b.CurrentTime,obs,ref.sStar,ref.ey,valid,double(valid),h(5),native);
    [u,a]=rl_td3_preview_action(a,h(5),cfg); learner.issued(b.CurrentTime,u);
    inference=toc(watch);
"""
    make(dense,"joint_rl_sfun.m",[("function dense_runtime_controller(", "function joint_rl_sfun(",1),
        (body[start:end],insert,1),("function update(b)","function update(b)\nlearner=joint_learner(); learner.commit(b.CurrentTime);",1)])
    fusionBlock="""learner=joint_learner(); cfg=b.DialogPrm(1).Data;
valid=trace(11)>.5;
action=learner.request(b.CurrentTime,trace(19:40),diag(3),trace(19)*cfg.policy.cfg.normalization.ey_m, ...
    valid,trace(7),trace(1),trace(12));
[rl,action]=rl_td3_preview_action(action,trace(1),cfg.policy.cfg);
if trace(7)>0
    limits=struct('alpha_max',1,'command_max_rad',cfg.policy.cfg.action_upper_rad, ...
        'command_increment_max_rad',cfg.policy.cfg.action_step_rad);
    mix=fusion_command_mix(trace(3),rl,trace(1),trace(7),limits); applied=mix.command_rad;
end
trace([4 5 12])=[rl;applied;action]; learner.issued(b.CurrentTime,applied);
"""
    # Both native projections use the same measured header on a healthy tick.
    fusionBlock=fusionBlock.replace("trace(19)*cfg.policy.cfg.normalization.ey_m","diag(1)")
    make(old/"continuous_sfun.m","joint_fusion_sfun.m",[("function continuous_sfun(","function joint_fusion_sfun(",1),("b.Dwork(2).Data=h; diag(13)=applied;",fusionBlock+"b.Dwork(2).Data=h; diag(13)=applied;",1),
        ("function commit(b)","function commit(b)\nlearner=joint_learner(); learner.commit(b.CurrentTime);",1)])
    worker=ROOT/"tests/final_three_matrix/final_matrix_worker.m"
    make(worker,"joint_worker.m",[("function final_matrix_worker(","function joint_worker(",1),("Simulink.fileGenControl(", """addpath(fullfile(root,'tests','fusion_continuous'),fullfile(root,'tests','fusion13_pilot'), ...
    fullfile(root,'results','fusion13_pilot_20261202','runtime'),fullfile(root,'tests','joint_mismatch_online'),fullfile(out,'runtime'));
Simulink.fileGenControl(""",1),("final_matrix_case(job,","joint_case(job,",1)])
    return runtime

def dispatch(p,workers):
    lock=hashfile(OUT/"protocol.json"); pending=[]
    # Start one short run of each distinct harness early, then schedule expensive jobs first.
    for c in p["scenes"]:
        for arm in ARMS:
            folder=OUT/"runs"/c["id"]/arm; folder.mkdir(exist_ok=True,parents=True)
            job=dict(directory=str(folder),arm=arm,scene=c,study_hash=lock)
            if (folder/"result.json").exists():
                assert read(folder/"request.json")==job and read(folder/"result.json")["study_hash"]==lock
                continue
            write(folder/"request.json",job)
            job["ack"]=str(folder/f"ack{len(list(folder.glob('ack*.json')))+1:02d}.json")
            priority=(c["id"]!="R1_L_nom", not (c["path"]=="compound_omega" and (arm.startswith("fusion") or arm=="mhe")), c["id"], ARMS.index(arm))
            pending.append((priority,job))
    pending.sort(key=lambda j:j[0]); active={}; errors=[]
    while pending or active:
        for w in workers:
            if w in active:
                job,start=active[w]; ack=Path(job["ack"])
                if ack.exists():
                    if not read(ack)["ok"]:errors.append((job["directory"],read(ack)["error"]))
                    del active[w]
                elif time.monotonic()-start>1800 or (w.parent/"end.json").exists(): raise RuntimeError(str(job))
            if w not in active and pending and not errors:
                _,j=pending.pop(0); write(w/"next.json",j); active[w]=(j,time.monotonic())
        if errors and not active:raise RuntimeError(str(errors))
        time.sleep(.25)

def run(n):
    p=register(); runtime=derive()
    lockfiles=[*runtime.glob("*.m"),CODE/"study.py", *CODE.glob("*.m"), ROOT/"tests/fusion_continuous/continuous_step.m", ROOT/"tests/fusion13_pilot/fusion13_step.m"]
    lock={str(f.relative_to(ROOT)):hashfile(f) for f in lockfiles}
    lockpath=OUT/"implementation.json"
    if lockpath.exists():assert read(lockpath)==lock
    else:write(lockpath,lock)
    with (OUT/"dispatch.lock").open("a") as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        previous=fleet.workers(OUT) if (OUT/"workers/current.json").exists() else []
        if previous and not (previous[0].parent/"end.json").exists():raise RuntimeError("Earlier MATLAB session is still active")
        server=subprocess.Popen([sys.executable,str(CODE/"study.py"),"serve","-n",str(n)])
        try:
            while True:
                if server.poll() is not None:raise RuntimeError("MATLAB startup failed")
                if (OUT/"workers/current.json").exists() and fleet.workers(OUT)!=previous:break
                time.sleep(.3)
            dispatch(p,fleet.workers(OUT))
        finally:
            if (OUT/"workers/current.json").exists() and fleet.workers(OUT)!=previous:fleet.halt(OUT)
            server.wait()

if __name__=="__main__":
    a=argparse.ArgumentParser();a.add_argument("action",choices=["register","serve","run"]);a.add_argument("-n",type=int,default=6)
    args=a.parse_args()
    if args.action=="serve":fleet.serve(args.n,study=OUT,code=OUT/"runtime",entry="joint_worker",prepare=lambda:None)
    elif args.action=="register":register();derive()
    else:run(args.n)
