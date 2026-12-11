"""Predeclare the double-Omega training, validation and paired test conditions."""
from pathlib import Path
import sys
import numpy as np

CODE=Path(__file__).resolve().parent
ROOT=CODE.parents[1]
PRIOR_CODE=ROOT/"tests/rl13_self_drive"
sys.path.insert(0,str(PRIOR_CODE))
from design import digest, read, save

OUT=ROOT/"results/rl13_omega_focus_20261128"
PRIOR=ROOT/"results/rl13_self_drive_20261128"
START=Path(read(PRIOR/"lock.json")["selected"]["network"])
LEVELS={"k0":(0,1.10,2.671,.503),"aligned":(0,1.10,2.217,.565),
        "medium":(1150,1.02,1.74,.81),"severe":(2300,.94,1.50,.90)}
SEARCH_ROUNDS=12
PPO_ROUNDS=16
SPEEDS=(.8,1.,1.25,2.)


def case(name,radius,length,spacing,transition,speed,ey,hd,level,seed,kind):
    payload,tire,wn,zeta=LEVELS[level]
    return dict(case_id=name,kind=kind,R_m=float(radius),row_m=float(length),spacing_m=float(spacing),
                transition_m=float(transition),speed_mps=float(speed),ey_m=float(ey),heading_deg=float(hd),
                seed=int(seed),level=level,payload=payload,tire=tire,wn=wn,zeta=zeta)


def plan():
    assert digest(START)==read(PRIOR/"lock.json")["selected"]["sha256"]
    assert digest(PRIOR/"candidate.mat")==read(PRIOR/"evaluation_done.json")["candidate_mat_sha256"]
    rng=np.random.default_rng(2811337)
    held=[(5.369,44.,2.85,2.77),(5.624,52.,3.19,3.16),(5.783,58.,3.43,2.91)]
    dev_geom=[(5.432,37.,2.91,3.04),(5.703,47.,3.38,2.85)]
    excluded={r for r,*_ in held+dev_geom}|{5.8}
    def draw(tag,rnd,j,level,slot):
        radius=round(rng.uniform(5.25,5.795),4)
        while radius in excluded:radius=round(rng.uniform(5.25,5.795),4)
        speed=SPEEDS[slot%4]
        if (rnd+j)%3==0 and speed!=2.:speed=round(rng.uniform(max(.8,speed-.09),min(2.,speed+.09)),3)
        ey,hd=((-0.30,5.),(.30,-5.),(-.60,-10.),(.60,10.),(-.60,10.),(.60,-10.))[(rnd*3+j)%6]
        return case(f"{tag}{rnd:02d}_{j+1}",radius,round(rng.uniform(25,59),2),round(rng.uniform(2.75,3.5),3),
                    round(rng.uniform(2.65,3.35),3),speed,ey,hd,level,int(rng.integers(100000,999999)),"train")
    search=[]
    for rnd in range(1,SEARCH_ROUNDS+1):
        batch=[]
        for j in range(2):
            i=(rnd-1)*2+j
            level="k0" if i%8 not in (3,6) else "aligned" if i%8==3 else ("medium","severe")[(i//8)%2]
            batch.append(draw("S",rnd,j,level,((rnd-1)%4+2*j)))
        search.append(batch)
    ppo=[]
    for rnd in range(1,PPO_ROUNDS+1):
        levels=["k0"]*6+["aligned",("medium","severe")[rnd%2]]
        ppo.append([draw("P",rnd,j,lev,j+rnd) for j,lev in enumerate(levels)])
    development=[]
    for i,v in enumerate(SPEEDS):
        development.append(case(f"D{i+1}",*dev_geom[i%2],v,(-.3,.6,-.6,.3)[i],(5,10,-10,-5)[i],"k0",72114+i,"development"))
    for i,level in enumerate(("aligned","severe")):
        development.append(case(f"D{i+5}",*dev_geom[i],(1.25,2.)[i],-.6,(-10,10)[i],level,72119+i,"development"))
    test=[]
    for i,g in enumerate(held):
        for j,v in enumerate(SPEEDS):
            ey,hd=((-0.30,5.),(.60,10.),(-.60,10.))[(i+j)%3]
            for level in LEVELS:
                test.append(case(f"H{i+1}V{j+1}",*g,v,ey,hd,level,891101+i*4+j,"blind"))
    canonical=[case(f"C1_{13+i}",5.8,60.,3.,3.,v,-.30,5.,"k0",2026082501,"canonical") for i,v in enumerate(SPEEDS)]
    return dict(start=str(START),start_sha256=digest(START),native_start_sha256=digest(PRIOR/"candidate.mat"),
            search=search,ppo=ppo,development=development,test=test,canonical=canonical,levels=LEVELS,
            control="Frozen thirteen-point 5-Hz actor and unchanged physical limits. Apply the original R06 episode cost to all curved samples plus six seconds after the last turn. No teacher or imitation updates.",
            selection="Evaluate initial, search rounds 3,6,9,12 and PPO rounds 4,8,12,16. Rank by nominal safe completion count, original 60/40 mean/worst nominal validation cost, then other-level safe count/cost. Lock before test. If baseline wins, report both baseline and best trained challenger.",
            learning="Stage one uses deterministic paired return search on nine log gains folded into the starting network. Two random symmetric directions plus current policy on two new training cases per round. Then run clipped PPO on all layers from the best validation checkpoint among start and stage one. Eight on-policy rollouts per update. All rollouts traverse the full double Omega until path end or native stop. 75 percent K0 by design.",
            scoring="True header lateral RMS per complete stage, then equal-case means. Acquisition t<6; stable excludes both turns, both 6s exits and acquisition. Score Omega 1, Omega 2, their union and four internal curvature sign-change ramps separately. Preserve all failed trajectories and report coverage, faults, fallback and hard limits.",
            reference="Existing native 17-segment compound_omega with 3 rows and 2 mirror 180-degree headland turns. Nominal K0 uses the project calibrated vehicle; aligned matches physical steering wn/zeta to unchanged controller nominal. Mathematical model order still differs.",
            limits=[32,16,33,16],seeds=dict(case_plan=2811337,direct_search=2811338,ppo=2811339))


def available_spacing(radius,transition):
    # This is the native constructor's zero-hold bracketing endpoint, evaluated
    # with the same varying-curvature integration and 0.02 m discretization.
    k=1/radius;heading=0.;y=0.
    chain=[(transition,0.,-k),(2*transition,-k,k),(np.pi*radius+transition,k,k),
           (2*transition,k,-k),(transition,-k,0.)]
    for length,start,end in chain:
        n=int(np.ceil(length/.02));h=length/n
        q=start+(end-start)*np.arange(n)/n;q_next=q+(end-start)/n
        dyaw=h*(q+q_next)/2;yaw=heading+np.r_[0,np.cumsum(dyaw[:-1])]
        if start==end:y+=float(np.sum((np.cos(yaw)-np.cos(yaw+dyaw))/k))
        else:y+=float(np.sum(h*np.sin(yaw+h*(3*q+q_next)/8)))
        heading+=float(dyaw.sum())
    return y


def register():
    import json
    p=json.loads(json.dumps(plan()))
    path=OUT/"protocol.json"
    if path.exists():assert read(path)==p
    else:save(path,p)
    changes=[]
    for group in ("search","ppo","development","test","canonical"):
        cases=[c for batch in p[group] for c in batch] if group in ("search","ppo") else p[group]
        for c in cases:
            before=c["transition_m"];room=available_spacing(c["R_m"],before)-c["spacing_m"]
            if room>=.03:continue
            assert group in ("search","ppo")
            while available_spacing(c["R_m"],c["transition_m"])-c["spacing_m"]<.03:
                c["transition_m"]=round(c["transition_m"]-.05,3)
                assert c["transition_m"]>2.3
            changes.append(dict(case_id=c["case_id"],original_transition_m=before,used_transition_m=c["transition_m"],
                                original_spacing_margin_m=room))
    p["geometry_revision"]=dict(original_protocol_sha256=digest(path),changes=changes,
            reason="Before any policy update, the native zero-hold test rejected S01_2. Check all geometry only; shorten a training transition in 0.05 m steps until spacing margin is at least 0.03 m. Development and test geometries are unchanged.")
    effective=OUT/"effective_protocol.json"
    if effective.exists():assert read(effective)==p
    else:save(effective,p)
    return p
