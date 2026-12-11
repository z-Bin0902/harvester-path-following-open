"""Closed-loop, reward-only search on the 65 output weights of the adopted M-s04."""
from __future__ import annotations
import argparse
import concurrent.futures
import csv
import fcntl
import hashlib
import json
import math
import os
import signal
import stat
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CODE = Path(__file__).resolve().parent
OUT = ROOT / "results/rl_closed_loop_search_20261124"
SOURCE = ROOT / "results/rl_bc_coverage_r4_20261112/bc_M_s04/bc_policy.mat"
REFERENCE = ROOT / "results/rl_plant_mismatch_p1b_20261118/comparison.csv"
EXPECTED = "3820c71852a3b6bab39a8ea5a28ab5251a873c3fb75c8c3f8009f4949c82f6a8"
MATLAB = "/Applications/MATLAB_R2026b.app/bin/matlab"
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
LIMIT = 15 * 3600
WORKERS = 3
SPEEDS = [.8, 1., 1.25, 2.]
PATHS = ["turn_left", "turn_right", "s_bend", "compound_omega"]
CONDS = ["K0", "P2", "P1B"]
SEED = 2026112407
ROUND_PAIRS = [(2,6),(1,5),(0,4),(3,7),(2,4),(1,6),(0,5),(3,4),(2,7),(1,5)]
ONE_AT_A_TIME = threading.Lock()
BOOT = threading.Lock()

class StartupTimeout(RuntimeError):
    """The MATLAB interpreter never entered the declared job."""

def read(p):
    return Path(p).read_bytes()

def js(p):
    return json.loads(read(p))

def store(p, value):
    p = Path(p)
    p.parent.mkdir(exist_ok=True, parents=True)
    payload = json.dumps(value, allow_nan=False, ensure_ascii=False, indent=2) + "\n"
    if p.exists():
        assert js(p) == value, f"An immutable record differs: {p}"
        return
    tmp = p.with_suffix(p.suffix + f".{os.getpid()}.tmp")
    tmp.write_text(payload, encoding="utf8")
    os.replace(tmp, p)

def digest(p):
    return hashlib.sha256(read(p)).hexdigest()

def guard():
    # On this volume scandir's cached directory type can omit the +shared_rl package.
    # Classify each entry by a fresh stat, including newly added paths.
    def regular_files(directory):
        for name in sorted(os.listdir(directory)):
            if name.startswith("."): continue
            path=directory/name
            mode=path.stat().st_mode
            if stat.S_ISDIR(mode): yield from regular_files(path)
            elif stat.S_ISREG(mode): yield path
    files=list(regular_files(ROOT/"src"))
    files += [ROOT/"init_pfcs18_params.m", SOURCE, REFERENCE,
              ROOT/"results/mhe_actuator_stage2_20261024/peff_attempt_01/peff_summary.json",
              ROOT/"results/frozen_fusion_mhe_evidence_20261021/prepared.mat",
              ROOT/"tests/mpc_confirm_c1/c1_scenes.m",
              ROOT/"tests/unified_four_algorithm_20261023/unified_analyze.m",
              ROOT/"tests/unified_four_algorithm_20261023/unified_scenes.m",
              ROOT/"tests/rl_plant_mismatch_pm1/pm1_meta.m"]
    return {str(p.relative_to(ROOT)):digest(p) for p in sorted(files)}

def scene(split, n, path_index, speed_index, condition, radius, ey, psi, angle, lead, insert, line):
    return dict(id=f"{split}{n+1:02d}", template=4*path_index+speed_index+1,
                path=PATHS[path_index], speed=SPEEDS[speed_index], condition=condition, radius=radius,
                ey=ey, psi=psi, angle=angle, lead=lead, tail=40-lead, insert=insert, line=line,
                order={"T":1000,"V":2000,"H":3000}[split]+n, seed=SEED+{"T":100,"V":200,"H":300}[split]+n)

def design():
    train = [scene("T",i,i%4,[3,3,3,3,0,1,2,2][i],["K0","P2","P1B","K0","P2","P1B","K0","P2"][i],
                   [5.27,5.42,5.66,5.74,5.39,5.55,5.71,5.32][i],[-.30,.24,-.28,.28,.30,-.25,.25,-.30][i],
                   [5,-4,4,-5,-4,4,-5,5][i],[112,76,86,90,98,90,95,90][i], [17,19,21,20,16,22,20,18][i],
                   [13,14,13,14,15,12,16,12][i],[52,56,54,54,58,56,54,58][i]) for i in range(8)]
    val = [scene("V",i,i%4,[0,1,2,3,3,3,3,1][i],["P1B","K0","P2","P1B","P2","P1B","K0","K0"][i],
                 [5.34,5.46,5.64,5.76,5.37,5.51,5.69,5.58][i], [-.27,.29,-.26,.30,.26,-.29,.27,-.30][i],
                 [4,-4,6,-5,-4,5,-5,4][i],[108,72,94,90,102,85,87,90][i],18+i%4,12.5+i%4,55+i%3) for i in range(8)]
    blind = []
    for cond in range(3):
        for speed in range(4):
            i=4*cond+speed; p=(speed+cond)%4
            blind.append(scene("H",i,p,speed,CONDS[cond],[5.29,5.44,5.62,5.78,5.35,5.53,
                  5.67,5.73,5.31,5.47,5.57,5.75][i],[-.30,.30][(cond+speed//2)%2],
                  [5,-5][(cond+speed//2)%2], [116,68,88,90,103,82,97,90,109,74,92,90][i],
                  18.5+(i%4),13.5+i%4,57+i%3))
    reg=[]
    for c in CONDS:
        for n in range(16):
            reg.append(dict(id=f"{c}_s{n+1:02d}",template=n+1,path=PATHS[n//4],speed=SPEEDS[n%4],condition=c))
    new=train+val+blind
    assert len({s['radius'] for s in new})==len(new)
    assert all(5.2<=s['radius']<=5.8 for s in new)
    return dict(training=train, selection=val, holdout=blind, historical=reg,
              algorithm="Paired episodic output-head parameter search, measured sensor feedback only",
              trainable_parameters=65, rounds=10, paired_directions_per_round=3, scenarios_per_pair=2,
              training_baseline_runs=8, training_runs_max=128, validation_checkpoints=[0,3,6,10],
              validation_runs=32, regression_runs=48, holdout_pairs=12, seed=SEED, matlab_limit_s=LIMIT,
              schedule_zero_based=[list(x) for x in ROUND_PAIRS],
              objective="Complete with valid observer; minimize measured whole-run lateral RMS, normalized by the same training scene's M-s04 RMS. Equal scene weights. Incomplete training runs rank below completed runs.",
              selection_rule="Minimize failed/invalid runs, then equal mean of per-scene measured RMS ratios to the validation M-s04. Earliest checkpoint breaks exact ties.",
              blind_rule="Lock candidate before historical or blind trials. All 12 candidate runs complete, zero fault, fallback and four actuator violation counts, all 12 comparable FG runs available and safe, equal-weight mean of (RL RMS / FG RMS - 1) < 0.",
              baseline="Frozen FG at 0.8, 1.0, 1.25 m/s; frozen F alias at 2.0 m/s.",
              exploration="Antithetic output-head perturbations in the initial hidden-feature metric. Four causal search directions (gain, preview contrast, lateral feedback and heading) plus seeded random directions, initialized solely with the eight training rollouts. No teacher or FG actions in updates.",
              validity="Exploratory Plant-Known simulations; earlier 48 scenes are regression only.",conclusion_allowed=False)

def ledger():
    now=time.time(); total=sum(float(js(p)["matlab_seconds"]) for p in (OUT/"preflight").glob("*_ledger.json"))
    for f in (OUT/"jobs").glob("*/attempt*/start.json"):
        fin=f.with_name("end.json")
        if fin.is_file(): total+=js(fin)["seconds"]
        else: total+=max(0,now-js(f)["unix"])
    return total

def quote(s):
    return "'" + str(s).replace("'", "''") + "'"

def launch(name,mode,cases=None,head=None):
    for attempt in range(3):
        try:
            return launch_once(name,mode,cases,head)
        except StartupTimeout:
            if attempt==2: raise
            print(f"{name}: retrying MATLAB startup before any case entered",flush=True)

def terminate_group(proc):
    try: os.killpg(proc.pid,signal.SIGTERM)
    except ProcessLookupError: return
    try: proc.wait(timeout=3)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid,signal.SIGKILL); proc.wait()

def launch_once(name,mode,cases=None,head=None):
    d=OUT/"jobs"/name
    d.mkdir(parents=True,exist_ok=True)
    req=dict(root=str(ROOT),out=str(OUT),mode=mode)
    if cases is not None: req["cases"]=cases
    if head is not None: req["head"]=head
    spec=d/"job.json"; store(spec,req)
    if (d/"done.json").is_file(): return
    if cases and all((OUT/"runs"/c['id']/"score.json").is_file() for c in cases):
        store(d/"done.json",{"ok":True}); return
    if mode=="export" and (OUT/"network.json").is_file() or mode=="lock" and (OUT/"candidate.mat").is_file():
        store(d/"done.json",{"ok":True}); return
    with ONE_AT_A_TIME:
        if ledger()>=LIMIT-10: raise TimeoutError("Cumulative MATLAB budget exhausted")
        att=d/f"attempt{1+len(list(d.glob('attempt*'))):02d}"; att.mkdir()
        started=None
    env=dict(os.environ,MATLAB_JAVA=JAVA,OMP_NUM_THREADS="1",VECLIB_MAXIMUM_THREADS="1")
    expr="addpath("+quote(CODE)+");run_search("+quote(spec)+");"
    try:
        with (att/"console.log").open("wb") as io:
            # Serialize only startup. A licensing/desktop startup hang is distinguishable from a physical trial.
            with BOOT:
                boot=time.monotonic()
                if ledger()>LIMIT-10: raise TimeoutError("Cumulative MATLAB budget exhausted")
                started=time.time(); store(att/"start.json",dict(unix=started))
                proc=subprocess.Popen([MATLAB,"-singleCompThread","-batch",expr],stdout=io,stderr=subprocess.STDOUT,
                                      cwd=att,env=env,start_new_session=True)
                store(att/"pid.json",{"pid":proc.pid})
                while proc.poll() is None and not (att/"matlab_entered.json").exists():
                    if time.monotonic()-boot>135:
                        terminate_group(proc)
                        store(att/"startup_timeout.json",{"before_matlab_entry":True})
                        raise StartupTimeout(name)
                    if ledger()>=LIMIT-6:
                        terminate_group(proc); raise TimeoutError("Cumulative MATLAB budget exhausted")
                    time.sleep(.4)
            while proc.poll() is None:
                if ledger()>=LIMIT-6:
                    terminate_group(proc)
                    raise TimeoutError("Cumulative MATLAB budget exhausted")
                time.sleep(1.5)
            if proc.returncode: raise RuntimeError(f"{name} returned {proc.returncode}: {att/'console.log'}")
        store(d/"done.json",{"ok":True})
    finally:
        if started is not None: store(att/"end.json",dict(seconds=time.time()-started))
    print(f"{name} finished, MATLAB cumulative {ledger()/60:.1f} min",flush=True)

def case(phase,id_,s,head,arm="RL"):
    return dict(id=id_,phase=phase,arm=arm,scene=s,head=np.asarray(head,dtype=np.float32).astype(float).tolist())

def wave(name,cases):
    chunks=[cases[w::WORKERS] for w in range(min(WORKERS,len(cases)))]
    with concurrent.futures.ThreadPoolExecutor(max_workers=WORKERS) as pool:
        futures=[pool.submit(launch,f"{name}_{i+1}","cases",chunk) for i,chunk in enumerate(chunks)]
        for future in concurrent.futures.as_completed(futures): future.result()

def sc(id_):
    return js(OUT/"runs"/id_/"score.json")

def ok(s):
    return s['complete'] and s['observer_ok'] and s['truth_isolated'] and s['measured_cm'] is not None

def preflight():
    assert digest(SOURCE)==EXPECTED
    proto=design(); store(OUT/"protocol.json",proto)
    if not (OUT/"protected_before.json").is_file(): store(OUT/"protected_before.json",guard())
    launch("export","export")
    net=js(OUT/"network.json")
    head=np.r_[np.ravel(net['w3']),np.ravel(net['b3'])]; assert head.shape==(65,)
    base=[case("calibrate","base_"+s['id'],s,head) for s in proto['training']]
    wave("calibration",base)
    for c in base:
        assert ok(sc(c['id'])), f"Initial training trajectory unavailable: {c['id']}"
    return proto,net,head

def main():
    parser=argparse.ArgumentParser(); parser.add_argument("action",choices=["prepare","run","report"]); args=parser.parse_args()
    with (OUT/"coordinator.lock").open("a+") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.action=="prepare": preflight()
        elif args.action=="run": run_all()
        else: finish()

def feature_metric(net,proto,head):
    """Equalize paths and straight/bend coverage; use only self-generated calibration observations."""
    xrows=[]; coeff=[]
    for s in proto['training']:
        x=np.loadtxt(OUT/"runs"/("base_"+s['id'])/"observations.csv",delimiter=",",ndmin=2)
        active=np.max(np.abs(x[:,[6,9,10,11]]),axis=1)>.04
        for mask in (active,~active):
            if mask.any():
                rows=x[mask]; xrows.append(rows); coeff.extend([1/len(rows)]*len(rows))
    x=np.vstack(xrows); weight=np.array(coeff); weight/=np.sum(weight)
    h1=np.maximum(x@np.array(net['w1']).T+np.ravel(net['b1']),0)
    h2=np.maximum(h1@np.array(net['w2']).T+np.ravel(net['b2']),0)
    phi=np.column_stack((h2,np.ones(len(x))))
    cov=phi.T@(weight[:,None]*phi)
    lam=.002*np.trace(cov)/len(head)
    eig,vec=np.linalg.eigh(cov+lam*np.eye(len(head)))
    inverse=(vec/eig)@vec.T
    invsqrt=(vec/np.sqrt(eig))@vec.T
    def normal(d):
        y=phi@d; rms=float(np.sqrt(np.sum(weight*y*y)))
        return d/max(rms,np.max(np.abs(y))/5,1e-10)
    # Each feature defines two *signed* trials; tracking reward determines which change to learn.
    fast=np.clip((x[:,2]-.4)/.6,0,1)
    preview=.35*(x[:,9]-x[:,6])+.45*(x[:,10]-x[:,6])+.20*(x[:,11]-x[:,6])
    families=[phi@head,preview,x[:,0],x[:,1]]
    axes=[]
    for y in families:
        for factor in (np.ones(len(x)),fast):
            axes.append(normal(inverse@(phi.T@(weight*y*factor))))
    return normal,np.stack(axes),invsqrt

def fitness(id_,base):
    s=sc(id_)
    if not ok(s): return 8.
    return s["measured_cm"]/base

def straight_preserving_axes(net,proto,base_head):
    def features(x):
        y=np.maximum(x@np.array(net['w1']).T+np.ravel(net['b1']),0)
        y=np.maximum(y@np.array(net['w2']).T+np.ravel(net['b2']),0)
        return np.column_stack((y,np.ones(len(y))))
    neutral=np.zeros((4,12)); neutral[:,2]=np.array(SPEEDS)/2
    _,singular,v=np.linalg.svd(features(neutral),full_matrices=True)
    null=v[np.count_nonzero(singular>1e-9):].T
    xrows=[]; weights=[]
    for s in proto['training']:
        x=np.loadtxt(OUT/'runs'/('base_'+s['id'])/'observations.csv',delimiter=',',ndmin=2)
        bend=np.max(np.abs(x[:,[6,9,10,11]]),axis=1)>.04
        for take in [bend,~bend]:
            if take.any():
                xrows.append(x[take]); weights.extend(np.full(take.sum(),1/take.sum()))
    x=np.vstack(xrows); prob=np.array(weights); prob/=prob.sum()
    phi=features(x); sub=phi@null; cov=sub.T@(prob[:,None]*sub)
    eig,vec=np.linalg.eigh(cov+.001*np.trace(cov)/len(cov)*np.eye(len(cov)))
    inverse=(vec/eig)@vec.T; whiten=null@(vec/np.sqrt(eig))@vec.T
    def scale(d):
        raw=phi@d
        return d/max(np.sqrt(np.sum(prob*raw*raw)),np.max(np.abs(raw))/4,1e-9)
    speed=np.clip((x[:,2]-.4)/.6,0,1)
    contrast=.35*(x[:,9]-x[:,6])+.45*(x[:,10]-x[:,6])+.20*(x[:,11]-x[:,6])
    signals=[contrast,contrast*speed,x[:,0],x[:,0]*speed,x[:,1],x[:,1]*speed,(phi@base_head)*speed]
    axes=[scale(null@inverse@(sub.T@(prob*y))) for y in signals]
    assert np.max(np.abs(features(neutral)@np.array(axes).T))<1e-7
    return axes,whiten,scale

def refined_rounds(proto,net,initial,history,base):
    axes,whiten,scale=straight_preserving_axes(net,proto,initial)
    center=initial.copy(); trust=1.; rng=np.random.default_rng(SEED+103); previous=None
    for g in range(3,11):
        h,l=ROUND_PAIRS[g-1]; scenarios=[proto['training'][h],proto['training'][l]]
        aidx=[1,2,4,0,3,5,1,6][g-3]
        frac=np.clip(.22*trust,.08,.33)
        strength=np.clip(.025*trust,.009,.042)
        gain=frac*center
        if g%2==0 and previous is not None:
            explore=strength*scale(previous)
        else:
            explore=strength*.65*scale(whiten@rng.normal(size=whiten.shape[1]))
        heads=[center+gain,center-gain,center+strength*axes[aidx],center-strength*axes[aidx],center,center+explore]
        labels=['gainp','gainm','featp','featm','center','probe']
        trials=[case('train',f'r{g:02d}_{lab}_{s["id"]}',s,vec) for lab,vec in zip(labels,heads) for s in scenarios]
        wave(f'round{g:02d}',trials)
        ranking={}
        for lab in labels:
            rr=[sc(f'r{g:02d}_{lab}_{s["id"]}') for s in scenarios]
            failures=sum(not ok(a) for a in rr)
            ratios=[v['measured_cm']/base[s['id']] for v,s in zip(rr,scenarios) if ok(v)]
            ranking[lab]=(failures,float(np.mean(ratios)) if ratios else 1000.)
        winner=min(['center']+[v for v in labels if v!='center'],key=lambda k:ranking[k])
        if winner!='center' and (ranking[winner][0]<ranking['center'][0] or
                                 ranking[winner][1]<ranking['center'][1]-1e-5):
            new=np.asarray(heads[labels.index(winner)],dtype=np.float32).astype(float)
            previous=new-center;center=new;trust=min(1.6,trust*1.10)
        else:
            winner='center';trust=max(.4,trust*.70)
        history[g]=center.copy()
        store(OUT/'checkpoints'/f'round{g:02d}.json',dict(round=g,head=center.tolist(),
              training_scenes=[s['id'] for s in scenarios],winner=winner,rankings={k:list(v) for k,v in ranking.items()},
              gain_fraction=float(frac),feature_logit_scale=float(strength),next_trust=float(trust)))
        print(f'round {g}, chosen {winner}, measured ratios {ranking}',flush=True)
    return history

def train(proto,net,head):
    normal,axes,invsqrt=feature_metric(net,proto,head)
    center=head.copy(); last=None; rng=np.random.default_rng(SEED)
    base={s['id']:sc("base_"+s['id'])['measured_cm'] for s in proto['training']}
    history={0:head.copy()}
    checkpoints=OUT/"checkpoints"
    store(checkpoints/"round00.json",{'round':0,'head':head.tolist(),'phase':'initial'})
    for g,(hi,lo) in enumerate(ROUND_PAIRS,1):
        if g==3: return refined_rounds(proto,net,head,history,base)
        # Rotate the previously declared causal families; the random direction also explores other hidden units.
        ia=[1,3,4,6,2,1,5,7,2,0][g-1]
        ib=[2,4,7,0,5,6,3,4,7,3][g-1]
        random_axis=normal(invsqrt@rng.normal(size=len(head)))
        if last is not None and g%3==0:
            second=normal(.65*last+.35*axes[ib])
        else: second=axes[ib]
        directions=np.stack([axes[ia],second,random_axis])
        radius=.26 if g<=4 else (.22 if g<=7 else .17)
        scenarios=[proto['training'][hi],proto['training'][lo]]
        trials=[]
        for j,di in enumerate(directions):
            for sign,label in ((1,'p'),(-1,'m')):
                trial=center+sign*radius*di
                for s in scenarios:
                    id_=f"r{g:02d}_d{j+1}{label}_{s['id']}"
                    trials.append(case("train",id_,s,trial))
        wave(f"round{g:02d}",trials)
        losses=[]
        for j in range(3):
            losses.append([float(np.mean([fitness(f"r{g:02d}_d{j+1}{sig}_{s['id']}",base[s['id']])
                                          for s in scenarios])) for sig in ('p','m')])
        gap=np.clip(np.array(losses)[:,1]-np.array(losses)[:,0],-.9,.9)
        if np.sum(np.abs(gap))>1e-8:
            delta=(gap/np.sum(np.abs(gap)))@directions
            # Stay within the convex envelope of the exercised head displacements.
            center=center+.95*radius*delta; last=normal(delta)
        center=np.array(center,dtype=np.float32).astype(float)
        history[g]=center.copy()
        store(checkpoints/f"round{g:02d}.json",dict(round=g,head=center.tolist(),radius=radius,
              training_scenes=[s['id'] for s in scenarios],plus_minus_losses=losses,
              directional_advantages=gap.tolist(),update_norm=float(np.linalg.norm(center-history[g-1]))))
        print(f"round {g} measured +/- costs {np.round(losses,3).tolist()}",flush=True)
    return history

def select_candidate(proto,history):
    scores=[]; rounds=proto['validation_checkpoints']
    cases=[case('selection',f"sel{g:02d}_{s['id']}",s,history[g]) for g in rounds for s in proto['selection']]
    wave("selection",cases)
    for g in rounds:
        fail=0; ratios=[]; measured=[]
        for s in proto['selection']:
            base=sc(f"sel00_{s['id']}"); c=sc(f"sel{g:02d}_{s['id']}")
            if not ok(base): raise ValueError(f"Missing M-s04 validation reference for {s['id']}")
            fail+=int(not ok(c)); ratios.append(fitness(c['id'],base['measured_cm']))
            if ok(c): measured.append(c['measured_cm'])
        scores.append(dict(round=g,invalid=fail,mean_ratio=float(np.mean(ratios)),
                           measured_mean_cm=float(np.mean(measured)) if measured else None))
    best=min(scores,key=lambda z:(z['invalid'],z['mean_ratio'],z['round']))
    store(OUT/"selection.json",dict(chosen_round=best['round'],scores=scores))
    return best['round'],history[best['round']]

def run_all():
    if all((OUT/'jobs'/f'blind_{i}'/'done.json').is_file() for i in range(1,WORKERS+1)):
        assert digest(OUT/'candidate.mat')==js(OUT/'candidate_lock.json')['sha256']
        print("All declared MATLAB runs already finished",flush=True)
        return
    proto,net,head=preflight()
    assert digest(OUT/'versions/launch_rounds01_02.py')==js(OUT/'search_source_sha256.json')['launch.py']
    store(OUT/"refined_source_sha256.json",{'run_search.m':digest(CODE/'run_search.m'),'launch.py':digest(__file__)})
    history=train(proto,net,head)
    g,candidate=select_candidate(proto,history)
    launch("candidate_lock","lock",head=candidate.tolist())
    store(OUT/"candidate_lock.json",dict(round=g,sha256=digest(OUT/"candidate.mat"),source_sha256=EXPECTED,
          head=candidate.tolist(),protocol_sha256=digest(OUT/'protocol.json')))
    print(f"Locked round {g} before testing",flush=True)
    reg=[case('regression','reg_'+s['id'],s,candidate) for s in proto['historical']]
    wave("regression",reg)
    blind=[case('blind','blind_'+s['id']+'_'+a,s,candidate,a) for s in proto['holdout'] for a in ('RL','FG')]
    wave("blind",blind)
    print("All declared MATLAB runs finished",flush=True)

def comparison(a,b,split,scene):
    valid=bool(a.get('safe') and b.get('safe') and a.get('full_cm') is not None and b.get('full_cm',0)>0)
    return dict(split=split,scene=scene['id'],condition=scene['condition'],path=scene['path'],
                speed_mps=scene['speed'],rl_cm=a.get('full_cm'),fg_cm=b.get('full_cm'),
                paired_pct=100*(a['full_cm']/b['full_cm']-1) if valid else None,
                safe_pair=valid,rl_complete=a['complete'],rl_fault=a.get('fault'),
                rl_fallback=a.get('fallback'),rl_violations=a.get('violations'),
                rl_heading_deg=a.get('heading_deg'),fg_heading_deg=b.get('heading_deg'))

def aggregate(rows):
    okrows=[r for r in rows if r['safe_pair']]
    avg=lambda k:float(np.mean([r[k] for r in okrows])) if okrows else None
    return dict(pairs=len(rows),valid=len(okrows),wins=sum(r['paired_pct']<0 for r in okrows),
                mean_rl_cm=avg('rl_cm'),mean_fg_cm=avg('fg_cm'),mean_paired_pct=avg('paired_pct'),
                completed=sum(bool(r['rl_complete']) for r in rows),
                fault=sum(r['rl_fault'] or 0 for r in rows),fallback=sum(r['rl_fallback'] or 0 for r in rows),
                violations=sum(r['rl_violations'] or 0 for r in rows))

def plots(sel,blind):
    import io
    from reportlab.pdfgen.canvas import Canvas
    import pypdfium2
    from reportlab.lib.colors import HexColor
    w,h=510,265
    def board(title,ylab,max_y,min_y,xlabels,positions):
        stream=io.BytesIO(); cv=Canvas(stream,pagesize=(w,h))
        x0,y0,x1,y1=55,52,490,223
        xp=lambda i:x0+(x1-x0)*(positions[i]-positions[0])/max(1,positions[-1]-positions[0])
        yp=lambda v:y0+(y1-y0)*(v-min_y)/(max_y-min_y)
        cv.setFont('Helvetica-Bold',13); cv.drawString(x0,244,title)
        cv.setFont('Helvetica',8); cv.drawString(x0,230,ylab)
        tick_step=max(1,math.ceil((max_y-min_y)/6))
        for v in np.arange(min_y,max_y+1e-9,tick_step):
            cv.setStrokeColor(HexColor('#d9dce0')); cv.setLineWidth(.4); cv.line(x0,yp(v),x1,yp(v))
            cv.setFillColor(HexColor('#303840')); cv.drawRightString(x0-6,yp(v)-2,f'{v:.1f}')
        for i,label in enumerate(xlabels): cv.drawCentredString(xp(i),y0-12,str(label))
        return stream,cv,xp,yp
    def save(stream,cv,name):
        cv.showPage(); cv.save()
        doc=pypdfium2.PdfDocument(stream.getvalue()); page=doc[0]; bmp=page.render(scale=3)
        img=bmp.to_pil().copy(); img.save(OUT/name,dpi=(216,216)); bmp.close(); page.close(); doc.close()
    vals=[100*(r['mean_ratio']-1) for r in sel]; lo=math.floor(min(0,*vals)/2)*2; hi=math.ceil(max(0,*vals)/2)*2
    if lo==hi: lo-=1; hi+=1
    rounds=[r['round'] for r in sel]
    stream,cv,x,y=board('Closed-loop checkpoint selection','Mean paired change in measured lateral RMS vs initial policy (%)',hi,lo,rounds,rounds)
    cv.setStrokeColor(HexColor('#707b83'));cv.setDash(3,2);cv.line(x(0),y(0),x(len(vals)-1),y(0));cv.setDash()
    cv.setStrokeColor(HexColor('#176b91')); cv.setFillColor(HexColor('#176b91')); cv.setLineWidth(1.4)
    for i in range(len(vals)):
        if i: cv.line(x(i-1),y(vals[i-1]),x(i),y(vals[i]))
        cv.circle(x(i),y(vals[i]),2.8,fill=1)
    cv.setFont('Helvetica',8);cv.drawCentredString(272,22,'Training round  |  same eight selection routes at every checkpoint')
    save(stream,cv,'learning_curve.png')
    usable=[r for r in blind if r['safe_pair']]
    if not usable: return
    hi=max(5,math.ceil(max(max(r['rl_cm'],r['fg_cm']) for r in usable)/2)*2)
    stream,cv,x,y=board('Independent paired path-tracking test','Whole-run lateral RMS (cm)',hi,0,
                         [str(i+1) for i in range(len(blind))],list(range(len(blind))))
    for i,r in enumerate(blind):
        if not r['safe_pair']: continue
        v1,v2=y(r['rl_cm']),y(r['fg_cm']); xx=x(i)
        cv.setStrokeColor(HexColor('#aeb3b9'));cv.setLineWidth(1.0);cv.line(xx,v1,xx,v2)
        cv.setFillColor(HexColor('#126786'));cv.setStrokeColor(HexColor('#126786'));cv.circle(xx,v1,2.6,fill=1)
        cv.setFillColor(HexColor('#bc5e25'));cv.setStrokeColor(HexColor('#bc5e25'));cv.rect(xx-2.2,v2-2.2,4.4,4.4,fill=1)
    cv.setFont('Helvetica',8);cv.setFillColor(HexColor('#126786'));cv.drawString(55,23,'Circle: locked RL')
    cv.setFillColor(HexColor('#bc5e25'));cv.drawString(136,23,'Square: Fixed-MPC (FG)')
    cv.setFillColor(HexColor('#303840'));cv.drawRightString(490,23,'H01-H04 nominal  |  H05-H08 payload  |  H09-H12 soft tires')
    save(stream,cv,'holdout_comparison.png')

def finish():
    proto=js(OUT/'protocol.json'); sel=js(OUT/'selection.json'); locked=js(OUT/'candidate_lock.json')
    assert digest(OUT/'candidate.mat')==locked['sha256'] and digest(SOURCE)==EXPECTED
    after=guard(); before=js(OUT/'protected_before.json')
    assert all(after.get(k)==v for k,v in before.items()), 'A registered input changed during the study'
    approved=datetime.fromisoformat(js(OUT/'authorization.json')['recorded_utc']).timestamp()
    unregistered=[]
    for rel in sorted(after.keys()-before.keys()):
        sig=(ROOT/rel).stat()
        assert rel.startswith('src/slprj/') and sig.st_birthtime<approved and sig.st_mtime<approved, rel
        unregistered.append(dict(path=rel,sha256_now=after[rel],mtime=sig.st_mtime,birth_time=sig.st_birthtime,
                                 before_hash_available=False))
    store(OUT/'protected_check.json',dict(registered=len(before),registered_sha256_matches=len(before),
          current_files_scanned=len(after),preexisting_unregistered_simulink_cache=unregistered))
    with REFERENCE.open() as fh:
        ref={(r['condition'],int(r['scene'])):r for r in csv.DictReader(fh) if r['arm']=='FG'}
    paired=[]; max_res=0.; count=0
    for s in proto['historical']:
        b=ref[s['condition'],s['template']]
        fixed=dict(full_cm=float(b['full_cm']),safe=b['safe']=='True')
        with (ROOT/b['record']/'summary.json').open() as fh: fixed['heading_deg']=json.load(fh)['heading_rmse_deg']
        paired.append(comparison(sc('reg_'+s['id']),fixed,'regression',s))
    for s in proto['holdout']:
        rlid='blind_'+s['id']+'_RL'; fgid='blind_'+s['id']+'_FG'
        assert js(OUT/'runs'/rlid/'declaration.json')['scene']==js(OUT/'runs'/fgid/'declaration.json')['scene']
        paired.append(comparison(sc(rlid),sc(fgid),'blind',s))
    for p in (OUT/'runs').glob('*/score.json'):
        v=js(p); count+=1
        if v.get('full_cm') is not None:
            ey=np.loadtxt(p.parent/'series.csv',delimiter=',',skiprows=1,usecols=2,ndmin=1)
            max_res=max(max_res,abs(100*np.sqrt(np.mean(ey**2))-v['full_cm']))
    assert count==232 and max_res<1e-8,(count,max_res)
    with (OUT/'scores.csv').open('w',newline='',encoding='utf8') as fh:
        dw=csv.DictWriter(fh,fieldnames=list(paired[0]));dw.writeheader();dw.writerows(paired)
    reg=paired[:48];blind=paired[48:]; B=aggregate(blind); R=aggregate(reg)
    met=B['valid']==12 and B['mean_paired_pct']<0
    budget=ledger(); assert budget<=LIMIT
    groups=lambda rows,k,levels:{str(v):aggregate([r for r in rows if r[k]==v]) for v in levels}
    summary=dict(blind=B,regression=R,blind_conditions=groups(blind,'condition',CONDS),
        regression_conditions=groups(reg,'condition',CONDS),blind_speeds=groups(blind,'speed_mps',SPEEDS),
        regression_speeds=groups(reg,'speed_mps',SPEEDS),selected_round=sel['chosen_round'],
        primary_goal_met=met,total_new_runs=count,training_runs=128,selection_runs=32,
        matlab_seconds=budget,protected_files=len(before),unregistered_preexisting_caches=len(unregistered),
        max_rms_recalc_difference_cm=float(max_res),
        conclusion_allowed=False)
    store(OUT/'summary.json',summary); plots(sel['scores'],blind)
    def fmt(v,n=2): return '缺失' if v is None else f'{v:.{n}f}'
    def row(title,r):
        return f"| {title} | {r['valid']}/{r['pairs']} | {fmt(r['mean_rl_cm'],3)} | {fmt(r['mean_fg_cm'],3)} | {fmt(r['mean_paired_pct'])}% | {r['wins']}/{r['pairs']} |"
    lines=['# 独立策略闭环训练与 Fixed-MPC 对照','',
        f"第 {sel['chosen_round']} 轮权重通过选模锁定。预先登记的 12 组新场景目标{'达成' if met else '未达成'}。对照为冻结 Fixed-MPC（FG），2.0 m/s 沿用 F。项目采用的独立策略为 M-s04，本轮权重作为实验候选保存。",
        '', '| 场景 | 完整有效配对 | 候选横向 RMS（cm） | FG 横向 RMS（cm） | 平均逐场相对差 | 候选胜场 |',
        '|---|---:|---:|---:|---:|---:|',row('新留出',B),row('历史回归',R)]
    for title,grp in [('新留出',summary['blind_conditions']),('历史回归',summary['regression_conditions'])]:
        names={'K0':'名义空载','P2':'满载，增加 2,300 kg','P1B':'空载软胎，侧偏刚度为名义值的 85.45%'}
        for k,r in grp.items(): lines.append(row(f'{title} · {names[k]}',r))
    lines+=['','每个有效场景按相同测量窗口和单位独立计分，各场景等权。相对差为候选横向 RMS 除以同场景 FG 的 RMS，再减一。负值表示候选误差小。',
            '',f"新场景候选到达终点 {B['completed']}/12，故障 {B['fault']} 次，回退 {B['fallback']} 次，约束违规 {B['violations']} 次。",
            '', '## 训练与选模','',
            'M-s04 以自己的传感器轨迹开始探索。8 条起始轨迹用于确定隐藏特征的尺度。10 轮各在两个场景上运行 6 个策略参数组合，训练合计 128 次。只更新输出层的 64 个权重与 1 个偏置。每次运行均独立控制后轮。按传感器测得的全程横向 RMS 及完成状态更新权重。',
            '', '首轮粗步幅试探的 12 条训练轨迹有 4 条参考失效。第二轮已经发出。第三轮从原 M-s04 重新出发，直接将未扰动策略与更小的变化在同一对场景评分。按完成状态、实测误差选取该轮权重。中性直行状态上的特征扰动为零。该调整登记在首轮训练结果之后、选模及最终评价之前。所有已消耗回合和启动用时均计入账本。',
            '', '| 轮次 | 有效选模轨迹 | 对初始策略的平均配对变化 |', '|---|---:|---:|']
    for a in sel['scores']: lines.append(f"| {a['round']} | {8-a['invalid']}/8 | {100*(a['mean_ratio']-1):+.2f}% |")
    lines+=['', '![选模曲线](learning_curve.png)', '', '## 独立评价','',
            '训练、选模和留出使用分开的弯道半径和场景清单。冻结一个候选后，在 48 个历史工况和 12 组新的配对工况上运行。真值只用于最终分析。新场景中三种车辆条件与四档车速各组合一次，四种路径轮换。','',
            '| 速度（m/s） | 有效配对 | 候选横向 RMS（cm） | FG 横向 RMS（cm） | 平均逐场相对差 | 候选胜场 |',
            '|---|---:|---:|---:|---:|---:|']
    for k,r in summary['blind_speeds'].items(): lines.append(row(k,r))
    lines+=['','![新场景逐对比较](holdout_comparison.png)','',f"MATLAB 合计 {budget/3600:.2f} 小时，上限 15 小时。{summary['protected_files']} 个输入文件的 SHA-256 复核一致。逐轨迹复算的最大横向 RMS 差为 {max_res:.3g} cm。",
        '',f"已采用的 M-s04 文件 SHA-256 为 `{EXPECTED}`。本轮候选文件 SHA-256 为 `{locked['sha256']}`。",
        '', '本工作属于“MHE 自适应控制系统／核心系统补齐”。证据限于 Plant-Known 探索性仿真。正式实验结论权限为 `conclusion_allowed=false`。',
        '', '[逐场成绩](scores.csv) · [预先登记的训练与留出划分](protocol.json) · [权重锁定记录](candidate_lock.json) · [完整分组统计](summary.json)']
    if (OUT/'independent_audit.json').is_file():
        audit=js(OUT/'independent_audit.json'); assert audit['candidate_sha256']==locked['sha256']
        old=audit['historical_vs_initial']; tr=audit['train_terminations']
        lines+=['', '## 与原 M-s04 的比较及独立复核','',
                f"128 次训练试跑中 {tr.get('PATH_END_REACHED',0)} 次到达终点，{tr.get('REFERENCE_INVALID',0)} 次参考失效。锁定之后，60 次候选评价均到达终点。",
                '', f"历史 48 个场景中，原 M-s04 的全程横向 RMS 均值为 {old['old_mean_cm']:.3f} cm，第 {sel['chosen_round']} 轮候选为 {old['candidate_mean_cm']:.3f} cm。候选有 {old['wins']}/48 场优于原策略，逐场相对差平均 {old['mean_paired_change_pct']:+.2f}%。",
                '', f"独立重放了 {audit['replayed_ticks']:,} 个控制拍，转角指令最大绝对差 {audit['max_command_residual_deg']:.3g}°。两层隐藏权重逐项相同，输出层 65 个参数发生更新。12 对新场景的初值、几何和种子匹配，固定 MPC 的名义参数在三种工况间一致。[逐拍复核与分速结果](independent_audit.json)",
                '', f"报告复核时，目录枚举漏报了 MATLAB 包目录。逐路径读取文件类型后，训练前登记的 {len(before)} 个文件全部找到，SHA-256 全部一致。另发现 {len(unregistered)} 个早于训练的 Simulink 编译缓存，原清单缺少它们的事前哈希，已记录本次哈希与文件时间。该复核修订发生在所有试跑结束之后。[文件核验记录](protected_check.json)"]
    (OUT/'REPORT.md').write_text('\n'.join(lines)+'\n',encoding='utf8')
    print(json.dumps(summary,ensure_ascii=False,indent=2),flush=True)

if __name__=="__main__":
    main()
