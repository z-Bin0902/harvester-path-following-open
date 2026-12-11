"""Register and execute matched PPO ablations on the native rear-steered harvester."""
import argparse
import fcntl
import json
from pathlib import Path
import sys

import numpy as np

from serve import CODE, OUT, ROOT
from launch_final import fleet, hashfile, write

sys.path.insert(0,str(ROOT / "tests/cumulative_online"))
from cumulative import batch

ARMS = ("short", "penalty", "turn", "critic", "gae", "band")
SEEDS = (17831, 27367, 39079)
HIST = ROOT / "results/fusion_continuous_20261202"
def read(p):
    return json.loads(p.read_text())
def retain(p,v):
    if p.exists():
        assert read(p)==json.loads(json.dumps(v)), p
    else:
        write(p,v)
def scene(name,radius,length,spacing,trans,seed,amp,turns=2,side=1):
    return dict(id=name,geometry=dict(radius=radius,length=length,rowSpacing=spacing,transitionLength=trans),
                seed=seed,ey_m=.30*side,heading_deg=-5*side,force_n=amp,
                slow_phase=(seed%37)/9,fast_phase=(seed%23)/7,turns=turns)
def register():
    OUT.mkdir(parents=True,exist_ok=True)
    rel=read(ROOT/"models/final_rl_controller.json")
    for item in (rel["policy"],rel["actor_weights"],*rel["runtime"]):
        assert hashfile(ROOT/item["file"])==item["sha256"]
    prior=read(HIST/"protocol.json")
    acute=[dict(id=c["id"],geometry=c["geometry"],turns=2,
                **{k:c[k] for k in ("seed","ey_m","heading_deg","force_n","slow_phase","fast_phase")})
           for c in prior["scenes"]]
    multi=[]
    for j,(rad,length,spacing,trans) in enumerate([(5.368791,45.72,3.072,2.868),(5.715819,46.55,3.244,2.946)]):
        for wave in (False,True):
            multi.append(scene(('K','L')[j]+('_wave' if wave else '_steady'),rad,length,spacing,trans,
                               712071+j, (2600+250*j)*wave,4, 1 if j else -1))
    cal=[scene(f'C{i+1}',5.32+.073119*i,43.91+.41*i,3.06+.021*i,2.81+.017*i,
               331017+i,0 if i%2==0 else 2400+100*i,2,1 if i%2 else -1) for i in range(6)]
    train=[scene(f'T{i+1}',5.341913+.065147*i,44.19+.58*i,3.08+.024*i,2.835+.018*i,
                 550131+i,0 if i%2==0 else 2250+135*i,2,1 if i%2 else -1) for i in range(6)]
    val=scene('V_wave',5.527813,46.73,3.121,2.903,661733,2600)
    hard=[dict(scene(f'F{i+1}',5.325813+.142*i,44.73,3.088,2.86,35091+i,2800),
               ey_m=ey,heading_deg=hd) for i,(ey,hd) in enumerate([(.82,-21),(-.96,24)])]
    src=read(ROOT/'results/joint_mismatch_online_20261207/protocol.json')
    lr=dict(src['learner'], value_rate=.30, ridge=1.5, initial_ridge=5., **{'lambda':.98},
            band_bonus=2.0,failure_cost=1000*src['scales']['2.0'],scale=src['scales']['2.0'])
    plan=dict(release=rel['policy'],actor=rel['actor_weights'],arms=ARMS,learning_seeds=SEEDS,
              acute=acute,multi=multi,calibration=cal,train=train,validation=val,stress=hard,
              learner=lr,checkpoints=[0,2,4,6],
              fixed="Native 18-state matched blank harvester, 2.0 m/s, identical SENS-IDEAL-SYNC, force history, pose and exploratory random draws within pair. No MHE fallback.",
              comparison="All six ablations use the same PPO15 actor, head, clipping and one on-policy update per measured complete turn plus 6 s. The short arms cut return at successive 20-sample boundaries inside the same batch so cadence and sample count agree. Positive-control band is a separate extension.",
              reward="Released telescoping measured stage costs. short never charges terminal failure. penalty/turn/critic/gae/band charge a control-observed reference loss to the last executed action. band additionally rewards sustained actual measured exit at 6 s. Nominal technical timeouts/solver faults are recorded separately.",
              critic="20 causal features, ridge value head initialized on six separate native PPO15 exploratory rollouts against full discounted returns; shared initialization. Online predictions precede each update. critic uses bootstrapped Monte Carlo minus V (lambda=1); gae uses the same targets and lambda=.98. No target or policy fitting uses evaluation data.",
              evaluation="Acute: all start at PPO15, first update after measured first turn exit+6 s, validate raw prefixes against equal-exploration no-update. One paired exploration seed per geometry and identical condition twins. Old G-J routes are known engineering benchmarks. New K/L have four uninterrupted turns. Cross-trip: learn on T1-T6 with 3 independent seeds, fixed no-exploration/no-update V_wave snapshots at 0/2/4/6, carry actor and value. Acute tests start fresh. Stress F excluded from main scores.",
              preservation="Arc preserved when paired mean long-arc RMS does not rise relative to equal-noise no-update (also report bend-specific and per-route outcomes); all planned exits count. Persistent band definition uses final entrance +/-5cm, dwell >=1s through six-second window.",
              representative="G_wave preselected for primary trajectories; K_wave for uninterrupted four-turn trajectories. Report every arm and every route. Positive difference in paired RMS means worsening.")
    retain(OUT/'protocol.json',plan)
    paths=sorted(CODE.glob('*.m'))+[CODE/'study.py',CODE/'serve.py',ROOT/'tests/joint_mismatch_online/OnlineSteering.m',
            ROOT/'results/joint_mismatch_online_20261207/runtime/joint_rl_sfun.m',ROOT/'results/joint_mismatch_online_20261207/runtime/joint_rl_runner.m',
            ROOT/'src/reference_compound_omega_path.m']
    retain(OUT/'implementation.json',{str(p.relative_to(ROOT)):hashfile(p) for p in paths})
    return plan
def job(key,arm,scene,state,seed,update=True,explore=True):
    head,value=state
    return dict(directory=str(OUT/'runs'/key),arm=arm,scene=scene,head=head,value=value,noise_seed=seed,
                update=update,explore=explore,study_hash=hashfile(OUT/'protocol.json'))
def submit(jobs,workers,label):
    batch(jobs,workers)
    print(label,flush=True)
def execute():
    p=register()
    workers=fleet.workers(OUT)
    w=read(ROOT/p['actor']['file'])
    initial=np.r_[np.ravel(w['w3']),np.ravel(w['b3'])].tolist()
    blank=(initial,[0.]*20)
    caljobs=[job('cal/'+c['id'],'probe',c,blank,320419+j,False) for j,c in enumerate(p['calibration'])]
    submit(caljobs,workers,'Six separate critic calibration routes complete')
    zs=[];ys=[]
    for j in caljobs:
        folder=Path(j['directory']);t=np.loadtxt(folder/'ticks.csv',delimiter=',',ndmin=2)
        z=np.loadtxt(folder/'value_features.csv',delimiter=',',ndmin=2)
        assert read(folder/'result.json')['complete']
        reward=t[1:,14]; future=0.;target=np.zeros(len(reward))
        for i in reversed(range(len(target))):
            future=reward[i]+p['learner']['gamma']*future;target[i]=future
        valid=t[:-1,3]>.5
        zs.append(z[:-1][valid]);ys.append(target[valid])
    z=np.vstack(zs);y=np.concatenate(ys)
    v=np.linalg.solve(z.T@z+p['learner']['initial_ridge']*np.eye(z.shape[1]),z.T@y)
    start=(initial,v.tolist());retain(OUT/'critic_init.json',dict(value=v.tolist(),samples=len(y),routes=[j['scene']['id'] for j in caljobs]))
    acute=[]
    for section in ['acute','multi','stress']:
        for i,c in enumerate(p[section]):
            arms=('probe','short','penalty') if section=='stress' else ('probe',*ARMS)
            for arm in arms:
                acute.append(job(f'{section}/{c["id"]}/{arm}',arm,c,start,570013+(i//2)*121+10000*(['acute','multi','stress'].index(section)),arm!='probe'))
    evaluation=[job('evaluation/base','probe',p['validation'],start,0,False,False)]
    states={(arm,seed):start for arm in ARMS for seed in SEEDS}
    for stage,c in enumerate(p['train'],1):
        work=[]
        for (arm,seed),state in states.items():
            work.append(job(f'train/{arm}/s{seed}/t{stage}',arm,c,state,seed+10007*stage))
        # Interleave the independent initial-state comparisons with training jobs.
        use=acute[:18];acute=acute[18:]
        submit(evaluation+work+use,workers,f'Training round {stage}/6 and {len(use)} acute runs complete')
        evaluation=[]
        for j in work:
            state=read(Path(j['directory'])/'checkpoint.json')
            arm=j['arm'];seed=j['noise_seed']-10007*stage
            states[(arm,seed)]=(state['head'],state['value'])
            if stage in p['checkpoints']:
                evaluation.append(job(f'evaluation/{arm}/s{seed}/e{stage}',arm,p['validation'],
                                      states[(arm,seed)],0,False,False))
    submit(evaluation+acute,workers,'All matched acute tests and cross-trip checkpoints complete')
if __name__=="__main__":
    parser=argparse.ArgumentParser();parser.add_argument('action',choices=['register','run'])
    action=parser.parse_args().action
    if action=='register':register()
    else:
        with (OUT/'dispatch.lock').open('a') as handle:
            fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
            execute()
