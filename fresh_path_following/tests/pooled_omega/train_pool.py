"""One mixed task distribution. Pair initializations and adapt the stopping time to validation."""
import argparse
import concurrent.futures
import csv
import fcntl
import json
from pathlib import Path
import sys
import numpy as np

from native import CODE, OUT, ROOT, fleet, hashfile, write
sys.path.insert(0, str(ROOT / 'tests/cumulative_online'))
from cumulative import batch
sys.path.insert(0, str(ROOT / 'tests/fusion_continuous'))
from score import crossed, lasting_return


def read(path):
    return json.loads(path.read_text())


def immutable(path, value):
    if path.exists():
        assert read(path) == value, path
    else:
        write(path, value)


def scene(stream, index, turns=None):
    rng = np.random.default_rng(np.random.SeedSequence([stream, index]))
    def number(lo, hi):
        return round(float(rng.uniform(lo, hi)), 6)
    def integer(lo, hi):
        return int(rng.integers(lo, hi+1))
    # Each dimension is sampled for the same physical rollout. Load and wind also vary in time.
    first = integer(80, 920); peak = integer(first+250, 2100)
    loads = [first, integer(first, peak), peak, integer(100, 2050)]
    amp = integer(100, 840)
    side = [0, 0, integer(35, amp), integer(-amp, amp), -integer(35, amp), integer(-amp, amp), 0, 0]
    sign = int(rng.choice([-1, 1])); side = [sign*i for i in side]
    return dict(id=f's{stream}_r{index:04}', turns=turns or int(rng.choice([2,3,4])),
                geometry=dict(radius=number(5.205, 5.795), length=number(33, 55),
                              rowSpacing=number(2.94, 3.40), transitionLength=number(2.72, 3.15)),
                tire=number(.95, 1.18), wn=number(1.60, 2.65), zeta=number(.50,.84),
                loads=loads, side_values=side, force_n=integer(300,3000),
                slow_phase=number(0,6.28318), fast_phase=number(0,6.28318),
                ey_m=number(-.48,.48), heading_deg=number(-8,8), seed=integer(1,2**29))


def register():
    release=read(ROOT/'models/final_rl_controller.json')
    for item in [release['policy'],release['actor_weights'],*release['runtime']]:
        assert hashfile(ROOT/item['file'])==item['sha256']
    p=dict(release=release['policy'],actor=release['actor_weights'],seeds=[41921,53077,64109],
           origins=['warm','scratch'], speed_mps=2.0,Ts=.2,
           learner=dict(lag_ticks=[2,4,10],sigma=.12,gamma=.995,clip=.2,rate=.00022,
                        max_kl=.018,epochs=3,failure=80,exit_bonus=4),
           load_fraction=[0,.30,.68,1],side_fraction=[0,.16,.23,.34,.49,.67,.81,1],
           val=[scene(190735,i,turns=n) for i,n in enumerate([2,3,4],1)],
           test=[scene(291847,i,turns=n) for i,n in enumerate([2,2,4,4],1)],
           training_stream=750013,check_every=5000,min_steps=30000,max_steps=60000,
           patience=3,material_gain=1.,
           design='One policy per origin and random replication across all joint mismatches. For a given training seed and episode ordinal, both initializations get the same complete geometry, initial state, dynamics, payload and forces and Gaussian innovations. Episode lengths follow native termination. Compare at common interaction milestones and use a common hard limit. Keep the best validation checkpoint including step zero. Adam and all layer weights persist between routes. True dynamics and disturbance parameters never enter the actor.',
           controller='13 curvature previews plus measured steering and vehicle signals; 9 added sensor features at -0.4, -0.8, -2.0 s (signed lateral/heading/previous issued minus measured steering). Zero-pad unavailable start history. The three lag positions bracket the 0.8 s maximum lag correlation found on eight archived exploratory drives. Same all-layer mirror-symmetric MLP and optimizer for both starts. Warm has zero new input columns and exactly reproduces PPO15 before learning. Scratch initializes every layer independently of PPO15 with a near-neutral initial output. No global trust radius around either starting policy.',
           update='On-policy full-window discounted Monte Carlo clipped PPO with standardized batch returns, no Critic. Use every valid transition since the previous gate, including approach/straight; update after each turn and its six-second exit observation, and on logical failure or terminal tail. Current sensor observation closes the previous action before sampling the next action. No past episode is replayed. Only committed updates survive a solver exception. Physical logs are for scoring only.',
           score='For each validation route J=250*(1-complete)+60*(1-progress fraction)+25*(1-retained exits/planned exits)+min(observed header RMS cm,150). An unavailable truth trace scores 485. Lower is better. Equal route weighting. Every 5000 training transitions (at next episode boundary) validate deterministic copies on fixed independent routes. Stop a chain after at least 30000 transitions when no new best J by at least one point for three successive validation checkpoints, or at 60000. Stagnation at poor accuracy is not convergence. Exact data at episode boundary may exceed the budget by the length of one route.',
           benchmark='After selecting all six by validation, open four independently seeded unseen joint routes. Score initial policy and selected policy without exploration. Also compare one first-bend update against the identical exploratory first bend without update and switch both to deterministic steering afterwards. Every planned exit counts. Preassigned example is first reserved two-turn route, first training seed. Confirm training, validation and blind route IDs and geometry do not overlap.',
           environment='One native 18-state harvester. Tire scale 0.95–1.18, steering wn 1.6–2.65 /s, zeta 0.50–0.84; fractional load knots, independent lateral/longitudinal force profiles, two to four continuous Omega turns. Standalone policy has no MPC nominal tire parameter. Fixed controller observations/scales and physical limits. Same synchronous sensor profile; no measurement noise injection.')
    OUT.mkdir(exist_ok=True)
    immutable(OUT/'protocol.json',p)
    sources=[*sorted(CODE.glob('*.m')),CODE/'train_pool.py',CODE/'native.py',
             ROOT/'tests/online_omega_bends/bend_path.m',ROOT/'results/joint_mismatch_online_20261207/runtime/joint_rl_sfun.m',
             ROOT/'results/joint_mismatch_online_20261207/runtime/joint_rl_runner.m',ROOT/'tests/rl13_speed_fluctuation/wave_force_input.m']
    immutable(OUT/'implementation.json',{str(f.relative_to(ROOT)):hashfile(f) for f in sources})
    return p


def load_array(path, cols):
    if not path.is_file() or path.stat().st_size == 0:
        return np.empty((0,cols))
    return np.loadtxt(path,delimiter=',',ndmin=2)


def measure(folder):
    s=read(folder/'result.json')
    total=s['planned_turns']
    row=dict(path=str(folder.relative_to(OUT)),case=s['id'],complete=s['complete'],known=s['known'],
             planned=total,retained=0,steps=s['steps'],updates=s['updates'],turns=[],progress=0.,
             rms=None,arc=None,objective=485.,reward=s['return_sum'],reason=s['reason'])
    if not s['known']:
        return row
    t,st,e=load_array(folder/'truth_score.csv',3).T
    seg=load_array(folder/'segments.csv',4)
    arc=np.zeros(len(t),bool)
    for j in range(total):
        points=seg[8*j+np.array([1,4,5,8]),0]
        tin,ain,aout,tout=[crossed(t,st,i) for i in points]
        use=(st>=points[1])&(st<points[2]);arc|=use
        entire=(st>=points[0])&(st<points[3])
        rec=lasting_return(t,e,tout)
        row['retained']+=int(bool(rec['retained']))
        row['turns'].append(dict(turn=j+1,turn_in_s=tin,turn_out_s=tout,arc_in_s=ain,arc_out_s=aout,
                                 rms=float(np.sqrt(np.mean(e[entire]**2))) if tout is not None and entire.any() else None,
                                 peak=float(np.max(abs(e[entire]))) if tout is not None and entire.any() else None,
                                 arc=float(np.sqrt(np.mean(e[use]**2))) if aout is not None and use.any() else None,
                                 retained=bool(rec['retained']),observed=bool(rec['exit_observed']),seconds=rec['retained_s']))
    row['progress']=float(np.clip((max(st)-st[0])/max(1,s['road_length_m']-st[0]),0,1))
    obs=float(np.sqrt(np.mean(e*e)))
    if row['complete']:
        row['rms']=obs;row['arc']=float(np.sqrt(np.mean(e[arc]**2)))
    row['objective']=250*int(not row['complete'])+60*(1-row['progress'])+25*(1-row['retained']/total)+min(obs,150)
    return row


def group(rows):
    def average(key):
        available=[v[key] for v in rows if v[key] is not None]
        return float(np.mean(available)) if available else None
    return dict(n=len(rows),complete=sum(x['complete'] for x in rows),planned=sum(x['planned'] for x in rows),
                retained=sum(x['retained'] for x in rows),rms=average('rms'),arc=average('arc'),
                objective=average('objective'),progress=average('progress'))


def job(p,origin,seed,key,scene_data,parent,mode,noise):
    return dict(directory=str(OUT/'runs'/key),origin=origin,scene=scene_data,chain_seed=seed,
                noise_seed=int(noise),mode=mode,parent=str(parent) if parent else '',
                parent_sha256=hashfile(parent) if parent else '',study_hash=hashfile(OUT/'protocol.json'))


def evaluate(p,origin,seed,label,scenes,parent,worker,mode='eval'):
    jobs=[job(p,origin,seed,f'{label}/{origin}/{seed}/{c["id"]}',c,parent,mode,seed+239*i)
          for i,c in enumerate(scenes)]
    batch(jobs,[worker])
    return [measure(Path(j['directory'])) for j in jobs]


def chain(p,origin,seed,worker):
    folder=OUT/'chains'/origin/str(seed);folder.mkdir(parents=True,exist_ok=True)
    if (folder/'finished.json').exists():
        return read(folder/'finished.json')
    total=episode=0;parent=None;history=[];best_value=float('inf');best=None;anchor=float('inf');stale=0
    for target in range(0,p['max_steps']+1,p['check_every']):
        while total<target:
            episode+=1;stream=p['training_stream']+seed
            c=scene(stream,episode)
            j=job(p,origin,seed,f'train/{origin}/{seed}/e{episode:04}',c,parent,'train',seed+719*episode)
            batch([j],[worker])
            run=Path(j['directory']);s=read(run/'result.json')
            assert s['steps']>0
            total+=s['steps'];parent=run/'state.mat'
        vals=evaluate(p,origin,seed,f'validation/{target:06}',p['val'],parent,worker)
        score=group(vals);record=dict(target=target,steps=total,episodes=episode,checkpoint=parent.relative_to(ROOT).as_posix() if parent else '',
                                      score=score,cases=vals)
        history.append(record)
        if score['objective']<best_value:
            best_value=score['objective'];best=dict(target=target,steps=total,checkpoint=parent.relative_to(ROOT).as_posix() if parent else '',score=score)
        if score['objective']<=anchor-p['material_gain']:
            anchor=score['objective'];stale=0
        else:
            stale+=1
        record['since_material_improvement']=stale
        write(folder/'progress.json',dict(history=history,best=best))
        print(f'{origin} {seed}: actual {total} at {target}, finished {score["complete"]}/{score["n"]}, '
              f'exits {score["retained"]}/{score["planned"]}, validation J {score["objective"]:.2f}, stale {stale}',flush=True)
        if target>=p['min_steps'] and (stale>=p['patience'] or target==p['max_steps']):
            reason='validation_plateau' if stale>=p['patience'] else 'interaction_budget'
            result=dict(origin=origin,seed=seed,history=history,best=best,last=record,reason=reason)
            write(folder/'finished.json',result)
            return result
    raise RuntimeError('Missing stop')


def blind(p,chain_state,worker):
    origin=chain_state['origin'];seed=chain_state['seed']
    name=f'{origin}/{seed}'
    path=chain_state['best']['checkpoint']
    source=ROOT / path if path else None
    scores={}
    for kind,mode,actor in [('initial','eval',None),('selected','eval',source),('hold','first_hold',source),('update','first_update',source)]:
        scores[kind]=evaluate(p,origin,seed,'blind/'+kind,p['test'],actor,worker,mode)
    write(OUT/'chains'/name/'blind.json',scores)


def run(p):
    workers=fleet.workers(OUT)
    pairs=[(origin,seed) for seed in p['seeds'] for origin in p['origins']]
    assert len(workers)==len(pairs)
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(workers)) as pool:
        futures=[pool.submit(chain,p,origin,seed,w) for (origin,seed),w in zip(pairs,workers)]
        chains=[f.result() for f in futures]
        immutable(OUT/'selected.json',[dict(origin=s['origin'],seed=s['seed'],best=s['best'],stop=s['reason']) for s in chains])
        confirm=[pool.submit(blind,p,s,w) for s,w in zip(chains,workers)]
        for f in confirm:f.result()
    write(OUT/'done.json',dict(chains=len(chains),blind_cases=sum(len(p['test'])*4 for _ in chains)))
    fleet.halt(OUT)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('action',choices=['register','run'])
    action=parser.parse_args().action
    plan=register()
    if action=='run':
        with (OUT/'dispatch.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);run(plan)
