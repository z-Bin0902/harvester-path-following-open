"""Matched dense-preview training, episodic policy search, and independent checkpoint lock."""
import fcntl
import json
import os
import time
import numpy as np
from training_data import ROOT, CODE, OUT, COMMON, PREV, datasets, original, fit, recovery
import train_design as spec
import train_loop as old_loop
import train_pool as pool
from train_design import ARMS, DEV, STEPS, TRAIN, SEED, digest, store, serial

OLD=PREV/'training'
WEIGHTS=OUT/'weights'
SCORES=OUT/'scores'
pool.OUT=OUT
old_loop.OUT=OUT
old_loop.WEIGHTS=WEIGHTS
old_loop.SCORES=SCORES

def read(path):
    return json.loads(path.read_bytes())

def register():
    protocol=spec.protocol()
    protocol.update(
        preview_times_s=(np.arange(1,14)/5).tolist(), legacy_input_columns_zero_based=COMMON,
        sparse_training_source_sha256=digest(OLD/'candidate.mat'),
        dense_initialization='Apply the same odd projection to the frozen M-s04 weights; common W1 columns copied, other columns initialized to zero.',
        batch_matching='Use the sparse-equivalent columns for all stratification, with the same random seed, source order, mini-batch draws and identical teacher labels.',
        parameters='Preserve the original 12 search coordinates. Share three preview gains across the dense horizon by piecewise linear interpolation in log gain; constant left endpoint on [0.2,0.4].',
        selection='Minimum six-scene development cost among BC, R02, R04, R06; ties first in that order. Fixed 84 training and 24 development episodes, no rescue. This rule reproduces the archived three-point lock.',
        reward_scoring_source_sha256=digest(ROOT/'tests/symmetric_rl_90/train_worker.m'),
        dense_worker_sha256=digest(CODE/'train_worker.m'),dense_runner_source_sha256=digest(CODE/'runtime_build.py'))
    store(OUT/'protocol.json',protocol)

def weights(base,theta):
    p={k:np.array(v,dtype=np.float32,copy=True) for k,v in base.items()}
    for col,coord in zip([0,1,3,4,5,7,8,6],[0,1,2,3,4,5,6,10]):
        p['w1'][:,col]*=np.exp(theta[coord])
    preview_log_gain=np.interp(np.arange(1,14)/5,[.4,1.2,2.6],theta[7:10])
    p['w1'][:,9:]*=np.exp(preview_log_gain)
    for k in ('w3','b3'): p[k]*=np.exp(theta[-1])
    return serial(p)

def aggregate(source,wave,names,scenes):
    scores={}
    for name in names:
        items=[read(source/'scores'/f'{wave}_{name}_{s["id"]}.json') for s in scenes]
        costs=np.array([r['cost'] for r in items])
        scores[name]=dict(cost=float(.6*np.mean(costs)+.4*np.max(costs)),per_case=costs.tolist(),
                         safe_cases=sum(int(r['safe']) for r in items),cases=[r['scene'] for r in items])
    return scores

def options_for(theta,rng,wave,sigma):
    directions=rng.normal(size=(3,12))
    directions/=np.sqrt(np.mean(directions**2,axis=1))[:,None]
    options={wave+'_center':theta}
    for i,d in enumerate(directions):
        for name,sign in [('p',1),('m',-1)]:
            options[f'{wave}_{i}{name}']=np.clip(theta+sign*sigma*d,-.45,.45)
    return options

def verify_sparse():
    lock=read(OLD/'candidate_lock.json')
    assert digest(OLD/'candidate.mat')==lock['candidate_sha256']
    assert digest(OLD/'candidate_network.json')==lock['network_sha256']
    groups=spec.protocol()['round_training_groups']
    theta=np.zeros(12)
    rng=np.random.default_rng(SEED+1)
    bc=read(OLD/'weights/bc.json')
    for epoch,sigma in enumerate(STEPS,1):
        wave=f'rl{epoch:02d}'
        options=options_for(theta,rng,wave,sigma)
        report=read(OLD/(wave+'.json'))
        scores=aggregate(OLD,wave,options,[TRAIN[i] for i in groups[epoch-1]])
        assert scores==report['scores']
        best=min(options,key=lambda k:scores[k]['cost'])
        assert best==report['selected_trial']
        theta=options[best]
        assert np.array_equal(theta,report['selected_theta'])
        assert old_loop.fold(bc,theta)==read(OLD/'weights'/f'r{epoch:02d}.json')
    scores=aggregate(OLD,'development',ARMS,DEV)
    assert scores==read(OLD/'development_selection.json')['scores']
    winner=min(ARMS,key=lambda k:scores[k]['cost'])
    assert winner==lock['checkpoint'] and bc!=read(OLD/'candidate_network.json')
    assert read(OLD/'weights'/(winner+'.json'))==read(OLD/'candidate_network.json')
    store(OUT/'matched_three_audit.json',dict(
        candidate_sha256=lock['candidate_sha256'],network_sha256=lock['network_sha256'],
        closed_loop_train_reaggregated=84,development_reaggregated=24,all_round_winners_reproduced=True,
        all_round_networks_reproduced=True,development_winner=winner,
        development_cost={k:v['cost'] for k,v in scores.items()},
        source_teacher_sha256=digest(PREV/'teacher/new_labels.npz')))

def train():
    OUT.mkdir(parents=True,exist_ok=True)
    SCORES.mkdir(exist_ok=True)
    register();verify_sparse();recovery()
    while not (OUT/'historical_dense.npz').is_file(): time.sleep(.5)
    if not (WEIGHTS/'bc.json').is_file():fit()
    base=read(WEIGHTS/'bc.json')
    theta=np.zeros(12);updates=0
    rng=np.random.default_rng(SEED+1)
    for epoch,sigma in enumerate(STEPS,1):
        wave=f'rl{epoch:02d}'
        options=options_for(theta,rng,wave,sigma)
        for name,vector in options.items():store(WEIGHTS/(name+'.json'),weights(base,vector))
        scenes=[TRAIN[i] for i in spec.protocol()['round_training_groups'][epoch-1]]
        scores=old_loop.evaluate(wave,options,scenes)
        best=min(options,key=lambda k:scores[k]['cost'])
        changed=not np.array_equal(options[best],theta)
        theta=options[best];updates+=int(changed)
        store(WEIGHTS/f'r{epoch:02d}.json',weights(base,theta))
        store(OUT/(wave+'.json'),dict(round=epoch,sigma=sigma,selected_trial=best,changed=changed,
              selected_theta=theta.tolist(),scores=scores,active_updates=updates))
        print(f'{wave}: selected {best}, cost {scores[best]["cost"]:.5f}, accepted updates {updates}',flush=True)
    scores=old_loop.evaluate('development',ARMS,DEV)
    winner=min(ARMS,key=lambda k:scores[k]['cost'])
    store(OUT/'development_selection.json',dict(scores=scores,winner=winner,trajectory_counts=dict(train=84,development=24)))
    network=OUT/'candidate_network.json'; destination=OUT/'candidate.mat'
    store(network,read(WEIGHTS/(winner+'.json')))
    job=pool.worker(0)/'job_zzz_lock.json'
    store(job,dict(mode='lock',destination=str(destination),network=str(network)))
    old_loop.wait([destination,job.with_suffix('.json.done')])
    store(OUT/'candidate_lock.json',dict(checkpoint=winner,candidate_sha256=digest(destination),network_sha256=digest(network),
          development_only=True,seen_final_evaluation=False,
          historical_dense_sha256=digest(OUT/'historical_dense.npz'),recovery_dense_sha256=digest(OUT/'recovery_dense.npz'),
          protocol_sha256=digest(OUT/'protocol.json'),architecture='odd projected 22-input policy, 13 preview points',
          closed_loop_training_trials=84,development_trials=24,imitation_updates=600,reward_updates=updates,
          selected_development_cost=scores[winner]['cost'],completed_unix=time.time()))
    for n in range(3):(pool.worker(n)/'stop').touch()
    print(f'Locked {winner}, development cost {scores[winner]["cost"]:.6f}.',flush=True)

if __name__=='__main__':
    with (OUT/'coordinator.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if not (OUT/'candidate_lock.json').exists():train()
