"""Train in closed loop with signed antithetic perturbations and lock on independent development data."""
import fcntl
import time
import csv
import os
import sys
from train_pool import worker
from train_imitation import fit
from train_design import *

WEIGHTS=OUT/'weights'
SCORES=OUT/'scores'

def inspect_workers():
    for n in range(3):
        att=sorted(worker(n).glob('attempt*'))
        if att and (att[-1]/'end.json').exists():
            info=json.loads((att[-1]/'end.json').read_bytes())
            if info['exit']:raise RuntimeError(f'MATLAB worker {n} failed: {att[-1]}')
        if att:
            log=att[-1]/'console.log'
            if log.is_file() and '出错 train_worker' in log.read_text(errors='replace'):
                raise RuntimeError(f'MATLAB worker {n} error: {log}')

def wait(paths):
    while not all(p.is_file() for p in paths):
        inspect_workers()
        time.sleep(.7)

def evaluate(wave,params,scenes):
    scores={}
    done=[]
    for i,s in enumerate(scenes):
        for j,name in enumerate(params):
            trial=f'{wave}_{name}_{s["id"]}'
            f=SCORES/(trial+'.json')
            scores.setdefault(name,[]).append(f)
            idx=i*len(params)+j
            job=worker(idx%3)/f'job_{trial}.json'
            store(job,dict(mode='score',network=str(WEIGHTS/(name+'.json')),cases=[dict(score=str(f),scene=s)]))
            done.append(Path(str(job)+'.done'))
    wait(done)
    outcomes={}
    for name,files in scores.items():
        material=[json.loads(f.read_bytes()) for f in files]
        costs=np.array([r['cost'] for r in material],dtype=float)
        outcomes[name]=dict(cost=float(.6*costs.mean()+.4*costs.max()),per_case=[r['cost'] for r in material],
            safe_cases=sum(int(r['safe']) for r in material),cases=[r['scene'] for r in material])
    return outcomes

def fold(base,theta):
    params={k:np.array(v,copy=True) for k,v in base.items()}
    indices=[0,1,3,4,5,7,8,9,10,11,6]
    params['w1'][:,indices]*=np.exp(theta[:11])[None,:]
    for k in ('w3','b3'):
        params[k]*=np.exp(theta[-1])
    return serial(params)

def train():
    from train_rescue import register, rescue
    register()
    SCORES.mkdir(exist_ok=True)
    store(OUT/'protocol.json',protocol())
    wait([OUT/'preflight.json'])
    assert json.loads((OUT/'preflight.json').read_bytes())['safe']
    while not TEACH.is_file():time.sleep(1)
    if not (WEIGHTS/'bc.json').exists():fit()
    base=json.loads((WEIGHTS/'bc.json').read_bytes())
    rng=np.random.default_rng(SEED+1)
    theta=np.zeros(12)
    active=0
    eligible=[]
    history=[]
    for epoch,sigma in enumerate(STEPS,1):
        wave=f'rl{epoch:02d}'
        directions=rng.normal(size=(3,12))
        directions/=np.sqrt(np.mean(directions**2,axis=1))[:,None]
        options={wave+'_center':theta}
        for i,d in enumerate(directions):
            for label,sign in [('p',1),('m',-1)]:
                options[f'{wave}_{i}{label}']=np.clip(theta+sign*sigma*d,-.45,.45)
        for name,vector in options.items():
            store(WEIGHTS/(name+'.json'),fold(base,vector))
        sid=protocol()['round_training_groups'][epoch-1]
        results=evaluate(wave,options,[TRAIN[z] for z in sid])
        best=min(options,key=lambda k:results[k]['cost'])
        changed=not np.array_equal(theta,options[best])
        active+=int(changed)
        theta=options[best]
        key=f'r{epoch:02d}'
        store(WEIGHTS/(key+'.json'),fold(base,theta))
        if key in ARMS and active>0:eligible.append(key)
        history.append(dict(round=epoch,sigma=sigma,selected_trial=best,changed=changed,
              selected_theta=theta.tolist(),scores=results,active_updates=active))
        store(OUT/f'{wave}.json',history[-1])
        print(f'{wave} winner {best} cost={results[best]["cost"]:.4f}; accepted updates={active}',flush=True)
    dev=evaluate('development',ARMS,DEV)
    extra_trials=extra_dev=extra_updates=0
    rescue_invoked=not eligible or min(dev[k]['cost'] for k in eligible)>=dev['bc']['cost']
    store(OUT/'initial_development.json',dict(scores=dev,reward_improved=eligible,rescue_trigger=rescue_invoked))
    if rescue_invoked:
        fine,extra_trials,extra_updates=rescue(base)
        if not (eligible or fine):
            last=json.loads((OUT/'fine04.json').read_bytes())
            alt=min((k for k in last['costs'] if not k.endswith('_center')),key=last['costs'].get)
            fine=[alt]
        if fine:
            dev.update(evaluate('development',fine,DEV))
            extra_dev=len(fine)*len(DEV)
        eligible+=fine
    winner=min(eligible,key=lambda k:dev[k]['cost'])
    store(OUT/'development_selection.json',dict(eligible=eligible,scores=dev,winner=winner,bc_benchmark=dev['bc'],
          rescue=rescue_invoked,positive_updates=active+extra_updates,
          trajectory_counts=dict(train=84+extra_trials,development=24+extra_dev)))
    destination=OUT/'candidate.mat'
    network=OUT/'candidate_network.json'
    store(network,json.loads((WEIGHTS/(winner+'.json')).read_bytes()))
    job=worker(0)/'job_zzz_lock.json'
    store(job,dict(mode='lock',destination=str(destination),network=str(network)))
    wait([Path(str(job)+'.done'),destination])
    store(OUT/'candidate_lock.json',dict(checkpoint=winner,candidate_sha256=digest(destination),
          network_sha256=digest(network),development_only=True,seen_final_evaluation=False,
          teacher_archive_sha256=digest(TEACH),protocol_sha256=digest(OUT/'protocol.json'),
          architecture='strictly odd under sign flip except longitudinal speed',
          closed_loop_training_trials=84+extra_trials,development_trials=24+extra_dev,imitation_updates=600,
          preflight_trials=1,reward_updates=active+extra_updates,completed_unix=time.time()))
    for n in range(3):(worker(n)/'stop').touch()
    print('Candidate locked.',flush=True)

if __name__=='__main__':
    with (OUT/'coordinator.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if not (OUT/'candidate_lock.json').exists():train()
