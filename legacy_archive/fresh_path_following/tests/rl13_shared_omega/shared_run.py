"""Train one actor and freeze it on development data before dispatching blind tests."""
import fcntl
from pathlib import Path
import time
import numpy as np
from shared_plan import (ARMS, CODE, OUT, ROOT, PPO_ROUNDS, SEARCH_ROUNDS, SPEEDS, START, SW, WAVES,
                         digest, dispatch, fleet, immutable, job, read, register, save)
from shared_learning import METRICS, basis_and_scale, compute, learn, normalized_episode, readout, training_score


def evaluation(p,name,actor):
    target=OUT/'development'/(name+'.json')
    if target.exists():
        r=read(target);assert r['sha256']==digest(actor) and r['name']==name;return r
    for file in sorted((OUT/'development').glob('*.json')):
        prior=read(file)
        if prior['sha256']==digest(actor):
            result=dict(prior,name=name,actor=str(actor),reuses_identical=prior['name'])
            immutable(target,result);return result
    batch=p['development']
    dirs=[OUT/'dev'/name/c['case_id'] for c in batch]
    dispatch([job('dev',c,actor,f) for c,f in zip(batch,dirs)])
    runs=[compute(f) for f in dirs]
    means={}
    for v in SPEEDS:
        for w in WAVES:
            group=[r for r in runs if r['speed']==v and r['wave']==w]
            assert len(group)==3
            means[f'{v}/{w}']={k:float(np.mean([r[k] for r in group])) if all(r['safe'] for r in group) else None for k in METRICS}
    r=dict(name=name,actor=str(actor),sha256=digest(actor),safe=sum(q['safe'] for q in runs),total=len(runs),means=means)
    immutable(target,r);return r


def criteria(r,base):
    violations=[];excess=0.;deltas={}
    def compare(key,phase,allow,label):
        nonlocal excess
        x=r['means'][key][phase];b=base['means'][key][phase]
        if b is None or x is None:
            violations.append(label);excess+=100.;return
        delta=x-b;deltas[label]=delta
        if delta>allow+1e-9:
            violations.append(label);excess+=(delta-allow)/max(allow,.1)
    for v in SPEEDS:
        for w in WAVES:
            key=f'{v}/{w}';ref=base['means'][key]
            protected=(('exit',.75,.03),) if v==2 else (('turns_exit',.25,.05),('exit',.25,.05),('straight',.15,.05))
            for ph,cm,pct in protected:
                b=ref[ph]
                compare(key,ph,max(cm,(b or 0)*pct),key+'/'+ph)
    baseline_high={};high={};gains={}
    for k in (*SW,'switch','exit','turns'):
        baseline_high[k]=float(np.mean([base['means'][f'2.0/{w}'][k] for w in WAVES]))
        entries=[r['means'][f'2.0/{w}'][k] for w in WAVES]
        high[k]=float(np.mean(entries)) if all(v is not None for v in entries) else None
        gains[k]=baseline_high[k]-high[k] if high[k] is not None else -1000.
    eligible=not violations and r['safe']==r['total'] and min(gains[k] for k in (*SW,'switch'))>1e-6
    # Rank only development measurements. Zero ranks the unchanged starting actor.
    rank=[r['total']-r['safe'],len(violations),round(excess,8),sum(gains[k]<-1e-6 for k in (*SW,'switch')),
          -gains['switch']]
    return dict(eligible=eligible,protection_violations=violations,excess=excess,
        protected_deltas_cm=deltas,high_cm=high,high_gains_cm=gains,rank=rank)


def pick(records,base):
    def rank(r):
        c=criteria(r,base)
        return (not c['eligible'],*(-np.array([c['high_gains_cm']['switch']]) if c['eligible'] else c['rank']))
    return min(records,key=rank)


def policy_file(path,weights):
    immutable(path,weights)
    return path


def search(p,info):
    dirs=np.asarray(info['directions']);coeff=np.zeros(len(dirs))
    current=START;records=[]
    for i in range(1,SEARCH_ROUNDS+1):
        out=OUT/'search'/f'u{i:02}';done=out/'update.json'
        if done.exists():
            record=read(done);assert record['input_hash']==digest(current)
            current=Path(record['network']);coeff=np.array(record['coeff'])
            assert digest(current)==record['output_hash']
        else:
            rng=np.random.default_rng(30120000+i)
            unit=np.eye(len(dirs))[(i-1)%len(dirs)]
            random=rng.normal(size=len(dirs));random/=np.linalg.norm(random)
            amplitude=(.13,.09,.055)[(i-1)//4]
            steps=[np.zeros(len(dirs)),amplitude*unit,-amplitude*unit,amplitude*random,-amplitude*random]
            nets=[current]+[policy_file(out/f'proposal{h}.json',readout(dirs,coeff+s)) for h,s in enumerate(steps[1:],1)]
            panel=p['bank'][(i-1)%4];refs=[compute(OUT/'bank'/c['case_id']) for c in panel]
            folders=[[out/f'policy{h}'/c['case_id'] for c in panel] for h in range(5)]
            # Reuse only the identical immutable training trajectory when the center is the starting actor.
            if digest(current)==digest(START):
                folders[0]=[OUT/'bank'/c['case_id'] for c in panel]
            tasks=[job('search',c,net,f) for h,net in enumerate(nets) for c,f in zip(panel,folders[h])
                   if f.parent!=OUT/'bank']
            dispatch(tasks)
            scores=[training_score(fs,refs) for fs in folders]
            win=int(np.argmin(scores));before=current;current=nets[win];coeff=coeff+steps[win]
            record=dict(round=i,input_hash=digest(before),output_hash=digest(current),network=str(current),
                        coeff=coeff.tolist(),scores=scores,winner=win,rollouts=len(tasks),baseline_cost=scores[0])
            immutable(done,record)
        print('Search',i,'selected',record['winner'],'score',round(min(record['scores']),4),flush=True)
        if i%4==0:records.append(evaluation(p,f'search{i:02}',current))
    return records


def ppo(p,info,source):
    current=Path(source['actor']);records=[]
    for i,panel in enumerate(p['ppo'],1):
        out=OUT/'ppo'/f'u{i:02}';done=out/'update.json'
        old=digest(current);actor=out/'actor.json'
        if done.exists():
            record=read(done);assert record['input_hash']==old and digest(actor)==record['output_hash']
        else:
            sigma=(.15,.11,.075)[min((i-1)//7,2)]
            folders=[out/c['case_id'] for c in panel]
            dispatch([job('train',c,current,f,sigma=sigma,seed=30121000+10*i+j) for j,(c,f) in enumerate(zip(panel,folders))])
            if any(read(f/'result.json').get('native_trajectory') is False for f in folders):
                weights=read(current);details=dict(update_applied=False,reason='An entire native exploration trajectory was unavailable; no partial-batch update.')
            else:
                weights,details=learn.fit(read(current),folders,30130000+i,sigma,episode_loader=lambda f:normalized_episode(f,info['scales']))
                details['update_applied']=True
            policy_file(actor,weights)
            assert details.get('sigma',sigma)==sigma
            details['sigma']=sigma
            record=dict(round=i,input_hash=old,output_hash=digest(actor),network=str(actor),**details)
            immutable(done,record)
        current=actor
        print('PPO',i,'ticks',record.get('ticks',0),'KL',round(record.get('kl',0),4),flush=True)
        if i%5==0:records.append(evaluation(p,f'ppo{i:02}',current))
    return records


def freeze(p):
    lock=OUT/'lock.json'
    if lock.exists():
        record=read(lock);assert digest(ROOT / record['selected']['actor'])==record['selected']['sha256']
        return record
    assert not (OUT/'test').exists()
    info=basis_and_scale(p);base=evaluation(p,'before',START)
    assert base['safe']==36
    first=search(p,info)
    parent=pick([base,*first],base)
    save(OUT/'ppo_parent.json',dict(name=parent['name'],sha256=parent['sha256']))
    candidates=[*first,*ppo(p,info,parent)]
    raw=[r for r in candidates if r['sha256']!=digest(START)]
    assert raw,'Training produced no changed weights'
    endpoint=pick(raw,base)
    u=learn.unpack(read(START));v=learn.unpack(read(endpoint['actor']))
    for fraction in (.5,.25):
        name=f'step{int(100*fraction):02}'
        net=policy_file(OUT/'interpolation'/(name+'.json'),learn.pack([a+(b-a)*fraction for a,b in zip(u,v)]))
        candidates.append(evaluation(p,name,net))
    selected=pick([r for r in candidates if r['sha256']!=digest(START)],base)
    record=dict(protocol_sha256=digest(OUT/'protocol.json'),ppo_parent=parent['name'],interpolation_parent=endpoint['name'],
        selected=dict(name=selected['name'],actor=(ROOT / selected['actor']).relative_to(ROOT).as_posix(),sha256=selected['sha256'],**criteria(selected,base)),
        candidates=[dict(name=r['name'],sha256=r['sha256'],safe=r['safe'],**criteria(r,base)) for r in [base,*candidates]],
        no_test_trajectories_at_freeze=not (OUT/'test').exists())
    immutable(lock,record)
    print('FROZEN',record['selected']['name'],record['selected']['sha256'],'eligible',record['selected']['eligible'],flush=True)
    return record


def blind(p,record):
    actor=ROOT / record['selected']['actor']
    assert record['no_test_trajectories_at_freeze'] and record['protocol_sha256']==digest(OUT/'protocol.json')
    exp=job('export',p['development'][0],actor,OUT/'export');exp['destination']=str(OUT/'candidate.mat')
    dispatch([exp])
    immutable(OUT/'export_lock.json',dict(network_sha256=digest(actor),mat_sha256=digest(OUT/'candidate.mat'),lock_sha256=digest(OUT/'lock.json')))
    jobs=[]
    for c in sorted(p['test'],key=lambda x:(x['source_id'][:3],-x['speed_mps'],WAVES.index(x['wave']))):
        for a in ('mhe','fixed','trained','before'):
            f=OUT/'test'/c['level']/c['case_id']/a
            jobs.append(job('test',c,actor if a=='trained' else START,f,arm=a,native=True))
    dispatch(jobs)
    expected=len(list((OUT/'test').glob('*/*/trained/trace.csv')))
    verify=job('verify',p['development'][0],actor,OUT/'verification');verify['expected']=expected
    dispatch([verify]);assert read(OUT/'verification/result.json')['traces']==expected
    immutable(OUT/'done.json',dict(jobs=len(jobs),conditions=len(p['test']),selected=record['selected']['name'],
        actor_sha256=digest(actor),mat_sha256=digest(OUT/'candidate.mat'),protocol_sha256=record['protocol_sha256']))
    print('Completed',len(jobs),'independent native test runs',flush=True)


if __name__=='__main__':
    p=register()
    with (OUT/'coordinator.lock').open('a') as guard:
        fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
        while not (OUT/'warm_done.json').exists():time.sleep(1)
        chosen=freeze(p);blind(p,chosen);fleet.halt(OUT)
