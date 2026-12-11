"""Re-score physical trajectories, count real interactions, and verify online policy application."""
import csv
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import h5py
import numpy as np

spec=importlib.util.spec_from_file_location('continual_driver',Path(__file__).with_name('study.py'))
driver=importlib.util.module_from_spec(spec);spec.loader.exec_module(driver)
ROOT=driver.OUT


def read(p):return json.loads(p.read_text())


def table(path,items):
    if not items:return
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(items[0]));w.writeheader();w.writerows(items)


def native_checks(folder,native,job):
    with h5py.File(folder/'run.mat') as f:
        ticks=f['ticks'][:].T
        predicted=f['diagnostics'][:].T;used=np.isfinite(predicted[:,0])
        seq=f['sequences'][:].T; step=np.deg2rad(3.2); limit=np.deg2rad(32)
        reconstructed=np.clip(ticks[:,5]+step*ticks[:,7],-limit,limit)
        cmd_err=float(np.max(abs(reconstructed-ticks[:,8])))
        assert cmd_err<1e-10 and np.allclose(ticks[1:,5],ticks[:-1,8],atol=1e-10,rtol=0)
        assert ticks[0,10]==native['start_version'] and ticks[-1,10]==native['end_version']
        if job['parent']:
            cp=Path(job['parent'])
            assert hashlib.sha256(cp.read_bytes()).hexdigest()==job['parent_sha']
        if job['phase']=='frozen':
            assert not native['updates'] and native['start_count']==native['end_count'] and np.all(ticks[:,6]==0)
        if used.any():
            assert np.max(abs(seq[used]))<=1+1e-9
            assert np.allclose(ticks[used,7],np.clip(seq[used,0]+ticks[used,6]/step,-1,1),atol=1e-10)
            assert np.max(predicted[used,1]-predicted[used,0])<1e-8
            assert np.allclose(ticks[used,11],-predicted[used,1],atol=1e-8)
            elapsed=predicted[used,4]
        else:elapsed=np.empty(0)
        speed_delta=0.
        if job['algorithm'] in ('forecast','boot') and not job['parent'] and 'futureSpeed' in f:
            # Recover every velocity forecast from observations available before that action.
            future=f['futureSpeed'][:].T; M=.01*np.eye(8); b=np.zeros(8); coef=np.zeros(8)
            lags=np.array([0,1,3,6,10,15,20,25]); hist=None
            for i,row in enumerate(ticks):
                vel=row[12]
                if i and row[9]>ticks[i-1,9]:
                    z=hist[lags]-2; M=.998*M+np.outer(z,z)
                    b=.998*b+z*(vel-ticks[i-1,12])
                if hist is None:hist=np.full(26,vel)
                else:hist=np.r_[vel,hist[:-1]]
                if i and row[10]!=ticks[i-1,10]:coef=np.linalg.solve(M,b)
                if not used[i]:continue
                h=hist.copy();fc=[]
                for _ in range(28):
                    nv=np.clip(h[0]+np.clip(coef@(h[lags]-2),-.13,.13),1.,3.)
                    fc.append(.5*(nv+h[0])); h=np.r_[nv,h[:-1]]
                speed_delta=max(speed_delta,float(np.max(abs(np.asarray(fc)-future[i]))))
            assert speed_delta<1e-7
        return ticks,cmd_err,elapsed,speed_delta


def collect():
    registered=read(ROOT/'protocol.json');runs=[];turns=[];schedules=[];traces={};verification=[];times={}
    arms=[('previous',ROOT),('bounded',ROOT),('forecast',ROOT/'forecast')]
    if (ROOT/'early_probe/checkpoints.json').is_file():arms.append(('boot',ROOT/'early_probe'))
    for name,path in arms:
        driver.OUT=path;driver.pool.OUT=path
        cp=read(path/'checkpoints.json')
        for f in sorted((path/'runs').rglob('result.json')):
            folder=f.parent; j=read(folder/'request.json')
            if j['algorithm']!=name or j['phase']=='development':continue
            stage=f.relative_to(path/'runs').parts[0]
            label=(folder.name if stage=='train' else f.relative_to(path/'runs').parts[2])
            r=driver.assess(folder);s=r['raw'];t,dc,elapsed,vel=native_checks(folder,s,j)
            times.setdefault((name,stage),[]).extend(elapsed)
            verification.append([dc,float(s['command_error']),vel])
            row=dict(algorithm=name,stage=stage,label=label,case=r['case'],seed=j['chain_seed'],
                     complete=r['complete'],accepted=r['accepted'],reason=r['reason'],rms_cm=r['rms'],
                     arc_cm=r['arc'],worst_arc_cm=max((v['arc'] for v in r['turns'] if v['arc'] is not None),default=None),
                     retained=r['retained'],planned=r['planned'],excess=r['excess'],updates=s['updates'],
                     start_version=s['start_version'],end_version=s['end_version'],pretraining_steps=s['start_exposure'],
                     drive_steps=s['steps'],new_fit_steps=s['end_count']-s['start_count'],
                     faults=s['faults'],fallbacks=s['fallback'],violations=sum(s['violations']),
                     source=str(folder.relative_to(ROOT)))
            runs.append(row)
            if stage=='cold':traces[(name,label,r['case'],j['chain_seed'])]=t
            for v in r['turns']:turns.append(dict(algorithm=name,stage=stage,label=label,case=r['case'],seed=j['chain_seed'],**v))
        train=[r for r in runs if r['algorithm']==name and r['stage']=='train']
        for seed in registered['seeds']:
            chain=sorted((r for r in train if r['seed']==seed),key=lambda r:r['label'])
            for prev,cur in zip(chain,chain[1:]):
                assert cur['start_version']==prev['end_version']
                assert cur['pretraining_steps']==prev['pretraining_steps']+prev['drive_steps']
            schedules.append(dict(algorithm=name,seed=seed,routes=len(chain),
                complete=sum(r['complete'] for r in chain),turns_planned=sum(r['planned'] for r in chain),
                physical_steps=sum(r['drive_steps'] for r in chain),minutes=sum(r['drive_steps'] for r in chain)/300,
                updates=sum(r['updates'] for r in chain),picked=cp['chosen'][name],stop=cp['stop'][name]))
    groups=[]
    for name,stage,label in dict.fromkeys((r['algorithm'],r['stage'],r['label']) for r in runs):
        sel=[r for r in runs if (r['algorithm'],r['stage'],r['label'])==(name,stage,label)]
        complete=[r for r in sel if r['complete']]
        per={c:sum(a['accepted'] for a in sel if a['case']==c) for c in sorted({r['case'] for r in sel})}
        def mean(key):return float(np.mean([s[key] for s in complete])) if complete else None
        groups.append(dict(algorithm=name,stage=stage,label=label,runs=len(sel),complete=len(complete),
            accepted=sum(r['accepted'] for r in sel),route_majorities=sum(i>=2 for i in per.values()),
            roads=len(per),passes_all_roads=all(i>=2 for i in per.values()),exits=sum(r['retained'] for r in sel),
            planned=sum(r['planned'] for r in sel),rms_cm=mean('rms_cm'),arc_cm=mean('arc_cm'),
            min_start_steps=min(r['pretraining_steps'] for r in sel),max_start_steps=max(r['pretraining_steps'] for r in sel),
            min_start_version=min(r['start_version'] for r in sel),max_start_version=max(r['start_version'] for r in sel),
            min_updates=min(r['updates'] for r in sel),max_updates=max(r['updates'] for r in sel),by_road=str(per)))
    prefix=0
    for key,t in traces.items():
        name,label,sc,seed=key
        if label=='online':continue
        full=traces[name,'online',sc,seed]; n=min(len(t),len(full))
        first_eligible=traces[name,'online',sc,seed]
        positive=np.flatnonzero(first_eligible[:,10]>0)
        first_t=first_eligible[positive[0],0] if len(positive) else np.inf
        cut=first_t-1e-6 if label=='s00' else float(label[1:])
        use=t[:n,0]<=cut+1e-8
        assert np.allclose(t[:n,:9][use],full[:n,:9][use],atol=2e-10,rtol=0)
        prefix+=1
    timing=[]
    for (n,s),x in times.items():
        if len(x):timing.append(dict(algorithm=n,stage=s,planned_ticks=len(x),median_ms=1000*np.median(x),
                                     p99_ms=1000*np.percentile(x,99),max_ms=1000*np.max(x)))
    table(ROOT/'scores/逐场成绩.csv',runs);table(ROOT/'scores/逐弯成绩.csv',turns)
    table(ROOT/'scores/里程与达标.csv',groups);table(ROOT/'scores/各随机种子训练记录.csv',schedules);table(ROOT/'scores/动作计算耗时.csv',timing)
    maxima=np.max(verification,axis=0)
    driver.write(ROOT/'verification.json',dict(runs=len(runs),training_rows=sum(r['stage']=='train' for r in runs),
        identical_cold_prefixes=prefix,max_replayed_command_error_rad=maxima[0],max_plant_input_difference_rad=maxima[1],
        max_causal_speed_forecast_replay_difference_mps=maxima[2],fallbacks=sum(r['fallbacks'] for r in runs),
        faults=sum(r['faults'] for r in runs),violations=sum(r['violations'] for r in runs),
        incomplete=sum(not r['complete'] for r in runs)))
    return groups


def replication():
    root=ROOT/'replication';driver.OUT=root;driver.pool.OUT=root
    first=read(ROOT/'protocol.json');rep=read(root/'protocol.json')
    assert set(first['seeds']).isdisjoint(rep['seeds'])
    def sig(g):return tuple(sorted(g['geometry'].items()))
    primary={sig(x) for k in ('development','training','validation','holdout') for x in first[k]}
    assert primary.isdisjoint({sig(x) for x in rep['training']+rep['holdout']})
    out=[];details=[];turns=[];checks=[]
    for phase in ('cold20','cold_online','six_plus_twenty'):
        cases=[]
        for f in sorted((root/'runs/repeat'/phase).glob('*/*/result.json')):
            folder=f.parent;s=read(f);job=read(folder/'request.json')
            r=driver.assess(folder);ticks,de,timing,vel=native_checks(folder,s,job)
            assert s['start_count']==(30 if phase=='six_plus_twenty' else 0)
            if phase!='cold_online': assert s['end_count']-s['start_count']<=100
            cases.append(r);checks.append([de,float(s['command_error']),vel])
            details.append(dict(rule=phase,case=r['case'],seed=job['chain_seed'],complete=r['complete'],accepted=r['accepted'],
                 reason=r['reason'],rms_cm=r['rms'],arc_cm=r['arc'],retained=r['retained'],planned=r['planned'],
                 pretraining_steps=s['start_exposure'],updates=s['updates'],source=str(folder.relative_to(ROOT))))
            turns.extend(dict(rule=phase,case=r['case'],seed=job['chain_seed'],**v) for v in r['turns'])
        assert len(cases)==12
        done=[r for r in cases if r['complete']]
        by=[sum(r['accepted'] for r in cases if r['case']==sc['id']) for sc in rep['holdout']]
        out.append(dict(rule=phase,n=len(cases),complete=len(done),accepted=sum(by),route_majorities=sum(v>=2 for v in by),
                   rms_cm=float(np.mean([r['rms'] for r in done])) if done else None,
                   arc_cm=float(np.mean([r['arc'] for r in done])) if done else None,
                   retained=sum(r['retained'] for r in cases),planned=sum(r['planned'] for r in cases),by_road=str(by)))
    table(root/'scores/独立复验.csv',out);table(root/'scores/逐场.csv',details);table(root/'scores/逐弯.csv',turns)
    vals=np.max(checks,axis=0)
    driver.write(root/'verification.json',dict(confirmation_runs=len(details),new_seeds=rep['seeds'],
                  disjoint_geometry=True,max_command_replay=vals[0],max_native_command_error=vals[1],
                  max_causal_forecast_error=vals[2]))


def memory():
    root=ROOT/'replication';driver.OUT=root;driver.pool.OUT=root
    p=read(root/'protocol.json');known=read(root/'memory/design.json'); rows=[]; summaries=[]; prefix=[]
    for budget in ('s20','online'):
        pairs={}
        for arm in ('as_trained','discount'):
            cases=[]
            for sc in p['holdout']:
                for seed in known['seeds']:
                    f=root/'memory/runs'/arm/budget/sc['id']/str(seed)
                    s=read(f/'result.json');j=read(f/'request.json');r=driver.assess(f)
                    ticks,dc,_,_=native_checks(f,s,j)
                    assert dc<1e-10 and s['command_error']<1e-10 and np.all(ticks[:,6]==0)
                    key=(sc['id'],seed)
                    if arm=='as_trained':pairs[key]=ticks
                    else:
                        prev=pairs[key];assert prev[0,10]==ticks[0,10]
                        n=min(len(prev),len(ticks));mask=prev[:n,10]==prev[0,10]
                        assert mask.any() and np.allclose(ticks[:n,:9][mask],prev[:n,:9][mask],rtol=0,atol=1e-10)
                        prefix.append(int(sum(mask)))
                    cases.append(r)
                    rows.append(dict(arm=arm,budget=budget,case=sc['id'],seed=seed,complete=r['complete'],accepted=r['accepted'],
                             reason=r['reason'],rms_cm=r['rms'],arc_cm=r['arc'],retained=r['retained'],planned=r['planned'],
                             start_version=s['start_version'],updates=s['updates'],source=str(f.relative_to(ROOT))))
            by=[sum(r['accepted'] for r in cases if r['case']==sc['id']) for sc in p['holdout']]
            complete=[r for r in cases if r['complete']]
            summaries.append(dict(arm=arm,budget=budget,complete=len(complete),accepted=sum(by),by_road=str(by),routes=sum(v>=2 for v in by),
                   rms_cm=float(np.mean([r['rms'] for r in complete])) if complete else None,
                   arc_cm=float(np.mean([r['arc'] for r in complete])) if complete else None,retained=sum(r['retained'] for r in cases)))
    table(root/'memory/scores/末代继续学习.csv',summaries);table(root/'memory/scores/逐场.csv',rows)
    driver.write(root/'memory/verification.json',dict(runs=len(rows),identical_prefix_pairs=len(prefix),
                 min_common_ticks=min(prefix),max_common_ticks=max(prefix),no_new_probe=True))


if __name__=='__main__':
    if sys.argv[1:]==['replication']:replication()
    elif sys.argv[1:]==['memory']:memory()
    else:
        for r in collect():
            if r['stage'] in ('confirmation','cold','transfer'):
                print(r['algorithm'],r['stage'],r['label'],r['accepted'],r['runs'],r['by_road'],flush=True)
