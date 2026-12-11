"""Continuing random-start trials on the native harvester; independent tuning, validation and confirmation."""
import argparse
import itertools
from pathlib import Path
import shutil
import subprocess
import sys
import time

CODE=Path(__file__).resolve().parent
ROOT=CODE.parents[1]
OUT=ROOT/'results/continual_omega_20261208'
sys.path.insert(0,str(ROOT/'tests/fast_online_omega'))
import study_fast as original
pool=original.pool
fleet=original.fleet
write=original.write
hashfile=original.hashfile
BASE=dict(algorithm='previous',ru=1200.,weight=25.,preview=13,forgetting=.99)


def register():
    p=pool.read(original.OUT/'protocol.json')
    p.update(seeds=[43193,50753,69371],development=[pool.scene(784321,i,turns=2) for i in (1,2)],
             training=[pool.scene(873169,i,turns=4) for i in range(1,25)],
             validation=[pool.scene(912751,i,turns=2) for i in (1,2)],
             holdout=[pool.scene(969937,i,turns=2) for i in range(1,5)],
             schedules=[1,2,4,8,12,16,24],early_steps=[10,30,100,300],baseline=BASE,
             candidates=[dict(algorithm='bounded',ru=r,weight=w,preview=h,forgetting=.999)
                         for r,w,h in itertools.product([2.,20.,70.],[1.,8.],[13,20])],
             tuning='Two development roads, one development seed. Maximize passed whole routes, then minimize mean normalized gate excess, then maximize retained exits, then minimize RMS. Never select using holdout results.',
             stopping='Both methods must continue for at least four four-turn missions. Stop after two consecutive passing validation checkpoints, or after at least eight missions and three successive validation checkpoints with no material improvement in passing count or mean gate excess (0.03). Audit cap 24 four-turn missions per seed. An independent four-road confirmation is mandatory. Pick the earliest passing validation checkpoint and the best observed validation checkpoint if none passes.',
             short_budget_s=60,
             design='Fresh random coefficients and zero prior interactions per chain. Carry all identification statistics, policy matrices and their versions between missions. Reset physical state and controller history only when starting a different route. Separate frozen validation and untouched confirmation receive no learning/noise from training. A second confirmation adapts from zero on each road and freezes at prescribed time budgets. Initial route excitation is the same for paired cold starts.')
    for key in ('scenes','pilot','scene_stream','budgets','protocol'):p.pop(key,None)
    pool.immutable(OUT/'protocol.json',p)
    return p


def put(path,text):
    if path.exists() and path.read_text()==text:return
    path.write_text(text)


def prepare():
    run=OUT/'runtime';run.mkdir(parents=True,exist_ok=True)
    register()
    for suffix in ('runner','sfun'):
        name=f'fast_native_{suffix}.m'
        shutil.copyfile(original.OUT/'runtime'/name,run/name)
    for name in ('worker','case'):
        s=(original.CODE/f'fast_{name}.m').read_text().replace('fast_worker','continual_worker').replace('fast_case','continual_case')
        if name=='worker':
            s=s.replace("addpath(root,", "addpath(fullfile(root,'tests','continual_omega'),fullfile(root,'tests','fast_online_omega'),fullfile(root,'tests','fast_online_omega','course'),root,")
        else:
            s=s.replace('learner=FastBellman(', 'learner=ContinuingOmega(')
            s=s.replace('s.return_sum=-sum(loss(find(valid)));','de=diff(ticks(:,3))/policy.cfg.Ts; scored=loss(1:end-1)+job.weight*de.^2; s.return_sum=-sum(scored(valid));')
            insert="""diagnostics=learner.diagnostics(1:n,:); sequences=learner.sequences(1:n,:);
checkpoint=learner.checkpointAt(n);
s.start_version=learner.starting.version; s.end_version=checkpoint.version;
s.start_count=learner.starting.count; s.end_count=checkpoint.count;
s.start_exposure=learner.starting.exposure; s.end_exposure=checkpoint.exposure;
assert(s.end_version-s.start_version==s.updates);
if known && strcmp(job.phase,'train')
    save(fullfile(folder,'checkpoint.mat'),'checkpoint','-v7');
    for target=p.early_steps(:)'
        k=1+target-learner.starting.exposure;
        if k>=1 && k<=n
            checkpoint=learner.checkpointAt(k);
            save(fullfile(folder,sprintf('step%d.mat',target)),'checkpoint','-v7');
        end
    end
end
if strcmp(job.phase,'frozen'), assert(s.updates==0 && s.start_count==s.end_count); end
"""
            s=s.replace("save(fullfile(folder,'run.mat')",insert+"save(fullfile(folder,'run.mat')")
            s=s.replace("'features','matrices'","'features','diagnostics','sequences','matrices'")
            s=s.replace('r.meta.controller_summary.controller_classification="Online local model and quadratic Bellman policy";',
                        'r.meta.controller_summary.controller_classification="Continuing online "+string(job.algorithm);')
        put(run/f'continual_{name}.m',s)
    mex=run/'bounded_rollout.mexmaca64'; src=CODE/'bounded_rollout.cpp'
    if not mex.exists() or mex.stat().st_mtime<src.stat().st_mtime:
        matlab='/Applications/MATLAB_R2026b.app'
        subprocess.run(['c++','-std=c++17','-O3','-fPIC','-bundle','-DMATLAB_MEX_FILE',
                        '-I'+matlab+'/extern/include',str(src),'-L'+matlab+'/bin/maca64','-lmex','-lmx','-o',str(mex)],check=True)


def assess(folder):
    pool.OUT=OUT; row=pool.measure(folder); s=pool.read(folder/'result.json'); turns=row['turns']
    accepted=bool(row['complete'] and row['rms']<=15 and all(t['arc'] is not None and t['arc']<=15 and t['retained'] for t in turns)
                  and not any(s['violations']) and s['faults']==0 and s['fallback']==0)
    if row['complete']:
        excess=max(0.,row['rms']/15-1)+sum(max(0.,t['arc']/15-1)+int(not t['retained']) for t in turns)/len(turns)
    else: excess=8+4*(1-row['progress'])+(1-row['retained']/row['planned'])
    return dict(**row,accepted=accepted,excess=excess,raw=s)


def job(folder,phase,conf,seed,scene,parent=None,rule='online',budget=1e6):
    return dict(directory=str(folder),phase=phase,study_hash=hashfile(OUT/'protocol.json'),**conf,chain_seed=seed,
                scene=scene,parent=str(parent) if parent else '',parent_sha=hashfile(parent) if parent else '',
                rule=rule,budget=budget)


def development(p):
    jobs=[job(OUT/'runs/development'/str(i)/sc['id'],'development',c,82019,sc)
          for i,c in enumerate(p['candidates']) for sc in p['development']]
    pool.batch(jobs,fleet.workers(OUT))
    scores=[]
    for i,c in enumerate(p['candidates']):
        rows=[assess(OUT/'runs/development'/str(i)/sc['id']) for sc in p['development']]
        scores.append(dict(index=i,passes=sum(r['accepted'] for r in rows),excess=sum(r['excess'] for r in rows)/2,
                           retained=sum(r['retained'] for r in rows),rms=sum(r['rms'] or 500 for r in rows)/2))
    best=min(scores,key=lambda s:(-s['passes'],s['excess'],-s['retained'],s['rms'],s['index']))
    pool.immutable(OUT/'selection.json',dict(scores=scores,bounded=p['candidates'][best['index']],
                       code={f.name:hashfile(f) for f in [CODE/'ContinuingOmega.m',CODE/'bounded_rollout.cpp',*sorted((OUT/'runtime').glob('*.m'))]}))
    print('Development selection',best,p['candidates'][best['index']],flush=True)


def config(name):
    return BASE if name=='previous' else pool.read(OUT/'selection.json')['bounded']


def train_dir(name,seed,ep):
    return OUT/'runs/train'/name/str(seed)/f'route{ep:02d}'


def checkpoint(name,seed,label):
    if label.startswith('step'):
        for f in sorted((OUT/'runs/train'/name/str(seed)).glob('route*/'+label+'.mat')):
            return f
        replayed=OUT/'prefix'/name/str(seed)/(label+'.mat')
        if replayed.is_file():return replayed
        raise RuntimeError('Missing physical step checkpoint '+label)
    return train_dir(name,seed,int(label[5:]))/'checkpoint.mat'


def evaluation(p,name,label,stage,workers):
    scenes=p['validation' if stage in ('validation','refinement_validation') else 'holdout']
    jobs=[job(OUT/'runs'/stage/name/label/sc['id']/str(seed),'frozen',config(name),seed,sc,
              checkpoint(name,seed,label),'frozen',-1) for sc in scenes for seed in p['seeds']]
    pool.batch(jobs,workers)
    rows=[assess(Path(j['directory'])) for j in jobs]
    group_pass=all(sum(r['accepted'] for r in rows if r['case']==sc['id'])>=2 for sc in scenes)
    return dict(label=label,passes=sum(r['accepted'] for r in rows),n=len(rows),passed=group_pass,
                excess=sum(r['excess'] for r in rows)/len(rows))


def continuing(p,names=('previous','bounded')):
    workers=fleet.workers(OUT)
    progress={n:[] for n in names}; stale={n:0 for n in names}; best={n:(-1,1e10) for n in names}; stop={}
    for ep,sc in enumerate(p['training'],1):
        jobs=[job(train_dir(n,seed,ep),'train',config(n),seed,sc,train_dir(n,seed,ep-1)/'checkpoint.mat' if ep>1 else None)
              for n in names if n not in stop for seed in p['seeds']]
        pool.batch(jobs,workers)
        if ep not in p['schedules']:continue
        for n in names:
            if n in stop:continue
            labels=([f'step{s}' for s in p['early_steps']] if ep==1 else [])+[f'route{ep:02d}']
            for label in labels:
                check=evaluation(p,n,label,'validation',workers);progress[n].append(check)
                score=(check['passes'],check['excess'])
                if score[0]>best[n][0] or (score[0]==best[n][0] and score[1]<best[n][1]-.03):
                    stale[n]=0;best[n]=score
                elif label.startswith('route'): stale[n]+=1
                print(n,label,check['passes'],check['n'],round(check['excess'],3),flush=True)
            successive=progress[n][-2:]
            if ep>=4 and all(x['passed'] for x in successive):stop[n]='two_passing_validations'
            elif ep>=8 and stale[n]>=3:stop[n]='three_stalled_validation_checkpoints'
            elif ep==len(p['training']):stop[n]='audit_exposure_cap'
        write(OUT/'training_progress.json',dict(validation=progress,stop=stop,last_route=ep))
        if len(stop)==len(names):break
    chosen={}
    for n,arr in progress.items():
        winners=[row for row in arr if row['passed']]
        chosen[n]=(winners[0] if winners else min(arr,key=lambda s:(-s['passes'],s['excess'])))['label']
    pool.immutable(OUT/'checkpoints.json',dict(chosen=chosen,validation=progress,stop=stop))


def confirmation(p,arms_budgets=None):
    workers=fleet.workers(OUT); cp=pool.read(OUT/'checkpoints.json')
    for n,label in cp['chosen'].items():
        for l in dict.fromkeys([label,cp['validation'][n][-1]['label']]):
            evaluation(p,n,l,'confirmation',workers)
    jobs=[]
    # Start from the validation-selected checkpoint and adapt again on each new vehicle.
    # Test-time measurements are local to this one test; they never enter another route.
    for n,label in cp['chosen'].items():
        for sc,seed,budget in itertools.product(p['holdout'],p['seeds'],[20,1e6]):
            tag='s20' if budget==20 else 'online'
            jobs.append(job(OUT/'runs/transfer'/n/tag/sc['id']/str(seed),'transfer',config(n),seed,sc,
                            checkpoint(n,seed,label),budget=budget))
    if arms_budgets is None:
        arms_budgets=[('bounded',['s00','s02','s06','s20','s60','online']),('previous',['online'])]
    for sc,seed in itertools.product(p['holdout'],p['seeds']):
        for n,labels in arms_budgets:
            for label in labels:
                budget=float(label[1:]) if label.startswith('s') else 1e6
                jobs.append(job(OUT/'runs/cold'/n/label/sc['id']/str(seed),'cold',config(n),seed,sc,
                                rule='none' if label=='s00' else 'online',budget=budget))
    pool.batch(jobs,workers)


if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='serve':fleet.serve(6,study=OUT,code=OUT/'runtime',entry='continual_worker',prepare=prepare)
    elif mode=='stop':fleet.halt(OUT)
    elif mode=='prepare':prepare()
    elif mode=='development':development(register())
    elif mode=='train':continuing(register())
    elif mode=='confirm':confirmation(register())
    else:raise SystemExit('unknown stage')
