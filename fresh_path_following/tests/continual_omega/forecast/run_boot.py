"""Evaluate shortening the initial identification excitation without transferring a fitted policy."""
import itertools
import shutil
import sys
from pathlib import Path
import run_forecast as forecast

base=forecast.base;pool=base.pool;fleet=base.fleet
OUT=forecast.PRIMARY/'early_probe';base.OUT=OUT


def register():
    p=pool.read(forecast.OUT/'protocol.json')
    conf=pool.read(forecast.OUT/'selection.json')['bounded']
    p['candidates']=[dict(conf,algorithm='boot',stride=k,probe_end=t) for k,t in [(10,4.),(10,2.),(5,2.),(5,1.)]]
    p['development_seeds']=[82019,59243]
    p['early_probe_design']='Same learned nonlinear planning policy and cost as the velocity forecast variant. On the two development roads and two independent random seeds, compare when the initial steering excitation stops and whether commits take five or ten valid transitions. Rank first by whole-route passes, then normalized excess. Freeze choices before applying to held-out roads.'
    pool.immutable(OUT/'protocol.json',p);return p


def prepare():
    run=OUT/'runtime';run.mkdir(exist_ok=True,parents=True);register()
    for f in (forecast.OUT/'runtime').iterdir():
        if f.suffix not in ('.m','.mexmaca64','.cpp'):continue
        if f.name=='continual_case.m':
            s=f.read_text().replace('learner=ForecastOmega(', 'p.learner.stride=job.stride; p.learner.probe_end=job.probe_end; learner=ForecastOmega(')
            base.put(run/f.name,s)
        else:shutil.copyfile(f,run/f.name)


def develop(p):
    jobs=[base.job(OUT/'runs/development'/str(i)/sc['id']/str(seed),'development',c,seed,sc)
          for i,c in enumerate(p['candidates']) for sc,seed in itertools.product(p['development'],p['development_seeds'])]
    pool.batch(jobs,fleet.workers(OUT));scores=[]
    for i,c in enumerate(p['candidates']):
        rows=[base.assess(OUT/'runs/development'/str(i)/sc['id']/str(seed))
              for sc,seed in itertools.product(p['development'],p['development_seeds'])]
        scores.append(dict(index=i,passes=sum(r['accepted'] for r in rows),excess=sum(r['excess'] for r in rows)/len(rows),
                        retained=sum(r['retained'] for r in rows)))
    best=min(scores,key=lambda s:(-s['passes'],s['excess'],-s['retained'],s['index']))
    pool.immutable(OUT/'selection.json',dict(bounded=p['candidates'][best['index']],scores=scores,
                   originating_model_sha256=base.hashfile(forecast.OUT/'selection.json')))
    print('Short-excitation comparison',scores,flush=True)


if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='prepare':prepare()
    elif mode=='serve':fleet.serve(3,study=OUT,code=OUT/'runtime',entry='continual_worker',prepare=prepare)
    elif mode=='stop':fleet.halt(OUT)
    elif mode=='development':develop(register())
    elif mode=='train':base.continuing(register(),('boot',))
    elif mode=='confirm':base.confirmation(register(),[('boot',['s00','s02','s06','s20','s60','online'])])
    else:raise SystemExit('unknown phase')
