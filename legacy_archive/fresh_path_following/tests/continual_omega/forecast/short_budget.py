"""Compare six, ten and twenty seconds of same-road learning with paired random starts."""
import itertools
import sys
from statistics import mean

import h5py
import numpy as np
import run_boot as boot

root=boot.forecast.PRIMARY
out=boot.OUT/'short_budgets'
sys.path.insert(0,str(boot.forecast.HERE.parent))
from audit import native_checks, table


def cases():
    for block,protocol,stage in [('first',boot.OUT/'protocol.json','cold'),
                                  ('second',root/'replication/protocol.json','replica_cold')]:
        p=boot.pool.read(protocol)
        for scene,seed in itertools.product(p['holdout'],p['seeds']):
            base=boot.OUT/'runs'/stage/'boot'
            for sec in (6,10,20):
                if sec==20 or (sec==6 and block=='first'):
                    folder=base/f's{sec:02d}'/scene['id']/str(seed)
                    new=False
                else:
                    folder=out/'runs'/block/f's{sec:02d}'/scene['id']/str(seed)
                    new=True
                yield block,sec,scene,seed,folder,base/'online'/scene['id']/str(seed),new


def run():
    boot.pool.immutable(out/'design.json',dict(
        experiment='After the 20 s and full-drive comparison, score the development-selected short-excitation controller for 6 s and 10 s on every road and seed of both blocks. Do not retune the controller or change a road. Test ten seconds as an intermediate budget; reuse existing identical six- and twenty-second attempts.',
        selection='Development-selected 2 s initial excitation and model commit every 5 measured transitions.',
        timing='Added after observing the two original 20 s block outcomes.',
        population='Two blocks, four roads per block, three fresh paired seeds per road.'))
    jobs=[]
    for _,sec,scene,seed,folder,live,new in cases():
        if not new:continue
        job=boot.pool.read(live/'request.json')
        jobs.append(dict(job,directory=str(folder),phase='short_budget',budget=sec,
                         study_hash=boot.base.hashfile(out/'design.json')))
    boot.pool.batch(jobs,boot.fleet.workers(boot.OUT))


def score():
    details=[];checks=0
    boot.base.OUT=root
    for block,sec,scene,seed,folder,live,new in cases():
        r=boot.base.assess(folder);s=r['raw'];j=boot.pool.read(folder/'request.json')
        t,_,_,_=native_checks(folder,s,j)
        with h5py.File(live/'run.mat') as fp:ref=fp['ticks'][:].T
        same=t[:,0]<=sec+1.e-8
        assert np.array_equal(t[same],ref[ref[:,0]<=sec+1.e-8],equal_nan=True)
        assert t[-1,10]==s['updates']==sec
        checks+=1
        details.append(dict(block=block,seconds=sec,road=scene['id'],seed=seed,new_run=new,steps=s['end_count'],
                updates=s['updates'],complete=r['complete'],accepted=r['accepted'],rms_cm=r['rms'],arc_cm=r['arc'],
                exits=r['retained'],planned=r['planned'],source=str(folder.relative_to(root))))
    summary=[]
    for block in ['first','second','both']:
        for sec in (6,10,20):
            rr=[r for r in details if (block=='both' or r['block']==block) and r['seconds']==sec]
            ok=[r for r in rr if r['complete']];roads=sorted({r['road'] for r in rr})
            summary.append(dict(block=block,seconds=sec,complete=len(ok),runs=len(rr),accepted=sum(r['accepted'] for r in rr),
                   road_majorities=sum(sum(v['accepted'] for v in rr if v['road']==c)>=2 for c in roads),roads=len(roads),
                   rms_cm=mean(v['rms_cm'] for v in ok),arc_cm=mean(v['arc_cm'] for v in ok),
                   exits=sum(v['exits'] for v in rr),planned=sum(v['planned'] for v in rr)))
    table(out/'6秒10秒20秒.csv',summary);table(out/'逐场.csv',details)
    boot.base.write(out/'verification.json',dict(identical_prefixes=checks,
        new_native_runs=sum(v['new_run'] for v in details),zero_prior_exposure=True))


if __name__=='__main__':
    if sys.argv[1]=='run':run()
    elif sys.argv[1]=='score':score()
