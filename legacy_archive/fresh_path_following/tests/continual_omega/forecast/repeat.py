"""Second independent block with new random seeds, a new calibration route and four new roads."""
import itertools
import shutil
import sys
import time
from pathlib import Path
import run_forecast as forecast

base=forecast.base;pool=base.pool;fleet=base.fleet
OUT=forecast.PRIMARY/'replication';base.OUT=OUT


def register():
    p=pool.read(forecast.OUT/'protocol.json')
    p['seeds']=[45019,57269,70709];p['training']=[pool.scene(1041749,1,turns=4)]
    p['holdout']=[pool.scene(1159217,i,turns=2) for i in range(1,5)]
    p['fixed_policy']=pool.read(forecast.OUT/'selection.json')['bounded']
    p['design']='Repeat the velocity-forecast policy chosen on the original development cases, with no further tuning. Use three new seeds, one new calibration road and four new joint-mismatch holdout roads. Compare learning for 20 s on the new road, learning continually from zero, and learning for 6 s on the separate calibration road plus 20 s on the new road. Charge only causal policy exposure, and log all trips.'
    pool.immutable(OUT/'protocol.json',p);return p


def prepare():
    runtime=OUT/'runtime';runtime.mkdir(parents=True,exist_ok=True);register()
    for f in (forecast.OUT/'runtime').iterdir():
        if f.suffix in ('.m','.mexmaca64'):shutil.copyfile(f,runtime/f.name)


def run():
    p=register();workers=fleet.workers(OUT);cfg=p['fixed_policy']
    def calibration(seed):return OUT/'runs/calibration'/str(seed)
    jobs=[base.job(calibration(seed),'train',cfg,seed,p['training'][0],budget=6) for seed in p['seeds']]
    pool.batch(jobs,workers)
    tasks=[]
    for sc,seed in itertools.product(p['holdout'],p['seeds']):
        for phase,budget,parent in [('cold20',20,None),('cold_online',1e6,None),('six_plus_twenty',20,calibration(seed)/'step30.mat')]:
            folder=OUT/'runs/repeat'/phase/sc['id']/str(seed)
            tasks.append(base.job(folder,'replication',cfg,seed,sc,parent,budget=budget))
    pool.batch(tasks,workers)


if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='prepare':prepare()
    elif mode in ('serve','serve_after_first'):
        if mode=='serve_after_first':
            old=forecast.PRIMARY
            while len(list((old/'runs/transfer_late').rglob('ack*.json')))<24:time.sleep(2)
            assert len(list((old/'runs/transfer_late').rglob('result.json')))==24
            fleet.halt(old)
        fleet.serve(5,study=OUT,code=OUT/'runtime',entry='continual_worker',prepare=prepare)
    elif mode=='stop':fleet.halt(OUT)
    elif mode=='run':run()
    else:raise SystemExit('unknown phase')
