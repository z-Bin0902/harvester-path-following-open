"""Deterministic new route families. No controller results used in selection."""
from pathlib import Path
import json,math,numpy as np
root=Path(__file__).resolve().parent
seeds=[3200051,3200069,3200101]
def routes(base):
    for i,v in enumerate([-.95,-.37,.37,.95]):
        for r in range(base+i*150000,base+(i+1)*150000):
            if abs(math.sin(.0097*r)-v)>.01: continue
            a,b,c,_=np.random.RandomState(r).rand(4)
            if 1/((5.2+.6*b)*(1.9+1.15*c))>.09: yield r;break
def design(modes):
    for base,scenes in [(23000000,{'long':'ABABABABABA','mirror':'ABABABABABA'}),
                        (22000000,{'hard':'AHA','soft':'ABA','wave':'AHA','mixed':'mix'})]:
        for r in routes(base):
            for scene,p in scenes.items():
                for seed in seeds:
                    for mode in modes:
                        yield dict(cohort=scene,scene='r'+str(r),route=r,seed=seed,mode=mode,
                           pattern=p,anti=False,mirror=scene=='mirror',budget=300 if mode in ('freeze','rlhold') else 100000)
if __name__=='__main__':
    for batch,arms in [('bare',['fixed','mhe']),('solo',['rl','rlhold','rlmodel']),
                       ('main',['joint','freeze','novalue','cruise','nomemory','nomargin'])]:
        jobs=list(design(arms))
        np.random.RandomState(488).shuffle(jobs)
        (root/(batch+'.json')).write_text(json.dumps(jobs,indent=1)+'\n')
        print(batch,len(jobs),sorted(set(j['route'] for j in jobs)))
