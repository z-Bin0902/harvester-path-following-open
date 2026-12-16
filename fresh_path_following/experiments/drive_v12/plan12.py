"""Prespecify independent vehicles, routes, commands and the exogenous wave phase."""
from pathlib import Path
import numpy as np, math, json
H=Path(__file__).resolve().parent
def choose(start):
    for i,v in enumerate([-.88,-.24,.24,.88]):
        r=start+150000*i
        while True:
            if abs(math.sin(.0097*r)-v)<.009:
                a,b,c,_=np.random.RandomState(r).rand(4)
                if 1/((5.2+.6*b)*(1.9+1.15*c))>.09:break
            r+=1
        yield r
def design():
    for base,cases in [(26000000,[('long','ABABABABABA'),('mirror','ABABABABABA')]),
                       (25000000,[('hard','AHA'),('wave','AHA'),('soft','ABA'),('mixed','mix')])]:
        for i,r in enumerate(choose(base)):
            for co,p in cases:
                for j,seed in enumerate([4511083,4511111,4511129]):
                    yield dict(route=r,cohort=co,pattern=p,seed=seed,rollPhase=2*math.pi*(.125+j/3+i/4),
                        gradePhase=2*math.pi*(.25-j/3+i/8),mirror=co=='mirror',anti=False,scene='r'+str(r))
def cases():
    for co in ('wave','hard','soft','long','mirror'):
        for i in (0,1):
            r=([23002093,23150583] if co in ('long','mirror') else [22000024,22152802])[i]
            yield dict(route=r,cohort=co,pattern='ABABABABABA' if co in ('long','mirror') else 'ABA' if co=='soft' else 'AHA',
                  seed=3200101,rollPhase=0,gradePhase=0,mirror=co=='mirror',anti=False,scene='r'+str(r))
def issue(group,design,arms):
    data=[dict(x,mode=m,budget=300 if m in ('rlhold','freeze') else 100000,group=group) for x in design for m in arms]
    np.random.RandomState(555).shuffle(data);data.sort(key=lambda x:-len(x['pattern']))
    (H/(group+'.json')).write_text(json.dumps(data,indent=1)+'\n')
    print(group,len(data))
if __name__=='__main__':
    print(list(choose(25000000)),list(choose(26000000)))
    issue('bench',design(),['fixed','mhe','rl','rlhold'])
