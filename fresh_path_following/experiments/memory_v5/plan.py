from pathlib import Path
import json
H=Path(__file__).resolve().parent
DEV=[947243,602317,511733,318263]
DS=[213019,270371]
T0=['v4','freeze','long','dual','batch','context','adaptive']
def task(group,r,s,pattern,m):
    rule=m
    if m in ['freeze','r60','fixed','mhe']:rule='v4'
    variant=m if m in ('fixed','mhe') else 'gservo'
    return dict(cohort=group,scene=f'r{r}_{pattern}',route=r,seed=s,mode=m,pattern=pattern,rule=rule,variant=variant,
      anti=False,v4=True,budget=300 if m=='freeze' else 100000,refNom=2,stopValue=100000,stopResponse=300 if m=='r60' else 100000)
def make(name,routes,seeds,patterns,modes):
    q=[task(name,r,s,p,m) for r in routes for p in patterns for m in modes for s in seeds]
    f=H/(name+'.json');x=json.dumps(q,indent=1)+'\n'
    if f.exists():assert f.read_text()==x
    else:f.write_text(x)
    print(name,len(q))
if __name__=='__main__':make('pilot',DEV,DS,['mix','ABA'],T0)

def extend():
    make('design',DEV,DS,['mix','ABA'],['aligned','anchor','short'])
    make('reverse',DEV,DS,['BAB'],['v4','freeze','context','adaptive','aligned','anchor','short'])
