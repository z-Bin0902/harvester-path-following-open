from pathlib import Path
import json
HERE=Path(__file__).resolve().parent
OLD={r:[127157,152657,183907] for r in (318263,402107,349871,381569)}
OLD.update({r:[51193,73589,95383] for r in (226381,267193)})
DEV=['cap','coord','act','prior','slip','free']
def job(group,r,s,m):
    v=m.split('_')[0]
    v4=v not in ('online','half','joint','progress','fixed','mhe','hull','slow','match')
    return dict(cohort=group,scene=f'r{r}_shock',route=r,seed=s,mode=m,variant=v,
                anti=m.endswith('_anti'),v4=v4,budget=100000,refNom=2,stopValue=100000,stopResponse=100000)
def manifest(name,jobs):
    p=HERE/(name+'.json')
    x=json.dumps(jobs,indent=1)+'\n'
    if p.exists():assert p.read_text()==x
    else:p.write_text(x)
if __name__=='__main__':
    manifest('development',[job("dev",r,s,m) for r,ss in OLD.items() for s in ss for m in DEV])
