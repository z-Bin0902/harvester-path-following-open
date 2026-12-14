"""Locked inputs for the dual-track feedback experiment."""
import hashlib,json
from pathlib import Path
HERE=Path(__file__).resolve().parent
GROUPS={'paired':([102181,116593,138239,157271],[46337,62773,90149]),
        'new':([208127,226381,244997,267193],[51193,73589,95383]),
        'holdout':([318263,349871,381569,402107],[127157,152657,183907])}
def jobs(cohorts,modes):
    for tag in cohorts:
        routes,seeds=GROUPS[tag]
        for r in routes:
            for s in seeds:
                for mode in modes:
                    a=mode.removesuffix('_anti')
                    variant=a.split('_')[0]
                    cut=50 if a.endswith('10') else 300 if a.endswith('60') else 100000
                    yield dict(cohort=tag,scene=f'r{r}_shock',route=r,seed=s,mode=mode,variant=variant,budget=cut,anti=mode.endswith('_anti'))
def put(name,content):
    f=HERE/(name+'.json')
    v=json.dumps(content,ensure_ascii=False,indent=2)+'\n'
    if f.exists():
        if f.read_text()!=v:raise ValueError(f'changed manifest {name}')
    else:f.write_text(v)
if __name__=='__main__':
    put('development',list(jobs(['paired','new'],['plan','loop','wide','lq','free'])))
    put('constrained',list(jobs(['paired','new'],['shared','fork','hull','grid'])))
    put('extensions',list(jobs(['paired','new'],['hull_10','hull_60','hull_anti','delay','select','progress','joint','slow'])))
    paired=['common','novalue','jointNV','match','joint_10','joint_60']
    put('ablation',list(jobs(['paired','new'],paired)))
    held=['online','half','fixed','mhe','freeze10','freeze60',
          'hull','hull_10','hull_60','shared','fork','grid','delay','select',
          'progress','joint','slow','hull_anti','online_anti','half_anti']+paired
    put('holdout',list(jobs(['holdout'],held)))
    snaps=[dict(j,variant='hull',budget=300) for j in jobs(['holdout'],['snap10','snap20','snap30','snap40','snap60'])]
    put('snapshots',snaps)
