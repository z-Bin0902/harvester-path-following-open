"""Independent development of a damped Bellman objective, before scoring new holdouts."""
import shutil
import sys
from pathlib import Path

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
import study_fast as base
from native import fleet,hashfile

OUT=base.OUT/'course'
pool=base.pool


def prepare():
    p=pool.read(base.OUT/'protocol.json')
    p['scenes']=[pool.scene(623107,i,turns=2) for i in range(1,5)]
    p['scene_stream']=623107
    p['development']=pool.read(base.OUT/'development.json')['scenes']
    p['candidates']=[[r,w] for r in (200,600,1200) for w in (5,25,100)]
    p['selection']='Maximize number passing the registered engineering gates on the two development cases, then retained exits, then minimize the mean preregistered completion-penalized tracking score; break ties by candidate registration order. Evaluate on a new route stream.'
    p['learner']['course_weight']=0
    runtime=OUT/'runtime'; runtime.mkdir(parents=True,exist_ok=True)
    for name in ('fast_native_runner.m','fast_native_sfun.m'):
        shutil.copyfile(base.OUT/'runtime'/name,runtime/name)
    for fn in ('fast_worker','fast_case'):
        s=(base.CODE/(fn+'.m')).read_text()
        s=s.replace('fast_worker','course_worker').replace('fast_case','course_case')
        if fn=='fast_worker':
            s=s.replace('addpath(root,', "addpath(fullfile(root,'tests','fast_online_omega'),fullfile(root,'tests','fast_online_omega','course'),root,")
        else:
            s=s.replace('learner=FastBellman(', 'p.learner.course_weight=job.course_weight; learner=CourseBellman(')
            s=s.replace('s.return_sum=-sum(loss(find(valid)));',
                'de=diff(ticks(:,3))/policy.cfg.Ts; scored=loss(1:end-1)+p.learner.course_weight*de.^2; s.return_sum=-sum(scored(valid));')
        (runtime/(fn.replace('fast_','course_')+'.m')).write_text(s)
    pool.immutable(OUT/'protocol.json',p)
    return p


def execute(mode):
    p=prepare(); pool.OUT=OUT; lock=hashfile(OUT/'protocol.json')
    def job(group,sc,seed,rule,ru,w,where):
        return dict(directory=str(OUT/'runs'/group/sc['id']/where),scene=sc,chain_seed=seed,rule=rule,
                    budget=p['budgets'][rule],ru=ru,course_weight=w,study_hash=lock)
    if mode=='development':
        jobs=[job('development',sc,p['seeds'][0],'online',r,w,f'{r}_{w}')
              for sc in p['development'] for r,w in p['candidates']]
    else:
        scores=[]
        for r,w in p['candidates']:
            rows=[pool.measure(OUT/'runs/development'/sc['id']/f'{r}_{w}') for sc in p['development']]
            gates=0
            for s,sc in zip(rows,p['development']):
                raw=pool.read(OUT/'runs/development'/sc['id']/f'{r}_{w}'/'result.json')
                gates+=int(s['complete'] and s['rms']<=15 and all(t['retained'] and t['arc']<=15 for t in s['turns'])
                           and not any(raw['violations']) and raw['fallback']==0 and raw['faults']==0)
            scores.append(dict(ru=r,w=w,passes=gates,exits=sum(s['retained'] for s in rows),
                               score=sum(s['objective'] for s in rows)/len(rows)))
        best=min(scores,key=lambda row:(-row['passes'],-row['exits'],row['score']))
        ru,w=best['ru'],best['w']
        pool.immutable(OUT/'selection.json',dict(scores=scores,selected_ru=ru,selected_course_weight=w,
                       protocol_sha256=lock,source_hashes={f.name:hashfile(f) for f in
                       [HERE/'CourseBellman.m',base.CODE/'FastBellman.m',*(OUT/'runtime').glob('*.m')]}))
        lock=hashfile(OUT/'selection.json')
        jobs=[job('formal',sc,seed,rule,ru,w,Path(str(seed))/rule) for sc in p['scenes']
              for seed in p['seeds'] for rule in p['budgets']]
    pool.batch(jobs,fleet.workers(OUT))


if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='serve':
        fleet.serve(4,study=OUT,code=OUT/'runtime',entry='course_worker',prepare=prepare)
    elif mode=='stop':
        fleet.halt(OUT)
    elif mode in ('development','formal'):
        execute(mode)
    elif mode=='prepare':
        prepare()
    else:
        raise SystemExit('unknown mode')
