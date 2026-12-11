"""Cross the two fixed actors with every task speed and disturbance amplitude."""
import argparse
import fcntl
from pathlib import Path
import sys

CODE=Path(__file__).resolve().parent
ROOT=CODE.parents[1]
OUT=ROOT/'results/rl13_single_weight_20261130'
sys.path.insert(0,str(ROOT/'tests/rl13_speed_fluctuation'))
import experiment as previous
from experiment import baseline, digest, fleet, read, record_solver_failure, save

POLICIES=('low_only','high_only')
MODELS=(*POLICIES,'fixed','mhe')
WAVES=('B','W1','W2')


def relative(folder):
    return str(folder.relative_to(ROOT))


def register():
    OUT.mkdir(exist_ok=True)
    base=read(baseline.OUT/'protocol.json')
    waves=read(previous.OUT/'protocol.json')
    baseline.audit_weights(base)
    assert base['weights']==waves['weights']
    for study,n in [(baseline.OUT,128),(previous.OUT,198)]:
        completed=read(study/'done.json')
        assert completed['runs']==n and completed['protocol_sha256']==digest(study/'protocol.json')
    assert digest(baseline.OUT/'protocol.json')==waves['base_protocol']
    assert all(digest(ROOT/k)==v for k,v in waves['native_sources'].items())
    weights=dict(zip(POLICIES,[base['weights']['original'],base['weights']['fast']]))
    forced={(c['source_id'],c['wave']):c for c in waves['test']}
    cells=[]
    for c in base['test']:
        source=c['case_id']
        route='high_only' if c['speed_mps']==2.0 else 'low_only'
        assert digest(baseline.weight_for_speed(base,c['speed_mps']))==weights[route]['sha256']
        for w in WAVES:
            if w=='B':
                scene=dict(forced[source,'W1'],case_id=source+'_B',wave='B',force_n=0)
                prior=baseline.OUT/'test'/c['level']/source
            else:
                scene=forced[source,w]
                prior=previous.OUT/'test'/c['level']/scene['case_id']
            assert all(scene[k]==v for k,v in c.items() if k!='case_id')
            paths={a:None for a in POLICIES}
            paths[route]=relative(prior/'scheduled')
            if w=='B' and route=='high_only':
                paths['low_only']=relative(prior/'before')
            paths.update({a:relative(prior/a) for a in ('fixed','mhe')})
            for a,where in paths.items():
                if where is None:continue
                folder=ROOT/where
                job=read(folder/'request.json');res=read(folder/'result.json')
                assert job['scene']==(c if w=='B' else scene) and job['native'] and job['sigma']==0
                assert job['arm']==res['arm']==folder.name and Path(job['directory'])==folder
                if a in weights:assert job['network_sha256']==res['network_sha256']==weights[a]['sha256']
            cells.append(dict(scene=scene,scheduled=route,archived=paths))
    missing=sum(v is None for cell in cells for v in cell['archived'].values())
    assert len(cells)==96 and missing==88
    files=[baseline.OUT/'protocol.json',previous.OUT/'protocol.json',baseline.OUT/'phase_scores.csv',
           previous.OUT/'phase_scores.csv',CODE/'single_weight_worker.m']
    plan=dict(weights=weights,cells=cells,source_sha256={relative(f):digest(f) for f in files},
              new_native_runs=88,archived_rl_runs=104,archived_mpc_runs=192,
              objective='Use each frozen neural network at all four task speeds, also during the no-force, smaller and larger longitudinal disturbances. Zero training updates and no within- or between-speed switching in either single-actor arm.',
              score='Same eight paths, signed initial poses, seeds, control interval, thirteen preview samples and steering limits. Primary per-path RMS of both headland turns and the two following 6 s windows, equal weight per path. Score entry, settled straight, reversals, long arcs, turns and exits separately. Preserve incomplete runs in completion denominators. Compare both RL arms on their common paths independently of MPC noncompletion. Retain distinct all-four and pairwise denominators.',
              route='The earlier speed-scheduled control uses exactly low_only through 1.25 m/s and high_only at 2.0 m/s. Its numbers are from the matching evaluated trajectory at each speed.')
    target=OUT/'protocol.json'
    if target.exists():assert read(target)==plan
    else:save(target,plan)
    seal=dict(protocol_sha256=digest(target),new_runs=missing,training_updates=0)
    lock=OUT/'design_lock.json'
    if lock.exists():assert read(lock)==seal
    else:save(lock,seal)
    return plan


def run(plan):
    jobs=[]
    for cell in plan['cells']:
        scene=cell['scene']
        for a in POLICIES:
            if cell['archived'][a] is not None:continue
            out=OUT/'test'/scene['level']/scene['case_id']/a
            actor=ROOT/plan['weights'][a]['file']
            job=fleet.task('test',scene,actor,out,study=OUT,native=True)
            job['arm']=a
            jobs.append(job)
    jobs.sort(key=lambda j:(j['scene']['source_id'][:3],('W2','W1','B').index(j['scene']['wave']),
                            -j['scene']['speed_mps']))
    assert len(jobs)==plan['new_native_runs']
    fleet.dispatch(jobs,study=OUT,timeout_s=3600,handle_failure=record_solver_failure)
    assert len(list((OUT/'test').glob('*/*/*/result.json')))==len(jobs)
    save(OUT/'done.json',dict(new_runs=len(jobs),training_updates=0,protocol_sha256=digest(OUT/'protocol.json')))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=('register','serve','run','stop'))
    parser.add_argument('--workers',type=int,default=6)
    args=parser.parse_args()
    if args.mode=='serve':fleet.serve(args.workers,study=OUT,code=CODE,entry='single_weight_worker',prepare=register)
    elif args.mode=='stop':fleet.halt(OUT)
    else:
        plan=register()
        if args.mode=='run':
            with (OUT/'coordinator.lock').open('a') as guard:
                fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
                try:run(plan)
                finally:fleet.halt(OUT)
        else:print('Registered',len(plan['cells']),'paired test conditions.',flush=True)
