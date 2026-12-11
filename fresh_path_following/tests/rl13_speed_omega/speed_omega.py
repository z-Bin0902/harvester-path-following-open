"""Evaluate two frozen steering actors selected once from the task speed."""
import argparse
import fcntl
from pathlib import Path
import sys

import numpy as np

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / 'results/rl13_speed_omega_20261130'
PREV = ROOT / 'results/rl13_omega_reversals_20261129'
BASE = ROOT / 'results/rl13_omega_focus_20261128'
REV_CODE = ROOT / 'tests/rl13_omega_reversals'
sys.path.insert(0, str(ROOT / 'tests/rl13_omega_focus'))
from omega_plan import available_spacing, case, digest, read, save
from omega_run import record_solver_failure
import fleet

SPEEDS = (.8, 1., 1.25, 2.)
ARMS = ('before', 'scheduled', 'fixed', 'mhe')
SEED = 30118117
EPS = 1e-6  # cm, for paired RMS ties
KEYS = ('R_m', 'row_m', 'spacing_m', 'transition_m')
BASE_HASH = 'b228dbe734df5b7977d8bfe22df706bc84e66e9be283950b17b14024d9e0b941'
FAST_HASH = 'a9ec95a234d3f25d99806530f13305f207f1ed6b3206cadb10fcb2773fde0f49'


def weight_for_speed(p, speed):
    if .8 <= speed <= 1.25:
        return ROOT / p['weights']['original']['file']
    if speed == 2.:
        return ROOT / p['weights']['fast']['file']
    raise ValueError(f'No frozen weight assigned at task speed {speed} m/s')


def audit_weights(p):
    assert digest(ROOT / p['weights']['original']['file']) == BASE_HASH
    assert digest(ROOT / p['weights']['fast']['file']) == FAST_HASH
    assert digest(BASE / 'candidate.mat') == p['base_mat_sha256']
    assert digest(PREV / 'lock.json') == p['prior_lock_sha256']


def archive():
    results = ROOT / 'results'
    files = set()
    for name in ('protocol.json', 'effective_protocol.json', 'geometry_cases.json'):
        files.update(f for f in results.glob('*/'+name) if f.parent != OUT)
        files.update((PREV/'design_revision').rglob(name))
    radii = {5.8}; seeds = set(); shapes = set()
    def visit(item):
        if isinstance(item, dict):
            for key in ('R_m', 'radius_m', 'radius'):
                v = item.get(key)
                if isinstance(v, (int, float)):
                    radii.add(round(v, 4))
            if all(k in item for k in KEYS):
                shapes.add(tuple(item[k] for k in KEYS))
            if isinstance(item.get('seed'), int):
                seeds.add(item['seed'])
            for value in item.values(): visit(value)
        elif isinstance(item, list):
            for value in item: visit(value)
    for f in files:
        visit(read(f))
    return files, radii, seeds, shapes


def make_plan():
    ck = {q['name']: q for q in read(PREV/'lock.json')['checkpoints']}
    weights = {}
    for k, name, sha in (('original','before',BASE_HASH), ('fast','search15',FAST_HASH)):
        q = ck[name]; path = Path(q['network']); assert digest(path) == q['sha256'] == sha
        weights[k] = dict(checkpoint=name, file=str(path.relative_to(ROOT)), sha256=sha,
                          development_2mps_cm=q['means']['2.0'])
    assert round(weights['fast']['development_2mps_cm']['switch'],2) == 9.56
    assert read(BASE/'done.json')['selected_sha256'] == BASE_HASH
    files, radii, seeds, shapes = archive()
    rng = np.random.default_rng(SEED)
    poses = [(sign*side,sign*heading) for side,heading in ((.3,5.),(.3,-5.),(.6,10.),(.6,-10.)) for sign in (-1,1)]
    poses = [poses[i] for i in rng.permutation(len(poses))]
    edges = np.linspace(5.26,5.79,9)
    test = []; geometries = []
    for i, (a,b) in enumerate(zip(edges,edges[1:])):
        while True:
            radius = round(rng.uniform(a,b),5); row = round(rng.uniform(36,59),2)
            spacing = round(rng.uniform(2.80,3.43),3); transition = round(rng.uniform(2.72,3.15),3)
            shape = (radius,row,spacing,transition)
            if round(radius,4) not in radii and shape not in shapes and available_spacing(radius,transition)-spacing>=.12:
                break
        radii.add(round(radius,4)); geometries.append(dict(case_id=f'N{i+1:02}',**dict(zip(KEYS,shape))))
        for j,v in enumerate(SPEEDS):
            scene_seed = 30187000+10*i+j
            assert scene_seed not in seeds
            test.append(case(f'N{i+1:02}v{j+1}',*shape,v,*poses[i],'aligned',scene_seed,'blind'))
    return dict(seed=SEED, weights=weights, base_mat_sha256=read(BASE/'done.json')['mat_sha256'],
                prior_lock_sha256=digest(PREV/'lock.json'), test=test, geometries=geometries,
                excluded_manifests={str(f.relative_to(ROOT)):digest(f) for f in sorted(files)},
                archived_geometries=len(shapes), arms=list(ARMS), speeds=list(SPEEDS), training_updates=0,
                routing='Choose once by prescribed task speed. The scheduled arm uses original on [0.8,1.25] and search15 only at 2.0. Separate native run for every arm, including the duplicate low-speed actor.',
                physics='Nominal empty 7800 kg; both MPC priors match plant mass, axle/hub geometry, inertia and axle stiffness. Tire factor 1.10, rear steering 2.217 rad/s, damping ratio 0.565. Ideal synchronized sensors and no external force. Command +/-32 degrees, physical wheel +/-33 degrees, both 16 degrees/s. Frozen MPC profiles FG/MPG at low speeds and F/MP5H at 2.0.',
                scoring='True header cross-track RMS per path at 5 Hz, then equal weight per path. Four individual reference reversals: one-based native segments 4,6,12,14; union as primary reversal score. Middle constant-radius arcs: 5 and 13, individually and combined. Whole turns: 2..8 and 10..16, individually and combined. Left boundary included, right excluded. Only completed phases contribute; all failed runs retained in completion denominator.',
                criteria='At 2.0, compare each phase, signed paired differences from baseline/Fixed/MHE, number better/tied/worse, number beating both on the same path, and joint result for reversal union, middle arcs and whole turns. Means use four-way common phases; report pairwise counts separately. Tie tolerance 1e-6 cm. At each lower speed require identical completion, actions, wheel, truth, steering and phases on independent reruns; tolerate 1e-8 SI and 1e-6 cm. No selection using this test.',
                example='N04v4', sampling='Eight stratified independent path shapes, radius 5.26–5.79 m, each run at four constant target speeds with a common initial pose across speeds for that geometry. Four pairs of signed 30/60 cm and 5/10 degree starts. Reject radii previously registered to four decimals and validate all new shapes in the native generator.')


def register():
    path=OUT/'protocol.json'
    if path.exists():
        p=read(path)
    else:
        p=make_plan(); save(path,p)
    audit_weights(p)
    geometry_file=OUT/'geometry_cases.json'
    if geometry_file.exists(): assert read(geometry_file)==p['geometries']
    else: save(geometry_file,p['geometries'])
    lock=OUT/'design_lock.json'
    value=dict(protocol_sha256=digest(path),low_network_sha256=BASE_HASH,high_network_sha256=FAST_HASH)
    if lock.exists(): assert read(lock)==value
    else: save(lock,value)
    return p


def run(p):
    check=read(OUT/'native_geometry.json')
    assert check['count']==len(p['geometries']) and check['protocol_sha256']==digest(OUT/'protocol.json')
    plans=[];base=ROOT/p['weights']['original']['file']
    for speed in (2.,.8,1.,1.25):
        for c in (c for c in p['test'] if c['speed_mps']==speed):
            for arm in ('mhe','before','scheduled','fixed'):
                net=weight_for_speed(p,c['speed_mps']) if arm=='scheduled' else base
                f=OUT/'test'/c['level']/c['case_id']/arm
                j=fleet.task('test',c,net,f,native=True,study=OUT)
                j.update(arm=arm);plans.append(j)
                if not (f/'result.json').exists() and (f/'request.json').exists() and read(f/'request.json')==j:
                    for ack in sorted(f.glob('ack*.json')):
                        reply=read(ack)
                        if not reply['ok'] and record_solver_failure(j,reply): break
    fleet.dispatch(plans,study=OUT,timeout_s=7200,handle_failure=record_solver_failure)
    assert len(plans)==len(list((OUT/'test').glob('*/*/*/result.json')))==128
    audit_weights(p)
    save(OUT/'done.json',dict(runs=len(plans),conditions=len(p['test']),protocol_sha256=digest(OUT/'protocol.json'),training_updates=0))


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('mode',choices=('register','serve','test','stop'))
    mode=parser.parse_args().mode
    if mode=='serve':
        fleet.serve(6,study=OUT,code=CODE,entry='speed_omega_worker',prepare=register)
    elif mode=='stop':
        fleet.halt(OUT)
    else:
        p=register()
        if mode=='test':
            with (OUT/'coordinator.lock').open('a') as file:
                fcntl.flock(file,fcntl.LOCK_EX|fcntl.LOCK_NB);run(p)
        else:
            print('Locked',len(p['geometries']),'new geometries and',len(p['test']),'paired conditions',digest(OUT/'protocol.json'))
