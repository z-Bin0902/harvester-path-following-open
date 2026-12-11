"""Preregister and run independent cold-start policies on the native 18-state plant."""
import argparse
import sys
from pathlib import Path

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / 'results/fast_online_omega_20261208'
sys.path.insert(0, str(ROOT / 'tests/pooled_omega'))
import train_pool as pool
from native import fleet, hashfile, write


def prepare():
    runtime = OUT / 'runtime'
    runtime.mkdir(parents=True, exist_ok=True)
    source = ROOT / 'results/joint_mismatch_online_20261207/runtime'
    for suffix in ('runner', 'sfun'):
        s = (source / f'joint_rl_{suffix}.m').read_text()
        s = s.replace('joint_rl_runner', 'fast_native_runner').replace('joint_rl_sfun', 'fast_native_sfun')
        if suffix == 'sfun':
            line = "    if valid, native=double(extractdata(predict(policy.actor,dlarray(single(obs),'CB')))); end"
            assert s.count(line) == 1
            s = s.replace(line, '').replace('    policy = b.DialogPrm(1).Data;\n', '')
            assert 'predict(' not in s and '.actor' not in s
        output = runtime / f'fast_native_{suffix}.m'
        if output.exists():
            assert output.read_text() == s
        else:
            output.write_text(s)
    seeds = [41921, 53077, 64109]
    plan = dict(speed_mps=2, Ts=.2, seeds=seeds, scene_stream=412088,
                scenes=[pool.scene(412088, i, turns=2) for i in range(1,5)],
                pilot=pool.scene(305814, 1, turns=2),
                learner=dict(random_scale=.004, ridge_act=1e-5, ridge_body=[.0003,.001,.001],
                             forgetting=.99, stride=10, gamma=.985,horizon=22,
                             qy=25,qh=.18,ru=2,probe_end=4,probe_rad=.044),
                load_fraction=[0,.30,.68,1],side_fraction=[0,.16,.23,.34,.49,.67,.81,1],
                budgets={'none':0,'s02':2,'s06':6,'s20':20,'turn_in':1000,'turn_out':1000,'online':1000},
                decision=dict(whole_rms_cm=15,each_arc_rms_cm=15,each_exit_band_cm=5,
                              exit_window_s=6,retention_s=1,require_complete=True,require_zero_violations=True,
                              group_pass='All four routes pass in at least two of three initial random seeds per route'),
                protocol='Each route starts a new random policy with no previous data. The route, plant, seed, actuator, sensors, load and disturbances match within a comparison. After its budget expires a policy keeps the last committed gain. All policies receive the same initial external excitation. Every route is run continuously with no turn reset. Zero training on the pilot is transferred to the formal runs.')
    pool.immutable(OUT/'protocol.json',plan)
    return plan


def run(stage):
    p=prepare()
    if stage=='development':
        dev=dict(scenes=[p['pilot'],pool.scene(305814,2,turns=2)],seed=p['seeds'][0],
                 candidates_ru=[2,60,300,1500,6000],
                 choice='Minimize the mean pre-existing completion/exit/progress/RMS score across the two development routes. Break ties in favor of the smaller increment cost.')
        pool.immutable(OUT/'development.json',dev)
        jobs=[dict(directory=str(OUT/'runs/development'/sc['id']/str(ru)),scene=sc,chain_seed=dev['seed'],
                   rule='online',budget=1000,ru=ru,study_hash=hashfile(OUT/'development.json'))
              for sc in dev['scenes'] for ru in dev['candidates_ru']]
        pool.batch(jobs,fleet.workers(OUT))
        return
    scopes = [('pilot',p['pilot'],p['seeds'][0],r) for r in ('none','online')] if stage=='pilot' else [
        ('formal',c,seed,rule) for c in p['scenes'] for seed in p['seeds'] for rule in p['budgets']]
    fingerprint=hashfile(OUT/'protocol.json')
    selected={}
    if stage=='formal':
        dev=pool.read(OUT/'development.json')
        pool.OUT=OUT
        by_ru={ru:sum(pool.measure(OUT/'runs/development'/sc['id']/str(ru))['objective']
                      for sc in dev['scenes'])/len(dev['scenes']) for ru in dev['candidates_ru']}
        ru=min(by_ru,key=lambda x:(by_ru[x],x))
        pool.immutable(OUT/'selection.json',dict(scores={str(k):v for k,v in by_ru.items()},selected_ru=ru,
                       protocol_sha256=fingerprint,development_sha256=hashfile(OUT/'development.json'),
                       sources={f.name:hashfile(f) for f in sorted(CODE.glob('*.m'))}))
        selected=dict(ru=ru)
        fingerprint=hashfile(OUT/'selection.json')
    jobs=[dict(directory=str(OUT/'runs'/group/c['id']/str(seed)/rule),scene=c,chain_seed=seed,
               rule=rule,budget=p['budgets'][rule],study_hash=fingerprint,**selected) for group,c,seed,rule in scopes]
    pool.batch(jobs,fleet.workers(OUT))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('command',choices=['serve','stop','pilot','development','formal','prepare'])
    mode=parser.parse_args().command
    if mode=='serve':
        fleet.serve(6,study=OUT,code=CODE,entry='fast_worker',prepare=prepare)
    elif mode=='stop':
        fleet.halt(OUT)
    elif mode=='prepare':
        prepare()
    else:
        run(mode)
