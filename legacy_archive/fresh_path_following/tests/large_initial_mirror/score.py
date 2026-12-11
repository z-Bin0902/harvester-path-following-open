"""Read-only scoring of large initial pose errors under exact reflected paths."""
import argparse
import csv
import json
import math
from pathlib import Path
import runpy

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/large_initial_mirror_20261127'
SMALL = ROOT / 'results/symmetry_followup_20261127'
FORCE = ROOT / 'results/force_switch_20261127'
SWEEP = ROOT / 'results/rl_initial_error_sweep_20261125'
LIB = runpy.run_path(str(ROOT / 'tests/force_switch/analyze.py'))
MIRROR = runpy.run_path(str(ROOT / 'tests/symmetry_followup_20261127/score.py'))['mirror']
PHASES = LIB['PHASES']
ARMS = LIB['ARMS']


def folder(level, side, arm):
    if level == 'small':
        if side == 'R':
            return FORCE / 'runs' / f's06_off_0_{arm}'
        return SMALL / 'runs' / f'L60_{arm}_0'
    return OUT / 'runs' / f'{level}_{side}_{arm}'


def trace(folder, level, side, arm, reference):
    summary = LIB['read_json'](folder/'summary.json')
    decl = LIB['read_json'](folder/'declaration.json')
    assert summary['analysis_status'] == summary['execution_status'] == 'COMPLETED'
    lat = .30 if level == 'small' else .60
    angle = {'small':-5.,'toward':-10.,'away':10.}[level]
    if side == 'R':
        lat, angle = -lat, -angle
    assert decl['path_id'] == {'L':'mirror_left_R58_A60','R':'turn_right_R58_A60'}[side]
    assert decl['initial_errors']['s'] == 2
    assert math.isclose(decl['initial_errors']['ey'],lat) and math.isclose(math.degrees(decl['initial_errors']['ePsi']),angle)
    assert decl['speed_mps'] == 1 and decl['rhoCalpha'] == 1.1 and decl['condition'] == 'K0'
    assert decl['force_n'] == 0 and decl['random_seed'] == 2026082501 and decl['sensor_profile_id'] == 'SENS-IDEAL-SYNC'
    assert summary['verified_force_peak_n'] == 0 and summary['mass_kg'] == 7800 and summary['payload_kg'] == 0
    assert summary['truth_isolation_verified'] and summary['arm'] == arm and bool(summary['mhe']['enabled']) == (arm == 'MHE')
    rows, phases, rms = LIB['trace'](folder/'series.csv',reference)
    ts = np.array([r['t_s'] for r in rows])
    ey = np.array([r['ey_truth_m']*100 for r in rows])
    st = np.array([r['s_truth_m'] for r in rows])
    k = np.array([r['kappa_per_m'] for r in rows])
    curved = np.abs(k) > 1e-9
    assert np.allclose(k[curved],(1 if side == 'L' else -1)/5.8)
    assert np.all(np.diff(st)>0) and abs(ey[0]-100*lat)<1e-6 and abs(math.degrees(rows[0]['epsi_truth_rad'])-angle)<1e-6
    assert abs(st[0]-2)<1e-8 and np.isclose(np.sqrt(np.mean(ey**2)),100*summary['full_rmse_m'])
    assert summary['path_completed'] and summary['termination'] == 'PATH_END_REACHED'
    raw = LIB['raw_check'](folder,dict(id=summary['id'],scene=6,arm=arm,force_n=0),
                           dict(speed_mps=1,height_m=1,nominal_mass_kg=7800,payload_kg=0))
    assert raw['minimum_force_N'] == raw['maximum_force_N'] == 0
    mats = LIB['read_mat_matrices'](folder/'run.mat',['/r/logs/controller/t','/r/logs/controller/values'])
    tlog,dlog = np.asarray(mats['/r/logs/controller/t'])[0],np.asarray(mats['/r/logs/controller/values'])
    feedback = (dlog[10,:]>.5)&(tlog<=ts[-1]+1e-7)
    fault_times = np.unique(tlog[feedback & (dlog[9,:]>.5)])
    fallback_times = np.unique(tlog[feedback & (dlog[29,:]>.5)])
    assert len(fault_times) == summary['fault_count'] and len(fallback_times)==summary['fallback_count'], summary['id']
    vio = sum(int(summary[name]) for name in LIB['COUNTS'][2:])
    verified = summary['fault_count']==summary['fallback_count']==vio==0
    ii = np.array(phases)=='bend'
    row = dict(level=level,direction=side,arm=arm,source=str(folder.relative_to(ROOT)),
               initial_ey_m=lat,initial_heading_deg=angle,
               **{phase+'_rms_cm':rms[phase][1] for phase in PHASES},**{phase+'_ticks':rms[phase][0] for phase in PHASES},
               bend_peak_cm=float(max(abs(ey[ii]))),pure_arc_rms_cm=np.sqrt(np.mean(ey[curved]**2)),
               post_exit_6s_rms_cm=np.sqrt(np.mean(ey[ii & ~curved]**2)),
               full_peak_cm=max(abs(ey)),initial_peak_cm=max(abs(ey[np.array(phases)=='initial'])),
               fault_count=summary['fault_count'],fallback_count=summary['fallback_count'],
               fallback_times_s=' '.join(f'{x:.1f}' for x in fallback_times),actuator_violations=vio,
               completed=summary['path_completed'],accepted=bool(verified and summary['operational_pass']),
               raw_environment_samples=raw['samples_environment'])
    return dict(ey=ey,t=ts,k=k,s=st,row=row,rows=rows,decl=decl)


def replay(level,arm,record):
    code = {'toward':'E3','away':'E5'}[level]
    source = SWEEP/'runs'/f'{code}_s06_{arm}'
    previous = LIB['table'](source/'series.csv')
    current = record['rows']
    shared = min(len(previous),len(current))
    cols = list(previous[0])
    assert set(cols) == set(current[0])
    assert [r['t_s'] for r in previous[:shared]] == [r['t_s'] for r in current[:shared]]
    maximum = {key:max(abs(a[key]-b[key]) for a,b in zip(previous,current)) for key in cols}
    old = LIB['read_json'](source/'summary.json')
    return dict(level=level,arm=arm,source_previous=str(source.relative_to(ROOT)),n_previous=len(previous),n_current=len(current),
                shared_ticks=shared,identical_scored_trajectory=(len(previous)==len(current) and max(maximum.values())==0),
                **{'max_abs_'+k:v for k,v in maximum.items()},old_fault_count=old['fault_count'],
                old_fallback_count=old['fallback_count'],same_fault_fallback=(old['fault_count']==record['row']['fault_count']
                and old['fallback_count']==record['row']['fallback_count']))


def main(partial=False):
    reference = LIB['reference_windows']()
    scores,pairs,replays = [],[],[]
    for level in ('small','toward','away'):
        data = {}
        for arm in ARMS:
            for side in ('L','R'):
                d = folder(level,side,arm)
                if partial and not (d/'summary.json').is_file():
                    continue
                rec = trace(d,level,side,arm,reference)
                data[side+'60',arm,0,'off'] = rec
                scores.append(rec['row'])
                if level != 'small' and side=='R':
                    replays.append(replay(level,arm,rec))
        for pair in MIRROR(data):
            arm = pair['arm']
            left = data['L60',arm,0,'off']['decl']
            right = data['R60',arm,0,'off']['decl']
            for key in ('run_context','shadow','baseline_arm','baseline_dir','policy_file',
                        'speed_mps','sensor_profile_id','random_seed','rhoCalpha','load_id','forcing'):
                assert left[key] == right[key], (level, arm, key)
            pairs.append(dict(level=level,**pair))
    if not partial:
        assert len(scores)==18 and len(pairs)==9 and len(replays)==6
        plan = LIB['read_json'](OUT/'protocol.json')
        ledger = LIB['read_json'](OUT/'matlab_ledger.json')
        starts = list(OUT.glob('jobs/*/*/start.json'))
        elapsed = sum(LIB['read_json'](f.with_name('end.json'))['seconds'] for f in starts)
        assert len(plan['cases']) == ledger['completed'] == 12 and plan['time_limit_s'] is None
        assert ledger['previous_matlab_s'] == LIB['read_json'](SMALL/'matlab_ledger.json')['combined_matlab_s']
        assert math.isclose(elapsed,ledger['new_matlab_s'],rel_tol=1e-12)
        assert math.isclose(elapsed+ledger['previous_matlab_s'],ledger['combined_matlab_s'],rel_tol=1e-12)
        with (SMALL/'mirror_pairs.csv').open() as stream:
            old={r['arm']:r for r in csv.DictReader(stream) if r['pulse_phase']=='off' and r['arm'] in ARMS}
        for p in pairs:
            if p['level']=='small':
                for k in ['max_mirror_residual_cm','max_same_station_residual_cm','left_bend_rms_cm','right_bend_rms_cm']:
                    assert abs(p[k]-float(old[p['arm']][k]))<1e-9
        for name,rows in [('phase_scores.csv',scores),('mirror_pairs.csv',pairs),('right_replay.csv',replays)]:
            LIB['write'](OUT/name,rows)
    print(f'{len(scores)}/18 trajectories, {len(pairs)}/9 mirror pairs, {len(replays)}/6 right-turn replays.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--partial',action='store_true',help='Audit available summaries only, without exporting partial tables')
    args=parser.parse_args()
    main(args.partial)
