"""Repeat the in-turn force comparison on the quarter-turn reference paths."""
import argparse
import fcntl
import json
import math
import runpy
from pathlib import Path

from launch import OUT, ROOT, cases, put, run_side


PULSE = OUT / 'turn_pulse'
LIB = runpy.run_path(str(ROOT / 'tests/force_switch/analyze.py'))
READ = LIB['read_json']
PROPERTIES = dict(duration_s=2, ramp_s=.2, recovery_window_s=8, height_m=1,
                  speed_mps=1, nominal_mass_kg=7800, payload_kg=0)


def experiment():
    plan = []
    for side in ('L', 'R'):
        for zero in cases(side):
            if zero['level'] == 'opposite_small':
                for force in (1000, -1000):
                    plan.append(dict(zero, id=f"{zero['id']}_{force:+d}N", phase='bend',
                                     onset_s=21, force_n=force, zero_id=zero['id']))
    return plan


def simulate():
    plan = experiment()
    PULSE.mkdir(parents=True, exist_ok=True)
    with (PULSE / 'study.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        put(PULSE / 'protocol.json', dict(cases=plan, **PROPERTIES, arc_degrees=90,
            radius_m=5.8, event_window_s=[21,31], band_cm=5, hold_s=1,
            force_frame='Vehicle lateral axis', baseline_root='../runs',
            recovery_definition='First post-removal in-band interval of at least 1 s.'))
        run_side('paired', plan, PULSE)
        processes = [READ(f)['seconds'] for f in PULSE.glob('jobs/*/*/end.json')]
        assert len(list(PULSE.glob('runs/*/summary.json'))) == len(plan)
        put(PULSE / 'matlab_ledger.json', dict(new_matlab_process_s=sum(processes),
                                               processes=len(processes), completed=len(plan)))


def phase_rms(rows):
    groups = {key: [] for key in ('initial', 'straight', 'bend')}
    last_arc = -math.inf
    for i, row in enumerate(rows):
        t = row['t_s']
        assert abs(t - i * .2) < 1e-7
        if abs(row['kappa_per_m']) > 1.e-9:
            last_arc = t
        phase = 'bend' if t <= last_arc + 6 else 'initial' if t < 6 else 'straight'
        groups[phase].append(100 * row['ey_truth_m'])
    return {f'{key}_rms_cm': math.sqrt(sum(v*v for v in values)/len(values)) for key, values in groups.items()}


def audit():
    plan = READ(PULSE / 'protocol.json')
    scores, inputs = [], []
    for c in plan['cases']:
        run = PULSE / 'runs' / c['id']
        zero = OUT / 'runs' / c['zero_id']
        decl, base = (READ(f / 'declaration.json') for f in (run, zero))
        summary, summary0 = (READ(f / 'summary.json') for f in (run, zero))
        for k in ('initial_errors','side','level','arc_angle_deg','radius_m','lead_in_m','lead_out_m',
                  'requested_duration_s','run_context','shadow',
                  'path_id','speed_mps','random_seed','sensor_profile_id','policy_file',
                  'rhoCalpha','payload_kg','condition','baseline_dir'):
            assert decl[k] == base[k], (c['id'],k)
        assert decl['arc_angle_deg'] == 90 and decl['radius_m'] == 5.8
        assert base['force_n'] == 0 and summary0['verified_force_peak_n'] == 0
        for s in (summary, summary0):
            assert s['truth_isolation_verified'] and s['path_completed']
            assert s['execution_status'] == s['analysis_status'] == 'COMPLETED'
        measures = LIB['plant_check'](run, c, summary, decl, plan)
        raw = LIB['raw_check'](run, c, plan)
        inputs.append(dict(**raw, **{k:v for k,v in measures.items() if k not in raw}))
        a, b = (LIB['table'](f / 'series.csv') for f in (run, zero))
        angle = 1 if c['side'] == 'L' else -1
        for rows in (a, b):
            assert abs(rows[-1]['ref_psi_rad'] - angle*math.pi/2) < 1e-9
            assert abs(rows[0]['ey_truth_m']-c['ey_m']) < 1e-8
            assert abs(math.degrees(rows[0]['epsi_truth_rad'])-c['psi_deg']) < 1e-7
            assert all(abs(r['kappa_per_m'] - angle/5.8) < 1e-9 for r in rows if 21 <= r['t_s'] <= 23)
        event = LIB['event'](a,b,c,plan)
        assert event['pre_match']
        counts = {key:summary[key] for key in LIB['COUNTS']}
        scores.append(dict(id=c['id'],zero=c['zero_id'],side=c['side'],arm=c['arm'],force_n=c['force_n'],
                           **phase_rms(a), **event, **counts, path_completed=summary['path_completed']))
    assert len(scores) == len(inputs) == 12
    LIB['write'](PULSE/'metrics.csv',scores)
    LIB['write'](PULSE/'raw_input_audit.csv',inputs)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['run', 'audit'])
    if parser.parse_args().action == 'run':
        simulate()
    else:
        audit()
