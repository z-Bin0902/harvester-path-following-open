"""Check, score and pair the measured trajectories of the 90-degree headland study."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import runpy

import numpy as np


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/headland_90_20261127'
LIB = runpy.run_path(str(ROOT / 'tests/force_switch/analyze.py'))
ARMS = LIB['ARMS']
PHASES = LIB['PHASES']
RADIUS = 5.8
ARC_LENGTH = math.pi * RADIUS / 2
LEAD = 20.0
LEFT_START = {'small': (.3, -5), 'toward': (.6, -10), 'away': (.6, 10),
              'opposite_small': (-.3, 5), 'opposite_large': (-.6, 5)}
POLICY = ROOT / 'results/rl_bc_coverage_r4_20261112/bc_M_s04/bc_policy.mat'
POLICY_HASH = '3820c71852a3b6bab39a8ea5a28ab5251a873c3fb75c8c3f8009f4949c82f6a8'


def quarter_circle(station, sign):
    """Analytic straight, 90-degree arc and exit, in increasing path station."""
    angle = np.clip((station - LEAD) / RADIUS, 0, math.pi / 2)
    x = np.minimum(station, LEAD) + RADIUS * np.sin(angle)
    y = sign * (RADIUS * (1 - np.cos(angle)) + np.maximum(station - LEAD - ARC_LENGTH, 0))
    curvature = np.where((station >= LEAD) & (station < LEAD + ARC_LENGTH), sign/RADIUS, 0)
    return x, y, sign * angle, curvature


def read_signals(folder):
    keys = ['/r/logs/' + q for q in ('truth/values','truth/t','controller/values','controller/t')]
    meta = ['uMax','rateMax','deltaPhysicalMax','physicalRateMax','path_length']
    path = '/r/analysis_meta/'
    data = LIB['read_mat_matrices'](folder/'run.mat', keys + [path+k for k in meta])
    arrays = [np.asarray(data[k]) for k in keys]
    metadata = [data[path+k][0][0] for k in meta]
    return *arrays, metadata


def score(folder, reference):
    summary, decl = (LIB['read_json'](folder / f) for f in ('summary.json','declaration.json'))
    level, side, arm = (decl[k] for k in ('level','side','arm'))
    assert arm in ARMS and side in ('L','R') and level in LEFT_START
    assert folder.name == summary['id'] == decl['id'] and summary['analysis_status'] == summary['execution_status'] == 'COMPLETED'
    sign = 1 if side == 'L' else -1
    lat, heading = [sign * v for v in LEFT_START[level]]
    assert summary['initial_errors'] == decl['initial_errors']
    initial = decl['initial_errors']
    assert np.allclose([initial['s'],initial['ey'],math.degrees(initial['ePsi'])], [2,lat,heading],rtol=0,atol=1e-9)
    assert summary['path_id'] == decl['path_id'] == f"turn_{'left' if side=='L' else 'right'}_R58_A90"
    assert decl['speed_mps'] == 1 and decl['condition'] == 'K0' and decl['rhoCalpha'] == 1.1 and decl['load_id']=='empty'
    assert decl['force_n'] == 0 and decl['random_seed'] == 2026082501 and decl['sensor_profile_id'] == 'SENS-IDEAL-SYNC'
    assert decl['baseline_arm'] == LIB['BASE'][arm] and Path(decl['policy_file']) == POLICY
    assert summary['truth_isolation_verified'] and summary['arm'] == arm and bool(summary['mhe']['enabled']) == (arm == 'MHE')
    assert summary['path_completed'] and summary['termination'] == 'PATH_END_REACHED'
    rows, phases, rms = LIB['trace'](folder/'series.csv', reference)
    def column(name):
        return np.array([r[name] for r in rows])
    t, ey, st = column('t_s'), 100 * column('ey_truth_m'), column('s_truth_m')
    assert abs(st[0] - 2) < 1e-8 and abs(ey[0] / 100 - lat) < 1e-8 and abs(math.degrees(rows[0]['epsi_truth_rad'])-heading) < 1e-7
    assert np.all(np.diff(st) > 0)
    x, y, psi, k = quarter_circle(st,sign)
    ref_tol = np.max([np.max(np.abs(a-column(b))) for a,b in
                     ((x,'ref_x_m'),(y,'ref_y_m'),(psi,'ref_psi_rad'),(k,'kappa_per_m'))])
    assert ref_tol < 1e-9 and abs(math.degrees(psi[-1])-sign*90) < 1e-9, (folder,ref_tol)
    raw = LIB['raw_check'](folder, dict(id=folder.name,scene=decl['scene'],arm=arm,force_n=0),
                          dict(speed_mps=1,height_m=1,nominal_mass_kg=7800,payload_kg=0))
    assert raw['minimum_force_N'] == raw['maximum_force_N'] == 0
    assert raw['samples_environment'] == summary['verified_force_samples']
    truth, tt, ctr, tc, meta = read_signals(folder)
    tt, tc = tt.ravel(), tc.ravel()
    *limits, path_length = meta
    assert np.allclose(np.rad2deg(limits), [32,16,33,16], rtol=0, atol=1e-9)
    assert abs(path_length-(2*LEAD+ARC_LENGTH)) < 1e-10
    # Interpolate raw plant pose to the controller times and transform the center of gravity to the header center.
    body_psi = np.interp(t, tt, np.unwrap(truth[2]))
    offset = summary['control_point_x_m'] - np.interp(t, tt, truth[39])
    header_x = np.interp(t,tt,truth[0]) + offset * np.cos(body_psi)
    header_y = np.interp(t,tt,truth[1]) + offset * np.sin(body_psi)
    rebuilt_ey = -(header_x-x)*np.sin(psi) + (header_y-y)*np.cos(psi)
    rebuilt_heading = np.arctan2(np.sin(body_psi-psi),np.cos(body_psi-psi))
    truth_tol = np.max(np.abs(rebuilt_ey - ey/100))
    heading_tol = np.max(np.abs(rebuilt_heading - column('epsi_truth_rad')))
    assert truth_tol < 1e-8 and heading_tol < 1e-8, (folder, truth_tol, heading_tol)
    tslice = tt <= t[-1] + 1e-9
    command = column('delta_cmd_rad')
    command_rate = np.diff(command,prepend=0)/LIB['TS']
    signals = [command, command_rate, truth[6,tslice], truth[7,tslice]]
    count_fields = LIB['COUNTS'][2:]
    violations = {f:int(np.count_nonzero(np.abs(v) > lim + 1e-9)) for f,v,lim in zip(count_fields,signals,limits)}
    assert all(violations[f] == summary[f] for f in violations)
    feedback = (ctr[10]>.5) & (tc <= t[-1]+1e-9)
    fault, fallback = (np.unique(tc[feedback & (ctr[k]>.5)]) for k in (9,29))
    assert len(fault)==summary['fault_count'] and len(fallback)==summary['fallback_count']
    assert abs(np.sqrt(np.mean(ey**2))/100 - summary['full_rmse_m']) < 1e-9
    curve = np.abs(k)>0
    bend = np.array(phases)=='bend'
    exit_window = bend & ~curve
    assert np.count_nonzero(exit_window) == 30 and np.count_nonzero(curve) > 1
    assert np.isclose(np.sqrt(np.mean((ey[curve]/100)**2)),summary['extra']['curve']['ey_rmse_m'])
    row = dict(id=folder.name, level=level, direction=side, arm=arm, source=str(folder.relative_to(ROOT)),
               initial_ey_m=lat,initial_heading_deg=heading,**{p+'_rms_cm':rms[p][1] for p in PHASES},
               **{p+'_ticks':rms[p][0] for p in PHASES}, **{p+'_peak_cm':float(np.max(abs(ey[np.array(phases)==p]))) for p in PHASES},
               pure_arc_rms_cm=np.sqrt(np.mean(ey[curve]**2)),post_exit_6s_rms_cm=np.sqrt(np.mean(ey[exit_window]**2)),
               arc_entry_tick_s=t[curve][0],arc_last_tick_s=t[curve][-1],full_peak_cm=np.max(abs(ey)),
               max_ey_reconstruction_error_m=truth_tol,max_heading_reconstruction_error_rad=heading_tol,max_reference_error=ref_tol,
               fault_count=len(fault),fallback_count=len(fallback),fallback_times_s=' '.join(f'{v:.1f}' for v in fallback),
               **violations,actuator_violations=sum(violations.values()),
               completed=summary['path_completed'],accepted=bool(summary['operational_pass'] and not (len(fault)+len(fallback)+sum(violations.values()))),
               raw_environment_samples=raw['samples_environment'],raw_truth_samples=raw['samples_truth'])
    return dict(row=row,t=t,ey=ey,s=st,curve=curve,decl=decl)


def paired(left,right):
    a, b = left['row'],right['row']
    assert a['initial_ey_m']==-b['initial_ey_m'] and a['initial_heading_deg']==-b['initial_heading_deg']
    for k in ('run_context','shadow','policy_file','random_seed','sensor_profile_id','speed_mps','forcing'):
        assert left['decl'][k] == right['decl'][k], (a['id'],b['id'],k)
    n = min(len(left['t']),len(right['t']))
    assert np.array_equal(left['t'][:n],right['t'][:n])
    residual = np.abs(left['ey'][:n]+right['ey'][:n])
    arcs = left['curve'][:n] & right['curve'][:n]
    within = (left['s']>=right['s'][0]) & (left['s']<=right['s'][-1])
    station = left['s'][within]
    as_station = left['ey'][within]+np.interp(station,right['s'],right['ey'])
    return dict(level=a['level'], arm=a['arm'], shared_ticks=n,peak_time_s=left['t'][np.argmax(residual)],
                max_mirror_residual_cm=np.max(residual),max_arc_residual_cm=np.max(residual[arcs]),
                max_same_station_residual_cm=np.max(np.abs(as_station)),left_bend_rms_cm=a['bend_rms_cm'],
                right_bend_rms_cm=b['bend_rms_cm'])


def main(partial=False):
    assert hashlib.sha256(POLICY.read_bytes()).hexdigest()==POLICY_HASH
    reference = LIB['reference_windows']()
    scores, pairs = {}, []
    for file in sorted((OUT/'runs').glob('*/summary.json')):
        item = score(file.parent, reference)
        key = tuple(item['row'][s] for s in ('level','direction','arm'))
        assert key not in scores
        scores[key] = item
    for level in LEFT_START:
        for arm in ARMS:
            if all((level,side,arm) in scores for side in ('L','R')):
                pairs.append(paired(scores[level,'L',arm],scores[level,'R',arm]))
    print(f'Checked {len(scores)} of 30 trajectories, {len(pairs)} of 15 pairs.', flush=True)
    if partial:
        return
    assert len(scores)==30 and len(pairs)==15
    plan = LIB['read_json'](OUT/'protocol.json')
    declared = {r['id']:r for r in plan['cases']}
    rows = [scores[level,side,arm]['row'] for level in LEFT_START for side in ('L','R') for arm in ARMS]
    assert len(plan['cases'])==30 and {r['id'] for r in rows}==set(declared)
    for row in rows:
        c = declared[row['id']]
        assert (c['level'],c['side'],c['arm'],c['ey_m'],c['psi_deg'],c['force_n']) == (
            row['level'],row['direction'],row['arm'],row['initial_ey_m'],row['initial_heading_deg'],0)
    LIB['write'](OUT/'phase_scores.csv',rows)
    LIB['write'](OUT/'mirror_pairs.csv',pairs)
    audit = dict(scored_trajectories=len(rows),mirror_pairs=len(pairs),completed=sum(r['completed'] for r in rows),
                 operational_pass=sum(r['accepted'] for r in rows),faults=sum(r['fault_count'] for r in rows),
                 fallbacks=sum(r['fallback_count'] for r in rows),actuator_violations=sum(r['actuator_violations'] for r in rows),
                 scored_control_ticks=sum(sum(r[p+'_ticks'] for p in PHASES) for r in rows),
                 raw_force_samples=sum(r['raw_environment_samples'] for r in rows),raw_truth_samples=sum(r['raw_truth_samples'] for r in rows),
                 zero_force_and_load_checked=True,vehicle_mass_kg=7800,verified_policy_sha256=POLICY_HASH,
                 radius_m=RADIUS,arc_length_m=ARC_LENGTH,path_length_m=2*LEAD+ARC_LENGTH,
                 final_heading_change_deg={'L':90,'R':-90},measurement='header center',
                 max_reference_reconstruction_error=max(r['max_reference_error'] for r in rows),
                 max_ey_reconstruction_error_m=max(r['max_ey_reconstruction_error_m'] for r in rows),
                 max_heading_reconstruction_error_rad=max(r['max_heading_reconstruction_error_rad'] for r in rows))
    tmp = OUT/'independent_audit.tmp'
    tmp.write_text(json.dumps(audit, indent=2)+'\n')
    tmp.replace(OUT/'independent_audit.json')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--partial',action='store_true',help='Inspect completed simulations without exporting partial results.')
    main(parser.parse_args().partial)
