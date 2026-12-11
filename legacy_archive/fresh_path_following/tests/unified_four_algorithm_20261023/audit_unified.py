"""Independent pure-Python audit of the unified four-algorithm test (no numpy,
no MATLAB). Recomputes every case's metrics from the exported series CSV,
reconstructs lateral/heading error from the Truth pose and the exported
reference pose, re-checks all recorded hashes and writes comparison.csv and
audit.json into the results directory."""
from pathlib import Path
import csv
import hashlib
import json
import math
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
WORKSPACE = ROOT.parent
OUT = ROOT / 'results/unified_four_algorithm_20261023'
TOL = 1e-9


def read(p):
    return json.loads(Path(p).read_text())


def digest(p):
    h = hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def table(p):
    with open(p, encoding='utf-8-sig') as f:
        return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]


def rms(a):
    return math.sqrt(sum(x * x for x in a) / len(a)) if a else float('nan')


def p95(a):
    s = sorted(a); h = (len(s) - 1) * .95; lo = math.floor(h); hi = min(lo + 1, len(s) - 1)
    return s[lo] + (h - lo) * (s[hi] - s[lo])


def unwrap(a):
    out = [a[0]]; off = 0.0
    for i in range(1, len(a)):
        d = a[i] - a[i - 1]
        if d > math.pi:
            off -= 2 * math.pi * round(d / (2 * math.pi))
        elif d < -math.pi:
            off += 2 * math.pi * round(-d / (2 * math.pi))
        out.append(a[i] + off)
    return out


def interp(t, tx, fx):
    out, j = [], 0
    for ti in t:
        if ti <= tx[0]:
            out.append(fx[0]); continue
        if ti >= tx[-1]:
            out.append(fx[-1]); continue
        while tx[j + 1] < ti:
            j += 1
        a = (ti - tx[j]) / (tx[j + 1] - tx[j]) if tx[j + 1] > tx[j] else 0.0
        out.append(fx[j] + a * (fx[j + 1] - fx[j]))
    return out


def close(a, b):
    if a is None or b is None:
        return (a is None) == (b is None) or (isinstance(a, float) and math.isnan(a)) or \
            (isinstance(b, float) and math.isnan(b))
    if isinstance(a, float) and math.isnan(a):
        return b is None or math.isnan(b)
    return abs(a - b) <= TOL


def main():
    started = time.time()
    manifest = read(OUT / 'manifest.json')
    closed = read(OUT / 'numerical_work_closed.json')
    rows, failures, max_metric, max_truth = [], [], 0.0, 0.0
    for e in manifest:
        case = OUT / f"case_{e['case_id']:03d}"
        if not (case / 'summary.json').is_file():
            continue
        s = read(case / 'summary.json')
        row = {'case_id': e['case_id'], 'condition': e['condition'], 'scene': e['scene'], 'arm': e['arm'],
               'path_id': s.get('path_id'), 'speed_mps': s.get('speed_mps'),
               'execution_status': s.get('execution_status'), 'analysis_status': s.get('analysis_status')}
        if s.get('analysis_status') != 'COMPLETED':
            rows.append(row); continue
        ts = table(case / 'series.csv')
        ey = [r['ey_truth_m'] for r in ts]; ep = [r['epsi_truth_rad'] for r in ts]
        expected = {
            'full_rmse_m': rms(ey),
            'first10_rmse_m': rms([r['ey_truth_m'] for r in ts if r['time_from_score_start_s'] <= 10 + 1e-9]),
            'after15_rmse_m': rms([r['ey_truth_m'] for r in ts if r['s_truth_m'] >= 15]),
            'peak_m': max(abs(x) for x in ey),
            'heading_rmse_deg': math.degrees(rms(ep)),
        }
        extra = s['extra']
        expected_extra = {
            'ey_p95_abs_m': p95([abs(x) for x in ey]),
            'straight': rms([r['ey_truth_m'] for r in ts if abs(r['kappa_per_m']) < 1e-12]),
            'curve': rms([r['ey_truth_m'] for r in ts if abs(r['kappa_per_m']) >= 1e-12]),
        }
        recorded = {k: s[k] for k in expected}
        recorded_extra = {'ey_p95_abs_m': extra['ey_p95_abs_m'], 'straight': extra['straight']['ey_rmse_m'],
                          'curve': extra['curve']['ey_rmse_m']}
        if e['condition_index'] == 3:
            win = [r['ey_truth_m'] for r in ts if 45 <= r['t_s'] * s['speed_mps'] <= 55]
            expected_extra['post'] = rms(win) if win else float('nan')
            recorded_extra['post'] = extra['post_disturbance_rmse_m']
        for k in expected:
            err = abs(expected[k] - recorded[k]); max_metric = max(max_metric, err)
            if err > TOL:
                failures.append(f"case {e['case_id']} {k} differs by {err:.3e}")
        for k in expected_extra:
            if not close(expected_extra[k], recorded_extra[k]):
                failures.append(f"case {e['case_id']} {k} recorded {recorded_extra[k]} vs {expected_extra[k]}")
            elif recorded_extra[k] is not None and not math.isnan(expected_extra[k]):
                max_metric = max(max_metric, abs(expected_extra[k] - recorded_extra[k]))
        tr = table(case / 'truth.csv'); tx = [r['t_s'] for r in tr]; t = [r['t_s'] for r in ts]
        x = interp(t, tx, [r['x_m'] for r in tr]); y = interp(t, tx, [r['y_m'] for r in tr])
        psi = interp(t, tx, unwrap([r['psi_rad'] for r in tr])); lr = interp(t, tx, [r['lr_m'] for r in tr])
        cp = s['control_point_x_m']
        for i, r in enumerate(ts):
            xc = x[i] + (cp - lr[i]) * math.cos(psi[i]); yc = y[i] + (cp - lr[i]) * math.sin(psi[i])
            e_y = -(xc - r['ref_x_m']) * math.sin(r['ref_psi_rad']) + (yc - r['ref_y_m']) * math.cos(r['ref_psi_rad'])
            e_p = math.atan2(math.sin(psi[i] - r['ref_psi_rad']), math.cos(psi[i] - r['ref_psi_rad']))
            max_truth = max(max_truth, abs(e_y - r['ey_truth_m']), abs(e_p - r['epsi_truth_rad']))
        mhe = s.get('mhe') or {}
        row.update({'outcome': s['outcome'], 'termination': s['termination'],
                    'operational_pass': s['operational_pass'], 'completion_percent': s['completion_percent'],
                    'full_rmse_m': s['full_rmse_m'], 'ey_p95_abs_m': extra['ey_p95_abs_m'], 'peak_m': s['peak_m'],
                    'heading_rmse_deg': s['heading_rmse_deg'], 'first10_rmse_m': s['first10_rmse_m'],
                    'after15_rmse_m': s['after15_rmse_m'], 'straight_rmse_m': extra['straight']['ey_rmse_m'],
                    'curve_rmse_m': extra['curve']['ey_rmse_m'],
                    'post_disturbance_rmse_m': extra.get('post_disturbance_rmse_m'),
                    'fault_count': s['fault_count'], 'fallback_count': s['fallback_count'],
                    'constraint_violations': sum(s[k] for k in ('command_angle_violations', 'command_rate_violations',
                                                                'physical_angle_violations', 'physical_rate_violations')),
                    'command_peak_deg': s['command_peak_deg'], 'command_tv_deg_s': s['command_tv_deg_s'],
                    'alpha_mean': s.get('alpha_mean'), 'correction_rms_deg': s.get('correction_rms_deg'),
                    'rl_participation_verified': s.get('rl_participation_verified'),
                    'mhe_bound_hit_ticks': mhe.get('bound_hit_tick_count'),
                    'mhe_optimality_above_tolerance': mhe.get('optimality_above_tolerance_count'),
                    'mhe_nonpositive_exit': mhe.get('nonpositive_exit_count'),
                    'mhe_deadline_exceeded': mhe.get('deadline_exceeded_count'),
                    'mhe_solve_p95_ms': mhe.get('solve_time_p95_ms'), 'mhe_solve_max_ms': mhe.get('solve_time_max_ms'),
                    'simulation_seconds': s['simulation_seconds'], 'wall_seconds': s['wall_seconds']})
        rows.append(row)
    if max_truth > TOL:
        failures.append(f'truth reconstruction max error {max_truth:.3e}')
    hashes = {}
    for name in ('protected_after.json', 'frozen_sources.json', 'old_evidence_before.json', 'reference_sources.json'):
        items = read(OUT / name)
        bad = [i['path'] for i in items if digest(WORKSPACE / i['path']) != i['sha256']]
        hashes[name] = {'files': len(items), 'mismatches': len(bad), 'first': bad[:5]}
        if bad:
            failures.append(f'{name}: {len(bad)} hash mismatches')
    keys = list(dict.fromkeys([k for r in rows for k in r]))
    for r in rows:
        for k in keys:
            r.setdefault(k, '')
    with (OUT / 'comparison.csv').open('x', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    src = Path(__file__).read_text()
    audit = {'schema': 'UNIFIED_FOUR_ALGORITHM_AUDIT_V1', 'passed': not failures, 'failures': failures,
             'cases_with_summary': len(rows), 'cases_analyzed': sum(r.get('analysis_status') == 'COMPLETED' for r in rows),
             'max_metric_recalculation_error': max_metric, 'max_truth_reconstruction_error': max_truth,
             'tolerance': TOL, 'hashes': hashes, 'numerical_work_closed': closed,
             'reference_pose_note': 'reference pose at s_truth exported by MATLAB reference_path_eval; '
                                    'the audit independently recomputes the control point and error arithmetic',
             'audit_script_sha256': hashlib.sha256(src.encode()).hexdigest(),
             'matlab_runs': 0, 'vehicle_trajectories': 0, 'conclusion_allowed': False,
             'audit_seconds': time.time() - started}
    with (OUT / 'audit.json').open('x') as f:
        f.write(json.dumps(audit, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps({k: audit[k] for k in ('passed', 'cases_analyzed', 'max_metric_recalculation_error',
                                             'max_truth_reconstruction_error')}, indent=1))
    print('failures:', failures[:10])


if __name__ == '__main__':
    main()
