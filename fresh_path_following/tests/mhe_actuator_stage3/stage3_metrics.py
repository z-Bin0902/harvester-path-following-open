"""Read-only metrics and independent audit for the stage-3 mismatch study.

Usage: stage3_metrics.py <fresh_path_following root>
Arms F/M/MP x mismatch K0..K4 x 10 scenes (stage-3 matrix); references: RL (unified, condition 1)
and stage-2 A2/D2 (condition 1, no steady-state reference). Truth e_y from each case's series.csv.
Writes comparison.csv, aspects.json, aggregates.json, audit.json into the stage-3 results.
"""
import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path(sys.argv[1])
sys.path.insert(0, str(ROOT / 'tests/mhe_actuator_stage2'))
from stage2_metrics import aspects, rms  # noqa: E402  (same three-aspect definitions as stage 2)

UNIFIED = ROOT / 'results/unified_four_algorithm_20261023'
STAGE2 = ROOT / 'results/mhe_actuator_stage2_20261024'
OUT = ROOT / 'results/mhe_actuator_stage3_20261024'
SCENES = (1, 3, 4, 6, 7, 9, 10, 12, 13, 15)
LEVELS = ('K0', 'K1', 'K2', 'K3', 'K4')
ARMS = ('F', 'M', 'MP')
SPEED = {n: (.8, 1.25, 2.0)[(n - 1) % 3] for n in range(1, 16)}
THETA_TRUE = [-20.4776149152542, -18.1373160677966, -10.7563862587893, -8.60510900703144]


def series(d):
    rows = list(csv.DictReader(open(d / 'series.csv')))
    return ([float(r['time_from_score_start_s']) for r in rows], [float(r['ey_truth_m']) for r in rows],
            [float(r['kappa_per_m']) for r in rows])


def theta_final(d):
    p = d / 'mhe_theta.csv'
    if not p.exists():
        return None
    rows = [r for r in csv.DictReader(open(p)) if float(r['valid']) > .5]
    if not rows:
        return None
    last = rows[-1]
    return [float(last[f'theta{i}']) / THETA_TRUE[i - 1] for i in range(1, 5)]


def cases():
    manifest = json.loads((UNIFIED / 'manifest.json').read_text())
    for e in manifest:
        if e['arm'] == 'RL' and e['condition_index'] == 1 and e['scene'] in SCENES:
            yield 'RL', 'REF', e['scene'], UNIFIED / f"case_{e['case_id']:03d}"
    for arm in ('A2', 'D2'):
        for n in SCENES:
            yield arm, 'REF', n, STAGE2 / 'matrix' / f'{arm.lower()}_c1_s{n:02d}'
    for d in sorted((OUT / 'matrix').iterdir()):
        if d.is_dir():
            arm, level, scene = d.name.split('_')
            yield arm.upper(), level.upper(), int(scene[1:]), d


def main():
    rows, asp = [], {}
    audit = {'cases': 0, 'max_abs_full_rmse_difference': 0.0, 'missing': []}
    for arm, level, n, d in cases():
        sp = d / 'summary.json'
        if not sp.exists():
            audit['missing'].append(f'{arm}_{level}_s{n:02d}')
            continue
        s = json.loads(sp.read_text())
        if s.get('analysis_status') != 'COMPLETED' or not (d / 'series.csv').exists():
            audit['missing'].append(f'{arm}_{level}_s{n:02d}:{s.get("execution_status")}')
            continue
        t, ey, kap = series(d)
        audit['max_abs_full_rmse_difference'] = max(audit['max_abs_full_rmse_difference'], abs(rms(ey) - s['full_rmse_m']))
        audit['cases'] += 1
        a = aspects(t, ey, kap)
        asp[f'{arm}|{level}|{n}'] = a
        ident = s.get('identification', {})
        th = theta_final(d) if arm in ('M', 'MP', 'D2') else None
        rows.append({'arm': arm, 'level': level, 'scene': n, 'speed_mps': SPEED[n], 'path_id': s.get('path_id'),
                     'outcome': s.get('outcome'), 'full_rmse_m': s['full_rmse_m'], 'peak_m': s.get('peak_m'),
                     'p95_abs_m': s['extra']['ey_p95_abs_m'], 'conv_10cm_s': a['conv_10cm_s'],
                     'straight_rms_m': a['straight_rms_m'], 'mean_arc_rms_m': a['mean_arc_rms_m'],
                     'mean_abs_arc_bias_m': a['mean_abs_arc_bias_m'], 'worst_exit_peak_m': a['worst_exit_peak_m'],
                     'fallback_count': s.get('fallback_count'), 'fault_count': s.get('fault_count'),
                     'id_updates': ident.get('updates'), 'id_final_wn': ident.get('final_wn'),
                     'id_final_zeta': ident.get('final_zeta'), 'id_final_offset_deg': ident.get('final_offset_deg'),
                     'theta_ratio_final': ';'.join(f'{x:.3f}' for x in th) if th else ''})
    with open(OUT / 'comparison.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    (OUT / 'aspects.json').write_text(json.dumps(asp, indent=1) + '\n')
    key = {(r['arm'], r['level'], r['scene']): r for r in rows}
    agg = {'mean_full_rmse_cm': {}, 'change_vs_K0_pct': {}, 'MP_vs_F_pct': {}, 'by_speed': {}}

    def mean(vals):
        vals = [v for v in vals if v == v]
        return sum(vals) / len(vals) if vals else None
    for level in LEVELS:
        common = [n for n in SCENES if all((a, level, n) in key and (a, 'K0', n) in key for a in ARMS)]
        agg['mean_full_rmse_cm'][level] = {a: 100 * mean([key[(a, level, n)]['full_rmse_m'] for n in common])
                                           for a in ARMS} if common else {}
        agg['mean_full_rmse_cm'][level]['scenes'] = len(common)
        agg['change_vs_K0_pct'][level] = {a: 100 * mean([key[(a, level, n)]['full_rmse_m'] /
                                                          key[(a, 'K0', n)]['full_rmse_m'] - 1 for n in common])
                                          for a in ARMS} if common else {}
        agg['MP_vs_F_pct'][level] = 100 * mean([key[('MP', level, n)]['full_rmse_m'] /
                                                key[('F', level, n)]['full_rmse_m'] - 1 for n in common]) if common else None
        agg['by_speed'][level] = {}
        for v in (.8, 2.0):
            sel = [n for n in common if SPEED[n] == v]
            agg['by_speed'][level][str(v)] = {a: {m: (100 if m.endswith('_m') else 1) *
                                                     (mean([key[(a, level, n)][m] for n in sel]) or float('nan'))
                                                     for m in ('full_rmse_m', 'straight_rms_m', 'mean_arc_rms_m',
                                                               'mean_abs_arc_bias_m', 'worst_exit_peak_m')}
                                              for a in ARMS}
    ref = {}
    for v in (.8, 2.0):
        sel = [n for n in SCENES if SPEED[n] == v]
        ref[str(v)] = {a: {m: 100 * (mean([key[(a, l, n)][m] for n in sel if (a, l, n) in key]) or float('nan'))
                           for m in ('full_rmse_m', 'mean_arc_rms_m', 'mean_abs_arc_bias_m')}
                       for a, l in (('RL', 'REF'), ('A2', 'REF'), ('D2', 'REF'), ('F', 'K0'), ('M', 'K0'))}
    agg['steady_reference_effect_cm'] = ref
    (OUT / 'aggregates.json').write_text(json.dumps(agg, indent=1) + '\n')
    audit['missing_count'] = len(audit['missing'])
    (OUT / 'audit.json').write_text(json.dumps(audit, indent=1) + '\n')
    print('mean full RMSE (cm):')
    for level in LEVELS:
        m = agg['mean_full_rmse_cm'][level]
        if m.get('scenes'):
            print(f"  {level} ({m['scenes']} scenes): " + '  '.join(f"{a} {m[a]:.2f}" for a in ARMS) +
                  f"   change vs K0: " + ' '.join(f"{a} {agg['change_vs_K0_pct'][level][a]:+.1f}%" for a in ARMS) +
                  f"   MP vs F {agg['MP_vs_F_pct'][level]:+.1f}%")
    print('steady-reference effect (cm, full / arc RMS / |arc bias|):')
    for v, d in ref.items():
        print(f'  {v} m/s: ' + '  '.join(f"{a} {x['full_rmse_m']:.1f}/{x['mean_arc_rms_m']:.1f}/{x['mean_abs_arc_bias_m']:.1f}"
                                          for a, x in d.items()))
    print('audit', audit['cases'], 'cases, max |RMSE diff|', audit['max_abs_full_rmse_difference'], 'missing', audit['missing'])


if __name__ == '__main__':
    main()
