"""Read-only metrics and independent audit for the stage-4 matrix.

Usage: stage4_metrics.py <fresh_path_following root>
Arms F/MP x K0..K4 x 15 scenes (stage 4). References: RL (unified, condition 1), stage-2 A2/D2
(condition 1) and stage-3 F/MP (10 scenes, unblended reference, rate_rms gate).
Writes comparison.csv, aspects.json, aggregates.json, audit.json into the stage-4 results.
"""
import csv
import json
import sys
from pathlib import Path

ROOT = Path(sys.argv[1])
sys.path.insert(0, str(ROOT / 'tests/mhe_actuator_stage2'))
from stage2_metrics import aspects, rms  # noqa: E402

UNIFIED = ROOT / 'results/unified_four_algorithm_20261023'
STAGE2 = ROOT / 'results/mhe_actuator_stage2_20261024'
STAGE3 = ROOT / 'results/mhe_actuator_stage3_20261024'
OUT = ROOT / 'results/mhe_actuator_stage4_20261025'
LEVELS = ('K0', 'K1', 'K2', 'K3', 'K4')
SPEED = {n: (.8, 1.25, 2.0)[(n - 1) % 3] for n in range(1, 16)}
METRICS = ('full_rmse_m', 'straight_rms_m', 'mean_arc_rms_m', 'mean_abs_arc_bias_m', 'worst_exit_peak_m')


def cases():
    for e in json.loads((UNIFIED / 'manifest.json').read_text()):
        if e['arm'] == 'RL' and e['condition_index'] == 1:
            yield 'RL', 'REF', e['scene'], UNIFIED / f"case_{e['case_id']:03d}"
    for arm in ('A2', 'D2'):
        for n in range(1, 16):
            yield arm, 'REF', n, STAGE2 / 'matrix' / f'{arm.lower()}_c1_s{n:02d}'
    for d in sorted((STAGE3 / 'matrix').iterdir()):
        arm, level, scene = d.name.split('_')
        if arm in ('f', 'mp'):
            yield arm.upper() + '3', level.upper(), int(scene[1:]), d
    for d in sorted((OUT / 'matrix').iterdir()):
        if d.is_dir():
            arm, level, scene = d.name.split('_')
            yield arm.upper(), level.upper(), int(scene[1:]), d


def main():
    rows, asp = [], {}
    audit = {'cases': 0, 'max_abs_full_rmse_difference': 0.0, 'missing': []}
    for arm, level, n, d in cases():
        sp = d / 'summary.json'
        s = json.loads(sp.read_text()) if sp.exists() else {}
        if s.get('analysis_status') != 'COMPLETED' or not (d / 'series.csv').exists():
            audit['missing'].append(f'{arm}_{level}_s{n:02d}:{s.get("execution_status")}')
            continue
        r = list(csv.DictReader(open(d / 'series.csv')))
        t = [float(x['time_from_score_start_s']) for x in r]
        ey = [float(x['ey_truth_m']) for x in r]
        kap = [float(x['kappa_per_m']) for x in r]
        audit['max_abs_full_rmse_difference'] = max(audit['max_abs_full_rmse_difference'], abs(rms(ey) - s['full_rmse_m']))
        audit['cases'] += 1
        a = aspects(t, ey, kap)
        asp[f'{arm}|{level}|{n}'] = a
        ident = s.get('identification', {})
        rows.append({'arm': arm, 'level': level, 'scene': n, 'speed_mps': SPEED[n], 'path_id': s.get('path_id'),
                     'outcome': s.get('outcome'), 'full_rmse_m': s['full_rmse_m'], 'peak_m': s.get('peak_m'),
                     'conv_10cm_s': a['conv_10cm_s'], 'straight_rms_m': a['straight_rms_m'],
                     'mean_arc_rms_m': a['mean_arc_rms_m'], 'mean_abs_arc_bias_m': a['mean_abs_arc_bias_m'],
                     'worst_exit_peak_m': a['worst_exit_peak_m'], 'fallback_count': s.get('fallback_count'),
                     'fault_count': s.get('fault_count'), 'id_updates': ident.get('updates'),
                     'id_final_wn': ident.get('final_wn'), 'id_final_zeta': ident.get('final_zeta'),
                     'id_final_offset_deg': ident.get('final_offset_deg')})
    with open(OUT / 'comparison.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    (OUT / 'aspects.json').write_text(json.dumps(asp, indent=1) + '\n')
    key = {(r['arm'], r['level'], r['scene']): r for r in rows}

    def mean(v):
        v = [x for x in v if x is not None and x == x]
        return sum(v) / len(v) if v else float('nan')

    agg = {'by_level': {}, 'by_speed': {}, 'stage4_vs_stage3_pct': {}, 'final_k0_vs_references_cm': {}}
    for level in LEVELS:
        common = [n for n in range(1, 16) if all((a, lv, n) in key for a in ('F', 'MP') for lv in (level, 'K0'))]
        agg['by_level'][level] = {
            'scenes': len(common),
            **{a: 100 * mean([key[(a, level, n)]['full_rmse_m'] for n in common]) for a in ('F', 'MP')},
            **{f'{a}_vs_K0_pct': 100 * mean([key[(a, level, n)]['full_rmse_m'] / key[(a, 'K0', n)]['full_rmse_m'] - 1
                                             for n in common]) for a in ('F', 'MP')},
            'MP_vs_F_pct': 100 * mean([key[('MP', level, n)]['full_rmse_m'] / key[('F', level, n)]['full_rmse_m'] - 1
                                       for n in common])}
        agg['by_speed'][level] = {str(v): {a: {m: 100 * (mean([key[(a, level, n)][m] for n in common if SPEED[n] == v]) )
                                               for m in METRICS} for a in ('F', 'MP')} for v in (.8, 1.25, 2.0)}
        shared = [n for n in common if all((a + '3', level, n) in key for a in ('F', 'MP'))]
        agg['stage4_vs_stage3_pct'][level] = {
            str(v): {a: 100 * (mean([key[(a, level, n)]['full_rmse_m'] / key[(a + '3', level, n)]['full_rmse_m'] - 1
                                     for n in shared if SPEED[n] == v]) ) for a in ('F', 'MP')}
            for v in (.8, 2.0)}
    for v in (.8, 1.25, 2.0):
        refs = (('A2', 'REF'), ('D2', 'REF'), ('RL', 'REF'), ('F', 'K0'), ('MP', 'K0'))
        sel = [n for n in range(1, 16) if SPEED[n] == v and all((a, l, n) in key for a, l in refs)]
        agg['final_k0_vs_references_cm'][str(v) + f'_common{len(sel)}'] = {
            a: {m: 100 * (mean([key[(a, l, n)][m] for n in sel if (a, l, n) in key]) )
                for m in ('full_rmse_m', 'mean_arc_rms_m', 'worst_exit_peak_m')}
            for a, l in refs}
    (OUT / 'aggregates.json').write_text(json.dumps(agg, indent=1) + '\n')
    audit['missing_count'] = len(audit['missing'])
    (OUT / 'audit.json').write_text(json.dumps(audit, indent=1) + '\n')
    for level in LEVELS:
        b = agg['by_level'][level]
        if b['scenes']:
            print(f"{level} ({b['scenes']}): F {b['F']:.2f} MP {b['MP']:.2f} | vs K0 F {b['F_vs_K0_pct']:+.1f}% "
                  f"MP {b['MP_vs_K0_pct']:+.1f}% | MP vs F {b['MP_vs_F_pct']:+.1f}% | stage4 vs stage3 "
                  f"{agg['stage4_vs_stage3_pct'][level]}")
    print('final K0 vs references (full / arc / exit, cm):')
    for v, d in agg['final_k0_vs_references_cm'].items():
        print(f'  {v}: ' + '  '.join(f"{a} {x['full_rmse_m']:.1f}/{x['mean_arc_rms_m']:.1f}/{x['worst_exit_peak_m']:.1f}"
                                     for a, x in d.items()))
    print('audit', audit['cases'], 'max diff', audit['max_abs_full_rmse_difference'], 'missing', audit['missing'][:5])


if __name__ == '__main__':
    main()
