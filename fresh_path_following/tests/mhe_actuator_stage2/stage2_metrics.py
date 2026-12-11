"""Read-only P6 metrics and independent audit for the stage-2 package.

Usage: stage2_metrics.py <fresh_path_following root>
Reads the sealed unified records (RL, A, D, FUSION) and the stage-2 matrix (A2, D2, FUSION2);
writes comparison.csv, aspects.json, aggregates.json and audit.json into the stage-2 results.
Three aspects per case, from series.csv (Truth e_y on the scoring window):
  initial convergence (10/5 cm hold until the first bend, undershoot), steady straight error
  (kappa=0, t>=6 s, outside 6 s after any bend exit), per-bend arc RMS/max/mean/std, exit peak, settle.
"""
import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path(sys.argv[1])
UNIFIED = ROOT / 'results/unified_four_algorithm_20261023'
OUT = ROOT / 'results/mhe_actuator_stage2_20261024'
EXIT_S, STRAIGHT_FROM_S = 6.0, 6.0
ARMS = ['A', 'A2', 'D', 'D2', 'FUSION', 'FUSION2', 'RL']


def rms(v):
    return math.sqrt(sum(x * x for x in v) / len(v)) if v else float('nan')


def hold_from(t, ey, start, stop, tol):
    for i in range(start, stop):
        if all(abs(ey[m]) <= tol for m in range(i, stop)):
            return t[i]
    return float('nan')


def aspects(t, ey, kap):
    n = len(t)
    bends, i = [], 0
    while i < n:
        if abs(kap[i]) > 1e-9:
            j = i
            while j + 1 < n and abs(kap[j + 1]) > 1e-9:
                j += 1
            bends.append((i, j))
            i = j + 1
        else:
            i += 1
    b0 = bends[0][0] if bends else n
    out = {'bend_count': len(bends), 'conv_10cm_s': hold_from(t, ey, 0, b0, .10),
           'conv_5cm_s': hold_from(t, ey, 0, b0, .05), 'initial_undershoot_m': min(ey[:b0]) if b0 else float('nan')}
    exits = [(t[j], bends[k + 1][0] if k + 1 < len(bends) else n) for k, (_, j) in enumerate(bends)]
    straight = [ey[m] for m in range(n) if abs(kap[m]) <= 1e-9 and t[m] >= STRAIGHT_FROM_S - 1e-9 and
                not any(te < t[m] <= te + EXIT_S for te, _ in exits)]
    out['straight_rms_m'] = rms(straight)
    out['straight_maxabs_m'] = max((abs(x) for x in straight), default=float('nan'))
    per = []
    for k, (i0, i1) in enumerate(bends):
        arc = ey[i0:i1 + 1]
        mean = sum(arc) / len(arc)
        stop = min(exits[k][1], next((m for m in range(i1 + 1, n) if t[m] > t[i1] + EXIT_S), n))
        window = ey[i1 + 1:stop]
        settle = hold_from(t, ey, i1 + 1, stop, .05) if window else float('nan')
        per.append({'arc_rms_m': rms(arc), 'arc_maxabs_m': max(abs(x) for x in arc), 'arc_mean_m': mean,
                    'arc_std_m': math.sqrt(sum((x - mean) ** 2 for x in arc) / len(arc)),
                    'exit_peak_m': max((abs(x) for x in window), default=float('nan')),
                    'exit_settle_5cm_s': settle - t[i1] if settle == settle else float('nan')})
    out['bends'] = per
    for key in ('arc_rms_m', 'arc_maxabs_m', 'arc_std_m', 'exit_peak_m', 'exit_settle_5cm_s'):
        vals = [b[key] for b in per if b[key] == b[key]]
        out['mean_' + key] = sum(vals) / len(vals) if vals else float('nan')
        out['worst_' + key] = max(vals) if vals else float('nan')
    out['mean_abs_arc_bias_m'] = sum(abs(b['arc_mean_m']) for b in per) / len(per) if per else float('nan')
    out['bend_region_rms_m'] = rms(ey[bends[0][0]:]) if bends else float('nan')
    return out


def series(path):
    rows = list(csv.DictReader(open(path)))
    return ([float(r['time_from_score_start_s']) for r in rows], [float(r['ey_truth_m']) for r in rows],
            [float(r['kappa_per_m']) for r in rows])


def cases():
    manifest = json.loads((UNIFIED / 'manifest.json').read_text())
    for e in manifest:
        if e['arm'] in ('RL', 'A', 'D', 'FUSION'):
            yield e['arm'], e['condition_index'], e['scene'], UNIFIED / f"case_{e['case_id']:03d}"
    for d in sorted((OUT / 'matrix').iterdir()):
        if d.is_dir() and (d / 'summary.json').exists():
            arm, cond, scene = d.name.rsplit('_c', 1)[0].upper(), int(d.name.split('_c')[-1][0]), int(d.name[-2:])
            yield arm, cond, scene, d


def main():
    rows, asp, audit = [], {}, {'max_abs_full_rmse_difference': 0.0, 'cases': 0, 'missing': []}
    for arm, cond, scene, d in cases():
        s = json.loads((d / 'summary.json').read_text())
        if s.get('analysis_status') != 'COMPLETED' or not (d / 'series.csv').exists():
            audit['missing'].append(f'{arm}_c{cond}_s{scene:02d}')
            continue
        t, ey, kap = series(d / 'series.csv')
        recomputed = rms(ey)
        audit['max_abs_full_rmse_difference'] = max(audit['max_abs_full_rmse_difference'],
                                                    abs(recomputed - s['full_rmse_m']))
        audit['cases'] += 1
        a = aspects(t, ey, kap)
        asp[f'{arm}|{cond}|{scene}'] = a
        mhe = s.get('mhe', {})
        rows.append({'arm': arm, 'condition': cond, 'scene': scene, 'path_id': s.get('path_id'),
                     'speed_mps': s.get('speed_mps'), 'outcome': s.get('outcome'),
                     'operational_pass': s.get('operational_pass'), 'full_rmse_m': s['full_rmse_m'],
                     'p95_abs_m': s['extra']['ey_p95_abs_m'], 'peak_m': s.get('peak_m'),
                     'straight_rmse_m': s['extra']['straight']['ey_rmse_m'],
                     'curve_rmse_m': s['extra']['curve']['ey_rmse_m'], 'heading_rmse_deg': s.get('heading_rmse_deg'),
                     'fallback_count': s.get('fallback_count'), 'fault_count': s.get('fault_count'),
                     'mhe_bound_hits': mhe.get('bound_hit_tick_count') if isinstance(mhe, dict) else None,
                     'wall_seconds': s.get('wall_seconds'), 'conv_10cm_s': a['conv_10cm_s'],
                     'straight_rms_m': a['straight_rms_m'], 'mean_arc_rms_m': a['mean_arc_rms_m'],
                     'worst_exit_peak_m': a['worst_exit_peak_m'], 'mean_exit_settle_5cm_s': a['mean_exit_settle_5cm_s'],
                     'bend_region_rms_m': a['bend_region_rms_m']})
    rows.sort(key=lambda r: (r['condition'], r['scene'], ARMS.index(r['arm'])))
    with open(OUT / 'comparison.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    (OUT / 'aspects.json').write_text(json.dumps(asp, indent=1) + '\n')
    agg = {}
    key = {(r['arm'], r['condition'], r['scene']): r for r in rows}
    for cond in (1, 2, 3):
        agg[cond] = {}
        common = [n for n in range(1, 16) if all((a, cond, n) in key for a in ARMS)]
        agg[cond]['common_scenes'] = common
        for arm in ARMS:
            v = [key[(arm, cond, n)]['full_rmse_m'] for n in common]
            agg[cond][arm] = {'n': len(v), 'mean_full_rmse_m': sum(v) / len(v) if v else None}
        for new, old in (('A2', 'A'), ('D2', 'D'), ('FUSION2', 'FUSION')):
            ch = [key[(new, cond, n)]['full_rmse_m'] / key[(old, cond, n)]['full_rmse_m'] - 1
                  for n in range(1, 16) if (new, cond, n) in key and (old, cond, n) in key]
            agg[cond][f'{new}_vs_{old}'] = {'n': len(ch), 'mean_change': sum(ch) / len(ch) if ch else None,
                                             'better': sum(c < -.01 for c in ch), 'worse': sum(c > .01 for c in ch),
                                             'min': min(ch) if ch else None, 'max': max(ch) if ch else None}
        best = {}
        for n in range(1, 16):
            cand = [(key[(a, cond, n)]['full_rmse_m'], a) for a in ('A2', 'D2', 'FUSION2', 'RL') if (a, cond, n) in key]
            if len(cand) == 4:
                b = min(cand)[1]
                best[b] = best.get(b, 0) + 1
        agg[cond]['best_count_new_four'] = best
    (OUT / 'aggregates.json').write_text(json.dumps(agg, indent=1) + '\n')
    audit['missing_count'] = len(audit['missing'])
    (OUT / 'audit.json').write_text(json.dumps(audit, indent=1) + '\n')
    for cond in (1, 2, 3):
        print(f'condition {cond} (common scenes {len(agg[cond]["common_scenes"])}): ' + '  '.join(f"{a} {100 * agg[cond][a]['mean_full_rmse_m']:.2f}"
                                                for a in ARMS if agg[cond][a]['mean_full_rmse_m'] is not None))
        for p in ('A2_vs_A', 'D2_vs_D', 'FUSION2_vs_FUSION'):
            x = agg[cond][p]
            if x['n']:
                print(f"   {p}: mean {100 * x['mean_change']:+.1f}%  better {x['better']} worse {x['worse']} "
                      f"range [{100 * x['min']:+.1f}%, {100 * x['max']:+.1f}%] (n={x['n']})")
        print('   best among new four:', agg[cond]['best_count_new_four'])
    print('audit', audit['cases'], 'cases; max |full RMSE diff|', audit['max_abs_full_rmse_difference'],
          'missing', audit['missing_count'])


if __name__ == '__main__':
    main()
