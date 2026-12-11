"""Read-only metrics of the M1 package (docs/MPC_FIRM_M1_PROTOCOL.md).

Usage: m1_metrics.py <fresh_path_following root>
Arms F (stage-4 records), FG (new at 0.8/1.25 m/s, F records at 2.0 m/s), MP5H (stage-5H records) and MPG (S1 c2
records at K0/K4, new at K1..K3, MP5H records at 2.0 m/s), K0..K4 x 15 scenes. Truth e_y from series.csv (Analysis
only), windows as in stage 5H. Writes comparison.csv and criteria.json into the M1 results.
"""
import csv, json, math, sys
from pathlib import Path

ROOT = Path(sys.argv[1])
S4 = ROOT / 'results/mhe_actuator_stage4_20261025/matrix'
S5H = ROOT / 'results/mhe_actuator_stage5h_20261026/matrix'
S1 = ROOT / 'results/mpc_weight_schedule_s1_20261027/sweep'
OUT = ROOT / 'results/mpc_firm_m1_20261027'
LEVELS = ('K0', 'K1', 'K2', 'K3', 'K4')
ARMS = ('F', 'FG', 'MP5H', 'MPG')
SPEED = {n: (.8, 1.25, 2.0)[(n - 1) % 3] for n in range(1, 16)}
LOW = [n for n in range(1, 16) if SPEED[n] < 1.5]
EXIT, INIT = 6.0, 6.0
WINDOWS = ('initial', 'straight', 'bend')
VIOLATIONS = ('command_angle_violations', 'command_rate_violations', 'physical_angle_violations',
              'physical_rate_violations')


def source(arm, lv, n):
    k = lv.lower()
    low = SPEED[n] < 1.5
    if arm == 'F' or (arm == 'FG' and not low):
        return S4 / f'f_{k}_s{n:02d}', 'stage4'
    if arm == 'FG':
        return OUT / 'matrix' / f'fg_{k}_s{n:02d}', 'm1'
    if arm == 'MP5H' or not low:
        return S5H / f'mp5h_{k}_s{n:02d}', 'stage5h'
    if lv in ('K0', 'K4'):
        return S1 / f'c2_{k}_s{n:02d}', 's1'
    return OUT / 'matrix' / f'mpg_{k}_s{n:02d}', 'm1'


def windows(path):
    r = list(csv.DictReader(open(path)))
    t = [float(x['time_from_score_start_s']) for x in r]
    ey = [float(x['ey_truth_m']) for x in r]
    k = [float(x['kappa_per_m']) for x in r]
    n = len(t); bends = []; i = 0
    while i < n:
        if abs(k[i]) > 1e-9:
            j = i
            while j + 1 < n and abs(k[j + 1]) > 1e-9:
                j += 1
            bends.append((i, j)); i = j + 1
        else:
            i += 1
    b0 = bends[0][0] if bends else n
    exits = [t[j] for _, j in bends]
    sq = {w: [] for w in WINDOWS}
    for m in range(n):
        if abs(k[m]) > 1e-9 or any(te < t[m] <= te + EXIT for te in exits):
            sq['bend'].append(ey[m] ** 2)
        elif m < b0 and t[m] < INIT:
            sq['initial'].append(ey[m] ** 2)
        else:
            sq['straight'].append(ey[m] ** 2)
    out = {f'{w}_rms_m': (math.sqrt(sum(v) / len(v)) if v else float('nan')) for w, v in sq.items()}
    out['full_rms_series_m'] = math.sqrt(sum(e * e for e in ey) / n)
    return out


def case(arm, lv, n):
    d, origin = source(arm, lv, n)
    p = d / 'summary.json'
    if not p.exists():
        return None
    s = json.loads(p.read_text())
    row = {'arm': arm, 'level': lv, 'scene': n, 'speed_mps': SPEED[n], 'origin': origin, 'record': d.name,
           'path_id': s.get('path_id'), 'execution_status': s.get('execution_status'), 'outcome': s.get('outcome'),
           'fault_count': s.get('fault_count'), 'fallback_count': s.get('fallback_count'),
           'violations': sum((s.get(v) or 0) for v in VIOLATIONS),
           'full_rmse_m': s.get('full_rmse_m', float('nan')), 'peak_m': s.get('peak_m'),
           'command_tv_deg_s': s.get('command_tv_deg_s')}
    if (d / 'series.csv').exists():
        row.update(windows(d / 'series.csv'))
    return row


def mean(v):
    v = [x for x in v if x is not None and x == x]
    return sum(v) / len(v) if v else float('nan')


def safe(r):
    return (r is not None and r['execution_status'] == 'COMPLETED' and r['outcome'] == 'SUCCESS'
            and (r['fault_count'] or 0) == 0 and (r['fallback_count'] or 0) == 0 and r['violations'] == 0)


def main():
    rows = [r for r in (case(a, lv, n) for a in ARMS for lv in LEVELS for n in range(1, 16)) if r is not None]
    keys = sorted({k for r in rows for k in r})
    with (OUT / 'comparison.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    key = {(r['arm'], r['level'], r['scene']): r for r in rows}
    full = lambda a, lv, n: key[(a, lv, n)]['full_rmse_m']
    rel = lambda a, b, lv, ns: 100 * mean([full(a, lv, n) / full(b, lv, n) - 1 for n in ns])
    new = [r for r in rows if r['origin'] == 'm1']
    c = {'rows': len(rows), 'complete': len(rows) == len(ARMS) * len(LEVELS) * 15,
         'new_cases': len(new), 'new_safe': sum(1 for r in new if safe(r)),
         'all_rows_safe': all(safe(r) for r in rows)}
    c['mean_full_cm'] = {f'{a}|{lv}': 100 * mean([full(a, lv, n) for n in range(1, 16)]) for a in ARMS for lv in LEVELS}
    c['mpg_vs_mp5h_pct'] = {lv: rel('MPG', 'MP5H', lv, range(1, 16)) for lv in LEVELS}
    c['mpg_vs_mp5h_low_pct'] = {lv: rel('MPG', 'MP5H', lv, LOW) for lv in LEVELS}
    c['mpg_wins_low'] = {lv: sum(full('MPG', lv, n) < full('MP5H', lv, n) for n in LOW) for lv in LEVELS}
    c['fg_vs_f_pct'] = {lv: rel('FG', 'F', lv, range(1, 16)) for lv in LEVELS}
    c['fg_vs_f_low_pct'] = {lv: rel('FG', 'F', lv, LOW) for lv in LEVELS}
    c['fg_wins_low'] = {lv: sum(full('FG', lv, n) < full('F', lv, n) for n in LOW) for lv in LEVELS}
    # MHE gain over the Fixed baseline: neither stiffened, both stiffened, and against the stronger Fixed arm.
    c['mp5h_vs_f_pct'] = {lv: rel('MP5H', 'F', lv, range(1, 16)) for lv in LEVELS}
    c['mpg_vs_fg_pct'] = {lv: rel('MPG', 'FG', lv, range(1, 16)) for lv in LEVELS}
    strong = {lv: min(('F', 'FG'), key=lambda a: c['mean_full_cm'][f'{a}|{lv}']) for lv in LEVELS}
    c['stronger_fixed'] = strong
    c['mpg_vs_stronger_fixed_pct'] = {lv: rel('MPG', strong[lv], lv, range(1, 16)) for lv in LEVELS}
    c['window_means_cm'] = {f'{a}|{lv}|{g}|{w}': 100 * mean([key[(a, lv, n)][f'{w}_rms_m'] for n in ns])
                            for a in ARMS for lv in LEVELS for w in WINDOWS
                            for g, ns in (('low', LOW), ('2.0', [3, 6, 9, 12, 15]))}
    for m in ('peak_m', 'command_tv_deg_s'):
        c[f'{m}_mean'] = {f'{a}|{lv}': mean([key[(a, lv, n)][m] for n in range(1, 16)]) for a in ARMS for lv in LEVELS}
    c['peak_max_cm'] = {f'{a}|{lv}': 100 * max(key[(a, lv, n)]['peak_m'] for n in range(1, 16)) for a in ARMS for lv in LEVELS}
    c['audit_max_abs_full_rmse_difference'] = max(abs(r['full_rms_series_m'] - r['full_rmse_m']) for r in rows
                                                  if 'full_rms_series_m' in r)
    c['gate_safe'] = c['new_cases'] == 80 and c['new_safe'] == 80
    c['gate_no_level_worse'] = all(v <= 0 for v in c['mpg_vs_mp5h_pct'].values())
    c['adopt_mpg'] = bool(c['complete'] and c['gate_safe'] and c['gate_no_level_worse'])
    c['conclusion_allowed'] = False
    (OUT / 'criteria.json').write_text(json.dumps(c, indent=2) + '\n')
    show = {k: c[k] for k in ('rows', 'complete', 'new_cases', 'new_safe', 'all_rows_safe', 'adopt_mpg',
                              'gate_safe', 'gate_no_level_worse', 'stronger_fixed', 'mpg_wins_low', 'fg_wins_low',
                              'audit_max_abs_full_rmse_difference')}
    for k in ('mpg_vs_mp5h_pct', 'fg_vs_f_pct', 'mp5h_vs_f_pct', 'mpg_vs_fg_pct', 'mpg_vs_stronger_fixed_pct'):
        show[k] = {lv: round(v, 2) for lv, v in c[k].items()}
    show['mean_full_cm'] = {k: round(v, 2) for k, v in c['mean_full_cm'].items()}
    print(json.dumps(show, indent=1))


if __name__ == '__main__':
    main()
