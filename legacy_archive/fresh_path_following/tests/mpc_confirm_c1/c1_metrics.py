"""Read-only metrics of the C1 confirmation (docs/MPC_CONFIRM_C1_PROTOCOL.md).

Usage: c1_metrics.py <fresh_path_following root>
Arms F, FG, MP5H, MPG on the 16 new scenes, K0..K4. At 2.0 m/s the rule switches stiffening off, so FG reuses
the F record and MPG the MP5H record of the same scene. Truth e_y from series.csv (Analysis only), windows as in
stage 5H. Freeze gate: regression passed, all 280 runs safe, and MPG <= MP5H in mean per-scene ratio at every
level. Writes comparison.csv and criteria.json into the C1 results.
"""
import csv, json, math, sys
from pathlib import Path

ROOT = Path(sys.argv[1])
OUT = ROOT / 'results/mpc_confirm_c1_20261028'
M1 = ROOT / 'results/mpc_firm_m1_20261027'
LEVELS = ('K0', 'K1', 'K2', 'K3', 'K4')
ARMS = ('F', 'FG', 'MP5H', 'MPG')
SPEED = {n: (.8, 1.0, 1.25, 2.0)[(n - 1) % 4] for n in range(1, 17)}
PATH = {n: ('left', 'right', 'S-bend', 'omega')[(n - 1) // 4] for n in range(1, 17)}
LOW = [n for n in range(1, 17) if SPEED[n] < 1.5]
FAST = [n for n in range(1, 17) if SPEED[n] > 1.5]
EXIT, INIT = 6.0, 6.0
WINDOWS = ('initial', 'straight', 'bend')
VIOLATIONS = ('command_angle_violations', 'command_rate_violations', 'physical_angle_violations',
              'physical_rate_violations')
PEAK_LIMIT_M = 0.441 + 0.10   # original double-omega 2.0 m/s MP5H K4 peak + 10 cm (report only)


def record(arm, lv, n):
    run = arm if SPEED[n] < 1.5 else {'FG': 'F', 'MPG': 'MP5H'}.get(arm, arm)
    return OUT / 'matrix' / f'{run.lower()}_{lv.lower()}_s{n:02d}', run != arm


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
    d, alias = record(arm, lv, n)
    p = d / 'summary.json'
    if not p.exists():
        return None
    s = json.loads(p.read_text())
    row = {'arm': arm, 'level': lv, 'scene': n, 'speed_mps': SPEED[n], 'path': PATH[n], 'record': d.name,
           'rule_alias': alias, 'path_id': s.get('path_id'), 'execution_status': s.get('execution_status'),
           'analysis_status': s.get('analysis_status'), 'outcome': s.get('outcome'),
           'fault_count': s.get('fault_count'), 'fallback_count': s.get('fallback_count'),
           'violations': sum((s.get(v) or 0) for v in VIOLATIONS),
           'full_rmse_m': s.get('full_rmse_m', float('nan')), 'peak_m': s.get('peak_m'),
           'command_tv_deg_s': s.get('command_tv_deg_s'),
           'mpc_solve_p95_s': (s.get('mpc_solve') or {}).get('p95_s'),
           'mpc_solve_max_s': (s.get('mpc_solve') or {}).get('max_s')}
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
    rows = [r for r in (case(a, lv, n) for a in ARMS for lv in LEVELS for n in range(1, 17)) if r is not None]
    keys = sorted({k for r in rows for k in r})
    with (OUT / 'comparison.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    key = {(r['arm'], r['level'], r['scene']): r for r in rows}
    have = lambda a, lv, ns: all((a, lv, n) in key for n in ns)
    full = lambda a, lv, n: key[(a, lv, n)]['full_rmse_m']
    rel = lambda a, b, lv, ns: (100 * mean([full(a, lv, n) / full(b, lv, n) - 1 for n in ns])
                                if have(a, lv, ns) and have(b, lv, ns) else float('nan'))
    runs = [r for r in rows if not r['rule_alias']]
    reg = json.loads((OUT / 'regression_summary.json').read_text()) if (OUT / 'regression_summary.json').exists() else {}
    c = {'rows': len(rows), 'complete': len(rows) == len(ARMS) * len(LEVELS) * 16,
         'runs': len(runs), 'runs_safe': sum(1 for r in runs if safe(r)),
         'runs_unsafe': [f"{r['arm']}|{r['level']}|{r['scene']}" for r in runs if not safe(r)],
         'regression_passed': reg.get('passed') is True}
    allsc = range(1, 17)
    c['mean_full_cm'] = {f'{a}|{lv}': 100 * mean([full(a, lv, n) for n in allsc if (a, lv, n) in key])
                         for a in ARMS for lv in LEVELS}
    c['mpg_vs_mp5h_pct'] = {lv: rel('MPG', 'MP5H', lv, allsc) for lv in LEVELS}
    c['mpg_vs_mp5h_low_pct'] = {lv: rel('MPG', 'MP5H', lv, LOW) for lv in LEVELS}
    c['mpg_wins_low'] = {lv: sum(full('MPG', lv, n) < full('MP5H', lv, n) for n in LOW if have('MPG', lv, [n])
                                 and have('MP5H', lv, [n])) for lv in LEVELS}
    c['mpg_worst_low_pct'] = {lv: max((100 * (full('MPG', lv, n) / full('MP5H', lv, n) - 1), n) for n in LOW
                                      if have('MPG', lv, [n]) and have('MP5H', lv, [n])) for lv in LEVELS}
    c['fg_vs_f_pct'] = {lv: rel('FG', 'F', lv, allsc) for lv in LEVELS}
    c['fg_vs_f_low_pct'] = {lv: rel('FG', 'F', lv, LOW) for lv in LEVELS}
    c['fg_wins_low'] = {lv: sum(full('FG', lv, n) < full('F', lv, n) for n in LOW if have('FG', lv, [n])
                                and have('F', lv, [n])) for lv in LEVELS}
    c['mp5h_vs_f_pct'] = {lv: rel('MP5H', 'F', lv, allsc) for lv in LEVELS}
    c['mpg_vs_fg_pct'] = {lv: rel('MPG', 'FG', lv, allsc) for lv in LEVELS}
    strong = {lv: min(('F', 'FG'), key=lambda a: c['mean_full_cm'][f'{a}|{lv}']) for lv in LEVELS}
    c['stronger_fixed'] = strong
    c['mpg_vs_stronger_fixed_pct'] = {lv: rel('MPG', strong[lv], lv, allsc) for lv in LEVELS}
    c['by_path_pct'] = {f'{cmp}|{p}|{lv}': rel(a, b, lv, [n for n in LOW if PATH[n] == p])
                        for cmp, a, b in (('MPG/MP5H', 'MPG', 'MP5H'), ('FG/F', 'FG', 'F'), ('MPG/FG', 'MPG', 'FG'))
                        for p in ('left', 'right', 'S-bend', 'omega') for lv in LEVELS}
    c['by_speed_pct'] = {f'{cmp}|{sp}|{lv}': rel(a, b, lv, [n for n in allsc if SPEED[n] == sp])
                         for cmp, a, b in (('MPG/MP5H', 'MPG', 'MP5H'), ('FG/F', 'FG', 'F'), ('MPG/FG', 'MPG', 'FG'),
                                           ('MP5H/F', 'MP5H', 'F'))
                         for sp in (.8, 1.0, 1.25, 2.0) for lv in LEVELS}
    c['window_means_cm'] = {f'{a}|{lv}|{g}|{w}': 100 * mean([key[(a, lv, n)][f'{w}_rms_m'] for n in ns if (a, lv, n) in key])
                            for a in ARMS for lv in LEVELS for w in WINDOWS for g, ns in (('low', LOW), ('2.0', FAST))}
    for m in ('peak_m', 'command_tv_deg_s', 'mpc_solve_p95_s'):
        c[f'{m}_mean'] = {f'{a}|{lv}': mean([key[(a, lv, n)][m] for n in allsc if (a, lv, n) in key]) for a in ARMS for lv in LEVELS}
    c['mpc_solve_max_s'] = max((r['mpc_solve_max_s'] for r in runs if r['mpc_solve_max_s'] is not None), default=float('nan'))
    c['peak_max_cm'] = {f'{a}|{lv}': 100 * max(key[(a, lv, n)]['peak_m'] for n in allsc if (a, lv, n) in key)
                        for a in ARMS for lv in LEVELS}
    c['omega_2p0_peak_cm'] = {f'{a}|{lv}': 100 * key[(a, lv, 16)]['peak_m'] for a in ('F', 'MP5H') for lv in LEVELS
                              if (a, lv, 16) in key}
    c['omega_2p0_mp5h_k4_peak_within_limit'] = (key[('MP5H', 'K4', 16)]['peak_m'] <= PEAK_LIMIT_M
                                                if ('MP5H', 'K4', 16) in key else None)
    m1 = json.loads((M1 / 'criteria.json').read_text())
    c['m1_reference'] = {k: m1[k] for k in ('mpg_vs_mp5h_pct', 'fg_vs_f_pct', 'mp5h_vs_f_pct', 'mpg_vs_fg_pct')}
    c['audit_max_abs_full_rmse_difference'] = max((abs(r['full_rms_series_m'] - r['full_rmse_m']) for r in rows
                                                   if 'full_rms_series_m' in r), default=float('nan'))
    c['gate_safe'] = c['runs'] == 280 and c['runs_safe'] == 280
    c['gate_no_level_worse'] = c['complete'] and all(v <= 0 for v in c['mpg_vs_mp5h_pct'].values())
    c['freeze'] = bool(c['regression_passed'] and c['gate_safe'] and c['gate_no_level_worse'])
    c['conclusion_allowed'] = False
    (OUT / 'criteria.json').write_text(json.dumps(c, indent=2) + '\n')
    show = {k: c[k] for k in ('rows', 'complete', 'runs', 'runs_safe', 'runs_unsafe', 'regression_passed', 'freeze',
                              'gate_safe', 'gate_no_level_worse', 'stronger_fixed', 'mpg_wins_low', 'fg_wins_low',
                              'mpg_worst_low_pct', 'omega_2p0_mp5h_k4_peak_within_limit', 'mpc_solve_max_s',
                              'audit_max_abs_full_rmse_difference')}
    for k in ('mpg_vs_mp5h_pct', 'fg_vs_f_pct', 'mp5h_vs_f_pct', 'mpg_vs_fg_pct'):
        show[k] = {lv: round(v, 2) for lv, v in c[k].items()}
    show['mean_full_cm'] = {k: round(v, 2) for k, v in c['mean_full_cm'].items()}
    print(json.dumps(show, indent=1))


if __name__ == '__main__':
    main()
