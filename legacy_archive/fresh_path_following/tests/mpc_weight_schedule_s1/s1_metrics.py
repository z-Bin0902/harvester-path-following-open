"""Read-only metrics of the RL-S stage S1 sweep (docs/RL_SCHEDULE_S1_PROTOCOL.md).

Usage: s1_metrics.py <fresh_path_following root>
Settings G1 (= stage-5H MP5H record), C05, C2, B2 at K0 and K4 x 15 scenes. Truth e_y from series.csv (Analysis
only), windows as in stage 5H. Gate: per-scene best setting improves the mean full RMS by <= -5 % at K0 or K4, and
every selected non-baseline setting is SUCCESS with zero fallback and zero angle/rate violations.
Writes comparison.csv and criteria.json into the S1 results.
"""
import csv, json, math, sys
from pathlib import Path

ROOT = Path(sys.argv[1])
S5H = ROOT / 'results/mhe_actuator_stage5h_20261026/matrix'
OUT = ROOT / 'results/mpc_weight_schedule_s1_20261027'
LEVELS = ('K0', 'K4')
SETTINGS = ('G1', 'C05', 'C2', 'B2')
SPEED = {n: (.8, 1.25, 2.0)[(n - 1) % 3] for n in range(1, 16)}
EXIT, INIT = 6.0, 6.0
WINDOWS = ('initial', 'straight', 'bend')
VIOLATIONS = ('command_angle_violations', 'command_rate_violations', 'physical_angle_violations',
              'physical_rate_violations')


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


def case(d, setting, level, n):
    p = d / 'summary.json'
    if not p.exists():
        return None
    s = json.loads(p.read_text())
    row = {'setting': setting, 'level': level, 'scene': n, 'speed_mps': SPEED[n], 'path_id': s.get('path_id'),
           'execution_status': s.get('execution_status'), 'outcome': s.get('outcome'),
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
    rows = []
    for level in LEVELS:
        for n in range(1, 16):
            rows.append(case(S5H / f'mp5h_{level.lower()}_s{n:02d}', 'G1', level, n))
            for s in SETTINGS[1:]:
                rows.append(case(OUT / 'sweep' / f'{s.lower()}_{level.lower()}_s{n:02d}', s, level, n))
    rows = [r for r in rows if r is not None]
    keys = sorted({k for r in rows for k in r})
    with (OUT / 'comparison.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    key = {(r['setting'], r['level'], r['scene']): r for r in rows}
    full = lambda s, lv, n: key[(s, lv, n)]['full_rmse_m'] if (s, lv, n) in key else float('nan')
    rel = lambda s, lv, n: full(s, lv, n) / full('G1', lv, n) - 1
    sweep = [r for r in rows if r['setting'] != 'G1']
    c = {'sweep_cases': len(sweep), 'sweep_safe': sum(1 for r in sweep if safe(r)),
         'sweep_success': sum(1 for r in sweep if r['execution_status'] == 'COMPLETED' and r['outcome'] == 'SUCCESS')}
    avail = lambda lv, n: [s for s in SETTINGS if (s, lv, n) in key]
    c['change_pct'] = {f'{s}|{lv}|{g}': 100 * mean([rel(s, lv, n) for n in ns if (s, lv, n) in key])
                       for s in SETTINGS[1:] for lv in LEVELS
                       for g, ns in (('all', range(1, 16)), ('0.8', [1, 4, 7, 10, 13]), ('1.25', [2, 5, 8, 11, 14]),
                                     ('2.0', [3, 6, 9, 12, 15]))}
    # Gate: per-scene, per-level best setting.
    oracle = {}
    for lv in LEVELS:
        pick = {n: min(avail(lv, n), key=lambda s: full(s, lv, n)) for n in range(1, 16)}
        oracle[lv] = {'picks': pick, 'change_pct': 100 * mean([rel(pick[n], lv, n) for n in range(1, 16)]),
                      'selected_safe': all(safe(key[(pick[n], lv, n)]) for n in range(1, 16) if pick[n] != 'G1')}
    c['oracle_per_level'] = oracle
    # Reported: per-scene best shared by K0 and K4 (level unknown to a scheduler).
    shared = {n: min([s for s in SETTINGS if all((s, lv, n) in key for lv in LEVELS)],
                     key=lambda s: sum(rel(s, lv, n) for lv in LEVELS)) for n in range(1, 16)}
    c['oracle_shared'] = {'picks': shared, **{f'change_pct_{lv}': 100 * mean([rel(shared[n], lv, n) for n in range(1, 16)])
                                              for lv in LEVELS}}
    # Reported: speed lookup table shared by K0 and K4.
    table = {}
    for sp in (.8, 1.25, 2.0):
        ns = [n for n in range(1, 16) if SPEED[n] == sp]
        ok = [s for s in SETTINGS if all((s, lv, n) in key for lv in LEVELS for n in ns)]
        table[str(sp)] = min(ok, key=lambda s: sum(rel(s, lv, n) for lv in LEVELS for n in ns))
    c['speed_table'] = {'picks': table, **{f'change_pct_{lv}': 100 * mean([rel(table[str(SPEED[n])], lv, n)
                                                                        for n in range(1, 16)]) for lv in LEVELS}}
    best_lv = min(LEVELS, key=lambda lv: oracle[lv]['change_pct'])
    o, t = oracle[best_lv]['change_pct'], c['speed_table'][f'change_pct_{best_lv}']
    c['table_share_of_oracle_gain'] = (t / o) if o < 0 else float('nan')
    c['window_means_m'] = {f'{s}|{lv}|{g}|{w}': mean([key[(s, lv, n)][f'{w}_rms_m'] for n in ns if (s, lv, n) in key])
                           for s in SETTINGS for lv in LEVELS for w in WINDOWS
                           for g, ns in (('all', range(1, 16)), ('low', [n for n in SPEED if SPEED[n] < 1.5]),
                                         ('2.0', [3, 6, 9, 12, 15]))}
    for m in ('peak_m', 'command_tv_deg_s', 'mpc_solve_p95_s', 'mpc_solve_max_s'):
        f = max if m == 'mpc_solve_max_s' else mean
        c[f'{m}_by_setting'] = {f'{s}|{lv}': f([key[(s, lv, n)][m] for n in range(1, 16) if (s, lv, n) in key
                                                and key[(s, lv, n)][m] is not None] or [float('nan')])
                                for s in SETTINGS for lv in LEVELS}
    c['audit_max_abs_full_rmse_difference'] = max(abs(r['full_rms_series_m'] - r['full_rmse_m']) for r in rows
                                                  if 'full_rms_series_m' in r)
    c['gate_gain'] = any(oracle[lv]['change_pct'] <= -5 for lv in LEVELS)
    c['gate_safe'] = all(oracle[lv]['selected_safe'] for lv in LEVELS if oracle[lv]['change_pct'] <= -5) if c['gate_gain'] else None
    c['go_s2'] = bool(c['gate_gain'] and c['gate_safe'])
    c['recommend_table_over_rl'] = bool(c['go_s2'] and c['table_share_of_oracle_gain'] >= .8)
    c['conclusion_allowed'] = False
    (OUT / 'criteria.json').write_text(json.dumps(c, indent=2) + '\n')
    show = {k: c[k] for k in ('sweep_cases', 'sweep_safe', 'sweep_success', 'go_s2', 'gate_gain', 'gate_safe',
                              'table_share_of_oracle_gain', 'recommend_table_over_rl',
                              'audit_max_abs_full_rmse_difference')}
    show['oracle'] = {lv: round(oracle[lv]['change_pct'], 2) for lv in LEVELS}
    show['speed_table'] = c['speed_table']
    show['change_all'] = {k: round(v, 2) for k, v in c['change_pct'].items() if k.endswith('|all')}
    print(json.dumps(show, indent=1))


if __name__ == '__main__':
    main()
