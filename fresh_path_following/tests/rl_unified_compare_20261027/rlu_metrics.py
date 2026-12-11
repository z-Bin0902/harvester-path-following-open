"""Read-only metrics of the RL-U comparison (docs/RL_UNIFIED_COMPARE_PROTOCOL.md).

Usage: rlu_metrics.py <fresh_path_following root>
Arms F, MP (stage-4 records) and MP5H (stage 5H), K0..K4 x 15 scenes, and the new frozen-RL runs (one per scene;
K levels only change the MPC controllers). Truth e_y from series.csv (Analysis only), split into initial
(t<6 s before the first bend), steady straight and bend (+6 s exit) windows as in stage 5H.
Writes comparison.csv and summary.json into the RL-U results.
"""
import csv, json, math, sys
from pathlib import Path

ROOT = Path(sys.argv[1])
S4 = ROOT / 'results/mhe_actuator_stage4_20261025/matrix'
S5H = ROOT / 'results/mhe_actuator_stage5h_20261026/matrix'
OUT = ROOT / 'results/rl_unified_compare_20261027'
LEVELS = ('K0', 'K1', 'K2', 'K3', 'K4')
SPEED = {n: (.8, 1.25, 2.0)[(n - 1) % 3] for n in range(1, 16)}
EXIT, INIT = 6.0, 6.0
WINDOWS = ('initial', 'straight', 'bend')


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


def case(d, arm, level, n):
    s = json.loads((d / 'summary.json').read_text())
    row = {'arm': arm, 'level': level, 'scene': n, 'speed_mps': SPEED[n], 'path_id': s.get('path_id'),
           'execution_status': s.get('execution_status'), 'outcome': s.get('outcome'),
           'fault_count': s.get('fault_count'), 'full_rmse_m': s.get('full_rmse_m', float('nan')),
           'peak_m': s.get('peak_m'), 'command_tv_deg_s': s.get('command_tv_deg_s'),
           'command_peak_deg': s.get('command_peak_deg'), 'actual_rate_peak_deg_s': s.get('actual_rate_peak_deg_s')}
    if arm == 'RL':
        rep = s.get('reproduction', {})
        row.update(reproduction_passed=rep.get('passed'), reproduction_max_abs=rep.get('max_abs_difference'))
    row.update(windows(d / 'series.csv'))
    return row


def mean(v):
    v = [x for x in v if x is not None and x == x]
    return sum(v) / len(v) if v else float('nan')


def main():
    rows = []
    for n in range(1, 16):
        d = OUT / 'matrix' / f'rl_s{n:02d}'
        if (d / 'series.csv').exists():
            rows.append(case(d, 'RL', '-', n))
        for level in LEVELS:
            for arm, base in (('F', S4), ('MP', S4), ('MP5H', S5H)):
                rows.append(case(base / f'{arm.lower()}_{level.lower()}_s{n:02d}', arm, level, n))
    keys = sorted({k for r in rows for k in r})
    with (OUT / 'comparison.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    key = {(r['arm'], r['level'], r['scene']): r for r in rows}
    rl = {r['scene']: r for r in rows if r['arm'] == 'RL'}
    groups = {'all': list(range(1, 16)), '0.8': [n for n in SPEED if SPEED[n] == .8],
              '1.25': [n for n in SPEED if SPEED[n] == 1.25], '2.0': [n for n in SPEED if SPEED[n] == 2.0],
              'low': [n for n in SPEED if SPEED[n] < 1.5]}

    def change(ref, lv, ns, m='full_rmse_m'):
        return 100 * mean([rl[n][m] / key[(ref, lv, n)][m] - 1 for n in ns if n in rl])

    c = {'rl_cases': len(rl),
         'rl_success': sum(1 for r in rl.values() if r['execution_status'] == 'COMPLETED' and r['outcome'] == 'SUCCESS'
                           and (r['fault_count'] or 0) == 0),
         'reproduction_passed': sum(1 for r in rl.values() if r.get('reproduction_passed') is True),
         'reproduction_max_abs': max((r['reproduction_max_abs'] for r in rl.values()
                                      if r.get('reproduction_max_abs') is not None), default=float('nan'))}
    c['rl_change_vs_pct'] = {f'{ref}|{lv}|{g}': change(ref, lv, ns) for ref in ('F', 'MP', 'MP5H')
                             for lv in LEVELS for g, ns in groups.items()}
    c['rl_change_vs_mp5h_by_scene_pct'] = {f'{lv}|s{n:02d}': 100 * (rl[n]['full_rmse_m'] / key[('MP5H', lv, n)]['full_rmse_m'] - 1)
                                           for lv in ('K0', 'K4') for n in range(1, 16) if n in rl}
    c['rl_wins_vs_mp5h'] = {lv: sum(1 for n in rl if rl[n]['full_rmse_m'] < key[('MP5H', lv, n)]['full_rmse_m'])
                            for lv in LEVELS}
    c['full_means_m'] = {f'{arm}|{lv}|{g}': mean([key[(arm, lv, n)]['full_rmse_m'] for n in ns])
                         for arm in ('F', 'MP', 'MP5H') for lv in LEVELS for g, ns in groups.items()}
    c['full_means_m'].update({f'RL|-|{g}': mean([rl[n]['full_rmse_m'] for n in ns if n in rl]) for g, ns in groups.items()})
    c['window_means_m'] = {}
    for g, ns in (('all', groups['all']), ('low', groups['low']), ('2.0', groups['2.0'])):
        for w in WINDOWS:
            for arm in ('F', 'MP', 'MP5H'):
                for lv in LEVELS:
                    c['window_means_m'][f'{arm}|{lv}|{g}|{w}'] = mean([key[(arm, lv, n)][f'{w}_rms_m'] for n in ns])
            c['window_means_m'][f'RL|-|{g}|{w}'] = mean([rl[n][f'{w}_rms_m'] for n in ns if n in rl])
    for m in ('peak_m', 'command_tv_deg_s'):
        c[f'{m}_means'] = {f'{arm}|{lv}|{g}': mean([key[(arm, lv, n)][m] for n in ns])
                           for arm in ('F', 'MP5H') for lv in ('K0', 'K4') for g, ns in (('low', groups['low']), ('2.0', groups['2.0']))}
        c[f'{m}_means'].update({f'RL|-|{g}': mean([rl[n][m] for n in ns if n in rl])
                                for g, ns in (('low', groups['low']), ('2.0', groups['2.0']))})
    c['audit_max_abs_full_rmse_difference'] = max(abs(r['full_rms_series_m'] - r['full_rmse_m']) for r in rows)
    c['audit_passed'] = c['audit_max_abs_full_rmse_difference'] <= 1e-12
    c['conclusion_allowed'] = False
    (OUT / 'summary.json').write_text(json.dumps(c, indent=2) + '\n')
    show = {k: c[k] for k in ('rl_cases', 'rl_success', 'reproduction_passed', 'reproduction_max_abs', 'rl_wins_vs_mp5h',
                              'audit_max_abs_full_rmse_difference')}
    show['rl_vs_mp5h_all'] = {lv: round(c['rl_change_vs_pct'][f'MP5H|{lv}|all'], 1) for lv in LEVELS}
    show['rl_vs_f_all'] = {lv: round(c['rl_change_vs_pct'][f'F|{lv}|all'], 1) for lv in LEVELS}
    print(json.dumps(show, indent=1))


if __name__ == '__main__':
    main()
