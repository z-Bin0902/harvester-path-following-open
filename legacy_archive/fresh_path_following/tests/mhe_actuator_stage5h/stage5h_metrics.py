"""Read-only metrics of the stage-5 matrix (docs/MHE_ACTUATOR_STAGE5H_PROTOCOL.md).

Usage: stage5h_metrics.py <fresh_path_following root>
Arms F, MP (stage-4 records), MP5R (stage-5 revision, reference) and MP5H (stage 5H), K0..K4 x 15 scenes. Truth e_y from series.csv (Analysis only),
split into initial (t<6 s before the first bend), steady straight and bend (+6 s exit) windows.
Writes comparison.csv and criteria.json into the stage-5 results.
"""
import csv, json, math, sys
from pathlib import Path

ROOT = Path(sys.argv[1])
S4 = ROOT / 'results/mhe_actuator_stage4_20261025/matrix'
OUT = ROOT / 'results/mhe_actuator_stage5h_20261026'
S5R = ROOT / 'results/mhe_actuator_stage5r_20261026/matrix'
LEVELS = ('K0', 'K1', 'K2', 'K3', 'K4')
SPEED = {n: (.8, 1.25, 2.0)[(n - 1) % 3] for n in range(1, 16)}
LOW_BEND = (4, 5, 7, 8, 10, 11, 13, 14)
EXIT, INIT = 6.0, 6.0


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
    sq = {'initial': [], 'straight': [], 'bend': []}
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
    s = json.loads((d / 'summary.json').read_text()) if (d / 'summary.json').exists() else {}
    row = {'arm': arm, 'level': level, 'scene': n, 'speed_mps': SPEED[n], 'path_id': s.get('path_id'),
           'execution_status': s.get('execution_status'), 'outcome': s.get('outcome'),
           'fault_count': s.get('fault_count'), 'fallback_count': s.get('fallback_count'),
           'full_rmse_m': s.get('full_rmse_m', float('nan'))}
    ident = s.get('identification', {})
    row.update(id_updates=ident.get('updates'), id_final_wn=ident.get('final_wn'), id_final_zeta=ident.get('final_zeta'),
               id_final_offset_deg=ident.get('final_offset_deg'))
    if (d / 'series.csv').exists():
        row.update(windows(d / 'series.csv'))
    return row


def mean(v):
    v = [x for x in v if x is not None and x == x]
    return sum(v) / len(v) if v else float('nan')


def main():
    rows = []
    for level in LEVELS:
        for n in range(1, 16):
            for arm, base in (('F', S4), ('MP', S4), ('MP5R', S5R), ('MP5H', OUT / 'matrix')):
                d = base / f'{arm.lower()}_{level.lower()}_s{n:02d}'
                if d.exists():
                    rows.append(case(d, arm, level, n))
    keys = sorted({k for r in rows for k in r})
    with (OUT / 'comparison.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    key = {(r['arm'], r['level'], r['scene']): r for r in rows}
    mp5 = [r for r in rows if r['arm'] == 'MP5H']
    ratio = lambda lv, ns=range(1, 16), m='full_rmse_m', arm='MP5H': [key[(arm, lv, n)][m] / key[('MP', lv, n)][m] - 1
                                                          for n in ns if (arm, lv, n) in key and ('MP', lv, n) in key]
    c = {'mp5_cases': len(mp5),
         'mp5_success': sum(1 for r in mp5 if r['execution_status'] == 'COMPLETED' and r['outcome'] == 'SUCCESS'
                            and (r['fault_count'] or 0) == 0)}
    c['all_complete'] = c['mp5_cases'] == 75 and c['mp5_success'] == 75
    c['k2_k4_full_change_pct'] = 100 * mean(ratio('K2') + ratio('K4'))
    c['full_change_pct_by_level'] = {lv: 100 * mean(ratio(lv)) for lv in LEVELS}
    c['mp5r_full_change_pct_by_level'] = {lv: 100 * mean(ratio(lv, arm='MP5R')) for lv in LEVELS}
    c['full_change_pct_by_level_speed'] = {f'{lv}@{sp}': 100 * mean(ratio(lv, [n for n in range(1, 16) if SPEED[n] == sp]))
                                          for lv in LEVELS for sp in (.8, 1.25, 2.0)}
    pairs = [(lv, n) for lv in ('K2', 'K4') for n in LOW_BEND if ('MP5H', lv, n) in key]
    b = lambda arm, lv, n: key[(arm, lv, n)]['bend_rms_m']
    mp, mp5, k0 = mean([b('MP', lv, n) for lv, n in pairs]), mean([b('MP5H', lv, n) for lv, n in pairs]), \
        mean([b('MP', 'K0', n) for _, n in pairs])
    c['low_speed_bend'] = {'pairs': len(pairs), 'MP_m': mp, 'MP5H_m': mp5, 'MP_K0_m': k0,
                           'recovery': (mp - mp5) / (mp - k0) if mp != k0 else float('nan')}
    for lv in ('K2', 'K4'):
        p = [(lv, n) for n in LOW_BEND if ('MP5H', lv, n) in key]
        m1, m2, m0 = mean([b('MP', l, n) for l, n in p]), mean([b('MP5H', l, n) for l, n in p]), mean([b('MP', 'K0', n) for _, n in p])
        c['low_speed_bend'][lv] = {'MP_m': m1, 'MP5H_m': m2, 'MP_K0_m': m0, 'recovery': (m1 - m2) / (m1 - m0)}
    c['window_means_m'] = {f'{arm}|{lv}|{w}': mean([r[f'{w}_rms_m'] for r in rows if r['arm'] == arm and r['level'] == lv])
                           for arm in ('F', 'MP', 'MP5R', 'MP5H') for lv in LEVELS for w in ('initial', 'straight', 'bend')}
    c['full_means_m'] = {f'{arm}|{lv}': mean([r['full_rmse_m'] for r in rows if r['arm'] == arm and r['level'] == lv])
                         for arm in ('F', 'MP', 'MP5R', 'MP5H') for lv in LEVELS}
    c['audit_max_abs_full_rmse_difference'] = max((abs(r['full_rms_series_m'] - r['full_rmse_m']) for r in rows
                                                   if 'full_rms_series_m' in r), default=float('nan'))
    c['criterion_complete'] = c['all_complete']
    c['criterion_k2_k4'] = c['k2_k4_full_change_pct'] <= -5
    c['criterion_bend_recovery'] = c['low_speed_bend']['recovery'] >= .30
    c['criterion_no_harm'] = all(c['full_change_pct_by_level'][lv] <= 2 for lv in ('K0', 'K1', 'K3'))
    c['go'] = c['criterion_complete'] and c['criterion_k2_k4'] and c['criterion_bend_recovery'] and c['criterion_no_harm']
    c['conclusion_allowed'] = False
    (OUT / 'criteria.json').write_text(json.dumps(c, indent=2) + '\n')
    print(json.dumps({k: c[k] for k in ('mp5_cases', 'mp5_success', 'k2_k4_full_change_pct', 'full_change_pct_by_level',
                                        'low_speed_bend', 'audit_max_abs_full_rmse_difference', 'go')}, indent=1))


if __name__ == '__main__':
    main()
