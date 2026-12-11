"""Read-only post-T1 diagnosis (stage-1b): is window command range the right excitation measure?

Joins every estimate accepted in the 2-deg replay (offline_accepted_estimates.csv) with the
unified-test command series of its record and computes, over the same 15 s window, the command
range and the command-rate RMS. Post-hoc filtering only: it does not replay the identifier with a
different gate (an estimate's value still depends on earlier accepted fits).
Usage: stage1b_rate_diagnosis.py <stage1b results dir>
"""
import csv
import json
import math
import sys
from pathlib import Path

RES = Path(sys.argv[1])
UNIFIED = RES.parent / 'unified_four_algorithm_20261023'
SPEED = {n: (.8, 1.25, 2.0)[(n - 1) % 3] for n in range(1, 16)}


def main():
    offline = sorted(RES.glob('offline_attempt_*'))[-1]
    band = json.loads((offline / 'offline_summary.json').read_text())['band']
    rows = [r for r in csv.DictReader(open(offline / 'offline_accepted_estimates.csv')) if r['gate_deg'] == '2']
    cmd, table = {}, []
    for r in rows:
        c, k = int(r['case_id']), int(r['tick'])
        if c not in cmd:
            cmd[c] = [float(x['delta_cmd_rad']) for x in csv.DictReader(open(UNIFIED / f'case_{c:03d}/series.csv'))]
        n = min(k - 1, 75)
        w = cmd[c][max(0, k - 1 - n):k - 1]
        if len(w) < 3:
            continue
        du = [(w[i + 1] - w[i]) / 0.2 for i in range(len(w) - 1)]
        wn, zeta, off = float(r['wn']), float(r['zeta']), float(r['offset_deg'])
        table.append({'case_id': c, 'condition': int(r['condition']), 'scene': int(r['scene']),
                      'speed_mps': SPEED[int(r['scene'])], 'arm': r['arm'], 'tick': k,
                      'range_deg': math.degrees(max(w) - min(w)),
                      'rate_rms_deg_s': math.degrees(math.sqrt(sum(x * x for x in du) / len(du))),
                      'wn': wn, 'zeta': zeta, 'offset_deg': off,
                      'in_band': int(band['wn'][0] <= wn <= band['wn'][1] and band['zeta'][0] <= zeta <= band['zeta'][1]
                                     and abs(off) <= band['offsetDeg'])})
    with open(RES / 'rate_diagnosis.csv', 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(table[0]))
        writer.writeheader()
        writer.writerows(table)

    def sweep(key, thresholds):
        out = []
        for th in thresholds:
            entry = {'threshold': th}
            for name, test in (('cond1', lambda t: t['condition'] == 1), ('cond23', lambda t: t['condition'] > 1)):
                pool = [t for t in table if test(t)]
                kept = [t for t in pool if t[key] >= th]
                bad = sum(1 - t['in_band'] for t in kept)
                entry[name] = {'kept_fraction': len(kept) / len(pool), 'out_of_band': bad,
                               'out_of_band_fraction': bad / len(kept) if kept else None}
            out.append(entry)
        return out

    def coverage(th):
        out = {}
        for v in (.8, 1.25, 2.0):
            cases = {t['case_id'] for t in table if t['speed_mps'] == v}
            hit = {t['case_id'] for t in table if t['speed_mps'] == v and t['rate_rms_deg_s'] >= th}
            out[str(v)] = len(hit) / len(cases)
        return out

    result = {'estimates': len(table), 'of_accepted_at_2deg': len(rows), 'band': band,
              'range_sweep': sweep('range_deg', [2, 4, 6, 8, 10, 15, 20]),
              'rate_sweep': sweep('rate_rms_deg_s', [1, 2, 3, 4, 5, 6, 8]),
              'record_coverage_rate_5': coverage(5), 'record_coverage_rate_6': coverage(6),
              'note': 'post-hoc filter of the 2-deg replay; not a replay with a rate gate'}
    (RES / 'rate_diagnosis.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps({k: result[k] for k in ('estimates', 'record_coverage_rate_5', 'record_coverage_rate_6')}))


if __name__ == '__main__':
    main()
