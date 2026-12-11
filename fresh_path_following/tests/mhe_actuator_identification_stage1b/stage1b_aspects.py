"""Read-only three-aspect metrics of the stage-1b series (protocol T5).

Usage: stage1b_aspects.py r2_series.csv out.json
Window per scene: 0 to the earliest final time among its arms. A bend event is a
contiguous run of nonzero reference curvature (sign changes stay in one event).
"""
import csv
import json
import math
import sys

EXIT_S, STRAIGHT_FROM_S, TOL = 6.0, 6.0, (0.10, 0.05)


def rms(v):
    return math.sqrt(sum(x * x for x in v) / len(v)) if v else float('nan')


def hold_from(t, ey, start, stop, tol):
    """First time from which |ey| <= tol holds for every sample in [i, stop)."""
    for i in range(start, stop):
        if all(abs(ey[m]) <= tol for m in range(i, stop)):
            return t[i]
    return float('nan')


def metrics(t, ey, kap):
    n = len(t)
    bends, i = [], 0
    while i < n:
        if abs(kap[i]) > 1e-6:
            j = i
            while j + 1 < n and abs(kap[j + 1]) > 1e-6:
                j += 1
            bends.append((i, j))
            i = j + 1
        else:
            i += 1
    b0 = bends[0][0] if bends else n
    out = {'window_s': t[-1], 'bend_count': len(bends), 'full_rms_m': rms(ey)}
    out['conv_10cm_s'] = hold_from(t, ey, 0, b0, TOL[0])
    out['conv_5cm_s'] = hold_from(t, ey, 0, b0, TOL[1])
    out['initial_undershoot_m'] = min(ey[:b0])
    exits = [(t[j], (bends[k + 1][0] if k + 1 < len(bends) else n)) for k, (_, j) in enumerate(bends)]
    straight = [ey[m] for m in range(n) if abs(kap[m]) <= 1e-6 and t[m] >= STRAIGHT_FROM_S - 1e-9 and
                not any(te < t[m] <= te + EXIT_S for te, _ in exits)]
    out['straight_rms_m'] = rms(straight)
    out['straight_maxabs_m'] = max((abs(x) for x in straight), default=float('nan'))
    per = []
    for k, (i0, i1) in enumerate(bends):
        arc = ey[i0:i1 + 1]
        mean = sum(arc) / len(arc)
        stop = min(exits[k][1], next((m for m in range(i1 + 1, n) if t[m] > t[i1] + EXIT_S), n))
        window = ey[i1 + 1:stop]
        settle = hold_from(t, ey, i1 + 1, stop, TOL[1]) if window else float('nan')
        per.append({'entry_s': t[i0], 'exit_s': t[i1], 'arc_rms_m': rms(arc),
                    'arc_maxabs_m': max(abs(x) for x in arc), 'arc_mean_m': mean,
                    'arc_std_m': math.sqrt(sum((x - mean) ** 2 for x in arc) / len(arc)),
                    'exit_peak_m': max((abs(x) for x in window), default=float('nan')),
                    'exit_settle_5cm_s': settle - t[i1] if settle == settle else float('nan')})
    out['bends'] = per
    if per:
        region = [ey[m] for m in range(bends[0][0], n)]
        out['bend_region_rms_m'] = rms(region)
        for key in ('arc_rms_m', 'arc_maxabs_m', 'arc_std_m', 'exit_peak_m', 'exit_settle_5cm_s'):
            vals = [b[key] for b in per if b[key] == b[key]]
            out['mean_' + key] = sum(vals) / len(vals) if vals else float('nan')
            out['worst_' + key] = max(vals) if vals else float('nan')
        out['mean_abs_arc_bias_m'] = sum(abs(b['arc_mean_m']) for b in per) / len(per)
    return out


def main(src, dst):
    data = {}
    for r in csv.DictReader(open(src)):
        key = (int(r['scene']), r['arm'])
        data.setdefault(key, []).append((float(r['t_s']), float(r['ey_m']), float(r['kappa_1pm'])))
    result = {}
    for scene in sorted({k[0] for k in data}):
        arms = {a: v for (s, a), v in data.items() if s == scene}
        end = min(v[-1][0] for v in arms.values())
        result[scene] = {}
        for arm, v in arms.items():
            v = [x for x in v if x[0] <= end + 1e-9]
            result[scene][arm] = metrics([x[0] for x in v], [x[1] for x in v], [x[2] for x in v])
    json.dump(result, open(dst, 'w'), indent=2)
    keys = ['conv_10cm_s', 'conv_5cm_s', 'initial_undershoot_m', 'straight_rms_m', 'straight_maxabs_m',
            'mean_arc_rms_m', 'worst_arc_maxabs_m', 'mean_abs_arc_bias_m', 'worst_exit_peak_m',
            'mean_exit_settle_5cm_s', 'bend_region_rms_m', 'full_rms_m']
    order = ['A', 'D', 'A_PRIME0', 'A_PRIME', 'D_F', 'D_PRIME']
    for scene, arms in result.items():
        print(f'\nscene {scene} (window {min(a["window_s"] for a in arms.values()):.1f}s, '
              f'bends {next(iter(arms.values()))["bend_count"]})')
        present = [a for a in order if a in arms]
        print(f"{'metric':26s}" + ''.join(f'{a:>10s}' for a in present))
        for k in keys:
            print(f'{k:26s}' + ''.join(f"{arms[a].get(k, float('nan')):10.4f}" for a in present))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
