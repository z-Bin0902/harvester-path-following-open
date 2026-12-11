"""Read-only three-aspect metrics of the R1 series (common window up to the shortest run).
Usage: stage1_r1_aspects.py r1_series.csv out.json"""
import csv, math, json, sys
rows = list(csv.DictReader(open(sys.argv[1])))
arms = {}
for r in rows:
    arms.setdefault(r['arm'], []).append({k: (float(v) if k != 'arm' else v) for k, v in r.items()})
T_END = min(max(x['t_s'] for x in s) for s in arms.values())
def metrics(s):
    s = [x for x in s if x['t_s'] <= T_END + 1e-9]
    t = [x['t_s'] for x in s]; ey = [x['ey_m'] for x in s]; k = [x['kappa_1pm'] for x in s]
    idx = [i for i, v in enumerate(k) if abs(v) > 1e-6]; b0, b1 = idx[0], idx[-1]
    def settle(start, stop, tol):
        # First tick from which |ey| <= tol holds for every sample up to stop (exclusive).
        for i in range(start, stop):
            if all(abs(ey[m]) <= tol for m in range(i, stop)): return t[i]
        return float('nan')
    rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v))
    conv5 = settle(0, b0, .05); conv10 = settle(0, b0, .10)
    # Steady straight: common fixed window from 6 s (after every arm's initial transient) to bend entry.
    straight = [ey[i] for i in range(b0) if t[i] >= 6.0 - 1e-9]
    arc = ey[b0:b1 + 1]
    after = [i for i in range(b1 + 1, len(t))]
    exit_ = [ey[i] for i in after]
    exit_settle = settle(b1 + 1, len(t), .05)
    bend = ey[b0:]
    mean = sum(abs(x) for x in bend) / len(bend)
    std = math.sqrt(sum((abs(x) - mean) ** 2 for x in bend) / len(bend))
    return dict(t_window_s=T_END, bend_s=[t[b0], t[b1]],
                conv_10cm_s=conv10, conv_5cm_s=conv5, initial_undershoot_m=min(ey[:b0]),
                straight_rms_m=rms(straight) if straight else float('nan'),
                straight_maxabs_m=max(abs(x) for x in straight) if straight else float('nan'),
                arc_rms_m=rms(arc), arc_maxabs_m=max(abs(x) for x in arc), arc_mean_m=sum(arc) / len(arc),
                exit_maxabs_m=max(abs(x) for x in exit_) if exit_ else float('nan'),
                exit_peak_signed_m=max(exit_, key=abs) if exit_ else float('nan'),
                exit_settle_5cm_after_bend_s=exit_settle - t[b1] if exit_settle == exit_settle else float('nan'),
                bend_to_end_mean_abs_m=mean, bend_to_end_std_abs_m=std, bend_to_end_rms_m=rms(bend),
                full_rms_m=rms(ey))
out = {a: metrics(s) for a, s in arms.items()}
json.dump(out, open(sys.argv[2], 'w'), indent=2)
keys = list(out['a'].keys())
for kk in keys:
    print(f"{kk:32s}", '  '.join(f"{a}:{(out[a][kk] if not isinstance(out[a][kk], float) else round(out[a][kk], 4))}" for a in ['a', 'd', 'a_prime', 'd_prime']))
