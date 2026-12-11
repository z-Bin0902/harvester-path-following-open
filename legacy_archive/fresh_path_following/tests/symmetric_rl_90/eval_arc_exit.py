"""Decompose each locked evaluation bend score into its circular arc and six-second exit."""
import csv
import math
from pathlib import Path
import runpy

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/symmetric_rl_90/evaluation'
LIB = runpy.run_path(str(ROOT / 'tests/force_switch/analyze.py'))


def segment(samples, prefix, total_ticks):
    times = [r['t_s'] for r in samples]
    errors = [100 * r['ey_truth_m'] for r in samples]
    peak = max(range(len(errors)), key=lambda i: abs(errors[i]))
    sum_squares = math.fsum(e*e for e in errors)
    return {f'{prefix}_ticks': len(errors), f'{prefix}_rms_cm': math.sqrt(sum_squares / len(errors)),
            f'{prefix}_abs_peak_cm': abs(errors[peak]), f'{prefix}_signed_at_peak_cm': errors[peak],
            f'{prefix}_peak_t_s': times[peak], f'{prefix}_weighted_mse_cm2': sum_squares / total_ticks}


def main():
    with (OUT / 'phase_scores.csv').open() as stream:
        original = list(csv.DictReader(stream))
    result = {}
    windows = LIB['reference_windows']()
    for s in original:
        series = ROOT / s['source'] / 'series.csv'
        samples, phases, _ = LIB['trace'](series, windows)
        bend = [r for r,p in zip(samples, phases) if p == 'bend']
        arc = [r for r in bend if abs(r['kappa_per_m']) > 1e-9]
        recovery = [r for r in bend if abs(r['kappa_per_m']) <= 1e-9]
        assert len(bend) == int(s['bend_ticks']) and len(recovery) == 30
        assert arc[-1]['t_s'] < recovery[0]['t_s']
        assert abs(recovery[-1]['t_s'] - arc[-1]['t_s'] - 6) < 1.e-8
        row = {k:s[k] for k in ('track','level','side','arm','initial_ey_m','heading_deg','source')}
        row.update(segment(arc, 'arc', len(bend)))
        row.update(segment(recovery, 'exit', len(bend)))
        recomputed = math.sqrt(row['arc_weighted_mse_cm2'] + row['exit_weighted_mse_cm2'])
        row.update(bend_rms_cm=recomputed, official_bend_rms_cm=float(s['bend_rms_cm']),
                   recomposition_abs_error_cm=abs(recomputed-float(s['bend_rms_cm'])))
        assert row['recomposition_abs_error_cm'] < 1e-9
        assert abs(row['arc_rms_cm'] - float(s['pure_arc_rms_cm'])) < 1e-9
        assert abs(max(row['arc_abs_peak_cm'], row['exit_abs_peak_cm']) - float(s['bend_peak_cm'])) < 1e-9
        key = tuple(row[k] for k in ('track','level','side','arm'))
        assert key not in result
        result[key] = row
    condition_keys = {key[:3] for key in result}
    assert len(condition_keys) == 14 and len(result) == 56
    for key in condition_keys:
        assert all((*key,arm) in result for arm in ('RL','NEW','FG','MHE'))
    for (track,level,side,arm), row in result.items():
        benchmark = 'RL' if side == 'L' else 'FG'
        ref = result[track,level,side,benchmark]
        row['goal_benchmark_arm'] = benchmark
        for stage in ('arc','exit'):
            k = f'{stage}_weighted_mse_cm2'
            row[f'{stage}_weighted_mse_minus_benchmark_cm2'] = row[k] - ref[k]
    LIB['write'](OUT/'arc_exit_comparison.csv', list(result.values()))
    print('Checked %d trajectories; maximum reassembly error = %.3g cm.' %
          (len(result), max(r['recomposition_abs_error_cm'] for r in result.values())))


if __name__ == '__main__':
    main()
