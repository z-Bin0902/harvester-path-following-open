"""Secondary event diagnostics on existing trajectories, using same-station and same-clock baselines."""
import json
import math
from bisect import bisect_left
from functools import lru_cache

from analyze import OUT, read_json, require, table, write


RATE_LIMIT = 16.0  # deg/s, init_pfcs18_params.m and rl_td3_config.m
COMMAND_ANGLE_LIMIT = 32.0  # deg, controller output
PHYSICAL_ANGLE_LIMIT = 33.0  # deg, Plant init_pfcs18_params.m
NEAR_LIMIT = 0.99 * RATE_LIMIT
DEG = 180 / math.pi


def interpolate(xs, ys, x):
    """Linear interpolation on a strictly increasing grid, excluding extrapolation."""
    i = bisect_left(xs, x)
    if i < len(xs) and abs(xs[i] - x) < 1.e-10:
        return ys[i]
    require(0 < i < len(xs), ("interpolation outside baseline", x, xs[0], xs[-1]))
    weight = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
    return ys[i - 1] + weight * (ys[i] - ys[i - 1])


@lru_cache(maxsize=8)
def logs(case_id):
    folder = OUT / 'runs' / case_id
    summary = read_json(folder / 'summary.json')
    require(summary['analysis_status'] == 'COMPLETED', case_id)
    ticks = table(folder / 'series.csv')
    truth = table(folder / 'truth.csv')
    result = {
        'time': [row['t_s'] for row in ticks],
        'station': [row['s_truth_m'] for row in ticks],
        'ey': [100 * row['ey_truth_m'] for row in ticks],
        'command': [DEG * row['delta_cmd_rad'] for row in ticks],
        'actual_time': [row['t_s'] for row in truth],
        'actual': [DEG * row['delta_rad'] for row in truth],
    }
    require(all(math.isfinite(x) for series in result.values() for x in series), case_id)
    for name in ('time', 'station', 'actual_time'):
        series = result[name]
        require(all(v > u for u, v in zip(series, series[1:])), (case_id, name))
    return result


def rate_stats(t, angle, start, end):
    """Time-weighted fraction, using interval mean rates on the native command or truth grid."""
    if end <= start:
        return None, None
    i = max(0, bisect_left(t, start) - 1)
    peak, near, covered = 0.0, 0.0, 0.0
    while i + 1 < len(t) and t[i] < end:
        dt = max(0.0, min(end, t[i+1]) - max(start, t[i]))
        if dt:
            rate = abs(angle[i+1] - angle[i]) / (t[i+1] - t[i])
            peak = max(peak, rate)
            covered += dt
            if rate >= NEAR_LIMIT - 1.e-8:
                near += dt
        i += 1
    require(abs(covered - (end - start)) < 1.e-7, (start, end, covered))
    return peak, 100 * near / covered


def secondary(case, protocol):
    forced = logs(case['id'])
    zero = logs(f"s{case['scene']:02d}_off_0_{case['arm']}")
    start = case['onset_s']
    end = start + protocol['duration_s'] + protocol['recovery_window_s']
    times = forced['time']
    indices = [i for i, t in enumerate(times) if start - 1.e-9 <= t <= end + 1.e-9]
    require(len(indices) == 51, (case['id'], len(indices)))
    window = [times[i] for i in indices]
    clock, station, delta_station, commands, actuals = [], [], [], [], []
    for i, t in zip(indices, window):
        s = forced['station'][i]
        clock.append(abs(forced['ey'][i] - interpolate(zero['time'], zero['ey'], t)))
        station.append(abs(forced['ey'][i] - interpolate(zero['station'], zero['ey'], s)))
        delta_station.append(abs(s - interpolate(zero['time'], zero['station'], t)))
        commands.append(abs(forced['command'][i] - interpolate(zero['time'], zero['command'], t)))
        actuals.append(abs(interpolate(forced['actual_time'], forced['actual'], t)
                           - interpolate(zero['actual_time'], zero['actual'], t)))
    it = max(range(len(window)), key=clock.__getitem__)
    ix = max(range(len(window)), key=station.__getitem__)
    peak_t = window[it]
    row = {k: case[k] for k in ('id', 'scene', 'phase', 'force_n', 'arm')}
    row.update(
        start_s=start, end_s=end, control_ticks=len(indices),
        clock_peak_cm=clock[it], clock_peak_s=peak_t, station_peak_cm=station[ix],
        station_peak_time_s=window[ix], station_at_station_peak_m=forced['station'][indices[ix]],
        peak_change_cm=station[ix]-clock[it], max_clock_progress_offset_m=max(delta_station),
        command_paired_peak_change_deg=max(commands), actual_paired_peak_change_deg_at_5Hz=max(actuals),
        command_angle_limit_deg=COMMAND_ANGLE_LIMIT, physical_angle_limit_deg=PHYSICAL_ANGLE_LIMIT,
        near_limit_threshold_deg_s=NEAR_LIMIT,
    )
    for label, series in [('force', forced), ('zero', zero)]:
        for kind, t_field, a_field in [('command', 'time', 'command'), ('actual', 'actual_time', 'actual')]:
            t, angle = series[t_field], series[a_field]
            i0, i1 = bisect_left(t, start), bisect_left(t, end)
            segment_angles = angle[i0:i1] + [interpolate(t, angle, start), interpolate(t, angle, end)]
            row[f'{label}_{kind}_peak_abs_angle_deg'] = max(map(abs, segment_angles))
            full, near = rate_stats(t, angle, start, end)
            _, pre_near = rate_stats(series[t_field], series[a_field], start, peak_t)
            row[f'{label}_{kind}_peak_rate_deg_s'] = full
            row[f'{label}_{kind}_near_limit_time_pct'] = near
            row[f'{label}_{kind}_pre_clock_peak_near_limit_time_pct'] = pre_near
    return row


def main():
    protocol = read_json(OUT/'protocol.json')
    cases = [case for case in protocol['cases'] if case['force_n']]
    require(len(cases) == 36, len(cases))
    rows = [secondary(case, protocol) for case in cases]
    for row in rows:
        peers = [r for r in rows if all(r[k] == row[k] for k in ('scene', 'phase', 'force_n'))]
        require(len(peers) == 3, peers)
        for kind in ('clock', 'station'):
            metric = kind + '_peak_cm'
            row[kind + '_rank'] = 1 + sum(r[metric] < row[metric] - 1.e-9 for r in peers)
    write(OUT/'event_progress_steering_diagnostics.csv', rows)
    changed = sorted({(r['scene'],r['phase'],r['force_n']) for r in rows if r['station_rank'] != r['clock_rank']})
    print(json.dumps(dict(cases=len(rows), changed_ranking=changed,
          max_abs_peak_change_cm=max(abs(r['peak_change_cm']) for r in rows)), ensure_ascii=False))


if __name__ == '__main__':
    main()
