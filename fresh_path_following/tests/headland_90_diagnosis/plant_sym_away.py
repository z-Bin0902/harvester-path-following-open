"""Trace the earliest divergence for the symmetry-projected policy at the hard mirrored start."""
import numpy as np

from plant_actuator import OUT, MAX_RATE, load, staged_replay, source, solver_survey


def main():
    pair = [load(OUT/'runs'/f'SYM_away_{side}_RL') for side in ('L','R')]
    l,r = pair
    for item in pair:
        cap = np.flatnonzero(abs(item['rate'])>=MAX_RATE-1e-5)
        assert len(cap)
        item['cap'] = item['tt'][cap[[0,-1]]]
    assert np.array_equal(l['t'],r['t'])
    t = l['t']
    actual = [np.interp(t,d['tt'],d['delta']) for d in pair]
    rate = [np.interp(t,d['tt'],d['rate']) for d in pair]
    pred = staged_replay(pair, .002)
    rows = []
    for j,tj in enumerate(t):
        rows.append(dict(t_s=tj, left_command_deg=l['cmd'][j], right_command_deg=r['cmd'][j],
            command_sum_deg=l['cmd'][j]+r['cmd'][j], left_measured_rate_deg_s=rate[0][j],
            right_measured_rate_deg_s=rate[1][j], measured_rate_sum_deg_s=rate[0][j]+rate[1][j],
            left_measured_angle_deg=actual[0][j], right_measured_angle_deg=actual[1][j],
            measured_angle_sum_deg=actual[0][j]+actual[1][j], replayed_angle_sum_deg=np.sum(pred[:,j]),
            measured_ey_sum_cm=l['ey'][j]+r['ey'][j]))
    source['LIB']['write'](OUT/'plant_sym_away_ticks.csv',rows)
    # Each controller tick has a logged physical state at exactly that instant.
    for d in pair:
        assert all(min(abs(d['tt']-x))<1e-8 for x in t)
    assert all(z['command_sum_deg']==0 for z in rows if z['t_s']<1.4)
    info = []
    for name,d in zip('LR',pair):
        info.append(dict(side=name, physical_rate_first_at_cap_s=d['cap'][0],
                         physical_rate_last_at_cap_s=d['cap'][1],
                         rate_cap_deg_s=MAX_RATE, cap_threshold_tolerance_deg_s=1e-5,
                         solver_survey_count=len(solver_survey(d))))
    source['LIB']['write'](OUT/'plant_sym_away_limits.csv',info)


if __name__=='__main__':
    main()
