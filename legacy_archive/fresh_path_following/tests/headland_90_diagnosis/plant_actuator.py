"""Diagnose the steering chain in frozen 90-degree runs using raw plant logs."""
import csv
import math
from pathlib import Path
import re
import runpy

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
source = runpy.run_path(str(ROOT/'tests/headland_90/score.py'))
STUDY = source['OUT']
OUT = ROOT/'results/headland_90_diagnosis_20261127'
PARAMS = (ROOT/'init_pfcs18_params.m').read_text()


def parameter(name):
    return float(re.search(rf'p\.{name}\s*=\s*(?:deg2rad\()?([\d.eE+\-]+)', PARAMS).group(1))


WN, ZETA, BAND, PLAY_RATE, MAX_ANGLE, MAX_RATE = (
    parameter(n) for n in ('steerWn','steerZeta','hysteresisHalfWidth','hysteresisRate','deltaMax','deltaRateMax'))
RATE_TOL = math.degrees(parameter('projectionTolerance'))
PERIOD = .2


def load(folder):
    rows = source['LIB']['table'](folder/'series.csv')
    truth, t_raw, _, _, limits = source['read_signals'](folder)
    t = np.array([r['t_s'] for r in rows])
    assert np.allclose(t, np.arange(len(t))*PERIOD)
    tt = t_raw.ravel()
    # Last physical state at each time, matching the I1 solver survey.
    indices = np.r_[np.diff(tt) > 0, True] & (tt <= t[-1]+1e-9)
    tt = tt[indices]
    v = truth[:,indices]
    cmd = np.rad2deg([r['delta_cmd_rad'] for r in rows])
    k = np.array([r['kappa_per_m'] for r in rows])
    ey = np.array([100*r['ey_truth_m'] for r in rows])
    entry = t[k!=0][0]
    exit_time = t[k!=0][-1]
    delta, rate, play = np.rad2deg(v[[6,7,33]])
    adc = np.diff(cmd,prepend=0)/PERIOD
    assert np.all(v[30]==1) and np.allclose(np.rad2deg(limits[:4]),[32,16,33,16])
    return dict(t=t, tt=tt, delta=delta, rate=rate, play=play, cmd=cmd, adc=adc,
                entry=entry, end=exit_time, ey=ey, yawrate=np.rad2deg(v[5]))


def actuator_derivative(state, command):
    # Equations in plant_known_18state_sfun.m. All angles expressed in degrees.
    delta, rate, play = state
    gap = command-play
    play_dot = PLAY_RATE * np.sign(gap) * np.maximum(np.abs(gap)-BAND, 0)
    acc = WN**2 * (play-delta) - 2*ZETA*WN*rate
    blocked_rate = (np.abs(rate)>=MAX_RATE-RATE_TOL) & (np.sign(acc)==np.sign(rate))
    blocked_pos = (np.abs(delta)>=MAX_ANGLE-RATE_TOL)
    velocity = np.where(blocked_pos & (np.sign(rate)==np.sign(delta)),0,rate)
    acc = np.where(blocked_rate | (blocked_pos & (rate*delta>=0) & (acc*delta>0)),0,acc)
    return np.stack([velocity,acc,play_dot])


def staged_replay(records, h):
    # Integrate a single control interval at a time. Positive and negative
    # steering use the identical update rule, starting from centered wheels.
    # Clamp the physical state after each accepted step, as in plant Projection.
    commands = np.stack([np.pad(d['cmd'],(0,max(len(q['t']) for q in records)-len(d['cmd'])),mode='edge')
                         for d in records])
    bounds = np.array([MAX_ANGLE, MAX_RATE, MAX_ANGLE])[:,None]
    state = np.zeros((3,len(records)))
    outputs = np.empty((len(records), commands.shape[1]))
    substeps = round(PERIOD/h)
    assert abs(substeps*h-PERIOD) < 1e-10
    for i, cmd in enumerate(commands.T):
        outputs[:,i] = state[0]
        if i == commands.shape[1]-1:
            break
        for _ in range(substeps):
            a = actuator_derivative(state, cmd)
            b = actuator_derivative(np.clip(state+.5*h*a, -bounds,bounds), cmd)
            c = actuator_derivative(np.clip(state+.5*h*b, -bounds,bounds), cmd)
            e = actuator_derivative(np.clip(state+h*c, -bounds,bounds), cmd)
            state = np.clip(state+h/6*(a+2*b+2*c+e), -bounds,bounds)
    return outputs


def solver_survey(r):
    tt,delta,rate,play = (r[k] for k in ('tt','delta','rate','play'))
    mid = lambda a: (a[1:]+a[:-1])/2
    acc = WN**2 * (mid(play)-mid(delta)) - 2*ZETA*WN*mid(rate)
    acc[(np.abs(mid(rate))>=MAX_RATE-RATE_TOL) & (acc*mid(rate)>0)] = 0
    dt = np.diff(tt)
    duration = []
    resid = np.abs(np.diff(rate)/dt-acc)
    flags = resid>50
    starts = np.where(np.diff(np.r_[False,flags].astype(int))==1)[0]
    ends = np.where(np.diff(np.r_[flags,False].astype(int))==-1)[0]+1
    for first,last in zip(starts,ends):
        if tt[last]-tt[first]>=.005:
            duration.append((tt[first],tt[last],float(max(resid[first:last]))))
    return duration


def summarize(r, phase):
    t, tt = r['t'],r['tt']
    limits = {'full': (0,t[-1]), 'initial': (0,6-PERIOD),
              'preview_to_arc_end': (r['entry']-2.6,r['end']), 'arc': (r['entry'],r['end'])}
    start,end = limits[phase]
    ticks = (t>=start-1e-8)&(t<=end+1e-8)
    dense = (tt>=start-1e-8)&(tt<=end+1e-8)
    physical = np.interp(t,tt,r['delta'])[ticks]
    act_rate = np.abs(r['rate'][dense])
    simtime = tt[dense]
    hit = act_rate>=MAX_RATE-1e-5
    return dict(phase=phase, start_s=start,end_s=end, command_peak_deg=max(abs(r['cmd'][ticks])),
        command_rate_peak_deg_s=max(abs(r['adc'][ticks])),command_rate_cap_ticks=sum(np.abs(r['adc'][ticks])>=16-1e-5),
        actual_angle_peak_deg=max(abs(r['delta'][dense])),actual_rate_peak_deg_s=max(act_rate),
        actual_rate_cap_seen=bool(hit.any()), first_cap_s=float(simtime[hit][0]) if hit.any() else '',
        command_minus_actual_rms_deg=np.sqrt(np.mean((r['cmd'][ticks]-physical)**2)),
        replay_max_error_deg=max(abs(physical-r['replay'][ticks])),
        replay_step_halving_max_deg=max(abs(r['replay'][ticks]-r['coarse'][ticks])))


def main():
    runs = {f.name:load(f) for f in sorted((STUDY/'runs').iterdir()) if (f/'summary.json').is_file()}
    assert len(runs)==30
    for key, step in [('coarse',.004),('replay',.002)]:
        predicted = staged_replay(list(runs.values()),step)
        for i,r in enumerate(runs.values()):
            r[key] = predicted[i,:len(r['t'])]
    stats, pairs, excursions, onset = [], [], [], []
    for run,r in runs.items():
        for phase in ['full','initial','preview_to_arc_end','arc']:
            stats.append(dict(run=run,**summarize(r,phase)))
        for start,end,height in solver_survey(r):
            excursions.append(dict(run=run,start_s=start,end_s=end,residual_peak_deg_s2=height))
    for level in source['LEFT_START']:
        for arm in source['ARMS']:
            l,r = [runs[f'{level}_{side}_{arm}'] for side in 'LR']
            count = min(len(l['t']),len(r['t']))
            t = l['t'][:count]
            assert np.array_equal(t,r['t'][:count])
            se = max(l['entry'],r['entry'])
            si = min(l['end'],r['end'])
            ld,rd = (np.interp(t,d['tt'],d['delta']) for d in (l,r))
            ly,ry = (np.interp(t,d['tt'],d['yawrate']) for d in (l,r))
            if level == 'away':
                for j in np.flatnonzero(t<=5):
                    onset.append(dict(level=level, arm=arm, time_s=t[j],
                        command_mirror_sum_deg=l['cmd'][j]+r['cmd'][j],
                        actual_mirror_sum_deg=ld[j]+rd[j],
                        replay_mirror_sum_deg=l['replay'][j]+r['replay'][j],
                        ey_mirror_sum_cm=l['ey'][j]+r['ey'][j]))
            for phase,mask in [('full',np.ones(t.shape,dtype=bool)),('arc',(t>=se)&(t<=si))]:
                i = np.where(mask)[0]
                residual = l['ey'][i] + r['ey'][i]
                worst = i[np.argmax(np.abs(residual))]
                act_sum = ld[i]+rd[i]
                predicted = l['replay'][i]+r['replay'][i]
                pairs.append(dict(level=level,arm=arm,phase=phase,
                    max_cmd_sum_deg=max(abs(l['cmd'][i]+r['cmd'][i])),
                    max_actual_steer_sum_deg=max(abs(act_sum)),max_replay_steer_sum_error_deg=max(abs(act_sum-predicted)),
                    max_yaw_rate_sum_deg_s=max(abs(ly[i]+ry[i])),max_ey_sum_cm=max(abs(residual)),
                    ey_peak_time_s=t[worst], left_ey_cm=l['ey'][worst], right_ey_cm=r['ey'][worst]))
    OUT.mkdir(exist_ok=True)
    source['LIB']['write'](OUT/'plant_limits.csv',stats)
    source['LIB']['write'](OUT/'plant_mirror.csv',pairs)
    source['LIB']['write'](OUT/'plant_away_onset.csv',onset)
    with (OUT/'plant_solver_excursions.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=['run','start_s','end_s','residual_peak_deg_s2'])
        w.writeheader();w.writerows(excursions)
    print(len(stats),len(pairs),len(excursions))


if __name__=='__main__':
    main()
