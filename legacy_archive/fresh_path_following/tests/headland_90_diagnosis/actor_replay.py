"""Replay the original actor on measured and reflected headland observations.

For increment f and reflection M, let L and R be the observed left and right
inputs on the same tick. The part of f(L)+f(R) attributable to failure of odd
symmetry at fixed inputs is [f(L)+f(ML)+f(R)+f(MR)]/2. The remainder is the
average of f(L)-f(MR) and f(R)-f(ML). Each difference of network outputs is
allocated to input groups using the existing Shapley replayer. No virtual
observation is used to advance the vehicle or infer a closed-loop effect.
"""
import csv
from pathlib import Path
import runpy

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'results/headland_90_20261127/runs'
OUT = ROOT / 'results/headland_90_diagnosis_20261127'
REPLAY = runpy.run_path(str(ROOT / 'tests/symmetry_followup_20261127/replay_actor.py'))
SIGN = REPLAY['SIGN']
GROUPS = REPLAY['GROUPS']
CONDITIONS = ['small', 'toward', 'away', 'opposite_small', 'opposite_large']


def export(name, rows):
    with (OUT / (name + '.csv')).open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def load_run(folder, net):
    t, trace = REPLAY['load'](folder)
    x = trace[:, :12]
    with (folder / 'series.csv').open() as stream:
        trajectory = list(csv.DictReader(stream))
    errors = np.array([100 * float(r['ey_truth_m']) for r in trajectory])
    station = np.array([float(r['s_truth_m']) for r in trajectory])
    inc = lambda obs: 3.2 * REPLAY['action'](net, obs)
    actual = inc(x)
    reflected = inc(x * SIGN)
    no_preview = x.copy()
    no_preview[:, 9:12] = 0
    no_preview_inc = inc(no_preview)
    carry = x[:, 7] * 32
    commanded = np.rad2deg(trace[:, 13])
    expected = np.clip(carry + actual, -32, 32)
    inc_err = np.max(abs(actual - 3.2 * trace[:, 12]))
    cmd_err = np.max(abs(expected - commanded))
    assert max(inc_err, cmd_err) < 2e-5
    curve = x[:, 6] != 0
    entry = np.flatnonzero(curve)[0]
    far = np.flatnonzero(x[:, 11] != 0)[0]
    arc_ids = np.flatnonzero(curve)
    peak = arc_ids[np.argmax(abs(errors[curve]))]
    defect = actual + reflected
    ticks = []
    for i, ti in enumerate(t):
        ticks.append(dict(run=folder.name, t_s=round(ti, 7), s_m=station[i], ey_cm=errors[i],
                          increment_deg=actual[i], reflected_increment_deg=reflected[i],
                          mirror_increment_residual_deg=defect[i], no_preview_increment_deg=no_preview_inc[i],
                          preceding_command_deg=carry[i], actual_command_deg=commanded[i], actual_steer_norm=x[i,5],
                          steer_rate_norm=x[i,8], current_curvature_norm=x[i,6],
                          preview_near_norm=x[i,9], preview_middle_norm=x[i,10], preview_far_norm=x[i,11]))
    report = dict(run=folder.name, samples=len(t), max_replay_increment_error_deg=inc_err,
                  max_replay_command_error_deg=cmd_err, first_increment_deg=actual[0],
                  first_reflected_increment_deg=reflected[0], first_defect_deg=defect[0],
                  max_all_fixed_input_defect_deg=np.max(abs(defect)), max_arc_fixed_input_defect_deg=np.max(abs(defect[curve])),
                  far_preview_s=round(t[far],7), middle_preview_s=round(t[np.flatnonzero(x[:,10]!=0)[0]],7),
                  near_preview_s=round(t[np.flatnonzero(x[:,9]!=0)[0]],7), arc_entry_s=round(t[entry],7),
                  far_preceding_command_deg=carry[far],far_increment_deg=actual[far],
                  far_increment_no_preview_deg=no_preview_inc[far], entry_command_deg=commanded[entry],
                  entry_ey_cm=errors[entry],arc_ey_min_cm=min(errors[curve]),arc_ey_max_cm=max(errors[curve]),
                  arc_max_abs_ey_s=round(t[peak],7),arc_peak_signed_ey_cm=errors[peak],
                  max_abs_request_deg=max(abs(actual)),max_abs_command_deg=max(abs(commanded)),
                  cmd_saturation_ticks=int(np.count_nonzero(abs(carry+actual)>32+1e-7)))
    return dict(t=t, x=x, inc=actual, reflected=reflected, ey=errors, cmd=commanded,
                carry=carry,curve=curve, far=far,entry=entry), ticks, report


def paired(net, name, left, right):
    n=min(len(left['t']),len(right['t']))
    t=left['t'][:n]
    assert np.array_equal(t,right['t'][:n])
    lx,rx=left['x'][:n],right['x'][:n]
    assert np.array_equal(lx[0]*SIGN,rx[0])
    swapped = []
    for source,target in [(lx,rx),(rx,lx)]:
        swapped.append(REPLAY['paired_replay'](net,(t,source*SIGN),(t,target),name))
    sh = {group:.5*np.array([a[group+'_shapley_deg']+b[group+'_shapley_deg'] for a,b in zip(*swapped)])
          for group in GROUPS}
    def total(key): return left[key][:n]+right[key][:n]
    direct=(total('inc')+total('reflected'))/2
    state=total('inc')-direct
    assert np.max(abs(state-sum(sh.values()))) < 3e-6
    clamp=total('cmd')-total('carry')-total('inc')
    assert np.max(abs(total('cmd')-total('carry')-direct-state-clamp))<1e-10
    rows = []
    for i,ti in enumerate(t):
        row=dict(level=name,t_s=round(ti,7),left_ey_cm=left['ey'][i],right_ey_cm=right['ey'][i],
                 mirror_error_cm=total('ey')[i],left_command_deg=left['cmd'][i],right_command_deg=right['cmd'][i],
                 mirror_command_sum_deg=total('cmd')[i],preceding_command_sum_deg=total('carry')[i],
                 increment_sum_deg=total('inc')[i],fixed_input_network_defect_deg=direct[i],
                 closed_loop_input_difference_deg=state[i],clamp_and_roundoff_deg=clamp[i])
        row.update({k+'_shapley_deg':v[i] for k,v in sh.items()})
        rows.append(row)
    assert left['far']==right['far'] and left['entry']==right['entry']
    curve=left['curve'][:n]&right['curve'][:n]
    idx=np.flatnonzero(curve)
    li,ri=left['ey'][:n][idx],right['ey'][:n][idx]
    avg=(li+ri)/2
    half_diff=(li-ri)/2
    imax=np.argmax(abs(li+ri))
    signed_delta=float(np.mean(li**2-ri**2))
    signed_term=float(4*np.mean(avg*half_diff))
    assert abs(signed_delta-signed_term)<1e-10
    metrics=dict(level=name,equal_inputs_under_reflection_first_tick=True,shared_ticks=n,common_arc_ticks=len(idx),
                 first_command_sum_deg=total('cmd')[0], max_abs_command_sum_deg=max(abs(total('cmd'))),
                 max_abs_current_arc_increment_sum_deg=max(abs(total('inc')[idx])),
                 peak_mirror_error_s=round(t[idx[imax]],7),peak_mirror_signed_error_cm=li[imax]+ri[imax],
                 peak_mirror_left_ey_cm=li[imax],peak_mirror_right_ey_cm=ri[imax],
                 arc_left_minus_right_ms_cm2=signed_delta,arc_geometric_identity_cm2=signed_term,
                 arc_window_min_common_error_cm=min(avg),arc_window_max_common_error_cm=max(avg),
                 far_on_s=round(t[left['far']],7),first_curve_s=round(t[left['entry']],7))
    return rows,metrics


def main():
    OUT.mkdir(exist_ok=True,parents=True)
    net=REPLAY['frozen_network']()
    ticks,summary,paired_ticks,moments=[],[],[],[]
    small_starts = {}
    for level in CONDITIONS:
        records=[]
        for side in ['L','R']:
            name=f'{level}_{side}_RL'
            rec,measure,audit=load_run(SOURCE/name,net)
            records.append(rec)
            if level in ('small', 'opposite_small'):
                small_starts[name] = rec
            summary.append(audit)
            ticks.extend(measure)
        rows,stats=paired(net,level,*records)
        paired_ticks.extend(rows)
        moments.append(stats)
    export('actor_run_summary',summary)
    export('actor_measured_and_mirrored_ticks',ticks)
    export('actor_mirror_pair_ticks',paired_ticks)
    export('actor_pair_summary',moments)
    same_start = []
    for lg,rg in [('small','opposite_small'),('opposite_small','small')]:
        ln,rn = lg+'_L_RL',rg+'_R_RL'
        l,r = small_starts[ln],small_starts[rn]
        i = l['far']
        assert i==r['far'] and np.array_equal(l['x'][:i],r['x'][:i])
        assert np.array_equal(l['cmd'][:i],r['cmd'][:i]) and np.array_equal(l['ey'][:i],r['ey'][:i])
        assert np.flatnonzero(l['x'][i] != r['x'][i]).tolist() == [11]
        neutral = l['x'][i:i+1].copy()
        neutral[:,11] = 0
        same_start.append(dict(left=ln,right=rn,starting_ey_cm=l['ey'][0],identical_observations_commands_ey_prior_ticks=i,
                          first_diverging_input='far_preview_curvature',first_diverging_tick_s=round(l['t'][i],7),
                          common_previous_command_deg=l['carry'][i],left_increment_deg=l['inc'][i],
                          right_increment_deg=r['inc'][i],zero_far_preview_increment_deg=(3.2*REPLAY['action'](net,neutral))[0]))
    export('actor_same_start_first_divergence',same_start)
    print(f'{len(summary)} runs, {len(ticks)} original decisions replayed, {len(paired_ticks)} paired decisions.')


if __name__=='__main__':
    main()
