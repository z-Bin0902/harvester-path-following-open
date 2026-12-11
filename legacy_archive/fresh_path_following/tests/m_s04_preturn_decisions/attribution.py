"""Exact single-tick mirror decomposition of the frozen M-s04 steering increments."""
import csv
from functools import lru_cache
import json
from math import comb
from pathlib import Path
import runpy

import numpy as np


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/'results/m_s04_preturn_decisions/attribution'
NATIVE = ROOT/'results/headland_90_20261127/runs'
LIB = runpy.run_path(str(ROOT/'tests/symmetry_followup_20261127/replay_actor.py'))
KEYS = ('ey','epsi','vx','vy','yaw_rate','wheel','curvature','prev_cmd','wheel_rate','near','mid','far')
UNITS = ('cm','deg','m/s','m/s','deg/s','deg','1/m','deg','deg/s','1/m','1/m','1/m')
SCALES = np.array([200.,90.,2.,1.,180/np.pi,32.,1/5.2,32.,16.,1/5.2,1/5.2,1/5.2])
SIGN = LIB['SIGN']
NEUTRAL = np.array([0.,0.,.5,0.,0.,0.,0.,0.,0.,0.,0.,0.])
WINDOWS = {'approach_15_19p8': (15,19.8), 'no_preview_15_17p2': (15,17.2),
           'preview_17p4_19p8': (17.4,19.8), 'far_only_17p4_18p6': (17.4,18.6),
           'far_mid_18p8_19p4': (18.8,19.4), 'all_preview_19p6_19p8': (19.6,19.8)}


def write(name, rows):
    with (OUT/name).open('w',newline='') as f:
        w=csv.DictWriter(f,list(rows[0]));w.writeheader();w.writerows(rows)


@lru_cache(maxsize=13)
def coalitions(count):
    ids=np.arange(1<<count)
    masks=(ids[:,None] & (1<<np.arange(count)))!=0
    weights=np.array([1/(count*comb(count-1,k)) for k in range(count)])
    return masks, [(ids[~masks[:,j]], weights[masks[~masks[:,j]].sum(axis=1)]) for j in range(count)]


def shapley(net,source,target,defect=False):
    # Null players can be removed without altering the exact Shapley values.
    used=np.flatnonzero(source!=target)
    out=np.zeros(len(target))
    if not len(used):
        return out
    mask,terms=coalitions(len(used))
    mixtures=np.broadcast_to(source,(len(mask),len(source))).copy()
    mixtures[:,used]=np.where(mask,target[used],source[used])
    values=3.2*LIB['action'](net,mixtures)
    if defect:
        values=values+3.2*LIB['action'](net,mixtures*SIGN)
    for j,(ids,w) in enumerate(terms):
        out[used[j]]=np.dot(w,values[ids|(1<<j)]-values[ids])
    assert abs(out.sum()-(values[-1]-values[0]))<1e-8
    return out


def main():
    OUT.mkdir(exist_ok=True,parents=True)
    net=LIB['frozen_network']()
    action=lambda x: 3.2*LIB['action'](net,x)
    neutral_defect=2*float(action(NEUTRAL[None,:])[0])
    l, r = [LIB['load'](NATIVE/f'away_{s}_RL') for s in 'LR']
    t=l[0][:101].round(7);assert np.array_equal(t,r[0][:101].round(7))
    lx,rx=l[1][:101,:12],r[1][:101,:12]
    cmd_l,cmd_r=np.rad2deg(l[1][:101,13]),np.rad2deg(r[1][:101,13])
    inc_l,inc_r=l[1][:101,12]*3.2,r[1][:101,12]*3.2
    al,am_l,ar,am_r=[action(x) for x in (lx,lx*SIGN,rx,rx*SIGN)]
    replay_err=np.max(abs(np.stack([inc_l-al,inc_r-ar])))
    no_preview = []
    for x in (lx,rx):
        cp=x.copy();cp[:,9:]=0;no_preview.append(action(cp))
    odd=(al+am_l+ar+am_r)/2
    total=al+ar
    carry=(lx[:,7]+rx[:,7])*32.
    feedback=total-odd
    assert np.max(abs(cmd_l+cmd_r-(inc_l+inc_r+carry)))<1e-5 and replay_err<2e-6
    assert np.array_equal(lx[0]*SIGN,rx[0])
    stats=[]; observations=[]; quant_rows=[]; prior_source=0.
    for i,ti in enumerate(t):
        d=dict(t_s=ti,left_delta_deg=inc_l[i],right_delta_deg=inc_r[i],delta_gap_deg=inc_l[i]+inc_r[i],
               left_cmd_deg=cmd_l[i],right_cmd_deg=cmd_r[i],cmd_gap_deg=cmd_l[i]+cmd_r[i],carry_gap_deg=carry[i],
               policy_defect_deg=odd[i],feedback_deg=feedback[i],neutral_defect_deg=neutral_defect,
               defect_at_left_state_deg=al[i]+am_l[i],defect_at_right_state_deg=ar[i]+am_r[i],
               left_no_preview_increment_deg=no_preview[0][i],right_no_preview_increment_deg=no_preview[1][i],
               delta_gap_without_preview_deg=no_preview[0][i]+no_preview[1][i],
               preview_presence_effect_on_gap_deg=total[i]-no_preview[0][i]-no_preview[1][i])
        d['clamp_roundoff_deg']=d['cmd_gap_deg']-carry[i]-total[i]
        d['replay_roundoff_deg']=total[i]-d['delta_gap_deg']
        d['identity_error_deg']=d['cmd_gap_deg']-prior_source-d['delta_gap_deg']
        prior_source=d['cmd_gap_deg']
        s1=shapley(net,lx[i]*SIGN,rx[i]);s2=shapley(net,rx[i]*SIGN,lx[i])
        # Separate same-state even term from closed-loop measured-input mismatches.
        f=(s1+s2)/2.
        m=(shapley(net,NEUTRAL,lx[i],True)+shapley(net,NEUTRAL,rx[i],True))/2.
        assert abs(m.sum()+neutral_defect-odd[i])<3e-6 and abs(f.sum()-feedback[i])<3e-6
        for term,vals in [('feedback',f),('defect',m),('total',m+f)]:
            d.update({'sh_'+term+'_'+k:v for k,v in zip(KEYS,vals)})
        stats.append(d)
        for j,k in enumerate(KEYS):
            a=lx[i,j]*SCALES[j];b=rx[i,j]*SCALES[j]
            observations.append(dict(t_s=ti,feature=k,unit=UNITS[j],left_native=a,right_native=b,
                     expected_right=SIGN[j]*a,right_minus_expected=b-SIGN[j]*a,left_normalized=lx[i,j],
                     right_normalized=rx[i,j],normalized_mirror_difference=rx[i,j]-SIGN[j]*lx[i,j]))
    write('ticks.csv',stats);write('observations.csv',observations)
    means=[]
    for window,(a,b) in WINDOWS.items():
        group=[row for row in stats if a<=row['t_s']<=b]
        for cat in ('feedback','defect','total'):
            for k in KEYS:
                arr=np.array([row['sh_'+cat+'_'+k] for row in group])
                quant_rows.append(dict(window=window,component=cat,feature=k,n=len(arr),signed_sum_deg=arr.sum(),
                    sum_abs_deg=abs(arr).sum(),mean_abs_deg_per_tick=abs(arr).mean(),peak_abs_deg_per_tick=abs(arr).max()))
        means.append(dict(window=window, n=len(group), incoming_command_gap_deg=group[0]['carry_gap_deg'],
            end_command_gap_deg=group[-1]['cmd_gap_deg'],sum_increment_gap_deg=sum(h['delta_gap_deg'] for h in group),
            sum_policy_defect_deg=sum(h['policy_defect_deg'] for h in group),sum_feedback_deg=sum(h['feedback_deg'] for h in group),
            sum_defect_at_left_state_deg=sum(h['defect_at_left_state_deg'] for h in group),
            sum_defect_at_right_state_deg=sum(h['defect_at_right_state_deg'] for h in group),
            sum_neutral_defect_deg=neutral_defect*len(group),
            sum_preview_presence_effect_on_gap_deg=sum(h['preview_presence_effect_on_gap_deg'] for h in group)))
    write('periods.csv',quant_rows);write('window_totals.csv',means)
    obs_diff=rx-lx*SIGN
    max_abs=float(max(abs(s['identity_error_deg']) for s in stats))
    first=lambda flags: float(t[np.flatnonzero(flags)[0]]) if np.any(flags) else None
    audit=dict(ticks=len(stats),prewindow_ticks=25,max_actual_increment_replay_difference_deg=replay_err,
          max_delta_recurrence_residual_deg=max_abs,neutral_1mps_defect_deg=neutral_defect,
          max_abs_defect_budget_residual_deg=max(abs(q['policy_defect_deg']-neutral_defect-sum(q['sh_defect_'+k] for k in KEYS)) for q in stats),
          max_abs_feedback_budget_residual_deg=max(abs(q['feedback_deg']-sum(q['sh_feedback_'+k] for k in KEYS)) for q in stats),
          first_action_difference_over_1e_5_deg_s=first(abs(inc_l+inc_r)>1e-5),
          first_nonmirror_observation_s={k:first(abs(obs_diff[:,i])>1e-7) for i,k in enumerate(KEYS)},
          first_curvature_seen_s={side:{k:first(abs(x[:,j])>0) for k,j in [('current',6),('near',9),('mid',10),('far',11)]}
                                  for side,x in [('L',lx),('R',rx)]},
          start_mirror_observations_exact=np.array_equal(lx[0]*SIGN,rx[0]),
          source='Original two headland_90_20261127 away runs and frozen M-s04. Equal 0.2s clock, 20.0s is first arc tick.',
          method='D=half the sum of the two fixed-state parity defects f(x)+f(Mx); F=observed action sum minus D. Feedback Shapley values are the mean of both directions of substitution from a reflected state to the opposite observed state. Fixed-state Shapley values are the mean across actual sides of exact marginal allocations of the parity defect relative to the centered, straight, 1 m/s reference. Hybrid inputs are used only to query the frozen actor; attribution depends on baseline and interaction allocation.')
    (OUT/'audit.json').write_text(json.dumps(audit,indent=2)+'\n')


if __name__=='__main__':
    main()
