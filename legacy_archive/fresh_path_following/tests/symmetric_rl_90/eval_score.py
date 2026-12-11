"""Independent stage, trajectory, input, control-limit, actor, and pairwise assessment."""
import argparse
import csv
import json
from math import degrees
import runpy

import numpy as np
from eval_launch import ARMS, OUT, ROOT, TRAIN, digest, folder, register, write

SC=runpy.run_path(str(ROOT/'tests/headland_90/score.py'))
LIB=SC['LIB']
ACT=runpy.run_path(str(ROOT/'tests/symmetry_followup_20261127/replay_actor.py'))
PHASES=SC['PHASES']
READ=LIB['read_json']
WRITE=LIB['write']


def score_case(case, reference, networks):
    path=folder(case);d=READ(path/'declaration.json');s=READ(path/'summary.json')
    track,level,side,arm=[case[k] for k in ('track','level','side','arm')]
    assert d['level']==level and d['side']==side and d['arm']==s['arm']==arm
    assert d['initial_errors']==s['initial_errors'] and d['force_n']==0 and d['initial_errors']['s']==2
    assert d['initial_errors']['ey']==case['ey_m'] and abs(degrees(d['initial_errors']['ePsi'])-case['heading_deg'])<1e-8
    assert (d['radius_m'],d['lead_in_m'],d['lead_out_m'],d['arc_angle_deg'],d['speed_mps'],d['random_seed'])==(
        case['radius_m'],case['lead_in'],case['lead_out'],90,case['speed_mps'],case['seed'])
    assert d['sensor_profile_id']=='SENS-IDEAL-SYNC' and d['condition']=='K0' and d['rhoCalpha']==1.1 and d['load_id']=='empty'
    assert d['policy_file']==str(TRAIN/'candidate.mat' if arm=='NEW' else SC['POLICY'])
    assert s['analysis_status']=='COMPLETED' and s['execution_status']=='COMPLETED' and s['truth_isolation_verified']
    assert bool(s['mhe']['enabled'])==(arm=='MHE')
    samples,phases,rms=LIB['trace'](path/'series.csv',reference)
    col=lambda k: np.array([r[k] for r in samples])
    t=col('t_s');station=col('s_truth_m');ey=col('ey_truth_m');k=col('kappa_per_m')
    radius=d['radius_m'];lead=d['lead_in_m'];end=lead+np.pi*radius/2;sign=1 if side=='L' else -1
    angle=np.clip((station-lead)/radius,0,np.pi/2)
    ref_x=np.minimum(station,lead)+radius*np.sin(angle)
    ref_y=sign*(radius*(1-np.cos(angle))+np.maximum(station-end,0))
    assert np.all(np.diff(station)>0) and abs(ey[0]-case['ey_m'])<1e-6 and abs(degrees(col('epsi_truth_rad')[0])-case['heading_deg'])<1e-6
    refs=[(ref_x,'ref_x_m'),(ref_y,'ref_y_m'),(angle*sign,'ref_psi_rad'),(np.where((station>=lead)&(station<end),sign/radius,0),'kappa_per_m')]
    ref_diff=max(np.max(abs(v-col(key))) for v,key in refs)
    assert ref_diff<1e-9 and s['termination']=='PATH_END_REACHED' and s['path_completed']
    raw=LIB['raw_check'](path,dict(id=path.name,scene=6,arm=arm,force_n=0),dict(speed_mps=d['speed_mps'],height_m=1,nominal_mass_kg=7800,payload_kg=0))
    assert raw['minimum_force_N']==raw['maximum_force_N']==0 and raw['samples_environment']==s['verified_force_samples']
    truth,tt,ctr,tc,meta=SC['read_signals'](path);tt=tt.ravel();tc=tc.ravel()
    psi=np.interp(t,tt,np.unwrap(truth[2]));lever=s['control_point_x_m']-np.interp(t,tt,truth[39])
    xx=np.interp(t,tt,truth[0])+lever*np.cos(psi);yy=np.interp(t,tt,truth[1])+lever*np.sin(psi)
    rebuilt=-(xx-ref_x)*np.sin(sign*angle)+(yy-ref_y)*np.cos(sign*angle)
    geometry=float(np.max(abs(ey-rebuilt)));assert geometry<1e-8
    *limits,length=meta
    assert np.allclose(np.rad2deg(limits),[32,16,33,16],rtol=0,atol=1e-9) and abs(length-(end+d['lead_out_m']))<1e-9
    assert max(np.diff(tt))<.010001
    cmd=col('delta_cmd_rad');part=tt<=t[-1]+1e-8
    observed=[cmd,np.diff(cmd,prepend=0)/.2,truth[6,part],truth[7,part]]
    vio={k:int((abs(x)>limit+1e-9).sum()) for k,x,limit in zip(LIB['COUNTS'][2:],observed,limits)}
    assert all(v==s[k] for k,v in vio.items())
    fb=(ctr[10]>.5)&(tc<=t[-1]+1e-8)
    fault,fall=(np.unique(tc[fb&(ctr[j]>.5)]) for j in [9,29])
    assert len(fault)==s['fault_count'] and len(fall)==s['fallback_count']
    assert np.isclose(np.sqrt(np.mean(ey**2)),s['full_rmse_m'])
    replay=None;odd=None
    if arm in networks:
        times,obs=ACT['load'](path);x=obs[:,:12];net=networks[arm]
        def action(v):
            y=ACT['action'](net,v)
            return (y-ACT['action'](net,v*ACT['SIGN']))/2 if arm=='NEW' else y
        a=action(x)
        replay=float(np.max(abs(np.clip(32*x[:,7]+3.2*a,-32,32)-np.rad2deg(obs[:,13]))))
        assert max(np.max(abs(3.2*(a-obs[:,12]))),replay)<2e-5
        odd=float(np.max(abs(3.2*(a+action(x*ACT['SIGN'])))))
        if arm=='NEW':assert odd<2e-5
    arc=abs(k)>1e-9
    row=dict(track=track,level=level,side=side,arm=arm,initial_ey_m=case['ey_m'],heading_deg=case['heading_deg'],
        **{p+'_rms_cm':rms[p][1] for p in PHASES}, **{p+'_ticks':rms[p][0] for p in PHASES},
        bend_peak_cm=100*max(abs(ey[np.array(phases)=='bend'])),pure_arc_rms_cm=100*np.sqrt(np.mean(ey[arc]**2)),
        completed=True,operational_pass=bool(s['operational_pass']),faults=len(fault),fallbacks=len(fall),
        fallback_times_s=' '.join(f'{v:.1f}' for v in fall),violations=sum(vio.values()),truth_error_m=geometry,
        reference_error=ref_diff,actuator_replay_error_deg=replay,odd_defect_deg=odd,raw_samples=raw['samples_environment'],
        source=str(path.relative_to(ROOT)))
    return row,d


def main(baseline_only=False):
    ref=LIB['reference_windows']()
    net={'RL':ACT['frozen_network']()}
    if not baseline_only:
        lock=READ(TRAIN/'candidate_lock.json')
        assert digest(TRAIN/'candidate.mat')==lock['candidate_sha256'] and digest(TRAIN/'candidate_network.json')==lock['network_sha256']
        net['NEW']={k:np.asarray(v,dtype=np.float32) for k,v in READ(TRAIN/'candidate_network.json').items() if k in ('b1','b2','b3','w1','w2','w3')}
    rows=[];decl={}
    for case in register():
        if baseline_only and case['arm']=='NEW':continue
        r,d=score_case(case,ref,net);rows.append(r);decl[r['track'],r['level'],r['side'],r['arm']]=d
    for key,d in decl.items():
        matching=decl[*key[:3],'RL']
        keys=('side','level','path_id','speed_mps','random_seed','sensor_profile_id','condition','forcing','rhoCalpha','payload_kg','initial_errors','requested_duration_s')
        if key[3]=='NEW': keys+=('run_context','shadow','baseline_arm','baseline_dir')
        assert all(d[k]==matching[k] for k in keys), key
    if baseline_only:
        WRITE(OUT/'baseline_audit.csv',rows)
        return
    WRITE(OUT/'phase_scores.csv',rows);pairs=[];agg=[]
    for r in rows:
        if r['arm']!='NEW':continue
        ref_name='FG' if r['side']=='R' else 'RL'
        b=next(z for z in rows if all(r[k]==z[k] for k in ('track','level','side')) and z['arm']==ref_name)
        val,base=r['bend_rms_cm'],b['bend_rms_cm']
        pairs.append(dict(track=r['track'],level=r['level'],side=r['side'],ey_m=r['initial_ey_m'],heading_deg=r['heading_deg'],benchmark=ref_name,
            candidate_bend_cm=val,benchmark_bend_cm=base,delta_cm=val-base,change_percent=100*(val/base-1),
            strict_met=val<base if r['side']=='R' else val<=base,
            left_within_5pct=(val<=base*1.05) if r['side']=='L' else ''))
    for track in ('primary','holdout'):
        for side in ('L','R'):
            for arm in ARMS:
                group=[r for r in rows if r['track']==track and r['side']==side and r['arm']==arm]
                agg.append(dict(track=track,side=side,arm=arm,n=len(group),**{ph+'_'+stat+'_cm':fun([r[ph+'_rms_cm'] for r in group])
                    for ph in PHASES for stat,fun in [('mean',np.mean),('worst',max)]}))
    WRITE(OUT/'paired_goals.csv',pairs);WRITE(OUT/'by_side.csv',agg)
    mirrors=[]
    candidate_cases=[c for c in register() if c['arm']=='NEW']
    for c in (c for c in candidate_cases if c['side']=='L'):
        partner=next(k for k in candidate_cases if k['track']==c['track'] and k['level']==c['level'] and k['side']=='R')
        traces=[LIB['table'](folder(k)/'series.csv') for k in (c,partner)]
        ey,spos,times=([np.array([v[column] for v in tr]) for tr in traces] for column in ('ey_truth_m','s_truth_m','t_s'))
        n=min(len(z) for z in ey);assert np.array_equal(times[0][:n],times[1][:n])
        residual=100*abs(ey[0][:n]+ey[1][:n]);overlap=(spos[0]>=spos[1][0])&(spos[0]<=spos[1][-1])
        mirrors.append(dict(track=c['track'],level=c['level'],max_time_mirror_cm=max(residual),peak_time_s=times[0][np.argmax(residual)],
                        max_station_mirror_cm=100*max(abs(ey[0][overlap]+np.interp(spos[0][overlap],spos[1],ey[1])))))
    WRITE(OUT/'candidate_mirror_pairs.csv',mirrors)
    group_checks=[]
    for track in ('primary','holdout'):
        eligible=[r for r in rows if r['track']==track]
        cs=[r for r in eligible if r['arm']=='NEW']
        goals=[r for r in pairs if r['track']==track]
        left=[r for r in goals if r['side']=='L']
        right=[r for r in goals if r['side']=='R']
        group_checks.append(dict(track=track,runs=len(eligible),completed=sum(r['completed'] for r in eligible),
                candidate_runs=len(cs),candidate_operational_pass=sum(r['operational_pass'] for r in cs),
                candidate_faults=sum(r['faults'] for r in cs),candidate_fallbacks=sum(r['fallbacks'] for r in cs),
                candidate_violations=sum(r['violations'] for r in cs),
                candidate_max_replay_error_deg=max(r['actuator_replay_error_deg'] for r in cs),
                candidate_max_same_state_mirror_sum_deg=max(r['odd_defect_deg'] for r in cs),
                right_beats_fixed=sum(r['strict_met'] for r in right),right_total=len(right),
                left_no_worse_than_m_s04=sum(r['strict_met'] for r in left),left_within_5pct=sum(r['left_within_5pct'] for r in left),left_total=len(left)))
    state=READ(OUT/'tested_policy.json')
    audit=dict(tested_policy=state,assessed=len(rows),newly_run=sum(not(r['track']=='primary' and r['arm']!='NEW') for r in rows),
               reused=30,raw_samples=sum(r['raw_samples'] for r in rows),
               truth_error_m=max(r['truth_error_m'] for r in rows),reference_error=max(r['reference_error'] for r in rows),
               checks=group_checks)
    write(OUT/'audit.json',audit)
    print(json.dumps(audit,indent=2))


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--baseline',action='store_true'); main(ap.parse_args().baseline)
