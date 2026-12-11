"""Reconstruct benchmark phase errors and independently verify the deployed 13-point actor."""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

from benchmark import CODE, ROOT, OUT, OLD, SPARSE, TRAIN, cases, sha, save

sys.path.append(str(ROOT/'tests/symmetric_rl_90'))
import eval_launch as historical
import eval_score as metrics

READ=metrics.READ
LIB=metrics.LIB
PHASES=metrics.PHASES
ARMS=(*historical.ARMS,'DENSE')


def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def network(directory):
    lock=READ(directory/'candidate_lock.json')
    for file,key in [('candidate.mat','candidate_sha256'),('candidate_network.json','network_sha256')]:
        assert sha(directory/file)==lock[key]
    return {k:np.asarray(v,dtype=np.float32) for k,v in READ(directory/'candidate_network.json').items()
            if k in ('w1','w2','w3','b1','b2','b3')}


def recover_baselines(ref):
    cache=OUT/'baseline_recheck.csv'
    if cache.exists() and (OUT/'baseline_audit.json').exists():
        assert sha(cache)==READ(OUT/'baseline_audit.json')['score_sha256']
        result=rows(cache)
        float_columns=['initial_ey_m','heading_deg',*(p+'_rms_cm' for p in PHASES),'bend_peak_cm','pure_arc_rms_cm','truth_error_m','reference_error']
        for r in result:
            for k in float_columns:r[k]=float(r[k])
            for k in ('faults','fallbacks','violations','raw_samples',*(p+'_ticks' for p in PHASES)):r[k]=int(r[k])
            for k in ('operational_pass','completed'):r[k]=r[k]=='True'
        return result
    archive=rows(OLD/'phase_scores.csv')
    by_case={(r['track'],r['level'],r['side'],r['arm']):r for r in archive}
    nets={'RL':metrics.ACT['frozen_network'](),'NEW':network(SPARSE)}
    result=[]
    errors=[]
    for c in historical.design():
        r,d=metrics.score_case(c,ref,nets)
        b=by_case[tuple(c[k] for k in ('track','level','side','arm'))]
        errors.extend(abs(r[p+'_rms_cm']-float(b[p+'_rms_cm'])) for p in PHASES)
        assert all(r[k]==int(b[k]) for k in ('faults','fallbacks','violations','raw_samples'))
        assert r['source']==b['source']
        result.append(r)
    assert len(result)==56 and max(errors)<1e-9
    LIB['write'](cache,result)
    save(OUT/'baseline_audit.json',dict(trajectories=len(result),stage_scores=len(errors),
                 max_archive_difference_cm=max(errors),score_sha256=sha(cache),
                 native_and_csv_files_checked='all 56 paths; original actor and matched sparse actor replayed'))
    return result


def score_dense(c,ref,net,lock):
    folder=OUT/'runs'/c['id']
    d=READ(folder/'declaration.json')
    archived=READ(ROOT/c['template']/'declaration.json')
    for k,v in archived.items():
        if k not in ('arm','id','policy_file'):
            assert d[k]==v,(c['id'],k)
    assert d['arm']=='DENSE' and d['policy_file']==str(TRAIN/'candidate.mat') and d['policy_at_launch']==lock
    assert d['initial_errors']['ey']==c['ey_m'] and abs(np.rad2deg(d['initial_errors']['ePsi'])-c['heading_deg'])<1e-8
    s=READ(folder/'summary.json')
    assert s['id']==c['id'] and s['arm']=='DENSE'
    if not s['path_completed']:
        raise ValueError(f"{c['id']} did not complete: {s}; inspect and report incomplete trajectories before aggregation")
    assert s['analysis_status']==s['execution_status']=='COMPLETED' and s['termination']=='PATH_END_REACHED'
    assert s['truth_isolation_verified'] and not s['mhe']['enabled']
    raw=LIB['raw_check'](folder,dict(id=c['id'],arm=c['arm'],force_n=0,scene=d['scene']),
             dict(speed_mps=c['speed_mps'],height_m=1,nominal_mass_kg=7800,payload_kg=0))
    assert raw['minimum_force_N']==raw['maximum_force_N']==0 and raw['samples_environment']==s['verified_force_samples']
    trajectory,phases,rms=LIB['trace'](folder/'series.csv',ref)
    col=lambda key: np.array([z[key] for z in trajectory])
    t,station,ey,cmd,k=[col(key) for key in ('t_s','s_truth_m','ey_truth_m','delta_cmd_rad','kappa_per_m')]
    I=1 if c['side']=='L' else -1
    radius=c['radius_m']; lead=c['lead_in'];arcend=lead+np.pi/2*radius
    angle=np.clip((station-lead)/radius,0,np.pi/2)
    refx=np.minimum(station,lead)+radius*np.sin(angle)
    refy=I*(radius*(1-np.cos(angle))+np.maximum(station-arcend,0))
    curvature=lambda st: np.where((st>=lead)&(st<arcend),I/radius,0)
    ref_error=max(np.max(abs(a-col(k))) for a,k in ((refx,'ref_x_m'),(refy,'ref_y_m'),(I*angle,'ref_psi_rad'),(curvature(station),'kappa_per_m')))
    assert ref_error<1e-9 and np.all(np.diff(station)>0)
    truth,tt,ctrl,tc,meta=metrics.SC['read_signals'](folder)
    tt=tt.ravel();tc=tc.ravel()
    psi=np.interp(t,tt,np.unwrap(truth[2]))
    lever=s['control_point_x_m']-np.interp(t,tt,truth[39])
    x,y=np.interp(t,tt,truth[0])+lever*np.cos(psi),np.interp(t,tt,truth[1])+lever*np.sin(psi)
    rebuilt=-(x-refx)*np.sin(I*angle)+(y-refy)*np.cos(I*angle)
    geometry=max(abs(ey-rebuilt))
    assert geometry<1e-8 and max(abs(np.arctan2(np.sin(psi-I*angle),np.cos(psi-I*angle))-col('epsi_truth_rad')))<1e-8
    assert abs(ey[0]-c['ey_m'])<1e-8 and abs(np.rad2deg(col('epsi_truth_rad')[0])-c['heading_deg'])<1e-6
    *limits,length=meta
    assert np.allclose(np.rad2deg(limits),[32,16,33,16],rtol=0,atol=1e-9) and abs(length-(arcend+c['lead_out']))<1e-9
    assert max(np.diff(tt))<=c['step']+1e-9 and abs(max(np.diff(tt))-s['max_logged_step_s'])<1e-10
    mask=tt<=t[-1]+1e-8
    vio=[int(np.sum(abs(v)>lim+1e-9)) for v,lim in zip((cmd,np.diff(cmd,prepend=0)/.2,truth[6,mask],truth[7,mask]),limits)]
    assert all(s[key]==v for key,v in zip(LIB['COUNTS'][2:],vio))
    scored=(ctrl[10]>.5)&(tc<=t[-1]+1e-8)
    fault,fall=(np.unique(tc[scored&(ctrl[j]>.5)]) for j in (9,29))
    assert len(fault)==s['fault_count'] and len(fall)==s['fallback_count']
    assert abs(np.sqrt(np.mean(ey**2))-s['full_rmse_m'])<1e-9
    keys=['/r/logs/policy_trace/'+v for v in ('values','t')]
    blob=LIB['read_mat_matrices'](folder/'run.mat',keys)
    n=len(t); native=np.asarray(blob[keys[0]]).T[:n];times=np.asarray(blob[keys[1]]).ravel()[:n]
    assert native.shape==(n,24) and np.max(abs(times-t))<1e-9 and np.max(abs(tc[:n]-t))<1e-9
    assert np.all(ctrl[[4,10],:n]>.5)
    obs=native[:,:22]
    future=np.clip(ctrl[2,:n,None]+np.maximum(obs[:,2,None]*2,0)*np.arange(1,14)[None,:]/5,0,length)
    preview_error=np.max(abs(curvature(future)-obs[:,9:22]/5.2))
    assert preview_error<1e-10,(c['id'],preview_error)
    sign=-np.ones(22,dtype=np.float32);sign[2]=1
    actor=metrics.ACT['action']
    req=(actor(net,obs)-actor(net,obs*sign))/2
    # Same-state counterfactual. Retain current curvature and all three original
    # samples; fill the ten extra times by linear interpolation between them.
    common=obs[:,[6,10,14,21]]
    interp=obs.copy()
    interp[:,9:22]=np.array([np.interp(np.arange(1,14)/5,[0,.4,1.2,2.6],line) for line in common])
    assert np.array_equal(obs[:,[10,14,21]],interp[:,[10,14,21]])
    inferred=(actor(net,interp)-actor(net,interp*sign))/2
    info_effect=abs(req-inferred)*3.2
    extra_diff=np.any(abs(obs-interp)>1e-10,axis=1)
    calc=np.clip(obs[:,7]*32+3.2*req,-32,32)
    replay=max(np.max(abs(3.2*(req-native[:,22]))),np.max(abs(calc-np.rad2deg(cmd))))
    assert replay<2e-5 and np.max(abs(native[:,23]-cmd))<1e-10
    assert np.max(abs(32*obs[1:,7]-np.rad2deg(cmd[:-1])))<1e-7 and abs(obs[0,7])<1e-12
    arc=abs(k)>1e-9
    row=dict(track=c['track'],level=c['level'],side=c['side'],arm=c['arm'],initial_ey_m=c['ey_m'],heading_deg=c['heading_deg'],
        **{p+'_rms_cm':rms[p][1] for p in PHASES},**{p+'_ticks':rms[p][0] for p in PHASES},
        bend_peak_cm=100*max(abs(ey[np.array(phases)=='bend'])),pure_arc_rms_cm=100*np.sqrt(np.mean(ey[arc]**2)),
        completed=True,operational_pass=bool(s['operational_pass']),faults=len(fault),fallbacks=len(fall),
        fallback_times_s=' '.join(f'{v:.1f}' for v in fall),violations=sum(vio),truth_error_m=geometry,
        reference_error=ref_error,actuator_replay_error_deg=replay,odd_defect_deg=0.,raw_samples=raw['samples_environment'],
        source=str(folder.relative_to(ROOT)))
    audit=dict(id=c['id'],ticks=n,preview_points=n*13,max_curvature_error_m_inv=preview_error,
               action_replay_max_deg=replay,observed_max_step_s=max(np.diff(tt)),mat_sha256=sha(folder/'run.mat'),
               preview_ticks_differ_from_interpolation=int(extra_diff.sum()),
               steering_increment_change_gt_001deg=int((info_effect>.01).sum()),
               peak_increment_change_vs_interpolated_3pt_deg=max(info_effect))
    return row,audit


def aggregate(result):
    bycase={(r['track'],r['level'],r['side'],r['arm']):r for r in result}
    pairs=[];aggregates=[];checks=[]
    for key,dense in bycase.items():
        if key[-1]!='DENSE':continue
        comparators=['NEW','FG','RL','MHE']
        for alt in comparators:
            b=bycase[(*key[:3],alt)]
            diffs={p+'_delta_cm':dense[p+'_rms_cm']-b[p+'_rms_cm'] for p in PHASES}
            pairs.append(dict(track=key[0],level=key[1],side=key[2],comparator=alt,
                     **diffs,dense_bend_cm=dense['bend_rms_cm'],comparator_bend_cm=b['bend_rms_cm'],
                     bend_change_pct=100*diffs['bend_delta_cm']/b['bend_rms_cm'],
                     inside_5pct=dense['bend_rms_cm']<=1.05*b['bend_rms_cm']))
    for track in ('primary','holdout'):
        for side in ('L','R'):
            for arm in ARMS:
                g=[r for r in result if (r['track'],r['side'],r['arm'])==(track,side,arm)]
                aggregates.append(dict(track=track,side=side,arm=arm,n=len(g),
                    **{p+'_'+stat+'_cm':func([r[p+'_rms_cm'] for r in g]) for p in PHASES for stat,func in [('mean',np.mean),('worst',max)]},
                    completed=sum(r['completed'] for r in g),operational_pass=sum(r['operational_pass'] for r in g),
                    faults=sum(r['faults'] for r in g),fallbacks=sum(r['fallbacks'] for r in g),violations=sum(r['violations'] for r in g)))
        pa=[p for p in pairs if p['track']==track]
        target=lambda side,alt:[p for p in pa if p['side']==side and p['comparator']==alt]
        left=target('L','RL');right=target('R','FG')
        checks.append(dict(track=track,n_left=len(left),n_right=len(right),
                    left_keep=sum(p['bend_delta_cm']<=0 for p in left),left_within_5pct=sum(p['inside_5pct'] for p in left),
                    right_beats_fixed=sum(p['bend_delta_cm']<0 for p in right),
                    joint_both_goals=sum(p['bend_delta_cm']<=0 and next(z for z in right if z['level']==p['level'])['bend_delta_cm']<0 for p in left),
                    beats_matched_left=sum(p['bend_delta_cm']<0 for p in target('L','NEW')),
                    beats_matched_right=sum(p['bend_delta_cm']<0 for p in target('R','NEW'))))
    LIB['write'](OUT/'paired_goals.csv',pairs)
    LIB['write'](OUT/'by_side.csv',aggregates)
    return checks


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--baseline',action='store_true')
    a=p.parse_args()
    ref=LIB['reference_windows']()
    result=recover_baselines(ref)
    if a.baseline:return
    net=network(TRAIN);lock=READ(OUT/'policy_at_launch.json')
    assert sha(TRAIN/'candidate.mat')==lock['policy_sha256']
    fine=[];audits=[]
    for c in cases():
        r,checks=score_dense(c,ref,net,lock)
        audits.append(checks)
        if c['step']==.01:result.append(r)
        else:fine.append(r)
    assert len(result)==70 and len(fine)==2
    LIB['write'](OUT/'phase_scores.csv',result)
    goals=aggregate(result)
    five=rows(ROOT/'results/symmetric_rl_90/precision/scores.csv')
    for r in five:
        if r['arm']=='candidate':r['arm']='NEW'
    fine_out=[]
    for normal in result:
        if (normal['track'],normal['level'])!=('primary','away'):continue
        refrow=next(z for z in (fine if normal['arm']=='DENSE' else five) if z['side']==normal['side'] and z['arm']==normal['arm'])
        fine_out.append(dict(side=normal['side'],arm=normal['arm'], **{p+'_10ms_cm':normal[p+'_rms_cm'] for p in PHASES},
                            **{p+'_5ms_cm':float(refrow[p+'_rms_cm']) for p in PHASES},
                            bend_change_cm=float(refrow['bend_rms_cm'])-normal['bend_rms_cm'],source_5ms=refrow['source']))
    LIB['write'](OUT/'fine_grid.csv',fine_out)
    LIB['write'](OUT/'dense_actor_audit.csv',audits)
    main_audits=[z for z in audits if not z['id'].endswith('5ms')]
    save(OUT/'audit.json',dict(policy=lock,historical_runs=56,dense_primary_and_prior_holdout_runs=14,extra_dense_fine_grid_runs=2,
        checks=goals,actor_replay_max_deg=max(z['action_replay_max_deg'] for z in audits),
        analytic_preview_points_main=sum(z['preview_points'] for z in main_audits),
        analytic_preview_error_m_inv=max(z['max_curvature_error_m_inv'] for z in audits),
        counterfactual_interpolated_preview=dict(
            definition='Retain current and three sparse curvature samples. In frozen 13-point actor, interpolate the other ten at the same vehicle state. Offline steering request comparison only.',
            ticks=sum(z['ticks'] for z in main_audits),
            different_preview_ticks=sum(z['preview_ticks_differ_from_interpolation'] for z in main_audits),
            action_changed_by_gt_001deg_ticks=sum(z['steering_increment_change_gt_001deg'] for z in main_audits),
            max_action_change_deg=max(z['peak_increment_change_vs_interpolated_3pt_deg'] for z in main_audits)),
        truth_geometry_max_error_m=max(r['truth_error_m'] for r in result),phase_scores_sha256=sha(OUT/'phase_scores.csv')))
    print(json.dumps(goals,indent=2))


if __name__=='__main__':
    main()
