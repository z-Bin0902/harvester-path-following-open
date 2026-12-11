"""Independently score the prospectively registered quarter turns from native plant and policy logs."""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from confirm_launch import OUT, ROOT, STUDY, scenes, sha
from benchmark_score import LIB, PHASES, metrics, network

TS = .2
ARMS = ('raw3','matched3','fixed','dense13')
GROUP = ('geometry','attitude','side')
READ = LIB['read_json']
WRITE = LIB['write']


def stats(values):
    return float(np.sqrt(np.mean(values**2))), float(np.max(np.abs(values)))


def actor_check(case, mat, time, command, controller, get_curvature, path_length, net):
    # Compare the logged observation field by field against the physical sensor and reference.
    traces = mat['/r/logs/policy_trace/values'].T[:len(time)]
    t_policy = mat['/r/logs/policy_trace/t'].ravel()[:len(time)]
    sensor = mat['/r/logs/sensor/values'].T[:len(time)]
    t_sensor = mat['/r/logs/sensor/t'].ravel()[:len(time)]
    assert np.allclose(t_policy,time,atol=1e-9,rtol=0) and np.allclose(t_sensor,time,atol=1e-9,rtol=0)
    assert np.all(sensor[:,0]>.5)
    dense = case['arm']=='dense13'
    tau = np.arange(1,14)/5 if dense else np.array([.4,1.2,2.6])
    z = traces[:,:-2]; n=z.shape[1]; assert n==9+len(tau)
    observed = np.column_stack([controller[0]/2,controller[1]/(np.pi/2),sensor[:,4]/2,
        sensor[:,5],sensor[:,6],sensor[:,7]/np.deg2rad(32),controller[3]*5.2,
        np.r_[0,command[:-1]]/np.deg2rad(32),np.r_[0,np.diff(sensor[:,7])]/(TS*np.deg2rad(16))])
    assert np.max(abs(observed-z[:,:9]))<1e-9
    ahead=np.clip(controller[2,:,None]+np.maximum(sensor[:,4,None],0)*tau,0,path_length)
    preview_error=float(np.max(abs(get_curvature(ahead)-z[:,9:]/5.2)))
    assert preview_error<1e-10
    infer=metrics.ACT['action']; requested=infer(net,z)
    if case['arm']!='raw3':
        mirror=-np.ones(n,dtype=np.float32); mirror[2]=1
        requested=(requested-infer(net,z*mirror))/2
    assert requested.shape==time.shape
    applied=np.clip(32*z[:,7]+3.2*requested,-32,32)
    replay_error=float(max(np.max(abs(3.2*(requested-traces[:,-2]))),np.max(abs(applied-np.rad2deg(command)))))
    assert np.max(abs(traces[:,-1]-command))<1e-10 and replay_error<2e-5
    return len(time)*len(tau),preview_error,replay_error


def score(case, reference, nets):
    path=OUT/'runs'/case['id']; d,s=(READ(path/f) for f in ['declaration.json','summary.json'])
    arm=case['arm']; sg=1 if case['side']=='L' else -1
    init=sg*.6; heading=sg*(-10 if case['attitude']=='toward' else 10)
    assert d['confirmation_case']==case and d['confirmation_arm']==arm and d['study_policy']==case['policy']
    assert d['id']==case['id']==s['id'] and s['path_id']==d['path_id']==f"{case['geometry']}_{case['side']}_90"
    assert arm=='fixed' or sha(Path(case['policy']))==case['policy_sha']
    assert d['rhoCalpha']==1.1 and d['load_id']=='empty' and d['payload_kg']==0 and d['condition']=='K0'
    assert d['random_seed']==case['seed'] and d['sensor_profile_id']=='SENS-IDEAL-SYNC'
    assert d['initial_errors']=={'s':2,'ey':init,'ePsi':math.radians(heading)}
    assert d['arc_angle_deg']==90 and (d['radius_m'],d['lead_in_m'],d['lead_out_m'],d['speed_mps'])==tuple(case[k] for k in ('R_m','lead_in_m','lead_out_m','speed_mps'))
    assert d['force_n']==0 and all(v==0 for v in d['forcing']['lateral_force_n'])
    assert s['truth_isolation_verified'] and s['controller']==('A' if arm=='fixed' else 'RL')
    completed=s['path_completed'] and s['actual_termination']==s['termination']=='PATH_END_REACHED'
    assert s['execution_status']=='COMPLETED' and completed,(case['id'],'inspect incomplete outcome before pooling',s)
    trajectory,labels,checks=LIB['trace'](path/'series.csv',reference)
    series={k:np.asarray([v[k] for v in trajectory]) for k in trajectory[0]}
    time,st,ey,cmd=(series[k] for k in ('t_s','s_truth_m','ey_truth_m','delta_cmd_rad'))
    assert np.allclose(time,np.arange(len(time))*TS,rtol=0,atol=1e-9)
    keys=['truth/values','truth/t','environment/values','environment/t','controller/values','controller/t']
    if arm!='fixed':keys+=['sensor/values','sensor/t','policy_trace/values','policy_trace/t']
    fullkeys=['/r/logs/'+k for k in keys]
    fields=['uMax','rateMax','deltaPhysicalMax','physicalRateMax','path_length']
    fullkeys+=['/r/analysis_meta/'+k for k in fields]+['/r/meta/truth_isolation_wiring_verified']
    mat={k:np.asarray(a) for k,a in LIB['read_mat_matrices'](path/'run.mat',fullkeys).items()}
    assert mat['/r/meta/truth_isolation_wiring_verified'].item()==1
    truth=mat['/r/logs/truth/values']; tt=mat['/r/logs/truth/t'].ravel()
    control=mat['/r/logs/controller/values'];tc=mat['/r/logs/controller/t'].ravel()
    env=mat['/r/logs/environment/values']; et=mat['/r/logs/environment/t'].ravel()
    assert np.max(abs(env-np.array([case['speed_mps'],0,0,0,0,1,.64,.64])[:,None]))<1e-10
    assert np.all(truth[37]==7800) and np.all(truth[42]==0)
    assert np.all(np.diff(et)>=0) and et[-1]>=time[-1] and np.max(np.diff(tt))<=.010000001
    assert np.allclose(tc[:len(time)],time,atol=1e-9,rtol=0)
    assert np.all(control[[4,10],:len(time)]>.5)
    assert np.max(abs(control[12,:len(time)]-cmd))<1e-9
    radius=case['R_m'];lead=case['lead_in_m']; end=lead+np.pi*radius/2; length=end+case['lead_out_m']
    curvature=lambda station:np.where((station>=lead)&(station<end),sg/radius,0.)
    theta=np.clip((st-lead)/radius,0,np.pi/2);yaw=sg*theta
    rx=np.minimum(st,lead)+radius*np.sin(theta)
    ry=sg*(radius*(1-np.cos(theta))+np.maximum(st-end,0))
    residual=max(np.max(abs(series[k]-v)) for k,v in [('ref_x_m',rx),('ref_y_m',ry),('ref_psi_rad',yaw),('kappa_per_m',curvature(st))])
    assert residual<1e-9 and np.all(np.diff(st)>0) and abs(st[0]-2)<1e-9 and abs(yaw[-1]-sg*np.pi/2)<1e-9
    assert abs(mat['/r/analysis_meta/path_length'].item()-length)<1e-9
    body=np.interp(time,tt,np.unwrap(truth[2])); lever=s['control_point_x_m']-np.interp(time,tt,truth[39])
    hx=np.interp(time,tt,truth[0])+lever*np.cos(body); hy=np.interp(time,tt,truth[1])+lever*np.sin(body)
    eheader=-(hx-rx)*np.sin(yaw)+(hy-ry)*np.cos(yaw)
    heading_residual=np.max(abs(series['epsi_truth_rad']-np.arctan2(np.sin(body-yaw),np.cos(body-yaw))))
    geometry=float(np.max(abs(eheader-ey)));assert geometry<1e-8 and heading_residual<1e-8
    assert abs(ey[0]-init)<1e-9 and abs(np.rad2deg(series['epsi_truth_rad'][0])-heading)<1e-8
    frames=tt<=time[-1]+1e-8; enabled=(control[10]>.5)&(tc<=time[-1]+1e-8)
    limits=np.array([mat['/r/analysis_meta/'+k].item() for k in fields[:-1]])
    assert np.allclose(np.rad2deg(limits),[32,16,33,16],rtol=0,atol=1e-9)
    signals=[cmd,np.diff(cmd,prepend=0)/TS,truth[6,frames],truth[7,frames]]
    violations=[int(np.sum(abs(v)>lim+1e-9)) for lim,v in zip(limits,signals)]
    faults,fall=(np.unique(tc[enabled&(control[k]>.5)]) for k in [9,29])
    assert violations==[s[k] for k in LIB['COUNTS'][2:]] and (len(faults),len(fall))==(s['fault_count'],s['fallback_count'])
    assert abs(stats(ey)[0]-s['full_rmse_m'])<1e-9
    out={k:case[k] for k in (*GROUP,'arm','id','R_m','speed_mps','lead_in_m','lead_out_m')}
    out.update(initial_ey_m=init,initial_heading_deg=heading)
    masks={p:np.array(labels)==p for p in PHASES}
    masks['arc']=abs(curvature(st))>0; masks['exit']=masks['bend'] & ~masks['arc']
    assert sum(masks['initial'])==30 and sum(masks['exit'])==30
    for p,mask in masks.items():
        rms,peak=stats(eheader[mask]*100)
        out.update({p+'_rms_cm':rms,p+'_peak_cm':peak,p+'_ticks':int(np.sum(mask))})
        if p in PHASES:assert abs(rms-checks[p][1])<1e-8
    assert abs(out['arc_rms_cm']/100-s['extra']['curve']['ey_rmse_m'])<1e-8
    points,ke,ae=actor_check(case,mat,time,cmd,control[:,:len(time)],curvature,length,nets[arm]) if arm in nets else (0,None,None)
    out.update(completed=completed,operational_pass=s['operational_pass'],faults=len(faults),fallbacks=len(fall),
         fallback_times_s=' '.join(f'{x:.1f}' for x in fall),violations=sum(violations),
         peak_command_deg=float(np.max(abs(np.rad2deg(cmd)))),peak_wheel_rate_deg_s=float(np.max(abs(np.rad2deg(truth[7,frames])))),
         geometry_error_m=geometry,preview_points=points,preview_error_per_m=ke,actor_replay_error_deg=ae,
         plant_samples=len(tt),source=str(path.relative_to(ROOT)),run_sha256=sha(path/'run.mat'))
    return out


def aggregate(rows):
    index={tuple(r[k] for k in (*GROUP,'arm')):r for r in rows}
    assert len(index)==32 and len({k[:3] for k in index})==8
    pairs=[]
    for key,r in index.items():
        if key[-1]!='dense13':continue
        for other in ARMS[:3]:
            b=index[*key[:3],other]
            delta={p+'_delta_cm':r[p+'_rms_cm']-b[p+'_rms_cm'] for p in (*PHASES,'arc','exit')}
            pairs.append(dict(geometry=key[0],attitude=key[1],side=key[2],comparator=other,**delta,
               dense_bend_cm=r['bend_rms_cm'],comparator_bend_cm=b['bend_rms_cm'],bend_peak_delta_cm=r['bend_peak_cm']-b['bend_peak_cm'],
               bend_change_percent=100*delta['bend_delta_cm']/b['bend_rms_cm']))
    by_side=[]
    for side in ['L','R']:
        for arm in ARMS:
            cluster=[r for r in rows if r['side']==side and r['arm']==arm]
            assert len(cluster)==4
            by_side.append(dict(side=side,arm=arm,n=len(cluster),
                **{p+'_mean_cm':float(np.mean([r[p+'_rms_cm'] for r in cluster])) for p in (*PHASES,'arc','exit')},
                **{p+'_worst_cm':max(r[p+'_rms_cm'] for r in cluster) for p in PHASES},
                bend_peak_max_cm=max(r['bend_peak_cm'] for r in cluster),
                **{k:sum(r[k] for r in cluster) for k in ('completed','operational_pass','faults','fallbacks','violations')}))
    def compare(side,other):
        return [p for p in pairs if p['comparator']==other and p['side']==side]
    left=compare('L','raw3');right=compare('R','fixed')
    goals=dict(left_no_worse=sum(p['bend_delta_cm']<=0 for p in left),left_within_5pct=sum(p['bend_change_percent']<=5 for p in left),
               right_beats_fixed=sum(p['bend_delta_cm']<0 for p in right),paired_both=sum(p['bend_delta_cm']<=0 and
               next(q['bend_delta_cm'] for q in right if (q['geometry'],q['attitude'])==(p['geometry'],p['attitude']))<0 for p in left),
               paired_mirror_configurations=4)
    for side in ['L','R']:
        m=compare(side,'matched3')
        goals[side+'_beats_matched3']=sum(p['bend_delta_cm']<0 for p in m)
        goals[side+'_ties_matched3']=sum(p['bend_delta_cm']==0 for p in m)
        goals[side+'_loses_matched3']=sum(p['bend_delta_cm']>0 for p in m)
    WRITE(OUT/'phase_scores.csv',rows);WRITE(OUT/'paired_goals.csv',pairs);WRITE(OUT/'by_side.csv',by_side)
    audit=dict(geometries=2,scenarios=8,trajectories=32,**{k:sum(r[k] for r in rows) for k in ('completed','faults','fallbacks','violations')},
        phase_scores_sha256=sha(OUT/'phase_scores.csv'),policy=READ(STUDY/'training/candidate_lock.json'),
        dense_13_point_samples=sum(r['preview_points'] for r in rows if r['arm']=='dense13'),
        max_preview_error_per_m=max(r['preview_error_per_m'] or 0 for r in rows),
        max_actor_replay_error_deg=max(r['actor_replay_error_deg'] or 0 for r in rows),
        max_header_reconstruction_error_m=max(r['geometry_error_m'] for r in rows),
        phase_definitions={'initial':'first 6 seconds','bend':'90-degree circular arc + 6 seconds after last curved tick',
                           'straight':'all other straight ticks','arc':'nonzero reference curvature','exit':'first 6 seconds after last curved tick'},
        goals=goals)
    (OUT/'audit.json').write_text(json.dumps(audit,indent=2)+'\n')
    print(json.dumps(goals,indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--baseline',action='store_true');a=parser.parse_args()
    arms=ARMS[:3] if a.baseline else ARMS
    nets={'raw3':metrics.ACT['frozen_network'](),'matched3':network(ROOT/'results/symmetric_rl_90/training')}
    if not a.baseline:nets['dense13']=network(STUDY/'training')
    ref=LIB['reference_windows']()
    records=[score(c,ref,nets) for c in scenes(arms)]
    if a.baseline: WRITE(OUT/'baseline_check.csv',records);print(f'Checked {len(records)} baseline trajectories.')
    else: aggregate(records)
