"""Score 2 x 2 exits against geometry, original trajectories, frozen actors and actuator limits."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import runpy

import numpy as np


ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'results/exit_cross_90'
AN=OUT/'analysis'
OLD=ROOT/'results/dense_preview_90/confirmation'
ACT=runpy.run_path(str(ROOT/'tests/symmetry_followup_20261127/replay_actor.py'))
ARMS=('matched3','dense13')
SUBJECT=('geometry','attitude','side')
TS=.2
CLOCK=np.arange(31)*TS
DEG=180/math.pi
# Truth-channel ordering of the original physical state vector, including hysteresis and speed-loop memory.
STATE=[0,1,2,3,4,5,8,9,10,11,12,13,14,15,6,7,33,34]
STATE_NAMES=['X','Y','psi','vx','vy','r','omegaFL','omegaFR','omegaRL','omegaRR',
             'alphaFL','alphaFR','alphaRL','alphaRR','delta','deltaDot','zH','xiV']


def csv_rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def numeric(data):
    return {k:np.asarray([float(r[k]) for r in data]) for k in data[0]}


def write_csv(path,rows):
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader(); w.writerows(rows)


def json_read(path):
    return json.loads(path.read_bytes())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def maxabs(x):
    return float(np.max(abs(x)))


def rms(x):
    return float(np.sqrt(np.mean(x*x)))


def signals(path):
    names=['truth','controller','sensor','policy_trace','applied','environment']
    keys=['/r/logs/'+s+'/'+field for s in names for field in ['t','values']]
    raw=ACT['READ'](path,keys)
    return {s:(np.asarray(raw[keys[i*2]]).ravel(),np.asarray(raw[keys[i*2+1]])) for i,s in enumerate(names)}


def sampled(time,logs):
    # Logged signals sometimes repeat a major time. For a decision tick use the last sample at that tick.
    t,z=logs
    assert np.all(np.diff(t)>=-1e-12)
    indices=np.searchsorted(t,time+1e-9,side='right')-1
    assert np.all(indices>=0) and maxabs(t[indices]-time)<1e-8
    return z[:,indices]


def source_reference(row):
    p=ROOT/row['source']
    assert digest(p/'run.mat')==row['run_sha256']
    z=numeric(csv_rows(p/'series.csv'))
    idx=np.flatnonzero(abs(z['kappa_per_m'])>1e-9)[-1]+1
    t0=z['t_s'][idx]
    t=z['t_s'][idx:idx+31]
    assert maxabs(t-t0-CLOCK)<1e-8
    assert np.all(abs(z['kappa_per_m'][idx:idx+31])<1e-12)
    piece={k:v[idx:idx+31] for k,v in z.items()}
    logs=signals(p/'run.mat')
    truth=sampled(t,logs['truth'])
    ctrl=sampled(t,logs['controller'])
    prev=sampled(t[:1]-TS,logs['sensor'])
    assert maxabs(ctrl[12]-piece['delta_cmd_rad'])<1e-10
    archived=rms(piece['ey_truth_m'][:-1]*100)
    assert abs(archived-float(row['exit_rms_cm']))<1e-9
    decl=json_read(p/'declaration.json')
    lead=decl['lead_in_m']; radius=decl['radius_m']
    station=lead+radius*math.pi/2
    assert 0<=piece['s_truth_m'][0]-station<float(row['speed_mps'])*TS*1.5
    return dict(t0=float(t0),t=t,source=str(p.relative_to(ROOT)),series=piece,
                state=truth[STATE,0],wheel=truth[6]*DEG,
                previous_command=z['delta_cmd_rad'][idx-1],previous_measured=prev[7,0],
                sensor_current=sampled(t[:1],logs['sensor'])[:,0],radius=radius,lead=lead,
                length=station+decl['lead_out_m'],speed=float(row['speed_mps']),geometry_station=station,
                archived=archived,truth=truth)


def fetch_networks():
    dirs={'matched3':ROOT/'results/symmetric_rl_90/training','dense13':ROOT/'results/dense_preview_90/training'}
    nets={}
    for a,d in dirs.items():
        lock=json_read(d/'candidate_lock.json')
        assert digest(d/'candidate.mat')==lock['candidate_sha256']
        assert digest(d/'candidate_network.json')==lock['network_sha256']
        nets[a]={k:np.array(v,dtype=np.float32) for k,v in json_read(d/'candidate_network.json').items()}
    return nets


def verify_checkpoint(path,orig):
    keys=['/cp/x0','/cp/h','/cp/first_source_sensor','/cp/time','/cp/tf']
    mat=ACT['READ'](path,keys)
    x,h,sns,t,tf=[np.asarray(mat[k]).ravel() for k in keys]
    assert len(x)==18 and len(h)==7 and h[0]==h[6]==1 and h[2]==h[3]==0
    dx=maxabs(x-orig['state']); ds=maxabs(sns-orig['sensor_current'])
    assert dx<1e-12 and ds<1e-10
    assert abs(t.item()-orig['t0'])<1e-9 and abs(tf.item()-t.item()-6)<1e-9
    assert abs(h[4]-orig['previous_command'])<1e-12 and abs(h[5]-orig['previous_measured'])<1e-12
    return dict(checkpoint=str(path.relative_to(ROOT)),checkpoint_sha256=digest(path),
                source_state_residual=dx,source_sensor_residual=ds,
                prior_measurement_rad=h[5],prior_command_rad=h[4],prior_projection_station_m=h[1])


def check_action(net,arm,trace,ctrl,sensor,prev_cmd,prev_measured,sg,orig):
    tau=np.arange(1,14)/5 if arm=='dense13' else np.array([.4,1.2,2.6])
    dim=9+len(tau)
    assert trace.shape==(dim+2,31)
    cmd=ctrl[12]
    oldcmd=np.r_[prev_cmd,cmd[:-1]]
    wheel_rate=np.diff(sensor[7],prepend=prev_measured)/TS/np.radians(16)
    vehicle=np.column_stack([ctrl[0]/2,ctrl[1]/(np.pi/2),sensor[4]/2,sensor[5],sensor[6],
                             sensor[7]/np.radians(32),ctrl[3]*5.2,oldcmd/np.radians(32),wheel_rate])
    ahead=np.clip(ctrl[2,:,None]+np.maximum(0,sensor[4,:,None])*tau,0,orig['length'])
    kappa=np.where((ahead>=orig['lead'])&(ahead<orig['geometry_station']),sg/orig['radius'],0)
    x=np.column_stack([vehicle,kappa*5.2])
    input_error=maxabs(x-trace[:dim].T)
    assert input_error<3e-8, ('observation',arm,input_error)
    odd=-np.ones(dim,dtype=np.float32);odd[2]=1
    u=(ACT['action'](net,x)-ACT['action'](net,x*odd))*.5
    act_deg=np.clip(oldcmd*DEG+3.2*u,-32,32)
    replay=max(maxabs(act_deg-cmd*DEG),maxabs(3.2*(u-trace[-2])))
    assert replay<2e-5 and maxabs(cmd-trace[-1])<1e-10, ('actor replay',arm,replay)
    return replay,input_error


def score_run(sub,source,actor,orig,net):
    geom,att,side=sub
    ident=dict(zip(SUBJECT,sub),state_source=source,receiver=actor)
    folder=OUT/'runs'/('_'.join(sub)+'_'+source+'_to_'+actor)
    z=numeric(csv_rows(folder/'series.csv')); t=z['t_s']
    assert maxabs(t-orig['t'])<1e-8 and maxabs(z['t_rel_s']-CLOCK)<1e-8
    logs=signals(folder/'run.mat')
    tplant,plant=logs['truth']
    assert tplant[0]<=t[0]+1e-8 and tplant[-1]>=t[-1]-1e-8
    active=(tplant>=t[0]-1e-9)&(tplant<=t[-1]+1e-9)
    assert max(np.diff(tplant[active]))<.01000001
    tr=sampled(t,logs['truth']);ctrl=sampled(t,logs['controller']);sens=sampled(t,logs['sensor'])
    trace=sampled(t,logs['policy_trace']); applied=sampled(t,logs['applied']).ravel()
    assert np.all(ctrl[[4,10]]>.5) and np.all(sens[0]>.5)
    env=sampled(t,logs['environment'])
    assert maxabs(env-np.array([orig['speed'],0,0,0,0,1,.64,.64])[:,None])<1e-9
    assert np.all(plant[37,active]==7800) and np.all(plant[42,active]==0)
    # The header is on the outbound tangent for all 31 samples; independently project raw plant pose.
    sg=1 if side=='L' else -1
    hx=tr[0]+(4-tr[39])*np.cos(tr[2])
    hy=tr[1]+(4-tr[39])*np.sin(tr[2])
    st=orig['geometry_station']+sg*hy-orig['radius']
    ey=-sg*(hx-orig['lead']-orig['radius'])*100
    psi_e=np.arctan2(np.sin(tr[2]-sg*math.pi/2),np.cos(tr[2]-sg*math.pi/2))
    assert min(st)>=orig['geometry_station']-1e-9 and max(st)<orig['length']
    error=maxabs(ey/100-z['ey_truth_m'])
    assert error<1e-8 and maxabs(st-z['s_truth_m'])<1e-8 and maxabs(psi_e-z['epsi_truth_rad'])<1e-8
    cmd=applied*DEG;wheel=tr[6]*DEG
    assert maxabs(cmd-ctrl[12]*DEG)<1e-9 and maxabs(cmd-z['delta_cmd_rad']*DEG)<1e-8
    assert maxabs(wheel-z['delta_rad']*DEG)<1e-8 and maxabs(z['kappa_per_m'])<1e-9
    replay,obs_error=check_action(net,actor,trace,ctrl,sens,orig['previous_command'],orig['previous_measured'],sg,orig)
    rate=np.diff(cmd,prepend=orig['previous_command']*DEG)/TS
    caps=[32,16,33,16]
    signals_deg=[cmd,rate,plant[6,active]*DEG,plant[7,active]*DEG]
    peaks=[maxabs(sig) for sig in signals_deg]
    counts=[int(np.sum(abs(sig)>lim+1e-7)) for lim,sig in zip(caps,signals_deg)]
    assert not any(counts),(ident,peaks)
    faults=int(np.sum(ctrl[9]>.5));fallbacks=int(np.sum(ctrl[29]>.5))
    assert faults+fallbacks==0,(ident,faults,fallbacks)
    row=dict(**ident,source_handoff_abs_s=orig['t0'],scored_ticks=30,endpoint_s=6,
             rms_cm=rms(ey[:-1]),peak_cm=maxabs(ey[:-1]),
             signed_mean_cm=float(ey[:-1].mean()),terminal_ey_cm=ey[-1],rms_inclusive31_cm=rms(ey),
             faults=faults,fallbacks=fallbacks,violations=sum(counts),
             peak_command_deg=peaks[0],peak_command_rate_deg_s=peaks[1],
             peak_wheel_deg=peaks[2],peak_wheel_rate_deg_s=peaks[3],
             raw_scored_plant_samples=int(np.sum(active)),truth_ey_error_m=error,
             max_action_replay_error_deg=replay,max_observation_error=obs_error,
             source_initial_vehicle_error=maxabs(tr[STATE,0]-orig['state']),
             source_initial_sensor_error=maxabs(sens[:,0]-orig['sensor_current']),
             reported_source=str(folder.relative_to(ROOT)),raw_sha256=digest(folder/'run.mat'))
    traces=[dict(**ident,time_s=round(CLOCK[i],1),t_abs_s=round(t[i],8),scored=int(i<30),
                 ey_cm=ey[i],command_deg=cmd[i],actual_deg=wheel[i],wheel_rate_deg_s=DEG*tr[7,i],
                 epsi_deg=DEG*psi_e[i],yaw_rate_deg_s=DEG*tr[5,i],station_m=st[i]) for i in range(31)]
    parity=None
    if source==actor:
        base=orig['series']
        parity=dict(**ident,original_rms_cm=orig['archived'],restarted_rms_cm=row['rms_cm'],
                    rms_delta_cm=row['rms_cm']-orig['archived'],
                    max_pointwise_ey_cm=maxabs(ey-100*base['ey_truth_m']),
                    max_pointwise_command_deg=maxabs(cmd-DEG*base['delta_cmd_rad']),
                    max_pointwise_wheel_deg=maxabs(wheel-orig['wheel']),
                    max_pointwise_yaw_rate_deg_s=maxabs((tr[5]-orig['truth'][5])*DEG),
                    max_pointwise_heading_deg=maxabs((psi_e-base['epsi_truth_rad'])*DEG))
    return row,traces,parity,tr[STATE,0]


def effects(values):
    a,b,c,d=values
    # A state-by-policy interaction is difference in the two simple policy effects.
    # The two marginal effects via equal-order averaging sum to the measured diagonal gap.
    se=((c-a)+(d-b))/2
    pe=((b-a)+(d-c))/2
    inter=(d-c)-(b-a)
    assert abs(se+pe-(d-a))<1e-10
    return se,pe,inter,d-a


def decomposition(sub,result,archive):
    key=dict(zip(SUBJECT,sub))
    a,b,c,d=[result[(*sub,i,j)] for i in ARMS for j in ARMS]
    out=dict(**key)
    for metric,prefix in [('rms_cm','rms'),('peak_cm','peak'),('rms_inclusive31_cm','inclusive')]:
        vals=[r[metric] for r in (a,b,c,d)]
        for label,v in zip(('3_3','3_13','13_3','13_13'),vals):
            out[prefix+'_'+label+'_cm']=v
        state,policy,interaction,gap=effects(vals)
        keys=['state_effect_cm','policy_effect_cm','interaction_cm','diagonal_gap_cm',
              'policy_effect_on_state3_cm','policy_effect_on_state13_cm',
              'state_effect_under_policy3_cm','state_effect_under_policy13_cm']
        for k,v in zip(keys,[state,policy,interaction,gap,vals[1]-vals[0],vals[3]-vals[2],vals[2]-vals[0],vals[3]-vals[1]]):
            out[('' if prefix=='rms' else prefix+'_')+k]=v
    out['archived_gap_cm']=archive[(*sub,ARMS[1])]['archived']-archive[(*sub,ARMS[0])]['archived']
    return out


def interval_effects(subjects,traces):
    by_arm={}
    for row in traces:
        key=tuple(row[field] for field in (*SUBJECT,'state_source','receiver'))
        by_arm.setdefault(key,[]).append(row)
    results=[]
    for sub in subjects:
        for start in (0,2,4):
            a,b,c,d=[rms(np.array([v['ey_cm'] for v in by_arm[(*sub,src,actor)]
                                    if start<=v['time_s']<start+2])) for src in ARMS for actor in ARMS]
            state,policy,interaction,gap=effects((a,b,c,d))
            results.append(dict(zip(SUBJECT,sub),from_s=start,to_s_exclusive=start+2,
                                rms_3_3_cm=a,rms_3_13_cm=b,rms_13_3_cm=c,rms_13_13_cm=d,
                                state_effect_cm=state,policy_effect_cm=policy,
                                interaction_cm=interaction,diagonal_gap_cm=gap))
    return results


def main(mode):
    AN.mkdir(parents=True,exist_ok=True)
    population=[r for r in csv_rows(OLD/'phase_scores.csv') if r['arm'] in ARMS]
    archive={(*(r[k] for k in SUBJECT),r['arm']):source_reference(r) for r in population}
    subjects=sorted({key[:3] for key in archive})
    assert len(subjects)==8 and len(archive)==16
    originals=[]
    for key,ref in archive.items():
        originals.append(dict(zip(SUBJECT,key[:3]),state_source=key[3],source_time_s=ref['t0'],
                station_into_exit_m=ref['series']['s_truth_m'][0]-ref['geometry_station'],
                source_previous_command_deg=ref['previous_command']*DEG,
                previous_sensor_wheel_deg=ref['previous_measured']*DEG,original_exit_rms_cm=ref['archived'],
                original_ey_cm=ref['series']['ey_truth_m'][0]*100,
                **dict(zip(STATE_NAMES,ref['state'])),source=ref['source']))
    write_csv(AN/'original_exit_states.csv',originals)
    if mode=='source':return
    nets=fetch_networks(); result={}; initial={}; traces=[];parity=[];pairs=[];state_checks=[]
    for sub in subjects:
        for donor in ARMS:
            for policy in ARMS:
                key=(*sub,donor,policy)
                if mode=='partial' and not (OUT/'runs'/('_'.join(sub)+'_'+donor+'_to_'+policy)/'summary.json').exists():continue
                row,s,q,iv=score_run(sub,donor,policy,archive[(*sub,donor)],nets[policy])
                result[key]=row; initial[key]=iv
                traces.extend(s)
                if q:parity.append(q)
            if all((*sub,donor,p) in initial for p in ARMS):
                sd=maxabs(initial[(*sub,donor,ARMS[0])]-initial[(*sub,donor,ARMS[1])])
                assert sd<1e-10,(sub,donor,sd)
                ckpt=OUT/'checkpoints'/('_'.join((*sub,donor))+'.mat')
                state_checks.append(dict(zip(SUBJECT,sub),state_source=donor,
                    max_receiver_initial_state_difference=sd,**verify_checkpoint(ckpt,archive[(*sub,donor)])))
        if all((*sub,d,p) in result for d in ARMS for p in ARMS):
            pairs.append(decomposition(sub,result,archive))
    print('Checked',len(result),'of 32 branches;',len(parity),'of 16 diagonals')
    if mode=='partial':return
    assert len(result)==32 and len(parity)==16
    for name,data in [('branch_scores',list(result.values())),('traces',traces),('effects',pairs),
                      ('diagonal_parity',parity),('initial_state_equality',state_checks),
                      ('interval_effects',interval_effects(subjects,traces))]:
        write_csv(AN/(name+'.csv'),data)
    aggregate={}
    measures=['rms_3_3_cm','rms_3_13_cm','rms_13_3_cm','rms_13_13_cm','state_effect_cm','policy_effect_cm',
              'interaction_cm','diagonal_gap_cm','policy_effect_on_state3_cm','policy_effect_on_state13_cm',
              'state_effect_under_policy3_cm','state_effect_under_policy13_cm','archived_gap_cm']
    for tag in ['all','tight','wide']:
        g=[v for v in pairs if tag=='all' or v['geometry']==tag]
        aggregate[tag]=dict(n=len(g),**{k:float(np.mean([v[k] for v in g])) for k in measures},
            abs_state_effect_larger=sum(abs(r['state_effect_cm'])>abs(r['policy_effect_cm']) for r in g),
            abs_policy_effect_larger=sum(abs(r['state_effect_cm'])<abs(r['policy_effect_cm']) for r in g))
    aud=dict(branches=32,original_trajectories=16,diagonals=16,scored_ticks=960,plotted_ticks=len(traces),
        window='t0 is first controller tick after last nonzero truth curvature. t0..t0+5.8 s scored; t0+6 s is the stored endpoint.',
        matrix='rows=source state, columns=receiving policy, order matched3 then dense13',
        original_states='18 plant states include measured wheel/steering speed, steering hysteresis and speed integrator. DWork/context archives are held by runtime.',
        effects='Signed main effects are averages over the opposite factor; their sum equals the paired diagonal difference. Interaction is the double difference of simple effects and is reported separately.',
        source_max_initial_state_difference=max(r['source_initial_vehicle_error'] for r in result.values()),
        source_max_initial_sensor_difference=max(r['source_initial_sensor_error'] for r in result.values()),
        max_same_state_across_receivers=max(r['max_receiver_initial_state_difference'] for r in state_checks),
        diagonal_maximum={k:max(abs(q[k]) for q in parity) for k in ['rms_delta_cm','max_pointwise_ey_cm','max_pointwise_command_deg','max_pointwise_wheel_deg','max_pointwise_heading_deg','max_pointwise_yaw_rate_deg_s']},
        actor_max_replay_error_deg=max(r['max_action_replay_error_deg'] for r in result.values()),
        faults=sum(r['faults'] for r in result.values()),fallbacks=sum(r['fallbacks'] for r in result.values()),
        violations=sum(r['violations'] for r in result.values()),means=aggregate)
    (AN/'audit.json').write_text(json.dumps(aud,indent=2,allow_nan=False)+'\n')
    print(json.dumps(aud,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('mode',choices=['source','partial','all'],nargs='?',default='all')
    main(p.parse_args().mode)
