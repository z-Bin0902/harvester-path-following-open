"""Independently reconstruct the 90-degree replay from raw plant and command logs."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import runpy

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/m_s04_turn_replay'
AN = OUT / 'analysis'
ORIG = ROOT / 'results/headland_90_20261127/runs'
MAT = runpy.run_path(str(ROOT/'tests/force_switch/analyze.py'))['read_mat_matrices']
R, ENTRY_X, ENTRY_T, HEADER, TS = 5.8, 20., 20., 4., .2
STATE = [0,1,2,3,4,5,8,9,10,11,12,13,14,15,6,7,33,34]
LABELS = ['X','Y','psi','vx','vy','r','omegaFL','omegaFR','omegaRL','omegaRR',
          'alphaFL','alphaFR','alphaRL','alphaRR','delta','deltaDot','zH','xiV']
UNITS = ['m','m','rad','m/s','m/s','rad/s']+['rad/s']*4+['rad']*5+['rad/s','rad','m']
SWAP = [0,1,2,3,4,5,7,6,9,8,11,10,13,12,14,15,16,17]
SIGNS = np.array([1,-1,-1,1,-1,-1,1,1,1,1,-1,-1,-1,-1,-1,-1,-1,1])
DEG = 180/np.pi


def save(file, rows):
    with (AN/file).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def mat(path,keys):
    return [np.asarray(v) for v in MAT(path,keys).values()]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def geometry(z,side):
    sign=1 if side=='L' else -1
    x=z[0]+(HEADER-z[39])*np.cos(z[2]);y=z[1]+(HEADER-z[39])*np.sin(z[2])
    # Project the header onto each finite piece, then pick its nearest point.
    a=np.clip(np.arctan2(x-ENTRY_X,R-sign*y),0,np.pi/2)
    entry=np.clip(x,0,ENTRY_X);tail=np.maximum(sign*y-R,0)
    cand_x=np.array([entry,ENTRY_X+R*np.sin(a),np.full_like(x,ENTRY_X+R)])
    cand_y=np.array([np.zeros_like(y),sign*R*(1-np.cos(a)),sign*(R+tail)])
    tangent=np.array([np.zeros_like(x),sign*a,np.full_like(x,sign*np.pi/2)])
    stations=np.array([entry,ENTRY_X+R*a,ENTRY_X+np.pi/2*R+tail])
    j=np.argmin((x-cand_x)**2+(y-cand_y)**2,axis=0);ii=np.arange(len(j))
    s=stations[j,ii];phi=tangent[j,ii]
    ey=-(x-cand_x[j,ii])*np.sin(phi)+(y-cand_y[j,ii])*np.cos(phi)
    return np.stack((s,ey,phi,x,y))


def extract(case,grid,side,folder,t,cmd,tt,truth):
    assert np.all(np.diff(tt)>=0) and np.all(np.diff(t)>.19)
    z=np.array([np.interp(t,tt,v) for v in truth])
    st,ey,phi,x,y=geometry(z,side);ey*=100
    arc=(st>=ENTRY_X)&(st<ENTRY_X+np.pi/2*R)
    first=t[arc][0];last=t[arc][-1]
    exit6=(t>last+1e-8)&(t<=last+6+1e-8)
    phases=np.where(arc,'arc',np.where(exit6,'exit',np.where(t<first,'approach','late_straight')))
    row=dict(case=case,grid_ms=grid,side=side,entry_tick_s=first,last_arc_tick_s=last)
    for name,p in [('arc',arc),('exit',exit6),('bend',arc|exit6)]:
        u=ey[p];row.update({name+'_ticks':len(u),name+'_rms_cm':np.sqrt(np.mean(u*u)),name+'_peak_cm':np.max(np.abs(u))})
    assert row['exit_ticks']==30 and first==ENTRY_T
    ticks=[]
    for i,ti in enumerate(t):
        ticks.append(dict(case=case,grid_ms=grid,t_s=ti,from_entry_s=ti-first,side=side,phase=phases[i],
            ey_cm=ey[i],station_m=st[i],kappa_per_m=(1 if side=='L' else -1)/R if arc[i] else 0,body_heading_deg=z[2,i]*DEG,heading_error_deg=(z[2,i]-phi[i])*DEG,
            wheel_deg=z[6,i]*DEG,wheel_rate_deg_s=z[7,i]*DEG,yaw_rate_deg_s=z[5,i]*DEG,cmd_deg=cmd[i]*DEG,
            vx_mps=z[3,i],vy_mps=z[4,i],hysteresis_deg=z[33,i]*DEG,header_x_m=x[i],header_y_m=y[i]))
    result=dict(row=row,ticks=ticks,states=z[STATE],t=t,cmd=cmd,ey=ey,st=st,arc=arc,exit=exit6,
        raw_times=tt,truth=truth,raw_hash=sha(folder/'run.mat'))
    serial=read(folder/'series.csv')
    def col(name):return np.array([float(r[name]) for r in serial])
    assert len(t)==len(serial) and np.max(abs(col('t_s')-t))<1e-8
    result['csv_command_difference_rad']=np.max(abs(cmd-col('delta_cmd_rad')))
    result['csv_lateral_difference_m']=np.max(abs(ey/100-col('ey_truth_m')))
    result['csv_station_difference_m']=np.max(abs(st-col('s_truth_m')))
    assert result['csv_command_difference_rad']<1e-10
    return result


def native(side):
    f=ORIG/f'away_{side}_RL'
    tt,z,tc,applied,ctrl=mat(f/'run.mat',['/r/logs/truth/t','/r/logs/truth/values','/r/logs/applied/t','/r/logs/applied/values','/r/logs/controller/values'])
    assert np.max(abs(applied.ravel()-ctrl[12]))<1e-12
    tc=tc.ravel();end=json.loads((f/'summary.json').read_text())['scoring']['end_time_s']
    use=tc<=end+1e-8
    return extract('source_left' if side=='L' else 'native_right',10,side,f,tc[use],applied.ravel()[use],tt.ravel(),z)


def preentry(left,right):
    lr,rr=left['ticks'],right['ticks']
    cols=['ey_cm','wheel_deg','body_heading_deg','heading_error_deg','yaw_rate_deg_s','cmd_deg',
          'wheel_rate_deg_s','vy_mps','hysteresis_deg']
    rows=[]
    for l,r in zip(lr,rr):
        if 15-1e-8<=l['t_s']<=20+1e-8:
            out=dict(t_s=l['t_s'],from_entry_s=l['from_entry_s'])
            for k in cols:
                out['left_'+k]=l[k];out['right_'+k]=r[k];out['mirror_sum_'+k]=l[k]+r[k]
            rows.append(out)
    save('native_approach.csv',rows)


def source_only():
    l,r=native('L'),native('R')
    preentry(l,r)
    save('native_phase_scores.csv',[l['row'],r['row']])
    print('Native analytic projection vs official lateral m/station m:',[(a['csv_lateral_difference_m'],a['csv_station_difference_m']) for a in (l,r)])
    return l,r


def at_time(d,t):
    return np.array([np.interp(t,d['raw_times'],q) for q in d['truth'][STATE]])


def cross(d):
    z=d['truth'];tt=d['raw_times']
    header_x=z[0]+(HEADER-z[39])*np.cos(z[2])
    crossing=np.flatnonzero((header_x[:-1]<ENTRY_X)&(header_x[1:]>=ENTRY_X))
    if not len(crossing):
        return None
    assert len(crossing)==1
    i=crossing[0]
    f=(ENTRY_X-header_x[i])/(header_x[i+1]-header_x[i])
    t=tt[i]+f*(tt[i+1]-tt[i])
    return dict(t=float(t),state=at_time(d,t),bracket_s=tt[i+1]-tt[i])


def replay(case,grid,suffix,side,state_donor,command_donor,mirror,cmd_sign):
    folder=OUT/'runs'/f'grid{grid:02}_{suffix}'
    tt,z,t,u,env,x0=mat(folder/'run.mat',['/truth/t','/truth/values','/applied/t','/applied/values','/environment/values','/x0'])
    tt,t,u=tt.ravel(),t.ravel(),u.ravel()
    decl=json.loads((folder/'declaration.json').read_text())
    assert decl['side']==side and t[0]==decl['start'] and np.max(abs(tt[0]-t[0]))<1e-8
    assert abs(tt[-1]-35.2)<1e-8 and np.all(z[30]==1) and np.max(abs(z[37]-7800))<1e-8 and np.all(z[42]==0)
    target_env=np.array([1,0,0,0,0,1,.64,.64])
    assert np.max(abs(env-target_env[:,None]))<1e-10
    assert np.max(np.diff(tt))<=grid/1000+1e-9
    obs=extract(case,grid,side,folder,t,u,tt,z)
    initial=at_time(state_donor,t[0]);expected=initial[SWAP]*SIGNS if mirror else initial
    state_audit=[dict(case=case,grid_ms=grid,start_s=t[0],field=lab,unit=unit,
        expected=v,declared=a,observed=b,abs_error=abs(b-v)) for lab,unit,v,a,b in zip(LABELS,UNITS,expected,x0.ravel(),z[STATE,0])]
    truth_err=max(r['abs_error'] for r in state_audit)
    assert truth_err<1e-12 and np.max(abs(x0.ravel()-expected))<1e-12
    # Match only actual 5 Hz plant input timestamps (no interpolated commands).
    ix=np.rint(t/TS).astype(int)
    assert np.max(abs(t-command_donor['t'][ix]))<1e-8
    err=np.max(abs(u-command_donor['cmd'][ix]*cmd_sign))
    prev=state_donor['cmd'][ix[0]-1]*(-1 if mirror else 1)
    cmdrate=np.diff(np.r_[prev,u])*DEG/TS
    assert err==0 and np.max(abs(cmdrate))<=16+1e-7 and np.max(abs(u*DEG))<=32+1e-9
    assert np.max(abs(z[6]))*DEG<=33+1e-8 and np.max(abs(z[7]))*DEG<=16+1e-8
    assert obs['csv_lateral_difference_m']<1e-8 and obs['csv_station_difference_m']<1e-6
    score=json.loads((folder/'summary.json').read_text())
    assert max(abs(obs['row'][k]-score[k]) for k in ('arc_rms_cm','exit_rms_cm','bend_rms_cm'))<1e-8
    obs['checks']=dict(case=case,grid_ms=grid,initial_18state_max_error=float(truth_err),
        applied_sequence_max_error_rad=float(err),verified_commands=len(t),first_command_step_deg=float(cmdrate[0]*TS),
        maximum_command_rate_deg_s=float(max(abs(cmdrate))),maximum_actual_rate_deg_s=float(max(abs(z[7]))*DEG),
        maximum_raw_integration_step_s=float(max(np.diff(tt))),raw_samples=len(tt),run_sha256=obs['raw_hash'])
    return obs,state_audit


def pair_rows(a,b,kind):
    side_diff=a['row']['side']!=b['row']['side']
    sign=-1 if side_diff else 1
    ai=np.rint(a['t']/TS).astype(int);bi=np.rint(b['t']/TS).astype(int)
    _,i,j=np.intersect1d(ai,bi,return_indices=True)
    err=a['ey'][i]-sign*b['ey'][j];arc=a['arc'][i]&b['arc'][j];bend=(a['arc'][i]|a['exit'][i])&(b['arc'][j]|b['exit'][j])
    return dict(comparison=kind,grid_ms=b['row']['grid_ms'],case_a=a['row']['case'],case_b=b['row']['case'],
        shared_bend_ticks=int(sum(bend)),delta_arc_rms_cm=b['row']['arc_rms_cm']-a['row']['arc_rms_cm'],
        delta_exit_rms_cm=b['row']['exit_rms_cm']-a['row']['exit_rms_cm'],delta_bend_rms_cm=b['row']['bend_rms_cm']-a['row']['bend_rms_cm'],
        peak_abs_lateral_disagreement_bend_cm=np.max(abs(err[bend])),peak_abs_lateral_disagreement_arc_cm=np.max(abs(err[arc])))


def main():
    l,r=source_only()
    group=[l,r];states=[];checks=[];pairs=[];case_map={}
    for grid in (10,5):
        for side,case,suffix,sd,cd,reflect,sgn in (
                ('L','replay_left','L',l,l,False,1),('R','mirror_right','R',l,l,True,-1),
                ('L','edge_left','edge_L',l,l,False,1),('R','edge_right','edge_R',l,l,True,-1),
                ('R','native_restart_right','native_R',r,r,False,1),('R','switch_right','switch_R',r,l,False,-1)):
            if grid==10 and case in ('native_restart_right','switch_right'):continue
            d,s=replay(case,grid,suffix,side,sd,cd,reflect,sgn);group.append(d);states+=s;checks.append(d['checks'])
            case_map[grid,case]=d
            pairs.append(pair_rows(r if case=='native_restart_right' else l,d,'source_vs_replayed'))
        for label,ll,rr in [('entry_tick_mirror','replay_left','mirror_right'),('before_edge_mirror','edge_left','edge_right')]:
            pairs.append(pair_rows(case_map[grid,ll],case_map[grid,rr],label))
    pairs.append(pair_rows(case_map[5,'mirror_right'],case_map[5,'switch_right'],'same_commands_change_entry_state'))
    pairs.append(pair_rows(case_map[5,'native_restart_right'],case_map[5,'switch_right'],'same_right_state_change_commands'))
    metrics=[(v,cross(v)) for v in group]
    lo=metrics[0][1];assert lo
    edge_rows=[]
    for v,x in metrics:
        if x is None:continue
        mirror=v['row']['side']=='R'
        expect=lo['state'][SWAP]*SIGNS if mirror else lo['state']
        for i,lab in enumerate(LABELS):
            edge_rows.append(dict(case=v['row']['case'],grid_ms=v['row']['grid_ms'],cross_t_s=x['t'],bracket_s=x['bracket_s'],
                field=lab,unit=UNITS[i],reference=expect[i],observed=x['state'][i],abs_error=abs(expect[i]-x['state'][i])))
    save('exact_geometry_states.csv',edge_rows)
    clock_scores=[]
    for v in group:
        masks={'donor_arc':(v['t']>=20-1e-8)&(v['t']<=28.8+1e-8),
            'donor_exit':(v['t']>28.8+1e-8)&(v['t']<=34.8+1e-8)}
        masks['donor_bend']=masks['donor_arc']|masks['donor_exit']
        values=dict(case=v['row']['case'],grid_ms=v['row']['grid_ms'])
        for k,mask in masks.items():
            assert sum(mask)=={'donor_arc':45,'donor_exit':30,'donor_bend':75}[k]
            values[k+'_rms_cm']=np.sqrt(np.mean(v['ey'][mask]**2))
            values[k+'_peak_cm']=max(abs(v['ey'][mask]))
        clock_scores.append(values)
    save('common_clock.csv',clock_scores)
    save('ticks.csv',[tick for v in group for tick in v['ticks']])
    save('phase_scores.csv',[v['row'] for v in group]);save('pair_comparisons.csv',pairs);save('initial_18state.csv',states)
    audit=dict(original_sources={v['row']['case']:v['raw_hash'] for v in (l,r)},replay_count=len(checks),
        total_trajectories_scored=len(group),all_independent_18state_and_command_checks_passed=True,
        max_rebuilt_ey_diff_m=float(max(v['csv_lateral_difference_m'] for v in group)),
        max_rebuilt_station_diff_m=float(max(v['csv_station_difference_m'] for v in group)),
        arc_scored_by='First 5 Hz truth projection station >=20 and less than 20+5.8*pi/2. Exit includes next 30 ticks.',
        geometric_entry_definition='Linear interpolation of consecutive raw physical samples bracketing header X = 20 m.',
        earliest_source_arc_tick_s=float(l['row']['entry_tick_s']),original_continuous_geometric_entry_s=lo['t'],
        checks=checks)
    (AN/'audit.json').write_text(json.dumps(audit,indent=2)+'\n')
    print(f"Audited {len(checks)} fresh complete replays at 5/10 ms; see {AN}")


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--source-only',action='store_true')
    args=parser.parse_args()
    AN.mkdir(exist_ok=True,parents=True)
    source_only() if args.source_only else main()
