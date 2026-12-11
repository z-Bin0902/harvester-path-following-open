"""Reconstruct every action from its live observation and every stage score from plant truth."""
import csv
import json
import runpy
from pathlib import Path

import numpy as np
from closed_launch import MAIN, OUT, ROOT

ACT=runpy.run_path(str(ROOT/'tests/symmetry_followup_20261127/replay_actor.py'))
GEOM=runpy.run_path(str(ROOT/'tests/m_s04_turn_replay/audit.py'))
RAW=ROOT/'results/headland_90_20261127/runs'
FINE=ROOT/'results/headland_90_diagnosis_20261127/sym_refinement/frozen_0.005/runs'


def table(path):
    with path.open() as f:return list(csv.DictReader(f))


def dump(name,rows):
    with (OUT/name).open('w',newline='') as f:
        w=csv.DictWriter(f,list(rows[0]));w.writeheader();w.writerows(rows)


def rms(z):return float(np.sqrt(np.mean(z**2)))


def score(folder,grid,name,first,end,net,side):
    t,z=ACT['load'](folder);n=len(t);x=z[:,:12]
    ticks=np.rint(t/.2).astype(int)
    mask=(ticks>=first)&(ticks<end)
    orig=ACT['action'](net,x)
    mir=-ACT['action'](net,x*ACT['SIGN'])
    predicted=np.where(mask,mir,orig)
    err=max(abs(predicted-z[:,12]))*3.2
    cmd=np.rad2deg(z[:,13]);cmdpred=np.clip(32*x[:,7]+3.2*predicted,-32,32)
    ferr=max(abs(cmdpred-cmd));assert err<2e-5 and ferr<2e-5,(name,err,ferr)
    keys=['/r/logs/'+s for s in ('truth/t','truth/values','applied/t','applied/values','controller/values','environment/values')]
    d=ACT['READ'](folder/'run.mat',keys)
    tt,tv,at,av,cv,ev=[np.asarray(d[k]) for k in keys];tt=tt.ravel();at=at.ravel();av=av.ravel()
    assert abs(np.max(np.diff(tt))-grid/1000)<1e-8
    assert np.array_equal(t,at[:n]) and np.array_equal(z[:,13],av[:n])
    assert np.all(ev[2]==0) and np.all(tv[37]==7800) and np.all(tv[42]==0)
    assert np.all(cv[9,:n]<.5) and np.all(cv[29,:n]<.5) and np.all(cv[10,:n]>.5)
    assert np.all(abs(cmd)<=32+1e-8) and np.all(abs(np.diff(cmd,prepend=0))<=3.2+1e-8)
    assert max(abs(np.rad2deg(tv[6])))<=33+1e-8 and max(abs(np.rad2deg(tv[7])))<=16+1e-8
    zt=np.array([np.interp(t,tt,row) for row in tv])
    s,ey,psi,xh,yh=GEOM['geometry'](zt,side)
    arc=(s>=20)&(s<20+np.pi/2*5.8)
    ex=(t>max(t[arc])+1e-8)&(t<=max(t[arc])+6+1e-8)
    initial=t<6;straight=~(initial|arc|ex);bend=arc|ex
    readings=table(folder/'series.csv')
    eyref=np.asarray([float(u['ey_truth_m']) for u in readings]);assert max(abs(ey-eyref))<1e-9
    ey=100*ey
    s0=json.loads((folder/'summary.json').read_text());assert s0['path_completed'] and s0['operational_pass']
    j=100;firstlive=min(t[abs(x[:,-1])>0])
    result=dict(case=name,grid_ms=grid,initial_rms_cm=rms(ey[initial]),straight_rms_cm=rms(ey[straight]),arc_rms_cm=rms(ey[arc]),exit_rms_cm=rms(ey[ex]),bend_rms_cm=rms(ey[bend]),
                bend_peak_cm=max(abs(ey[bend])),initial_ticks=int(initial.sum()),straight_ticks=int(straight.sum()),arc_ticks=int(arc.sum()),exit_ticks=int(ex.sum()),first_arc_tick_s=min(t[arc]),
                far_preview_first_s=firstlive,entry20_ey_cm=ey[j],entry20_heading_deg=np.rad2deg(zt[2,j]),entry20_yaw_deg_s=np.rad2deg(zt[5,j]),
                entry20_wheel_deg=np.rad2deg(zt[6,j]),entry20_command_deg=cmd[j],switched_scored_ticks=int(mask.sum()),max_action_replay_error_deg=err,max_command_replay_error_deg=ferr,
                completion=True,faults=0,fallbacks=0,angle_rate_violations=0,folder=str(folder.relative_to(ROOT)))
    per=[dict(case=name,grid_ms=grid,t_s=round(t[i],3),mirror=bool(mask[i]),native_request_deg=orig[i]*3.2,mirrored_request_deg=mir[i]*3.2,
             observed_request_deg=z[i,12]*3.2,actual_cmd_deg=cmd[i],actual_steer_deg=np.rad2deg(zt[6,i]),ey_cm=ey[i],s_m=s[i]) for i in range(n)]
    return result,per,np.column_stack([ey,cmd,z[:,:12]])


def main():
    net=ACT['frozen_network']();scores=[];log=[];audit=[]
    for g in (10,5):
        olds={}
        for side in ('L','R'):
            p=(RAW/f'away_{side}_RL' if g==10 else FINE/f'RAW_away_{side}_RL')
            r,_,tr=score(p,g,'source_'+side,0,0,net,side);olds[side]=tr;scores.append(r)
        cases={}
        for name,b,e in MAIN:
            p=OUT/'runs'/f'grid{g:02d}_{name}'
            r,l,tr=score(p,g,name,b,e,net,'R');scores.append(r);log.extend(l);cases[name]=tr
        for name,b,e in MAIN:
            seq=cases[name];ref=olds['R']
            prefix=b if name!='original' else min(len(ref),len(seq))
            if prefix==0 and name!='original':continue
            absdiff=np.max(np.abs(seq[:prefix]-ref[:prefix]),axis=0)
            assert max(absdiff)<1e-7,(name,b,max(absdiff))
            audit.append(dict(grid_ms=g,case=name,verified_native_pre_switch_ticks=prefix,max_pre_switch_ey_difference_cm=absdiff[0],max_pre_switch_cmd_difference_deg=absdiff[1]))
        for earlier,longer in [('pre5','from15'),('preview','from_preview'),('start_to_entry','always')]:
            u,v=cases[earlier],cases[longer]
            before_difference=float(np.max(np.abs(u[:100]-v[:100])))
            assert before_difference==0
            # On the changeover tick the current observation is still identical.
            assert np.array_equal(u[100,2:],v[100,2:])
            audit.append(dict(grid_ms=g,paired_prefix=[earlier,longer],
                              common_actions_until_s=19.8,identical_observation_at_switch_s=20.0))
        a,mirror=olds['L'],cases['always'];n=min(len(a),len(mirror))
        audit.append(dict(grid_ms=g,case='always_mirror_comparison',shared_ticks=n,
                          max_lateral_mirror_sum_cm=max(abs(a[:n,0]+mirror[:n,0])),
                          max_command_mirror_sum_deg=max(abs(a[:n,1]+mirror[:n,1]))))
    dump('scores.csv',scores);dump('tick_policy.csv',log)
    (OUT/'audit.json').write_text(json.dumps(dict(runs=16,controls_replayed=len(log),checks=audit),indent=2)+'\n')


if __name__=='__main__':main()
