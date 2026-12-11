"""Matched closed-loop metrics for mirror geometry, developmental actors and the causal observer."""
import argparse
import csv
import json
from pathlib import Path
import runpy

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'results/symmetry_followup_20261127'
PREV=ROOT/'results/force_switch_20261127'
LIB=runpy.run_path(str(ROOT/'tests/force_switch/analyze.py'))
RMS_CHECK=LIB['reference_windows']()


def read(f):
    return json.loads(f.read_bytes())


def save(name,rows):
    if not rows:
        return
    keys=dict.fromkeys(k for r in rows for k in r)
    path=OUT/name
    tmp=path.with_suffix('.pending')
    with tmp.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
    tmp.replace(path)


def existing():
    for geom,scene in [('R60','s06'),('L120','s02')]:
        for arm in ('RL','FG','MHE'):
            for f in [-1000,0,1000]:
                for phase in (('straight','bend') if f else ('off',)):
                    case=f'{scene}_{phase}_{f}_{arm}'
                    yield (geom,arm,f,phase),PREV/'runs'/case


def gather():
    paths=dict(existing())
    planned=[c for group in read(OUT/'protocol.json')['stages'].values() for c in group]
    status=[]
    for ext in sorted(OUT.glob('extension_*.json')):
        planned.extend(read(ext)['cases'])
    for c in planned:
        d=OUT/'runs'/c['id']
        if (d/'summary.json').is_file():
            paths[c['geometry'],c['arm'],c['force_n'],c['phase']]=d
        else:
            status.append(dict(geometry=c['geometry'],arm=c['arm'],force_n=c['force_n'],
                               pulse_phase=c['phase'],source=str(d.relative_to(ROOT)),
                               execution='STARTED' if (d/'started.json').exists() else 'NOT_STARTED',
                               analysis='NO_SUMMARY'))
    data={}
    for (g,a,f,ph),d in paths.items():
        decl=read(d/'declaration.json')
        s=read(d/'summary.json')
        head=dict(geometry=g,arm=a,force_n=f,pulse_phase=ph,source=str(d.relative_to(ROOT)))
        status.append(dict(**head,execution=s['execution_status'],analysis=s['analysis_status']))
        if s['analysis_status']!='COMPLETED':
            continue
        trace,labels,rms=LIB['trace'](d/'series.csv',RMS_CHECK)
        xi,psi=(.3,-5) if g=='L60' else ((-.15,3) if g=='R75' else (-.3,5))
        assert abs(s['first_ey_m']-xi)<1e-6 and abs(s['first_epsi_rad']-np.deg2rad(psi))<1e-6
        dur=3 if g=='R75' else 2
        on=(21 if ph=='bend' else 9.2 if g=='R75' else 8)
        truth=LIB['plant_check'](d,dict(force_n=f,onset_s=decl['onset_s']),s,decl,
                                dict(duration_s=dur,ramp_s=.2,recovery_window_s=8,height_m=1,payload_kg=0,nominal_mass_kg=7800))
        assert decl['sensor_profile_id']=='SENS-IDEAL-SYNC' and decl['rhoCalpha']==1.1 and s['truth_isolation_verified']
        assert s['verified_force_peak_n']==abs(f) and s['mass_kg']==7800 and s['payload_kg']==0
        vf=[s[k] for k in LIB['COUNTS']]
        safe=all(v==0 for v in vf) and s['path_completed'] and s['termination']=='PATH_END_REACHED' and s['operational_pass']
        ey=np.asarray([v['ey_truth_m']*100 for v in trace])
        t=np.asarray([v['t_s'] for v in trace])
        kappa=np.asarray([v['kappa_per_m'] for v in trace])
        station=np.asarray([v['s_truth_m'] for v in trace])
        assert np.all(np.diff(station)>0) and len(ey)==len(t)
        labels=np.asarray(labels)
        after=t>=on-1e-7
        bend=labels=='bend'
        assert np.isclose(1/max(abs(kappa)),5.47 if g=='R75' else 5.8,atol=1e-6)
        row=dict(**head,radius_m=1/max(abs(kappa)),initial_ey_m=xi,initial_heading_deg=psi,**{ph+'_rms_cm':v[1] for ph,v in rms.items()},
                 **{ph+'_ticks':v[0] for ph,v in rms.items()},bend_peak_cm=max(abs(ey[bend])),
                 after_onset_peak_cm=max(abs(ey[after])),after_onset_peak_t_s=t[after][np.argmax(abs(ey[after]))],
                 fault_count=s['fault_count'],fallback_count=s['fallback_count'],actuator_violations=sum(vf[2:]),
                 safe_completed=bool(safe),force_verified_n=truth['verified_abs_peak_N'],onset_for_comparison_s=on)
        data[g,a,f,ph]=dict(ey=ey,t=t,k=kappa,s=station,lab=labels,row=row,trace=trace,on=on,dur=dur)
    return data,status


def paired(data):
    events=[]
    for (g,a,f,ph),r in data.items():
        if not f or (g,a,0,'off') not in data:
            continue
        z=data[g,a,0,'off']
        e=LIB['event'](r['trace'],z['trace'],dict(id=f'{g}_{a}_{f}',onset_s=r['on']),
                       dict(duration_s=r['dur'],recovery_window_s=8))
        assert e['pre_match']
        n=min(len(r['ey']),len(z['ey']))
        assert np.array_equal(r['t'][:n],z['t'][:n])
        t=r['t'][:n]; m=t>=r['on']-1e-8
        delta=r['ey'][:n]-z['ey'][:n]
        peak=np.argmax(abs(delta[m]))
        events.append(dict(geometry=g,arm=a,force_n=f,pulse_phase=ph,**e,paired_end_s=t[-1],
            max_added_to_end_cm=max(abs(delta[m])),max_added_to_end_s=t[m][peak],
            bend_rms_zero_cm=z['row']['bend_rms_cm'],bend_rms_force_cm=r['row']['bend_rms_cm']))
    return events


def mirror(data):
    out=[]
    for (g,a,f,ph),l in data.items():
        if g!='L60' or ('R60',a,-f,ph) not in data:
            continue
        r=data['R60',a,-f,ph]
        n=min(len(l['ey']),len(r['ey']))
        assert np.array_equal(l['t'][:n],r['t'][:n])
        t=l['t'][:n]; mismatch=l['ey'][:n]+r['ey'][:n]
        curved=(np.abs(l['k'][:n])>1e-9)&(np.abs(r['k'][:n])>1e-9)
        assert np.max(np.abs(l['k'][:n][curved]+r['k'][:n][curved]))<1e-8
        lm=(abs(l['k'])>1e-9)
        lm&=(l['s']>=r['s'][0]) & (l['s']<=r['s'][-1])
        arc_station=l['s'][lm]
        lo,hi=r['s'][abs(r['k'])>1e-9][[0,-1]]
        within=(arc_station>=lo)&(arc_station<=hi)
        mstat=l['ey'][lm][within]+np.interp(arc_station[within],r['s'],r['ey'])
        assert np.any(curved) and len(mstat)>1
        sref=min(l['s'][-1],r['s'][-1])
        sl=(l['s']<=sref)&(l['s']>=r['s'][0])
        stfull=l['ey'][sl]+np.interp(l['s'][sl],r['s'],r['ey'])
        out.append(dict(arm=a,pulse_phase=ph,left_force_n=f,right_force_n=-f,shared_ticks=n,
            max_mirror_residual_cm=max(abs(mismatch)),rms_mirror_residual_cm=np.sqrt(np.mean(mismatch**2)),
            peak_time_s=t[np.argmax(abs(mismatch))],
            arc_overlap_ticks=sum(curved),max_arc_residual_cm=max(abs(mismatch[curved])),
            rms_arc_residual_cm=np.sqrt(np.mean(mismatch[curved]**2)),
            max_arc_same_station_residual_cm=max(abs(mstat)),max_same_station_residual_cm=max(abs(stfull)),
            left_bend_rms_cm=l['row']['bend_rms_cm'],right_bend_rms_cm=r['row']['bend_rms_cm'],
            max_clock_progress_offset_m=max(abs(l['s'][:n]-r['s'][:n])),
            left_initial_rms_cm=l['row']['initial_rms_cm'],right_initial_rms_cm=r['row']['initial_rms_cm']))
    return out


def criteria(data):
    rows=[]
    for (g,arm,f,ph),tr in data.items():
        if arm not in ('SYM','OBS','HIST'): continue
        comp='FG' if arm=='OBS' else 'RL'
        if (g,comp,f,ph) not in data: continue
        c=tr['row']; b=data[g,comp,f,ph]['row']
        row=dict(geometry=g,force_n=f,pulse_phase=ph,arm=arm,reference_arm=comp,safe_completed=c['safe_completed'])
        for metric in ('initial_rms_cm','straight_rms_cm','bend_rms_cm','bend_peak_cm','after_onset_peak_cm'):
            row[metric]=c[metric]
            row['reference_'+metric]=b[metric]
            row['percent_change_'+metric]=100*(c[metric]/b[metric]-1)
        row['initial_guard_5pct']=bool(c['initial_rms_cm']<=1.05*b['initial_rms_cm'])
        row['left_bend_guard_5pct']=bool(c['bend_rms_cm']<=1.05*b['bend_rms_cm']) if g.startswith('L') else None
        row['right_improves_rms_and_bend_peak']=bool(c['bend_rms_cm']<b['bend_rms_cm'] and c['bend_peak_cm']<b['bend_peak_cm']) if g.startswith('R') else None
        rows.append(row)
    return rows


def left_ablation(data):
    out=[]
    for f in [0,1000,-1000]:
        ph='bend' if f else 'off'
        for name,ga,gb in [('initial_pose_sign','L60','L60same'),('arc_angle','L60same','L120')]:
            ka,kb=(ga,'RL',f,ph),(gb,'RL',f,ph)
            if ka not in data or kb not in data:
                continue
            a,b=data[ka],data[kb]
            n=min(len(a['ey']),len(b['ey']))
            mask=(abs(a['k'][:n])>1.e-9)&(abs(b['k'][:n])>1.e-9)
            assert np.max(abs(a['k'][:n][mask]-b['k'][:n][mask]))<1e-8
            ta,ea,eb=a['t'][:n][mask],a['ey'][:n][mask],b['ey'][:n][mask]
            out.append(dict(factor=name,geometry_a=ga,geometry_b=gb,force_n=f,pulse_phase=ph,
                common_arc_start_s=ta[0],common_arc_stop_s=ta[-1],common_arc_ticks=len(ta),
                common_arc_a_rms_cm=np.sqrt(np.mean(ea**2)),common_arc_b_rms_cm=np.sqrt(np.mean(eb**2)),
                common_arc_a_peak_cm=max(abs(ea)),common_arc_b_peak_cm=max(abs(eb)),
                common_arc_max_abs_difference_cm=max(abs(ea-eb)),all_bend_a_rms_cm=a['row']['bend_rms_cm'],
                all_bend_b_rms_cm=b['row']['bend_rms_cm']))
    return out


def draw(data):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    arms={'RL':('M-s04','#0d608c','-'),'FG':('Fixed-MPC','#ab5b14','--'),
          'MHE':('MHE-MPC','#248456','-.'),'SYM':('Odd-projected M-s04','#873d81',':'),
          'OBS':('Observer + Fixed-MPC','#454545','-.'),'HIST':('History candidate','#9c2845','--')}
    fig,ax=plt.subplots(1,2,figsize=(9.6,3.15),layout='constrained')
    for arm,(name,col,ls) in arms.items():
        lk=('L60',arm,1000,'straight');rk=('R60',arm,-1000,'straight')
        if lk in data and rk in data:
            l,r=data[lk],data[rk];n=min(len(l['t']),len(r['t']))
            t=r['t'][:n];sel=(t>=6)&(t<=36)
            ax[0].plot(t[sel],(l['ey'][:n]+r['ey'][:n])[sel],label=name,color=col,ls=ls,lw=1.4)
        if rk in data:
            r=data[rk]
            sel=(r['t']>=6)&(r['t']<=36)
            ax[1].plot(r['t'][sel],r['ey'][sel],label=name,color=col,ls=ls,lw=1.4)
    for i,(title,y) in enumerate([('(a)  Mirrored left and right 60° turns','Signed mirror residual (cm)'),
                                 ('(b)  Right turn after a −1000 N pulse','Lateral error (cm)')]):
        ax[i].axhline(0,color='#929292',lw=.6,zorder=0)
        ax[i].axvspan(8,10,color='#b58a31',alpha=.2,zorder=0)
        ax[i].set(xlabel='Time (s)',ylabel=y,xlim=(6,36))
        ax[i].set_title(title,loc='left',fontsize=10,weight='bold')
        ax[i].grid(axis='y',alpha=.2)
        ax[i].spines[['top','right']].set_visible(False)
    from matplotlib.patches import Patch
    h,labels=ax[1].get_legend_handles_labels()
    fig.legend(h+[Patch(facecolor='#b58a31',alpha=.3)],labels+['Pulse on'],
               loc='outside lower center',fontsize=7,ncol=6,frameon=False)
    fig.savefig(OUT/'symmetry_response.pdf',bbox_inches='tight');fig.savefig(OUT/'symmetry_response.png',dpi=335,bbox_inches='tight');plt.close(fig)
    fig,ax=plt.subplots(1,2,figsize=(9.6,3.15),layout='constrained')
    cases=[('R60',-1000,'Right 60°\n−1 kN'),('L60',1000,'Left 60°\n+1 kN'),
           ('L120',-1000,'Left 120°\n−1 kN'),('R75',-1000,'Right 75° / 5.47 m\n−1 kN')]
    cases=[c for c in cases if (c[0],'RL',c[1],'straight') in data]
    for i,(metric,title) in enumerate([('bend_rms_cm','(a)  Turning-phase RMS'),
                                       ('bend_peak_cm','(b)  Turning-phase peak')]):
        for j,arm in enumerate(('RL','SYM','HIST','FG','OBS')):
            name,col,_=arms[arm]
            points=[(k+j*.075-.15,data[g,arm,f,'straight']['row'][metric]) for k,(g,f,_) in enumerate(cases)
                    if (g,arm,f,'straight') in data]
            if points:
                x,y=zip(*points);ax[i].scatter(x,y,s=28,c=col,marker=['o','D','v','s','^'][j],label=name)
        ax[i].set_xticks(range(len(cases)),[label for _,_,label in cases]);ax[i].set_xlim(-.4,len(cases)-.6)
        ax[i].set_ylim(bottom=0);ax[i].set_ylabel('Lateral error (cm)')
        ax[i].set_title(title,loc='left',fontsize=10,weight='bold')
        ax[i].spines[['top','right']].set_visible(False);ax[i].grid(axis='y',alpha=.2)
    h,labels=ax[0].get_legend_handles_labels()
    fig.legend(h,labels,loc='outside lower center',fontsize=7,ncol=5,frameon=False)
    fig.savefig(OUT/'candidate_tradeoffs.pdf',bbox_inches='tight');fig.savefig(OUT/'candidate_tradeoffs.png',dpi=335,bbox_inches='tight');plt.close(fig)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--plot',action='store_true')
    args=parser.parse_args()
    data,status=gather()
    save('closed_loop_status.csv',status);save('phase_scores.csv',[d['row'] for d in data.values()])
    save('mirror_pairs.csv',mirror(data))
    save('left_ablation.csv',left_ablation(data))
    save('candidate_gates.csv',criteria(data));save('paired_pulses.csv',paired(data))
    if args.plot:draw(data)
    print('Traces',len(data),'mirror pairs',len(mirror(data)),'candidate contrasts',len(criteria(data)))

if __name__=='__main__':main()
