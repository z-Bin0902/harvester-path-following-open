"""Make repeated-measures comparisons and figures from verified speed-disturbance results."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np

from experiment import ARMS, OUT, baseline, read
from omega_score import numeric_log, series, write_table
from score_fluctuation import PHASES, WAVES, expected_environment, parse_csv, speed_series
from selfdrive_figures import style

FIG = OUT/'figures'
LABEL = {'scheduled':'分速 RL','fixed':'Fixed-MPC','mhe':'MHE-MPC'}
COLOR = {'scheduled':'#11698a','fixed':'#585a67','mhe':'#ae4a1e'}
LINE = {'scheduled':'-','fixed':'--','mhe':'-.'}
MARK = {'scheduled':'o','fixed':'^','mhe':'s'}
WL = {'B':'无附加扰动','W1':'较小扰动','W2':'较大扰动'}
PL = {'initial':'上线 0–6 s','straight':'稳定直线','switch':'四段换向','middle':'中间长圆弧',
      'turns':'完整掉头','exit':'出弯后 6 s','turns_exit':'掉头含出弯'}
NAMES = ['01_同一路径的实际车速','02_四档作业速度的跟踪误差','03_高速分阶段横向误差','04_双Omega横偏实测曲线']


def table(path):
    with path.open() as f:return [{k:parse_csv(v) for k,v in row.items()} for row in csv.DictReader(f)]


def repeated(rows):
    by={(r['speed'],r['source_id'],r['wave'],r['arm']):r for r in rows}
    repeated_measures=[];pairs=[];individual=[]
    for speed in baseline.SPEEDS:
        ids=sorted({k[1] for k in by if k[0]==speed})
        assert len(ids)==8
        for ph in PHASES:
            key=ph+'_cm'
            stable=[i for i in ids if all(by[speed,i,w,a][key] is not None for w in WAVES for a in ARMS)]
            for w in WAVES:
                rec=dict(speed=speed,wave=w,phase=ph,n=len(stable),total=len(ids),paths=' '.join(stable))
                for a in ARMS:
                    vals=[by[speed,i,w,a][key] for i in stable]
                    rec[a+'_cm']=float(np.mean(vals)) if vals else None
                    rec[a+'_delta_cm']=float(np.mean([by[speed,i,w,a][key]-by[speed,i,'B',a][key] for i in stable])) if stable else None
                    available=[i for i in ids if by[speed,i,w,a][key] is not None]
                    own=[by[speed,i,w,a][key] for i in available]
                    individual.append(dict(speed=speed,wave=w,phase=ph,arm=a,n=len(own),total=8,
                        mean_cm=float(np.mean(own)) if own else None,
                        change_cm=float(np.mean([by[speed,i,w,a][key]-by[speed,i,'B',a][key] for i in available])) if available else None))
                repeated_measures.append(rec)
                for ref in ('fixed','mhe'):
                    match=[i for i in ids if all(by[speed,i,w,a][key] is not None for a in ('scheduled',ref))]
                    rl=np.array([by[speed,i,w,'scheduled'][key] for i in match])
                    comp=np.array([by[speed,i,w,ref][key] for i in match])
                    pairs.append(dict(speed=speed,wave=w,phase=ph,reference=ref,n=len(match),paths=' '.join(match),
                        rl_cm=float(rl.mean()) if len(rl) else None,reference_cm=float(comp.mean()) if len(comp) else None,
                        delta_rl_minus_mpc_cm=float((rl-comp).mean()) if len(rl) else None,
                        wins=int((rl < comp-baseline.EPS).sum()),ties=int((abs(rl-comp)<=baseline.EPS).sum()),
                        losses=int((rl > comp+baseline.EPS).sum())))
    write_table(OUT/'same_paths_across_strengths.csv',repeated_measures)
    write_table(OUT/'controller_pairs.csv',pairs)
    write_table(OUT/'individual.csv',individual)
    return {(r['speed'],r['wave'],r['phase']):r for r in repeated_measures}


def handles(markers=False):
    return [Line2D([],[],lw=1.8,linestyle=LINE[a],color=COLOR[a],marker=MARK[a] if markers else None,
                   markersize=5,label=LABEL[a]) for a in ARMS]


def folder(source,w,a):
    if w=='B':return baseline.OUT/'test'/'aligned'/source/a
    return OUT/'test'/'aligned'/(source+'_'+w)/a


def diagnose(rows):
    failures=[];rl_speeds=[]
    for r in rows:
        fd=Path(r['source'])
        if not r['completed']:
            rec={k:r[k] for k in ('source_id','speed','wave','arm','termination','stop_s','peak_to_stop_cm')}
            if r['known_diagnostics']:
                tr,v,_=speed_series(fd)
                t=tr['t_s']
                data=numeric_log(fd/'run.mat',['/r/logs/controller/t','/r/logs/controller/values'])
                ix=int(np.argmin(abs(data['/r/logs/controller/t'].ravel()-t[-1])))
                d=data['/r/logs/controller/values'][:,ix]
                rec.update(last_v_mps=float(v[-1]),last_truth_ey_cm=float(100*tr['ey_truth_m'][-1]),
                           last_s_m=float(tr['s_truth_m'][-1]),last_controller_ey_cm=float(100*d[0]),
                           last_ref_valid=int(d[4]>.5),above_2m_limit=bool(abs(d[0])>2))
            failures.append(rec)
        if r['arm']!='scheduled' or not r['known_diagnostics']:continue
        tr,v,_=speed_series(fd);v=v[tr['t_s']>=4-1e-8]
        rl_speeds.append(dict(source_id=r['source_id'],target_mps=r['speed'],wave=r['wave'],
             network_sha256=r['network_sha256'],v_min=float(v.min()),v_max=float(v.max()),
             below_target_pct=float(100*np.mean(v<r['speed'])),above_125_pct=float(100*np.mean(v>1.25)),
             max_abs_deviation_mps=float(np.max(abs(v-r['speed'])))))
    write_table(OUT/'early_terminations.csv',failures)
    write_table(OUT/'rl_measured_speeds.csv',rl_speeds)


def distance_check(rows,groups):
    # Acceleration changes the time spent per metre. Check the three geometric
    # stages by integrating a piecewise-linear transverse error along the path.
    values={}
    for r in rows:
        if not r['known_diagnostics']:continue
        fd=Path(r['source']);tr=series(fd)
        st,idx=np.unique(tr['s_truth_m'],return_index=True)
        err=100*tr['ey_truth_m'][idx]
        seg=np.loadtxt(fd/'segments.csv',delimiter=',')
        ranges={'switch':[(seg[i,0],seg[i,0]+seg[i,1]) for i in (3,5,11,13)],
                'middle':[(seg[i,0],seg[i,0]+seg[i,1]) for i in (4,12)],
                'turns':[(seg[i,0],seg[i+7,0]) for i in (1,9)]}
        for ph,intervals in ranges.items():
            if r[ph+'_cm'] is None:continue
            square=0.;distance=0.
            for lo,hi in intervals:
                assert st[0]<=lo<hi<=st[-1]+1e-8
                s=np.r_[lo,st[(st>lo)&(st<hi)],hi]
                e=np.interp(s,st,err)
                square+=float(np.dot(np.diff(s),(e[:-1]**2+e[:-1]*e[1:]+e[1:]**2)/3))
                distance+=hi-lo
            values[r['source_id'],r['wave'],r['arm'],ph]=float(np.sqrt(square/distance))
    checks=[]
    for (speed,w,ph),row in groups.items():
        if ph not in ('switch','middle','turns'):continue
        ids=row['paths'].split()
        rec=dict(speed=speed,wave=w,phase=ph,n=len(ids),paths=row['paths'])
        for a in ARMS:
            rec[a+'_time_cm']=row[a+'_cm']
            rec[a+'_distance_cm']=float(np.mean([values[i,w,a,ph] for i in ids])) if ids else None
        checks.append(rec)
    write_table(OUT/'distance_sensitivity.csv',checks)


def velocity():
    # N04 was designated for both no-force reproducibility checks before simulation.
    p=read(OUT/'protocol.json')
    c=next(x for x in p['test'] if x['case_id']=='N04v4_W2')
    fig,axes=plt.subplots(3,1,sharex=True,figsize=(8.6,6.3),gridspec_kw={'height_ratios':[.65,1,1]})
    tm=np.arange(20,65.01,.1)
    fx=expected_environment(c,tm)[1]/1000
    axes[0].plot(tm,fx,color='#393f45',lw=1.6,label='较大扰动')
    axes[0].plot(tm,fx/2,color='#8f9296',ls='--',lw=1.4,label='较小扰动')
    axes[0].axhline(0,c='#888',lw=.55)
    axes[0].set_ylim(-3.4,3.4);axes[0].set_ylabel('纵向力 / kN')
    axes[0].set_title('a   N04 路径上三种控制器受到的纵向力',loc='left')
    axes[0].legend(loc='upper right',ncol=2,frameon=True,framealpha=.94,fontsize=9)
    for j,(source,speed) in enumerate((('N04v3',1.25),('N04v4',2.)),1):
        ax=axes[j]
        values=[]
        for a in ARMS:
            fd=folder(source,'W2',a)
            tr,v,_=speed_series(fd)
            ax.plot(tr['t_s'],v,ls=LINE[a],c=COLOR[a],lw=1.6)
            values.extend(v[(tr['t_s']>=20)&(tr['t_s']<=65)])
            if not read(fd/'result.json')['complete'] and 20<=tr['t_s'][-1]<=65:
                ax.plot(tr['t_s'][-1],v[-1],'x',c=COLOR[a],ms=8,mew=1.6,zorder=5)
        ax.axhline(speed,c='#272d32',lw=.95,ls=(0,(1,2)))
        ax.set_ylabel('实际纵向速度 / (m/s)')
        ax.set_title(('b' if j==1 else 'c')+f'   作业目标 {speed:.2f} m/s，较大扰动',loc='left')
        lo,hi=min(values),max(values)
        ax.set_ylim(lo-.14*(hi-lo),hi+.14*(hi-lo))
    for ax in axes:ax.grid(axis='y',alpha=.2);ax.set_xlim(20,65)
    axes[-1].set_xlabel('行驶时间 / s')
    h=handles()+[Line2D([],[],c='#272d32',lw=1.1,ls=(0,(1,2)),label='作业目标速度'),
                 Line2D([],[],color='#585a67',ls='',marker='x',label='提前终止')]
    fig.legend(handles=h,loc='upper center',ncol=5,frameon=False,bbox_to_anchor=(.53,.995),fontsize=9)
    fig.subplots_adjust(left=.12,right=.98,bottom=.095,top=.89,hspace=.63)
    return fig


def all_speeds(groups):
    fig,axes=plt.subplots(2,2,figsize=(8.8,5.95))
    for k,(speed,ax) in enumerate(zip(baseline.SPEEDS,axes.flat)):
        rows=[groups[speed,w,'turns_exit'] for w in WAVES]
        n=rows[0]['n'];assert all(r['n']==n for r in rows)
        for a in ARMS:
            ax.plot(np.arange(3),[r[a+'_cm'] for r in rows],lw=1.8,ls=LINE[a],c=COLOR[a],marker=MARK[a],ms=5.5)
        ax.set_title(f'{chr(97+k)}   {speed:.2f} m/s（共同路径 {n}/8）',loc='left')
        ax.set_xlim(-.15,2.15);ax.set_xticks(range(3),[WL[w] for w in WAVES])
        ax.grid(axis='y',alpha=.22)
        ax.set_ylim(bottom=0)
        if k%2==0:ax.set_ylabel('割台横向误差 RMS / cm')
    low_max=max(ax.get_ylim()[1] for ax in axes.flat[:3])
    for ax in axes.flat[:3]:ax.set_ylim(0,low_max)
    fig.legend(handles=handles(True),loc='upper center',ncol=3,frameon=False,bbox_to_anchor=(.53,.997),
               title='两个完整掉头及各自出弯后 6 s 的跟踪误差')
    fig.subplots_adjust(left=.102,right=.98,bottom=.093,top=.83,hspace=.53,wspace=.23)
    return fig


def high_phases(groups):
    fig,axes=plt.subplots(1,3,sharex=True,sharey=True,figsize=(10.4,4.85))
    names=list(PL)
    labs=[f'{PL[ph]}（{groups[2.,"W2",ph]["n"]}/8）' for ph in names]
    largest=max(groups[2.,w,ph][a+'_cm'] for w in WAVES for ph in names for a in ARMS
                if groups[2.,w,ph][a+'_cm'] is not None)
    for j,(ax,w) in enumerate(zip(axes,WAVES)):
        for z,a in enumerate(ARMS):
            xx=[groups[2.,w,ph][a+'_cm'] for ph in names]
            yy=np.arange(len(names))+(z-1)*.19
            ax.plot(xx,yy,ls='',marker=MARK[a],ms=6.1,c=COLOR[a],zorder=3)
        for i in range(len(names)):
            if i%2==0:ax.axhspan(i-.46,i+.46,facecolor='#f3f5f5',zorder=0)
        ax.set_title(f'{chr(97+j)}   {WL[w]}',loc='left')
        ax.grid(axis='x',alpha=.22)
        ax.set_yticks(range(len(names)),labs);ax.tick_params(axis='y',length=0)
    axes[0].set_ylim(len(names)-.45,-.5)
    axes[0].set_xlim(0,10*np.ceil((largest+4)/10))
    for ax in axes:
        assert all(np.all(np.asarray(line.get_xdata(),dtype=float)<=ax.get_xlim()[1]-2)
                   for line in ax.lines)
    fig.supxlabel('割台横向误差 RMS / cm',fontsize=10,y=.052)
    fig.legend(handles=handles(True),loc='upper center',ncol=3,frameon=False,bbox_to_anchor=(.55,.997),
               title='作业目标 2.0 m/s，括号内为三种强度共同完成该阶段的路径数')
    fig.subplots_adjust(left=.187,right=.982,bottom=.15,top=.805,wspace=.13)
    return fig


def tracking():
    fig,axes=plt.subplots(3,1,sharex=True,sharey=True,figsize=(9,6.35))
    source='N04v4'
    seg=np.loadtxt(folder(source,'B','scheduled')/'segments.csv',delimiter=',')
    for j,(w,ax) in enumerate(zip(WAVES,axes)):
        for i in (1,9):ax.axvspan(seg[i,0],seg[i+7,0],color='#e4ecf0',alpha=.75,lw=0)
        for i in (3,5,11,13):ax.axvspan(seg[i,0],seg[i,0]+seg[i,1],color='#b6cad4',lw=0)
        ax.axhline(0,c='#59636a',lw=.65)
        for a in ARMS:
            fd=folder(source,w,a)
            tr=series(fd)
            ax.plot(tr['s_truth_m'],100*tr['ey_truth_m'],ls=LINE[a],lw=1.45,c=COLOR[a])
            if not read(fd/'result.json')['complete']:
                ax.plot(tr['s_truth_m'][-1],100*tr['ey_truth_m'][-1],'x',c=COLOR[a],ms=8,mew=1.6,zorder=5)
        title=f'{chr(97+j)}   {WL[w]}'
        if j==0:title+='，N04 双 Ω，作业目标 2.0 m/s'
        ax.set_title(title,loc='left')
        ax.set_ylabel('横向误差 / cm');ax.grid(axis='y',alpha=.17);ax.margins(x=0)
    axes[-1].set_xlabel('割台沿参考路径的投影里程 / m')
    h=handles()+[Patch(facecolor='#e4ecf0',label='掉头段'),Patch(facecolor='#b6cad4',label='换向段'),
                 Line2D([],[],color='#585a67',ls='',marker='x',label='提前终止')]
    fig.legend(handles=h,ncol=6,loc='upper center',bbox_to_anchor=(.53,.995),frameon=False,
               columnspacing=1.15,handlelength=2.1,fontsize=9)
    fig.subplots_adjust(left=.105,right=.982,bottom=.094,top=.895,hspace=.58)
    return fig


def main():
    style();FIG.mkdir(exist_ok=True)
    rows=table(OUT/'phase_scores.csv')
    groups=repeated(rows)
    diagnose(rows)
    distance_check(rows,groups)
    functions=(velocity,lambda:all_speeds(groups),lambda:high_phases(groups),tracking)
    with PdfPages(FIG/'速度波动双Omega同场对照.pdf') as pdf:
        pdf.infodict().update(Title='作业目标速度固定、行驶速度波动的双 Ω 对照')
        for name,render in zip(NAMES,functions):
            fig=render();fig.savefig(FIG/(name+'.png'),dpi=300,facecolor='white')
            pdf.savefig(fig,facecolor='white');plt.close(fig)


if __name__=='__main__':main()
