"""Plot paired phase scores and a preselected actual double-Omega trajectory."""
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np

from speed_omega import ARMS, OUT, SPEEDS, read
from omega_score import numeric_log, series, table
from selfdrive_figures import style

LABEL={'before':'原 RL','scheduled':'按车速选权重 RL','fixed':'Fixed-MPC','mhe':'MHE-MPC'}
COLOR={'before':'#8868a0','scheduled':'#006b88','fixed':'#454c50','mhe':'#b44e1d'}
MARK={'before':'D','scheduled':'o','fixed':'^','mhe':'s'}
LINE={'before':':','scheduled':'-','fixed':'--','mhe':'-.'}
PRIMARY=('switch','middle','turns')
PHASE={'switch':'四段换向合计','middle':'两段中间长圆弧','turns':'两个完整掉头'}


def val(row,key):
    return float(row[key]) if row.get(key) not in (None,'') else np.nan


def four_rows():
    return {(float(r['speed']),r['phase']):r for r in table(OUT/'four_controllers.csv')}


def handles():
    return [Line2D([],[],c=COLOR[a],ls=LINE[a],marker=MARK[a],markersize=5,
                   mfc='white' if a=='before' else COLOR[a],lw=1.6,label=LABEL[a]) for a in ARMS]


def axis_line(ax,x,y,arm):
    ax.plot(x,y,c=COLOR[arm],ls=LINE[arm],marker=MARK[arm],ms=7.3 if arm=='before' else 4.6,
            mfc='white' if arm=='before' else COLOR[arm],lw=1.65,clip_on=False)


def high():
    g=four_rows();fig,(ax,bx)=plt.subplots(1,2,figsize=(9.5,4.25),gridspec_kw={'width_ratios':[1,.99]})
    for j,a in enumerate(ARMS):
        axis_line(ax,np.arange(1,5),[val(g[2.,'switch'+str(i)],a+'_cm') for i in range(1,5)],a)
        x=[val(g[2.,ph],a+'_cm') for ph in PRIMARY]
        bx.plot(x,np.arange(3)+(j-1.5)*.14,c=COLOR[a],marker=MARK[a],ls='',ms=6,
                mfc='white' if a=='before' else COLOR[a])
    ax.set_xticks(range(1,5),['第 1 段','第 2 段','第 3 段','第 4 段']);ax.set_ylim(bottom=0);ax.set_xlabel('沿行驶方向的换向顺序')
    ax.set_ylabel('割台横向误差 RMS / cm');ax.set_title('每一次换向',loc='left');ax.grid(axis='y',alpha=.20)
    bx.set_yticks(range(3),[PHASE[x] for x in PRIMARY]);bx.set_ylim(2.42,-.42);bx.set_xlim(left=0)
    bx.set_xlabel('割台横向误差 RMS / cm');bx.grid(axis='x',alpha=.20);bx.set_title('换向、长圆弧与完整掉头',loc='left')
    fig.legend(handles=handles(),loc='upper center',ncol=4,frameon=False,title='2.0 m/s，参数匹配的双 Ω')
    fig.subplots_adjust(left=.08,right=.983,top=.78,bottom=.16,wspace=.41);return fig


def differences():
    data=table(OUT/'high_paths.csv');ids=sorted({r['case_id'] for r in data});fig,axes=plt.subplots(1,3,figsize=(10.0,3.85),sharex=True)
    for ax,phase in zip(axes,PRIMARY):
        rows={r['case_id']:r for r in data if r['phase']==phase}
        for a in ('fixed','mhe'):
            ax.plot(range(1,len(ids)+1),[val(rows[i],'scheduled_cm')-val(rows[i],a+'_cm') for i in ids],
                    ls=LINE[a],c=COLOR[a],marker=MARK[a],ms=5,lw=1.45)
        ax.axhline(0,c='#52646c',lw=.85);ax.grid(axis='y',alpha=.18);ax.set_title(PHASE[phase],loc='left')
        ax.set_xticks(range(1,len(ids)+1));ax.set_xlabel('新路径编号');ax.set_ylabel('RL 减 MPC 的 RMS / cm')
    hs=[Line2D([],[],c=COLOR[a],ls=LINE[a],marker=MARK[a],label='分速 RL 减 '+LABEL[a]) for a in ('fixed','mhe')]
    fig.legend(handles=hs,loc='upper center',ncol=2,frameon=False,title='2.0 m/s，每条新路径的配对差值（负值表示 RL 误差较小）')
    fig.subplots_adjust(left=.073,right=.986,top=.76,bottom=.18,wspace=.40);return fig


def example_data():
    p=read(OUT/'protocol.json');c=next(c for c in p['test'] if c['case_id']==p['example']);logs={};seg=ref=None
    for a in ARMS:
        d=OUT/'test'/c['level']/c['case_id']/a
        if read(d/'result.json').get('native_trajectory') is False:continue
        tr=series(d);truth=np.genfromtxt(d/'truth.csv',delimiter=',',names=True);t=tr['t_s'];tt=truth['t_s'];heading=np.interp(t,tt,np.unwrap(truth['psi_rad']))
        lever=4.-np.interp(t,tt,truth['lr_m']);x=np.interp(t,tt,truth['x_m'])+lever*np.cos(heading);y=np.interp(t,tt,truth['y_m'])+lever*np.sin(heading)
        logs[a]=(tr,x,y)
        if ref is None:
            seg=np.loadtxt(d/'segments.csv',delimiter=',');keys=['/r/path/samples/'+k for k in ('X','Y')]
            mat=numeric_log(d/'run.mat',keys);ref=[mat[k].ravel() for k in keys]
    assert ref is not None
    return c,logs,seg,ref


def trace_figure():
    c,logs,seg,ref=example_data();fig=plt.figure(figsize=(9.75,5.95));grid=fig.add_gridspec(2,2,height_ratios=(1.03,1.27),wspace=.26,hspace=.65)
    geo=fig.add_subplot(grid[0,:]);geo.plot(*ref,c='#989fa1',ls=(0,(.7,1.7)),lw=2.8)
    for a,(tr,x,y) in logs.items():geo.plot(x,y,c=COLOR[a],ls=LINE[a],lw=1.45)
    geo.set_aspect('equal',adjustable='box');geo.grid(alpha=.16);geo.set_xlabel('纵向位置 X / m',labelpad=1);geo.set_ylabel('横向位置 Y / m')
    geo.set_title(f"新路径 {c['case_id'][:3]}，最小半径 {c['R_m']:.3f} m",loc='left',fontsize=10)
    axes=[fig.add_subplot(grid[1,i]) for i in (0,1)];limit=1.
    for j,ax in enumerate(axes):
        start,end=seg[1+8*j,0],seg[8+8*j,0]
        right=end-start
        for k in (3+8*j,5+8*j):ax.axvspan(seg[k,0]-start,seg[k,0]+seg[k,1]-start,color='#dfe8ed',lw=0)
        k=4+8*j;ax.axvspan(seg[k,0]-start,seg[k,0]+seg[k,1]-start,color='#f6e8d5',lw=0)
        for a,(tr,_,_) in logs.items():
            s=tr['s_truth_m'];passed=np.flatnonzero(s>=end)
            last=min(int(passed[0])+29,len(s)-1) if len(passed) else len(s)-1
            mask=(s>=start-1)&(np.arange(len(s))<=last)
            if mask.any():
                y=100*tr['ey_truth_m'][mask];ax.plot(s[mask]-start,y,c=COLOR[a],ls=LINE[a],lw=1.5);limit=max(limit,float(np.max(abs(y))))
                right=max(right,float(np.max(s[mask])-start))
        ax.axvline(end-start,c='#626f74',ls=':',lw=1.1)
        ax.axhline(0,c='#78858b',lw=.65);ax.grid(axis='y',alpha=.16);ax.set_xlim(-1,right+.35)
        ax.set_title(('第一次' if j==0 else '第二次')+' Ω 掉头及出弯后 6 s',loc='left')
        ax.set_xlabel('从该次掉头起点量起的弧长 / m');ax.set_ylabel('割台横向误差 / cm')
    for ax in axes:ax.set_ylim(-1.06*limit,1.06*limit)
    hs=[Line2D([],[],c='#93999a',ls=':',lw=2,label='参考路径'),*handles(),Patch(facecolor='#dfe8ed',label='换向段'),Patch(facecolor='#f6e8d5',label='长圆弧')]
    fig.legend(handles=hs,loc='upper center',ncol=len(hs),fontsize=8.5,columnspacing=1.1,handlelength=2,frameon=False,title='2.0 m/s 实际割台轨迹与横向误差')
    fig.subplots_adjust(left=.086,right=.977,top=.84,bottom=.11);return fig


def lower():
    g=four_rows();fig,axes=plt.subplots(1,3,figsize=(9.95,3.8))
    for ax,ph in zip(axes,PRIMARY):
        for a in ARMS:axis_line(ax,SPEEDS[:3],[val(g[v,ph],a+'_cm') for v in SPEEDS[:3]],a)
        ax.set_xticks(SPEEDS[:3],['0.8','1.0','1.25']);ax.set_xlim(.77,1.28);ax.set_ylim(bottom=0);ax.grid(axis='y',alpha=.18)
        ax.set_title(PHASE[ph],loc='left');ax.set_xlabel('作业目标车速 / (m/s)');ax.set_ylabel('割台横向误差 RMS / cm')
    fig.legend(handles=handles(),loc='upper center',ncol=4,frameon=False,title='低中速，原 RL 与按车速选权重 RL 独立运行')
    fig.subplots_adjust(left=.071,right=.983,top=.75,bottom=.18,wspace=.45);return fig


FIGURES=(('01_高速分阶段精度',high),('02_高速逐条路径与两套MPC的差值',differences),('03_双Omega实际轨迹与误差',trace_figure),('04_低中速精度复验',lower))


if __name__=='__main__':
    style();folder=OUT/'figures';folder.mkdir(exist_ok=True)
    with PdfPages(folder/'分速RL双Omega同场对照.pdf') as pdf:
        for name,plot in FIGURES:
            fig=plot();fig.savefig(folder/(name+'.png'),dpi=300);pdf.savefig(fig);plt.close(fig)
