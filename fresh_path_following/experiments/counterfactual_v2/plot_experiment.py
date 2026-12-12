"""Figures use native plant header coordinates and signed truth error."""
import csv,sys
from pathlib import Path
import numpy as np
from scipy.io import loadmat
import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import MaxNLocator

study=Path(__file__).resolve().parent;project=Path(sys.argv[1]).resolve()
out=study/'figures';out.mkdir(exist_ok=True)
for font in ['/System/Library/Fonts/Supplemental/Arial Unicode.ttf','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc']:
    if Path(font).is_file():
        font_manager.fontManager.addfont(font)
        plt.rcParams['font.family']=font_manager.FontProperties(fname=font).get_name();break
plt.rcParams.update({'font.size':10,'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,
    'axes.labelcolor':'#242c33','text.color':'#242c33','axes.edgecolor':'#acb1b5','lines.solid_capstyle':'round','figure.facecolor':'white'})
colors=dict(forecast='#007e79',micro='#cb540c',half='#3d64a7',dynamic='#777684',model='#64548f',ref='#20292e')
linestyle=dict(forecast='-',micro='-',half='--',dynamic=':',model='-.',ref=(0,(4,2)))
labels=dict(forecast='9档预测仲裁',micro='9档预测仲裁＋按需微探测',half='固定50% RL',dynamic='原三因子动态权限',model='独立响应学习',ref='参考路径')
def line(ax,x,y,arm,**kw):
    return ax.plot(x,y,color=colors[arm],ls=linestyle[arm],lw=1.8 if arm in ('forecast','micro') else 1.4,**kw)
def leg(arms):
    return [Line2D([0],[0],color=colors[a],ls=linestyle[a],lw=2,label=labels[a]) for a in arms]
def load(group,scene,seed,mode):
    base=(project/'results/adaptive_shared_v1/runs') if mode in ('dynamic','half','model') else (study/'runs')
    d=loadmat(base/group/scene/str(seed)/mode/'trajectory.mat',simplify_cells=True)
    z=dict(zip(d['names'],d['trace'].T));a={}
    if 'audit' in d:a=dict(zip(d['auditNames'],d['audit'].T))
    return z,np.asarray(d['gates']).reshape(-1,4),d['reference'],a
def addband(ax):
    ax.axhspan(-5,5,color='#d3e4ed',alpha=.65,lw=0,zorder=-1);ax.axhline(0,lw=.5,c='#65727b')
def save(fig,name):
    fig.savefig(out/name,dpi=155,bbox_inches='tight',pad_inches=.18);plt.close(fig)
def wheel(scene,group,seed,filename):
    modes=('dynamic','half','forecast');data={m:load(group,scene,seed,m) for m in modes}
    z,g,ref,_=data['forecast']
    fig,axes=plt.subplots(2,3,figsize=(13.5,6.7),gridspec_kw={'width_ratios':[1.05,1.6,.85]})
    fig.subplots_adjust(top=.79,left=.065,right=.985,bottom=.095,wspace=.31,hspace=.35)
    fig.suptitle(f'实际割台如何过弯  |  {scene}',fontsize=19,x=.06,ha='left',y=.99)
    handles=leg(('ref','dynamic','half','forecast'))+[Patch(color='#eee7da',label='中间长圆弧'),Patch(color='#d3e4ed',label='±5 cm 误差带')]
    fig.legend(handles=handles,loc='upper left',bbox_to_anchor=(.055,.93),ncol=6,frameon=False,fontsize=10)
    for j,(start,a,b,end) in enumerate(g[:2]):
        xy,err,weight=axes[j]
        mask=(ref[:,0]>=start-1)&(ref[:,0]<=end+3)
        line(xy,ref[mask,1],ref[mask,2],'ref',zorder=5)
        xy.scatter(np.interp([a,b],ref[:,0],ref[:,1]),np.interp([a,b],ref[:,0],ref[:,2]),s=20,facecolors='white',edgecolors='#493a25',zorder=6)
        for m in modes:
            q=data[m][0];s=q['station'];i=(s>=start-1)&(s<=end+3);line(xy,q['x'][i],q['y'][i],m)
            ii=np.flatnonzero(s>=end)
            until=q['t'][ii[0]]+6 if len(ii) else q['t'][-1]
            part=(s>=start-2)&(q['t']<=until+1e-8)
            line(err,s[part]-start,100*q['ey'][part],m)
            line(weight,s[part]-start,100*q['alpha'][part],m)
        xy.set_aspect('equal',adjustable='datalim');xy.set_ylabel('Y（m）');xy.set_xlabel('X（m）')
        xy.set_title(f'第{j+1}弯  ·  实际 XY',loc='left',fontsize=12)
        for ax in (err,weight):
            ax.axvspan(a-start,b-start,color='#eee7da',zorder=-2)
            ax.axvline(end-start,ls=':',color='#645f53',lw=1);ax.set_xlabel('距本次完整掉头起点（m）')
            ax.grid(axis='y',alpha=.15)
        addband(err);err.set_ylabel('横向误差（cm）');err.set_title('带符号横偏，竖线为完整掉头终点',loc='left',fontsize=12)
        weight.set_ylabel('实际 RL 权限（%）');weight.set_ylim(-3,103);weight.set_yticks([0,50,100]);weight.set_title('本拍转向权限',loc='left',fontsize=12)
    save(fig,filename)
def zero():
    scene='Z_left_52_24';seed=43193;data={m:load('zeroStraight',scene,seed,m) for m in ('forecast','micro')}
    z,g,ref,_=data['micro'];entry=g[0,0];exit=g[0,3]
    fig,ax=plt.subplots(1,3,figsize=(13,4.15),gridspec_kw={'width_ratios':[1.0,1.55,.95]})
    fig.subplots_adjust(top=.75,bottom=.18,wspace=.33)
    fig.suptitle('零初偏首弯  |  同一条 5.2 m 半径左弯，微探测方向随种子变化',fontsize=17,x=.065,ha='left',y=1.04)
    handles=leg(('ref','forecast','micro'))
    handles[1].set_label('探测关 · 三个种子重合')
    handles[2].set_label('探测开 · 43193')
    handles.append(Line2D([0],[0],color='#84365c',ls='--',lw=1.8,label='探测开 · 50753 与 69371 重合'))
    fig.legend(handles=handles,loc='upper left',bbox_to_anchor=(.06,.955),ncol=4,frameon=False)
    refMask=(ref[:,0]>=entry-4)&(ref[:,0]<=exit+3);line(ax[0],ref[refMask,1],ref[refMask,2],'ref',zorder=5)
    for m,(z,_,_,a) in data.items():
        inside=(z['station']>=entry-4)&(z['station']<=exit+3)
        line(ax[0],z['x'][inside],z['y'][inside],m)
        line(ax[1],z['station'],100*z['ey'],m)
        used=z['t']<=10;line(ax[2],z['t'][used],np.rad2deg(z['actual'][used]),m)
    q=load('zeroStraight',scene,50753,'micro')[0]
    twin=load('zeroStraight',scene,69371,'micro')[0]
    np.testing.assert_allclose(q['ey'],twin['ey'],atol=1e-12)
    for seed in (50753,69371):
        np.testing.assert_allclose(data['forecast'][0]['ey'],load('zeroStraight',scene,seed,'forecast')[0]['ey'],atol=1e-12)
    inside=(q['station']>=entry-4)&(q['station']<=exit+3);used=q['t']<=10
    for axis,x,y in ((ax[0],q['x'][inside],q['y'][inside]),(ax[1],q['station'],100*q['ey']),
                     (ax[2],q['t'][used],np.rad2deg(q['actual'][used]))):
        axis.plot(x,y,color='#84365c',ls='--',lw=1.8)
    ax[0].set_aspect('equal',adjustable='datalim');ax[0].set(xlabel='X（m）',ylabel='Y（m）',title='首弯实际割台轨迹')
    addband(ax[1]);ax[1].axvspan(entry,exit,color='#eee7da',zorder=-2)
    ax[1].set(xlabel='参考里程（m）',ylabel='割台横向误差（cm）',title='整趟带符号横偏，灰褐色为首弯')
    z,_,_,a=data['micro'];live=a['probeIndex']>0
    if np.any(live):ax[2].axvspan(z['t'][live][0],z['t'][live][-1],color='#f2dfcc',zorder=-2)
    ax[2].set(xlabel='时间（s）',ylabel='实际后轮角（°）',title='启动后前 10 s 的实测转向')
    for a in ax:a.grid(axis='y',alpha=.15)
    save(fig,'zero_first.png')
def track():
    scene='r102181_shock';seed=46337;modes=('model','dynamic','forecast','micro')
    data={m:load('E4',scene,seed,m) for m in modes}
    with (study/'summary/cases.csv').open(encoding='utf-8-sig') as f:cs=list(csv.DictReader(f))
    roads=sorted({c['scene'] for c in cs if c['family']=='E4'})
    fig=plt.figure(figsize=(12.2,6.9));gs=fig.add_gridspec(2,2,height_ratios=[1.1,1])
    ax=fig.add_subplot(gs[0,:]);rms=fig.add_subplot(gs[1,0]);ext=fig.add_subplot(gs[1,1])
    fig.subplots_adjust(top=.80,bottom=.10,left=.08,right=.97,wspace=.25,hspace=.5)
    fig.suptitle('双履带负载阶跃  |  实际横偏与逐路线成绩',fontsize=18,x=.065,ha='left',y=.987)
    fig.legend(handles=leg(modes),loc='upper left',bbox_to_anchor=(.06,.932),ncol=4,frameon=False)
    for m,(z,g,ref,a) in data.items():line(ax,z['t'],100*z['ey'],m)
    addband(ax)
    for time,lbl in ((40,'加载'),(95,'卸载')):
        ax.axvline(time,color='#514c42',ls=':',lw=1)
        ax.text(time+2,.95,lbl,transform=ax.get_xaxis_transform(),fontsize=9,va='top')
    ax.set(xlabel='时间（s）',ylabel='割台横向误差（cm）',title='预定示例：路线 102181，种子 46337，连续六个 Ω')
    for mi,m in enumerate(modes):
        scores=[];returns=[]
        for rd in roads:
            rows=[c for c in cs if c['scene']==rd and c['mode']==m];assert len(rows)==3
            scores.append(np.mean([float(c['whole_RMS_cm']) for c in rows]));returns.append(sum(int(c['retained']) for c in rows))
        dx=(mi-1.5)*.12
        for a,vals in ((rms,scores),(ext,returns)):
            a.plot(np.arange(len(roads))+dx,vals,linestyle='none',marker=['o','s','D','^'][mi],ms=7,color=colors[m])
    for a in (rms,ext):
        a.set_xticks(range(4),[r.split('_')[0][1:] for r in roads]);a.set_xlabel('路线编号（每条 3 种种子）');a.grid(axis='y',alpha=.22)
    rms.set_ylabel('全程 RMS（cm）');rms.set_title('越低越好')
    ext.set_ylabel('持续回带次数 / 18 个出口');ext.set_ylim(-.5,18.5);ext.yaxis.set_major_locator(MaxNLocator(integer=True));ext.set_title('越高越好')
    save(fig,'track_shock.png')
wheel('G_steady','GJ',26120280,'wheel_gj.png')
wheel('R1_O_gap','large',26120732,'wheel_large.png')
if len(sys.argv)<3 or sys.argv[2]!='wheels':
    zero();track()
