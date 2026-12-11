"""Scientific figures drawn from the actual closed-loop and learning records."""
import os, tempfile
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR',str(Path(tempfile.gettempdir())/'harvester-mpl'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.io import loadmat
from matplotlib.ticker import MaxNLocator
from summarize_shared import LABEL,COLORS,trace_data
plt.rcParams.update({'font.size':9,'axes.spines.right':False,'axes.spines.top':False,'axes.grid':True,
                    'grid.alpha':.18,'axes.axisbelow':True,'savefig.dpi':180,'pdf.fonttype':42})
# Use Chinese labels when a CJK font is available, with portable English fallback.
from matplotlib import font_manager
for font in ('Noto Sans CJK SC','Hiragino Sans GB','Microsoft YaHei','PingFang SC','WenQuanYi Zen Hei'):
    try:
        font_manager.findfont(font,fallback_to_default=False)
    except ValueError:
        continue
    plt.rcParams['font.family']=[font,'DejaVu Sans']
    break
else:
    font=None
ZH={'Reference':'参考路径','Absolute header error (cm)':'割台绝对横偏 (cm)','Applied RL fraction':'实际 RL 权限',
    'Time since start (s)':'作业时间 (s)','Field X (m)':'田间 X (m)','Field Y (m)':'田间 Y (m)',
    'Signed error (cm)':'有符号横偏 (cm)','Signed header error (cm)':'割台有符号横偏 (cm)','RL fraction':'RL 权限',
    'Curvature phase':'预瞄曲率相位因子','Surprise threshold':'预测残差突增','Turn 1':'第一次掉头','Turn 2':'第二次掉头',
    'Distance from turn entry (m)':'距完整掉头入口的里程 (m)','GNSS unavailable':'卫星定位失锁','Payload (kg)':'负载 (kg)',
    'Cold start on the eight held-out double-Omega roads · median and IQR':'八条留出双 Ω 路线的冷启动表现（中位数与四分位区间）',
    'G wave · continuous steering through both headland turns':'路径 G、车速波动：一趟连续两次掉头',
    'Tracked harvester · six turns on mud with loss of fix and payload steps':'双履带六次掉头：泥地、定位失锁与负载阶跃',
    'Online reward and value · G wave':'路径 G 车速波动工况的在线回报与价值估计','Measured stage reward':'单拍实测奖励',
    'Predicted value':'预测价值','Half squared TD error':'半平方 TD 误差','Signed TD error':'有符号 TD 误差'}
ZH.update(dict(zip([LABEL[k] for k in ('fixed','zero','one','half','three','schedule','dynamic','probe','model','critic')],
   ['Fixed-MPC','MHE-MPC 独控','在线 RL 独控（无探测）','RL 固定 50%','三拍误差加权','提前 2 s、出口保底 6 s','三因子动态权限',
   '独立 RL（起步探测）','原模型 RL','原价值 RL'])))
def txt(s):return ZH.get(s,s) if font else s
def save(fig,where,name):
    for a in fig.axes:
        a.set_xlabel(txt(a.get_xlabel()));a.set_ylabel(txt(a.get_ylabel()))
        for side in ('left','center','right'):
            title=a.get_title(loc=side)
            if title:a.set_title(txt(title),loc=side)
        legend=a.get_legend()
        if legend:
            for label in legend.get_texts():label.set_text(txt(label.get_text()))
    for legend in fig.legends:
        for label in legend.get_texts():label.set_text(txt(label.get_text()))
    fig.savefig(where/(name+'.png'),dpi=180,bbox_inches='tight');fig.savefig(where/(name+'.pdf'),bbox_inches='tight');plt.close(fig)
def get(out,job):
    return trace_data(out/'runs'/job['family']/job['scene']/str(job['seed'])/job['arm']/'trajectory.mat')
def ribbon(a,t,samples,label,color):
    y=np.asarray(samples);med=np.nanmedian(y,axis=0);q=np.nanpercentile(y,[25,75],axis=0)
    a.plot(t,med,color=color,label=label,lw=1.7);a.fill_between(t,q[0],q[1],color=color,alpha=.14)
def generate(out,figdir,scope,jobs):
    if 'E1' in scope:
        fig,axes=plt.subplots(2,1,figsize=(7.4,5.2),sharex=True,layout='constrained');tt=np.arange(0,20.01,.2)
        for arm in ('probe','one','dynamic'):
            early=[];authority=[]
            for j in jobs:
                if j['family']!='E1' or j['arm']!=arm:continue
                z,_,_,_=get(out,j);early.append(np.interp(tt,z['t'],100*np.abs(z['ey']),right=np.nan));authority.append(np.interp(tt,z['t'],z['alpha'],right=np.nan))
            ribbon(axes[0],tt,early,LABEL[arm],COLORS[arm]);ribbon(axes[1],tt,authority,LABEL[arm],COLORS[arm])
        axes[0].set_ylabel('Absolute header error (cm)');axes[0].legend(fontsize=8,ncols=3,loc='upper right')
        axes[1].set(ylabel='Applied RL fraction',xlabel='Time since start (s)',ylim=(-.02,1.04));axes[1].axvspan(0,4,color='#b5b6ad',alpha=.15)
        axes[0].set_title('Cold start on the eight held-out double-Omega roads · median and IQR',loc='left')
        save(fig,figdir,'fig4_coldstart')
    if 'GJ' in scope:
        selected=[j for j in jobs if j['family']=='GJ' and j['scene']=='G_wave'];data={j['arm']:get(out,j) for j in selected}
        z,gates,ref,_=data['dynamic']
        fig,axes=plt.subplots(3,1,figsize=(8.2,7.2),layout='constrained',gridspec_kw={'height_ratios':[1.04,1,1]})
        axes[0].plot(ref[:,1],ref[:,2],ls='--',color='black',lw=1.15,label='Reference')
        for arm in ('zero','one','half','three','schedule','dynamic'):
            q=data[arm][0];axes[0].plot(q['x'],q['y'],lw=1.35 if arm=='dynamic' else .9,color=COLORS[arm],label=LABEL[arm])
        axes[0].set_aspect('equal',adjustable='datalim');axes[0].set(xlabel='Field X (m)',ylabel='Field Y (m)');axes[0].legend(fontsize=7,ncols=3)
        for arm in ('zero','one','half','three','schedule','dynamic'):
            q=data[arm][0];axes[1].plot(q['t'],100*q['ey'],color=COLORS[arm],lw=1.4 if arm=='dynamic' else .8,label=LABEL[arm])
        axes[1].axhspan(-5,5,color='#80988b',alpha=.15);axes[1].set(xlabel='Time since start (s)',ylabel='Signed error (cm)')
        axes[2].plot(z['t'],z['alpha'],color=COLORS['dynamic'],lw=1.4,label='Applied RL fraction');axes[2].plot(z['t'],z['phase'],color='#999293',ls=':',label='Curvature phase')
        scatter=np.flatnonzero(z['surprise']>.5);axes[2].scatter(z['t'][scatter],z['alpha'][scatter],s=12,marker='v',color='#a64330',label='Surprise threshold')
        for a in (axes[1],axes[2]):
            for _,start,end,_ in gates:
                h=np.flatnonzero(z['station']>=start);k=np.flatnonzero(z['station']>=end)
                if h.size and k.size:a.axvspan(z['t'][h[0]],z['t'][k[0]],color='#708a7a',alpha=.09)
        axes[2].set(xlabel='Time since start (s)',ylabel='RL fraction',ylim=(-.035,1.05));axes[2].legend(loc='upper left',ncols=3,fontsize=8)
        axes[0].set_title('G wave · continuous steering through both headland turns',loc='left');save(fig,figdir,'fig3_authority')
        fig,ax=plt.subplots(2,2,figsize=(10,6),layout='constrained')
        for k,(s0,arc0,arc1,s1) in enumerate(gates,1):
            a,b=ax[k-1];keep=(ref[:,0]>=s0-4)&(ref[:,0]<=s1+12)
            a.plot(ref[keep,1],ref[keep,2],ls='--',c='black',lw=1.0,label='Reference')
            for arm in ('zero','one','half','three','schedule','dynamic'):
                q=data[arm][0];m=(q['station']>=s0-4)&(q['station']<=s1+12)
                a.plot(q['x'][m],q['y'][m],c=COLORS[arm],label=LABEL[arm]);b.plot(q['station'][m]-s0,100*q['ey'][m],c=COLORS[arm],lw=1.1)
            a.set_aspect('equal',adjustable='datalim');a.set(xlabel='Field X (m)',ylabel='Field Y (m)',title=f'Turn {k}')
            b.axvspan(arc0-s0,arc1-s0,color='#708a7a',alpha=.12);b.axvline(s1-s0,ls=':',c='gray');b.axhspan(-5,5,color='#80988b',alpha=.1)
            b.set(xlabel='Distance from turn entry (m)',ylabel='Signed header error (cm)')
        handles,labels=ax[0,0].get_legend_handles_labels();fig.legend(handles,labels,loc='outside lower center',ncols=4,fontsize=8)
        save(fig,figdir,'turns_xy_error')
        fig,axes=plt.subplots(3,1,figsize=(7.4,6.2),sharex=True,layout='constrained')
        for a,field,label in zip(axes,('reward','value','td'),('Measured stage reward','Predicted value','Signed TD error')):
            mask=np.isfinite(z[field]);a.plot(z['t'][mask],z[field][mask],color=COLORS['dynamic'],lw=1.0)
            a.set_ylabel(label);a.axhline(0,color='gray',lw=.5)
        axes[-1].set_xlabel('Time since start (s)');axes[0].set_title('Online reward and value · G wave',loc='left')
        save(fig,figdir,'learning_diagnostics')
    if 'E4' in scope:
        selected=[j for j in jobs if j['family']=='E4' and j['scene']=='r102181_shock' and j['seed']==46337]
        fig,axes=plt.subplots(3,1,figsize=(8,6.3),layout='constrained',sharex=True)
        for j in selected:
            arm=j['arm'];z,g,ref,forks=get(out,j)
            axes[0].plot(z['t'],100*z['ey'],lw=1,color=COLORS[arm],label=LABEL[arm])
            if arm=='dynamic':
                axes[1].plot(z['t'],z['alpha'],lw=1,color=COLORS[arm]);axes[2].step(z['t'],z['loadKg'],where='post',color='#4c6174',lw=1.2)
                miss=z['fix']==0;axes[1].scatter(z['t'][miss],np.full(sum(miss),-.03),marker='|',color='#a74436',s=8,label='GNSS unavailable')
        axes[0].set_ylabel('Signed error (cm)');axes[0].legend(fontsize=8,ncols=2);axes[1].set(ylabel='Applied RL fraction',ylim=(-.08,1.02));axes[1].legend(fontsize=8)
        axes[2].set(ylabel='Payload (kg)',xlabel='Time since start (s)');axes[0].set_title('Tracked harvester · six turns on mud with loss of fix and payload steps',loc='left');save(fig,figdir,'tracked_shock')
