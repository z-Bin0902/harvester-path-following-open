"""Paper-size figures drawn from actual trajectories, observed costs and frozen tests."""
import csv
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator

from analyze_value import OUT,P,ARMS,LABEL,case_path,metrics

FIG=OUT/'figures'
COL={'model':'#283742','critic':'#146e99','active':'#b36125','both':'#198367',
     'zero':'#283742','entry':'#a55e28','exit':'#146e99'}
LS={'model':(0,(5,2)),'critic':'-','active':(0,(2,2)),'both':(0,(8,2,2,2)),
    'zero':(0,(5,2)),'entry':(0,(2,2)),'exit':'-'}
G=P['new_roads'][0];SEED=P['new_seeds'][0]
REFSTYLE=dict(color='#878888',lw=2.2,ls=(0,(1,1.8)))


def style():
    file='/System/Library/Fonts/Supplemental/Arial Unicode.ttf'
    try:font_manager.fontManager.addfont(file);font=font_manager.FontProperties(fname=file).get_name()
    except OSError:font='sans-serif'
    plt.rcParams.update({'font.family':font,'font.size':10,'axes.unicode_minus':False,'axes.titlelocation':'left',
        'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#75848b','legend.frameon':False,
        'axes.labelcolor':'#263740','xtick.color':'#35454d','ytick.color':'#35454d','axes.titlepad':8})
    FIG.mkdir(exist_ok=True)


def trace(arm,fork=False):
    stage='forks' if fork else 'runs'
    p=case_path(stage,'new',G,'adverse',arm,SEED)
    a=metrics.saved(p,['fine','t','projection','learnLog','forkTime'])
    a['ref'],a['gates']=metrics.road(f'r{G}_{2 if fork else 6}')
    fine=a['fine'];a['s'],a['e']=metrics.project(fine,np.interp(fine[:,0],a['t'],a['projection'][:,0]),a['ref'])
    return a


def curve(axis,x,y,arm,**kw):
    return axis.plot(x,y,color=COL[arm],ls=LS[arm],lw=1.45,label=LABEL[arm],**kw)[0]


def visual_key(fig,arms,with_ref=False):
    handles=[Line2D([],[],label=LABEL[a],color=COL[a],ls=LS[a],lw=2) for a in arms]
    if with_ref:handles.append(Line2D([],[],label='参考路径',**REFSTYLE))
    fig.legend(handles=handles,loc='outside upper center',ncol=len(handles))


def decorate(ax):
    ax.grid(True,c='#e0e5e7',lw=.55);ax.set_axisbelow(True)


def band(ax):
    ax.axhspan(-5,5,color='#c8e9d6',alpha=.65,lw=0,zorder=0)
    ax.axhline(0,color='#93a9a0',lw=.6,zorder=0)


def save(fig,name):
    fig.savefig(FIG/(name+'.png'),dpi=160);plt.close(fig)


def trajectories():
    data={a:trace(a) for a in ARMS};example=data['model'];ref=example['ref'];gates=example['gates']
    fig,(ax,err)=plt.subplots(2,1,figsize=(11,6.9),height_ratios=[1,1.05],layout='constrained')
    ax.plot(ref[:,1],ref[:,2],**REFSTYLE)
    for arm,d in data.items():
        curve(ax,d['fine'][::6,1],d['fine'][::6,2],arm);curve(err,d['s'][::4],d['e'][::4],arm)
    ax.scatter(ref[[0,-1],1],ref[[0,-1],2],s=14,c='#34424b',zorder=5)
    for i,label in [(0,'起点'),(-1,'终点')]:ax.annotate(label,(ref[i,1],ref[i,2]),xytext=(4,5),textcoords='offset points',fontsize=8)
    ax.set(aspect='equal',xlabel='X（m）',ylabel='Y（m）',title='留出路线 1 · 连续六次掉头的割台轨迹')
    band(err)
    for j,g in enumerate(gates,1):
        err.axvspan(g[1],g[2],color='#dfe6ef',alpha=.55,lw=0,zorder=0)
        err.text((g[1]+g[2])/2,.95,str(j),ha='center',va='top',transform=err.get_xaxis_transform(),fontsize=8)
    err.set(xlabel='沿参考路径的里程（m）',ylabel='割台横向误差（cm）',title='同一次驾驶的有符号横偏 · 蓝带为各段长圆弧，绿带为 ±5 cm')
    for a in [ax,err]:decorate(a)
    visual_key(fig,ARMS,True);save(fig,'六弯实际轨迹与横偏')

    fig,axs=plt.subplots(2,2,figsize=(11,6.6),width_ratios=[.92,1.3],layout='constrained')
    for i,(xy,ey) in enumerate(axs):
        g=gates[i];lo,hi=g[0]-2,g[3]+12;mask=(ref[:,0]>=lo)&(ref[:,0]<=hi)
        xy.plot(ref[mask,1],ref[mask,2],**REFSTYLE);band(ey)
        for arm,d in data.items():
            use=(d['s']>=lo)&(d['s']<=hi)
            curve(xy,d['fine'][use,1],d['fine'][use,2],arm);curve(ey,d['s'][use]-g[0],d['e'][use],arm)
        ey.axvspan(g[1]-g[0],g[2]-g[0],color='#dfe6ef',alpha=.55,lw=0,zorder=0)
        ey.axvline(g[3]-g[0],c='#728187',lw=.8,ls=':')
        xy.set(aspect='equal',xlabel='X（m）',ylabel='Y（m）',title=f'第 {i+1} 次掉头 · 割台实际轨迹')
        ey.set(xlabel='相对掉头入口的里程（m）',ylabel='有符号横偏（cm）',title='长弧与出弯后的误差 · 竖线为完整掉头出口')
        decorate(xy);decorate(ey)
    visual_key(fig,ARMS,True);save(fig,'两次掉头的局部轨迹和横偏')


def fork_trajectory():
    arms=['zero','entry','exit'];data={a:trace(a,True) for a in arms};base=data['zero']
    ref=base['ref'];g=base['gates'][1];lo=g[0]-2;hi=g[3]+12
    fig=plt.figure(figsize=(10.8,6.4),layout='constrained');gs=fig.add_gridspec(2,2,width_ratios=[1,1.25])
    xy=fig.add_subplot(gs[:,0]);arc=fig.add_subplot(gs[0,1]);recovery=fig.add_subplot(gs[1,1])
    mask=(ref[:,0]>=lo)&(ref[:,0]<=hi);xy.plot(ref[mask,1],ref[mask,2],**REFSTYLE)
    for a,d in data.items():
        sel=(d['s']>=lo)&(d['s']<=hi)
        curve(xy,d['fine'][sel,1],d['fine'][sel,2],a);curve(arc,d['s'][sel]-g[0],d['e'][sel],a)
        t=d['fine'][:,0];t0=metrics.crossed(t,d['s'],g[3])
        if t0 is not None:
            times=np.linspace(t0,t0+6,601);curve(recovery,times-t0,np.interp(times,t,d['e']),a)
    xy.set(aspect='equal',xlabel='X（m）',ylabel='Y（m）',title='同一首弯出口状态 · 第二弯轨迹')
    arc.axvspan(g[1]-g[0],g[2]-g[0],color='#dfe6ef',alpha=.6,lw=0,zorder=0)
    arc.axvline(g[3]-g[0],ls=':',c='#728187');band(arc);band(recovery)
    arc.set(xlabel='距第二弯入口的里程（m）',ylabel='有符号横偏（cm）',title='第二弯长圆弧与完整掉头出口')
    recovery.set(xlabel='距完整掉头出口的时间（s）',ylabel='有符号横偏（cm）',title='出弯后 6 秒 · 绿色误差带为 ±5 cm')
    for a in [xy,arc,recovery]:decorate(a)
    visual_key(fig,arms,True);save(fig,'同状态第二弯的实际轨迹与回带')


def budget_curve():
    with (OUT/'scores/冻结策略学习曲线.csv').open(encoding='utf-8-sig') as f:rr=list(csv.DictReader(f))
    long=OUT/'endurance/加时学习曲线.csv'
    panels=[(rr,'短时学习','本车累计学习时间（s）',1,[0,20,60,120,240])]
    if long.exists():
        with long.open(encoding='utf-8-sig') as f:extra=list(csv.DictReader(f))
        panels.append(([r for r in rr if int(r['budget_s'])==240]+extra,'持续学习','本车累计学习时间（min）',60,[4,6,12,18]))
    fig,axs=plt.subplots(len(panels),3,figsize=(12,3.35*len(panels)+.35),layout='constrained',squeeze=False,sharey='col')
    markers=['o','s','^','D']
    for axes,(data,stage,xlabel,unit,ticks) in zip(axs,panels):
        for arm,marker in zip(ARMS,markers):
            group=[r for r in data if r['arm']==arm]
            for ax,key in zip(axes,['complete','accepted','retained']):
                curve(ax,[int(r['budget_s'])/unit for r in group],[int(r[key]) for r in group],arm,
                      marker=marker,markerfacecolor='none',markersize=5)
        for ax,title,ylim in zip(axes,['完程数（共 12 趟）','全部达标数（共 12 趟）','持续回带数（共 72 个）'],[12,12,72]):
            ax.set(title=stage+' · '+title,ylim=(-.04*ylim,1.07*ylim),xlabel=xlabel,ylabel='次数')
            ax.set_xticks(ticks);ax.yaxis.set_major_locator(MaxNLocator(nbins=5,integer=True));decorate(ax)
        axes[1].axhline(9,c='#86969c',ls=':',lw=1)
    visual_key(fig,ARMS);save(fig,'固定交互预算的闭环学习曲线')


def value_curve():
    a=trace('critic');t=a['t'];d=a['learnLog'];reward=d[:,0]
    returns=np.zeros_like(t)
    for i in range(len(t)-2,-1,-1):returns[i]=reward[i+1]+.985*returns[i+1]
    loss=.5*d[:,2]**2;window=25;valid=np.isfinite(loss)
    smooth=np.convolve(np.where(valid,loss,0),np.ones(window),'full')[:len(t)]
    count=np.convolve(valid.astype(float),np.ones(window),'full')[:len(t)]
    smooth=np.divide(smooth,count,out=np.full_like(t,np.nan),where=count>=window)
    fig,(v,l)=plt.subplots(2,1,figsize=(10.8,5.4),layout='constrained',sharex=True)
    v.plot(t,returns,c='#b36125',ls='--',lw=1.25,label='事后算出的实得折扣回报')
    v.plot(t,d[:,1],c='#146e99',lw=1.4,label='当时在线估计的价值')
    l.plot(t,smooth,c='#146e99',lw=1.3)
    for g in a['gates']:
        t0=metrics.crossed(a['fine'][:,0],a['s'],g[1]);t1=metrics.crossed(a['fine'][:,0],a['s'],g[2])
        if t0 is not None and t1 is not None:
            for ax in (v,l):ax.axvspan(t0,t1,color='#dfe6ef',alpha=.55,lw=0,zorder=0)
    v.set(title='留出路线 1 · 只加 Critic 时的价值估计与实得回报',ylabel='折扣回报（奖励单位）');v.legend(loc='best',ncol=2)
    l.set(title='更新前的 12 步 TD 损失 · 最近 25 拍均值，蓝带为六段长圆弧',xlabel='模拟作业时间（s）',ylabel='TD 损失（对称对数刻度）')
    l.set_yscale('symlog',linthresh=.1)
    for ax in (v,l):decorate(ax)
    save(fig,'作业内的价值估计与TD损失')
    metrics.csvwrite(OUT/'scores/示例价值与损失.csv',[dict(seconds=float(t[i]),reward=reward[i] if i else None,
        estimated_value=d[i,1],realized_discounted_return=returns[i],td_cost_residual=d[i,2] if np.isfinite(d[i,2]) else None,
        rolling_td_loss=smooth[i] if np.isfinite(smooth[i]) else None) for i in range(len(t))])


if __name__=='__main__':
    style();trajectories();fork_trajectory();budget_curve();value_curve()
