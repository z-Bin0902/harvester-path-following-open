"""Publication-scale figures from verified counts and measured header trajectories."""
import csv
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

OUT=Path(__file__).resolve().parents[2]/'results/continual_omega_20261208'
FIG=OUT/'figures'
NAMES={'previous':'原二次价值策略','bounded':'限幅下规划','forecast':'限幅规划＋在线车速预测','boot':'车速预测＋缩短起步探索'}
COLORS={'previous':'#975870','bounded':'#b67936','forecast':'#23659c','boot':'#00836f','none':'#707774'}


def read(path):
    with path.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))


def style():
    name='/System/Library/Fonts/Supplemental/Arial Unicode.ttf'
    font_manager.fontManager.addfont(name)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=name).get_name(),'axes.unicode_minus':False,
          'axes.spines.top':False,'axes.spines.right':False,'axes.titlelocation':'left','font.size':10})
    FIG.mkdir(exist_ok=True)


def charts():
    style(); summary=read(OUT/'scores/里程与达标.csv'); rows=read(OUT/'scores/逐场成绩.csv')
    methods=[m for m in NAMES if any(r['algorithm']==m for r in rows)]
    # Show the short-excitation variant selected on the two development roads.
    best=methods[-1]
    fig,(va,hold)=plt.subplots(1,2,figsize=(12,4.55),layout='constrained')
    for method in methods:
        select=[r for r in summary if r['algorithm']==method and r['stage'] in ('validation','refinement_validation')]
        select.sort(key=lambda r:float(r['min_start_steps']))
        lo=np.array([float(r['min_start_steps'])*.2 for r in select]);hi=np.array([float(r['max_start_steps'])*.2 for r in select])
        x=(lo+hi)/2;y=[int(r['accepted']) for r in select]
        va.errorbar(x,y,xerr=(hi-lo)/2,marker='o',markersize=4,c=COLORS[method],label=NAMES[method],lw=1.4)
    va.set(xscale='log',xlabel='累计学习驾驶时间（秒，对数轴）',ylabel='整趟达标次数 / 6',ylim=(-.2,6.4),yticks=[0,2,4,6],
           title='冻结检查点后，在验证路线复测')
    va.legend(fontsize=8,frameon=False,loc='best');va.grid(alpha=.16)
    cold={r['label']:r for r in summary if r['algorithm']==best and r['stage']=='cold'}
    budgets=OUT/'early_probe/short_budgets/6秒10秒20秒.csv'
    short_ten=(next(r for r in read(budgets) if r['block']=='first' and r['seconds']=='10') if budgets.exists() else None)
    order=[l for l in ('s00','s02','s04','s06','s10','s20','s60','online') if l in cold or (l=='s10' and short_ten)]
    x=np.arange(len(order))
    for m in methods:
        counts={r['label']:int(r['accepted']) for r in summary if r['stage']=='cold' and r['algorithm']==m}
        if m=='boot' and short_ten:counts['s10']=int(short_ten['accepted'])
        use=[i for i,l in enumerate(order) if l in counts]
        hold.plot(x[use],[counts[order[i]] for i in use],marker='o',ms=4,c=COLORS[m],label=NAMES[m],lw=1.4)
    hold.set(xticks=x,xticklabels=[(str(int(l[1:])) if l!='online' else '全程') for l in order],xlabel='在本条新路上允许学习的秒数',ylabel='整趟达标次数 / 12',
             yticks=[0,3,6,9,12],ylim=(-.3,12.6),title='第一批四条新路线 · 每趟重新随机起步')
    hold.set_axisbelow(True);hold.grid(axis='y',alpha=.16)
    fig.savefig(FIG/'实际驾驶时间与学习成绩.png',dpi=185);plt.close(fig)

    p=json.loads((OUT/'protocol.json').read_text());case=p['holdout'][0]['id'];seed=str(p['seeds'][0])
    def folder(m,label):
        return OUT/next(r['source'] for r in rows if r['algorithm']==m and r['stage']=='cold' and
                        r['label']==label and r['case']==case and r['seed']==seed)
    chosen=[('previous','online','原二次价值策略全程学习',COLORS['previous'],':'),
            (best,'s20','短探索，学 20 秒后冻结','#ce8234','--'),(best,'online','短探索，全程在线更新',COLORS[best],'-')]
    trajectories={};ref=None
    for m,l,*_ in chosen:
        f=folder(m,l); v=np.genfromtxt(f/'trajectory.csv',delimiter=',',names=True)
        trajectories[m,l]=v
        if ref is None or v['station_m'].max()>ref['station_m'].max():ref=v
    seg=np.loadtxt(folder(best,'online')/'segments.csv',delimiter=',')
    fig=plt.figure(figsize=(12,9),layout='constrained')
    grid=fig.add_gridspec(3,2,height_ratios=[1.02,1,1],width_ratios=[1,1.55])
    full=fig.add_subplot(grid[0,:]);full.plot(ref['ref_x_m'],ref['ref_y_m'],ls='--',lw=1.3,c='#172a36',label='参考路径',zorder=7)
    for m,l,label,c,ls in chosen:
        a=trajectories[m,l];full.plot(a['x_m'],a['y_m'],ls=ls,c=c,lw=1.6,label=label)
    f0=folder(best,'s00');frozen=np.genfromtxt(f0/'trajectory.csv',delimiter=',',names=True)
    full.plot(frozen['x_m'],frozen['y_m'],c='#888980',lw=1.15,label='随机策略全程冻结')
    full.plot(frozen['x_m'][-1],frozen['y_m'][-1],marker='x',c='#565b55')
    full.set_aspect('equal',adjustable='datalim');full.set(xlabel='X（m）',ylabel='Y（m）',title='连续双 Ω · 仿真割台实际轨迹与参考路径')
    full.legend(ncol=5,loc='upper center',bbox_to_anchor=(.5,1.22),frameon=False,fontsize=8.5);full.grid(alpha=.15)
    for j in range(2):
        xy=fig.add_subplot(grid[1+j,0]);err=fig.add_subplot(grid[1+j,1])
        start,ain,aout,end=seg[8*j+np.array([1,4,5,8]),0]
        mask=(ref['station_m']>=start-2)&(ref['station_m']<=end+10)
        xy.plot(ref['ref_x_m'][mask],ref['ref_y_m'][mask],ls='--',c='#172a36',zorder=8,lw=1.3)
        err.axhspan(-5,5,color='#dcf0e5',label='±5 cm');err.axvspan(ain-start,aout-start,color='#e9eaf6',label='中间长圆弧')
        err.axvline(end-start,c='#4b535d',ls=':',lw=1,label='完整掉头出口')
        for m,l,_,c,ls in chosen:
            a=trajectories[m,l];mask=(a['station_m']>=start-2)&(a['station_m']<=end+10)
            xy.plot(a['x_m'][mask],a['y_m'][mask],c=c,ls=ls,lw=1.5)
            err.plot(a['station_m'][mask]-start,a['ey_cm'][mask],c=c,ls=ls,lw=1.55)
        xy.set_aspect('equal',adjustable='datalim');xy.set(xlabel='X（m）',ylabel='Y（m）',title=f'第 {j+1} 次掉头')
        err.set(xlabel='距本次完整掉头入口的参考里程（m）',ylabel='横向误差（cm）',title=f'第 {j+1} 次掉头 · 左偏为正')
        if j==0:err.legend(ncol=3,fontsize=8,frameon=False,loc='best')
        xy.grid(alpha=.14);err.grid(alpha=.14)
    fig.savefig(FIG/'双Ω割台轨迹与逐弯横向误差.png',dpi=185);plt.close(fig)


def difficult(short_probe=False):
    style()
    if short_probe:
        cases=[r for r in read(OUT/'scores/逐场成绩.csv') if r['algorithm']=='boot' and r['stage'] in ('cold','replica_cold') and r['label']=='s20']
    else:
        cases=[r for r in read(OUT/'replication/scores/逐场.csv') if r['rule']=='cold20']
    by={key:[r for r in cases if r['case']==key] for key in sorted({v['case'] for v in cases})}
    case=min(by,key=lambda k:(sum(v['accepted']=='True' for v in by[k]),k))
    selected=sorted(by[case],key=lambda v:float(v['rms_cm']))
    fig,axes=plt.subplots(3,1,figsize=(10.8,7.1),layout='constrained',gridspec_kw={'height_ratios':[1,.78,.78]})
    a=axes[0];colors=['#158269','#ae6d29','#874c73'];styles=['-','--',':']
    folder=OUT/selected[0]['source'];ref=np.genfromtxt(folder/'trajectory.csv',delimiter=',',names=True)
    segments=np.loadtxt(folder/'segments.csv',delimiter=',')
    a.plot(ref['ref_x_m'],ref['ref_y_m'],color='#20333b',ls='--',lw=1.25,label='参考路径',zorder=7)
    for r,col,ls in zip(selected,colors,styles):
        path=OUT/r['source'];tr=np.genfromtxt(path/'trajectory.csv',delimiter=',',names=True)
        a.plot(tr['x_m'],tr['y_m'],c=col,ls=ls,lw=1.6,label='种子 '+r['seed']+'，'+('达标' if r['accepted']=='True' else '未达标'))
        axes[1].plot(tr['station_m'],tr['ey_cm'],c=col,ls=ls,lw=1.3)
        for j in range(2):
            local=(tr['station_m']>=segments[j*8+4,0])&(tr['station_m']<segments[j*8+5,0])
            if not local.any():continue
            # Separate the two physical arcs on a shared station axis; no line bridges the gap.
            axes[2].plot(tr['station_m'][local],tr['ey_cm'][local],c=col,ls=ls,lw=1.6)
    a.set_aspect('equal',adjustable='datalim');a.set(xlabel='X（m）',ylabel='Y（m）',
          title=('短探索 · 两批中有未达标种子的路线' if short_probe else '标准探索 · 第二批达标种子最少的路线')+' · 从随机起步学 20 秒')
    a.legend(ncol=4,fontsize=8.8,frameon=False,loc='upper center',bbox_to_anchor=(.5,1.25))
    for ax in axes[1:]:
        ax.axhspan(-5,5,color='#dceee3',zorder=0)
        for j in range(2):ax.axvspan(segments[j*8+4,0],segments[j*8+5,0],color='#e9eaf6',zorder=0)
        ax.set(xlabel='参考路径里程（m）',ylabel='有符号横偏（cm）')
    axes[1].set_title('全程横偏 · 绿色为 ±5 cm，淡蓝色为两个中间长圆弧')
    axes[2].set_title('只显示两段中间长圆弧内的实际横偏')
    for ax in axes:ax.grid(alpha=.16)
    name='短探索未达标路线的实际横偏.png' if short_probe else '独立复验困难路线的实际横偏.png'
    fig.savefig(FIG/name,dpi=175);plt.close(fig)


def loss_and_value():
    import h5py
    style()
    protocol=json.loads((OUT/'protocol.json').read_text())
    case=protocol['holdout'][0]['id']; seed=str(protocol['seeds'][0])
    fig,axes=plt.subplots(2,1,sharex=True,figsize=(10.2,6.25),layout='constrained')
    for method,parent in [('forecast','forecast'),('boot','early_probe')]:
        path=OUT/parent/'runs'/'cold'/method/'online'/case/seed
        with h5py.File(path/'run.mat') as data:
            ticks=data['ticks'][:].T
            predictions=data['futureSpeed'][:].T[:,0]
            value=-data['diagnostics'][:].T[:,1]
        # futureSpeed records the mean of the present and next predicted speed.
        # The following measured speed only enters the score after that action.
        speed=ticks[:,12]; actual=speed[1:]; predicted=2*predictions[:-1]-speed[:-1]
        valid=np.isfinite(predicted) & (ticks[:-1,13]>0) & (ticks[1:,13]>0)
        t=ticks[1:,0]; loss=(actual-predicted)**2
        win=10; adequate=np.convolve(valid.astype(int),np.ones(win,dtype=int),mode='valid')==win
        moving=np.convolve(np.where(valid,loss,0.),np.ones(win)/win,mode='valid')
        moving[~adequate]=np.nan
        use=np.isfinite(value)
        axes[0].plot(t[win-1:],moving,color=COLORS[method],lw=1.25,label=NAMES[method])
        axes[1].plot(ticks[use,0],value[use],color=COLORS[method],lw=1.3)
        dest=FIG.parent/'scores'/('逐拍速度预测误差与价值_'+method+'.csv')
        dest.parent.mkdir(exist_ok=True)
        with dest.open('w',encoding='utf-8-sig',newline='') as stream:
            writer=csv.writer(stream);writer.writerow(['decision_time_s','next_measurement_s','next_predicted_speed_m_s','next_actual_speed_m_s','squared_error_m2_s2','estimated_value_negative_planning_cost'])
            for i in np.flatnonzero(valid):writer.writerow([ticks[i,0],t[i],predicted[i],actual[i],loss[i],value[i]])
    axes[0].set(title='车速模型的一步预测损失 · 此后 0.2 秒取得的车速用于评分',ylabel='近 10 拍平均平方误差\n（m²/s²）')
    axes[1].set(title='当前状态的价值估计 · 实际选中转向序列的负预测代价',xlabel='从随机起步算起的模拟驾驶时间（s）',ylabel='价值估计')
    axes[0].legend(frameon=False,ncol=2)
    for ax in axes:ax.grid(alpha=.17)
    fig.savefig(FIG/'在线模型的实测预测损失与价值.png',dpi=180);plt.close(fig)


if __name__=='__main__':
    import sys
    if sys.argv[1:]==['difficult']:difficult()
    elif sys.argv[1:]==['short_failure']:difficult(short_probe=True)
    elif sys.argv[1:]==['loss']:loss_and_value()
    else:charts()
