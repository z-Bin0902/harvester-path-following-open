"""Scientific figures for cold-start time budgets and one prospectively fixed example."""
import csv
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from study_fast import OUT, pool


def rows(path):
    with path.open(encoding='utf-8-sig') as f: return list(csv.DictReader(f))


def style():
    font='/System/Library/Fonts/Supplemental/Arial Unicode.ttf'
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(),
        'axes.spines.right':False,'axes.spines.top':False,'axes.unicode_minus':False,
        'axes.titlelocation':'left','axes.titleweight':'bold','font.size':10,'savefig.facecolor':'white'})


def draw(out):
    style(); pool.OUT=out
    study=pool.read(out/'protocol.json'); select=pool.read(out/'selection.json')
    figdir=out/'figures'; figdir.mkdir(exist_ok=True)
    labels={'none':'始终冻结','s02':'学 2 秒','s06':'学 6 秒','s20':'学 20 秒','turn_in':'学至首弯入口',
            'turn_out':'学至首弯出口后 6 秒','online':'全程在线'}
    rules=list(study['budgets'])
    summary={r['rule']:r for r in rows(out/'scores/budgets.csv')}
    fig,ax=plt.subplots(figsize=(10.7,4.45),layout='constrained')
    y=np.arange(7); h=.24
    for col,label,color,den,off in [('complete','路线完程','#2c687a',12,-h),('accepted','整趟达标','#28916f',12,0),
                                      ('retained','出口持续回带','#d07837',24,h)]:
        vals=[int(summary[r][col]) for r in rules]
        ax.barh(y+off,np.array(vals)/den,height=h*.87,color=color,label=label)
        for yi,num in zip(y+off,vals): ax.text(num/den+.012,yi,f'{num}/{den}',va='center',fontsize=8)
    ax.set(yticks=y,yticklabels=[labels[r] for r in rules],xlim=(0,1.15),
           xticks=[0,.25,.5,.75,1],xticklabels=['0%','25%','50%','75%','100%'])
    ax.invert_yaxis(); ax.set_axisbelow(True); ax.grid(axis='x',alpha=.17)
    ax.legend(ncol=3,frameon=False,loc='lower center',bbox_to_anchor=(.5,1.01))
    fig.savefig(figdir/'作业学习时间与达标率.png',dpi=175); plt.close(fig)

    scene=study['scenes'][0]; seed=study['seeds'][0]
    base=out/'runs/formal'/scene['id']/str(seed)
    colors={'none':'#707776','s06':'#b86b2f','turn_in':'#9873aa','turn_out':'#137aaf','online':'#117b55'}
    series={r:np.genfromtxt(base/r/'trajectory.csv',delimiter=',',names=True) for r in colors}
    # The longest actually observed station span supplies the reference for the common display.
    ref=max(series.values(),key=lambda s:max(s['station_m']))
    fig,ax=plt.subplots(figsize=(11.3,4.3),layout='constrained')
    ax.plot(ref['ref_x_m'],ref['ref_y_m'],color='#1d2933',ls='--',lw=1.5,label='参考路径',zorder=8)
    for r in ('none','s06','online'):
        a=series[r]; ax.plot(a['x_m'],a['y_m'],lw=1.4,color=colors[r],label=labels[r])
        if len(a)<.5*len(ref): ax.scatter(a['x_m'][-1],a['y_m'][-1],c=colors[r],marker='x',s=48)
    ax.set_aspect('equal',adjustable='datalim'); ax.grid(alpha=.16)
    ax.set(xlabel='X（m）',ylabel='Y（m）',title='割台实际轨迹 · 同起点、同随机种子与扰动')
    ax.legend(frameon=False,ncol=4,loc='lower center',bbox_to_anchor=(.5,1.03))
    fig.savefig(figdir/'割台全程实际轨迹.png',dpi=180);plt.close(fig)

    seg=np.loadtxt(base/'online/segments.csv',delimiter=',')
    fig,axes=plt.subplots(2,2,figsize=(11.5,6.1),gridspec_kw={'width_ratios':[1,1.6]},layout='constrained')
    for j,(xy,err) in enumerate(axes):
        begin,arc_in,arc_out,end=seg[8*j+np.array([1,4,5,8]),0]
        mask=(ref['station_m']>=begin-2)&(ref['station_m']<=end+10)
        xy.plot(ref['ref_x_m'][mask],ref['ref_y_m'][mask],color='#172837',ls='--',lw=1.45,label='参考路径',zorder=8)
        err.axhspan(-5,5,color='#dbece4',label='±5 cm'); err.axvspan(arc_in-begin,arc_out-begin,color='#e9edf8',alpha=.65,label='中间长圆弧')
        err.axvline(end-begin,color='#555',ls=':',lw=1)
        for r in ('turn_in','turn_out','online'):
            a=series[r]; mask=(a['station_m']>=begin-2)&(a['station_m']<=end+10)
            style_line={'turn_in':':','turn_out':'--','online':'-'}[r]
            xy.plot(a['x_m'][mask],a['y_m'][mask],ls=style_line,c=colors[r],lw=1.5,label=labels[r])
            err.plot(a['station_m'][mask]-begin,a['ey_cm'][mask],ls=style_line,c=colors[r],lw=1.6)
        xy.set_aspect('equal',adjustable='datalim'); xy.set(xlabel='X（m）',ylabel='Y（m）',title=f'第{j+1}次掉头 · 割台轨迹')
        err.set(xlabel='相对完整掉头入口的参考里程（m）',ylabel='有符号横偏（cm）',title=f'第{j+1}次掉头 · 竖虚线为完整掉头出口')
        for a in (xy,err): a.grid(alpha=.15)
    axes[0,0].legend(loc='best',fontsize=8,framealpha=.92);axes[0,1].legend(loc='best',fontsize=8)
    fig.savefig(figdir/'两个掉头的实际轨迹与有符号误差.png',dpi=185);plt.close(fig)

    ticks=np.loadtxt(base/'online/ticks.csv',delimiter=','); q=study['learner']
    du=ticks[:,8]-ticks[:,5]; value=ticks[:,11]
    loss=q['qy']*ticks[:-1,2]**2+q['qh']*ticks[:-1,3]**2+select['selected_ru']*du[:-1]**2
    loss+=select.get('selected_course_weight',0)*(np.diff(ticks[:,2])/.2)**2
    n=q['horizon']; gamma=q['gamma']
    if len(loss)>=n:
        actual=-np.lib.stride_tricks.sliding_window_view(loss,n)@(gamma**np.arange(n))
        fig,(a,b)=plt.subplots(2,1,figsize=(10.2,5.1),sharex=True,layout='constrained')
        a.plot(ticks[:,0],value,lw=1.5,c='#246591',label='在线模型对当前状态的价值估计')
        a.plot(ticks[:len(actual),0],actual,lw=1.25,c='#be6c32',label=f'随后 {n} 拍实际折扣回报')
        a.legend(ncol=2,frameon=False); a.set(ylabel='负折扣跟踪代价',title='当前驾驶状态的价值与随后实绩')
        b.plot(ticks[:-1,0],loss,c='#27705c',lw=1.25,label='本拍实时代价')
        b.set(xlabel='连续作业时间（s）',ylabel='单拍代价',ylim=(0,None),title='在线二次控制代价')
        for a in (a,b): a.grid(alpha=.16)
        fig.savefig(figdir/'价值与实际折扣回报.png',dpi=175);plt.close(fig)


def draw_fork(out):
    style(); study=pool.read(out/'protocol.json')
    case=study['scenes'][0]['id']; seed=study['seeds'][0]; base=out/'runs'/case/str(seed)
    series={k:np.genfromtxt(base/k/'trajectory.csv',delimiter=',',names=True) for k in ('adopt','retain')}
    shadow=np.loadtxt(base/'adopt/shadow.csv',delimiter=',')
    fork=shadow[np.flatnonzero(shadow[:,5]>.5)[0],0]
    tick=np.loadtxt(base/'adopt/ticks.csv',delimiter=',')
    fs=np.interp(fork,tick[:,0],tick[:,1]); seg=np.loadtxt(base/'adopt/segments.csv',delimiter=',')
    fig,(ax,err)=plt.subplots(1,2,figsize=(11.2,3.8),gridspec_kw={'width_ratios':[1,1.6]},layout='constrained')
    ref=series['retain']; mask=(ref['station_m']>=seg[9,0]-1)&(ref['station_m']<=seg[16,0]+12)
    ax.plot(ref['ref_x_m'][mask],ref['ref_y_m'][mask],ls='--',c='#172837',lw=1.25,label='参考路径',zorder=5)
    err.axhspan(-5,5,color='#dceee4');err.axvspan(seg[12,0]-fs,seg[13,0]-fs,color='#e8edf8')
    for label,style_line,color,title in [('retain',':','#99632d','沿用首弯入弯前策略'),('adopt','-','#1c7184','启用首弯学到的策略')]:
        a=series[label]; m=(a['station_m']>=seg[9,0]-1)&(a['station_m']<=seg[16,0]+12)
        ax.plot(a['x_m'][m],a['y_m'][m],ls=style_line,c=color,lw=1.65,label=title)
        mask=(a['station_m']>=fs-3)&(a['station_m']<=seg[16,0]+12)
        err.plot(a['station_m'][mask]-fs,a['ey_cm'][mask],ls=style_line,c=color,lw=1.7)
    err.axvline(0,c='#555',ls=':');err.axvline(seg[16,0]-fs,c='#555',ls=':')
    err.set(xlabel='从同一分支点起算的参考里程（m）',ylabel='横向误差（cm）',
            title='分支点至第二弯出弯后 · 蓝色为长圆弧，绿色为 ±5 cm')
    ax.set_aspect('equal',adjustable='datalim');ax.set(xlabel='X（m）',ylabel='Y（m）',title='第二次掉头的割台轨迹')
    ax.legend(fontsize=8,framealpha=.9)
    for panel in (ax,err): panel.grid(alpha=.15)
    figdir=out/'figures';figdir.mkdir(exist_ok=True)
    fig.savefig(figdir/'相同首弯出口状态的第二弯.png',dpi=180);plt.close(fig)


if __name__=='__main__':
    if sys.argv[1:]==['paired']: draw_fork(OUT/'course/paired')
    else: draw(OUT/'course' if sys.argv[1:]==['course'] else OUT)
