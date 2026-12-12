"""Static, equal-aspect XY and the two actual branches of selected V2 forks."""
import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator, FuncFormatter
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib import font_manager as fm

DARK, LIGHT, GRID = '#152e42', '#466277', '#dde6ec'
NOW, HOLD, FILL, GOOD, BAD = '#0b6893', '#bc5118', '#f9edda', '#00796e', '#b53e38'
def config():
    names = set(f.name for f in fm.fontManager.ttflist)
    font = next((n for n in ['Hiragino Sans GB','PingFang SC','Noto Sans CJK SC','Microsoft YaHei','Source Han Sans SC','SimHei','WenQuanYi Zen Hei','Heiti SC'] if n in names),None)
    if not font:
        raise RuntimeError('Install a CJK font (e.g. Noto Sans CJK SC) or use --no-plots.')
    mpl.rcParams.update({'font.family':['DejaVu Sans',font], 'font.size':11,
        'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,
        'axes.edgecolor':'#b9cbd7','axes.labelcolor':LIGHT,'xtick.color':LIGHT,
        'ytick.color':LIGHT,'text.color':DARK,'axes.titlecolor':DARK,
        'xtick.major.size':0,'ytick.major.size':0,'axes.axisbelow':True,
        'grid.linewidth':.65,'grid.color':GRID,'legend.frameon':False,
        'figure.facecolor':'white','axes.facecolor':'white'})
def put(fig,x,y,s,fs=11,weight='normal',color=DARK,**kw):
    return fig.text(x,y,s,fontsize=fs,weight=weight,va='center',color=color,**kw)
def fmt(x,d=2):
    return f'{x:+.{d}f}'.replace('-','−')
def pair(path,events,curves,traces,ids,title,sub,foot):
    fig = plt.figure(figsize=(15.5,8.85))
    put(fig,.04,.947,title,21,'bold')
    put(fig,.04,.895,sub,12,color=LIGHT)
    parts = [Line2D([],[],c=NOW,lw=2.7,label='立即降权'),Line2D([],[],c=HOLD,lw=2.6,ls=(0,(4,2)),label='暂缓 1 s'),
        Line2D([],[],marker='D',markerfacecolor='white',markeredgecolor=DARK,markeredgewidth=1.5,lw=0,label='当拍测量横偏'),
        Patch(facecolor=FILL,label='暂缓约束期')]
    fig.legend(handles=parts,ncol=4,loc='center right',bbox_to_anchor=(.974,.888),columnspacing=1.25,handlelength=2.3,fontsize=10.5)
    pos = [(.064,.215),(.365,.267),(.702,.27)]
    for (x,width),s in zip(pos,['割台实际 XY  ·  等比例，m','实际带符号横偏  ·  cm','实际 RL 转向权  ·  %']):
        put(fig,x+width/2,.831,s,12,'bold',ha='center')
    for j,uid in enumerate(ids):
        ev=events[events.id==uid].iloc[0]
        z,g,r=traces[ev.route,ev.seed]
        i=ev.trace_row-1
        win=curves[curves.id==uid]
        y=.52-j*.387
        lab='立即有益' if ev.label<0 else '立即有害'
        clr=GOOD if ev.label<0 else BAD
        put(fig,.04,y+.242,f'{uid}   {lab}',12,'bold',clr)
        put(fig,.171,y+.242,f'路线 {ev.route}   /   种子 {ev.seed}   /   第 {ev.turn} 弯   /   {ev.t0_s:.1f} s',11)
        put(fig,.59,y+.242,f'RMS   {ev.now_cm:.2f}  vs  {ev.hold_cm:.2f} cm',11.5,'bold')
        put(fig,.853,y+.242,f'Δ  {fmt(ev.delta_cm)} cm',12,'bold',clr)
        axes=[fig.add_axes([x,y,w,.194]) for x,w in pos]
        ax=axes[0]
        s0,_,_,s1=g[ev.turn-1]
        mask=z.station.between(s0-.35,s1+.35)
        ref=(r[:,0]>=s0-.35)&(r[:,0]<=s1+.35)
        ax.plot(z.x[mask],z.y[mask],color='#7897a9',lw=2.6,zorder=2)
        ax.plot(r[ref,1],r[ref,2],ls=(0,(4,3)),lw=1.1,color=DARK,zorder=3)
        ax.plot(win.x_now_m,win.y_now_m,color=NOW,lw=3.5,zorder=4)
        ax.plot(win.x_now_m.iloc[0],win.y_now_m.iloc[0],'o',ms=7,color=NOW,mec='white',zorder=5)
        ax.set_aspect('equal','datalim')
        ax.xaxis.set_major_locator(MaxNLocator(nbins=5,integer=True))
        ax.yaxis.set_major_locator(MaxNLocator(nbins=4,integer=True))
        ax.set_xlabel('X (m)');ax.set_ylabel('Y (m)')
        for h in axes:
            h.tick_params(labelsize=10,pad=4)
            h.grid(True)
        for az in axes[1:]:
            az.set_xlim(-1,3.22)
            az.set_xticks([-1,0,1,2,3.2])
            az.set_xticklabels(['−1','0','1','2','3.2'])
            az.set_xlabel('相对触发时刻 (s)')
            az.axvspan(0,1,color=FILL,lw=0,zorder=-3)
            az.axvline(0,c=LIGHT,lw=1.0)
            az.axvline(1,c='#bc9664',lw=1.0)
        a=axes[1]
        a.axhline(0,color=LIGHT,lw=.9,alpha=.8)
        a.plot(z.t.iloc[i-5:i+1]-ev.t0_s,100*z.ey.iloc[i-5:i+1],c=LIGHT,lw=1.9)
        a.plot(win.dt_s,win.ey_now_cm,c=NOW,lw=2.3)
        a.plot(win.dt_s,win.ey_hold_cm,c=HOLD,lw=2.3,ls=(0,(4,2)))
        a.plot(0,ev.meas_ey_cm,'D',ms=5.7,mec=DARK,mew=1.4,mfc='white',zorder=5)
        a.margins(y=.14)
        a.yaxis.set_major_locator(MaxNLocator(nbins=5))
        aa=axes[2];aa.set_ylim(-3,104);aa.set_yticks([0,25,50,75,100])
        tt=np.arange(-5,1)*.2
        prev=z.alpha.values[i-5:i]*100
        aa.step(tt,np.r_[prev,prev[-1]],where='post',c=LIGHT,lw=1.9)
        for col,cl,ls,mk in [('alpha_now',NOW,'-','o'),('alpha_hold',HOLD,(0,(4,2)),'s')]:
            dat=win[col].to_numpy()*100
            aa.step(np.r_[0,win.dt_s],np.r_[prev[-1],dat],where='post',c=cl,lw=2.0,ls=ls)
            aa.plot([0,3.2],dat[[0,-1]],marker=mk,ls='none',c=cl,mec='white',ms=5.5,zorder=4,clip_on=False)
    put(fig,.04,.03,foot,10.7,color=LIGHT)
    fig.savefig(path,dpi=165)
    plt.close(fig)

def repeat(path,strata,cv):
    fig=plt.figure(figsize=(14.5,7.7))
    put(fig,.042,.939,'风险标记在四条路线都出现，换种子后收益差异很大',20,'bold')
    put(fig,.042,.875,'左图看立即降权有害的比例。右图把同一趟的所有事件都计入，正数表示按标记暂缓后，事件平均 RMS 降低。',11.7,color=LIGHT)
    sub=strata[strata.dimension.isin(['route','seed'])]
    put(fig,.044,.792,'有害次数 / 本组事件数',13,'bold')
    put(fig,.553,.792,'按路线和种子分开的局部收益  ·  cm',13,'bold')
    ax=fig.add_axes([.132,.236,.342,.445])
    y=np.array([7,6,5,4,2.65,1.65,.65])
    names=[]
    for yi,v in zip(y,sub.itertuples()):
        name='路线 '+str(v.route) if v.dimension=='route' else '种子 '+str(v.seed)
        names.append(name)
        n1,n2=v.flags,v.n-v.flags
        f1,f2=v.hit_harm,v.harm-v.hit_harm
        a,b=100*f1/n1,100*f2/n2
        ax.plot([a,b],[yi,yi],lw=1.8,c='#c5d4da')
        ax.plot(a,yi,'o',ms=8,c=BAD)
        ax.plot(b,yi,'s',ms=6,c=NOW)
        ax.text(a+2.5,yi,f'{f1}/{n1}',va='center',ha='left',color=BAD,fontsize=10.5)
        ax.text(b-2.3,yi,f'{f2}/{n2}',va='center',ha='right',color=NOW,fontsize=10.5)
    ax.set_yticks(y,labels=names)
    ax.set_xlim(-2,73)
    ax.set_xticks([0,20,40,60],labels=['0%','20%','40%','60%'])
    ax.set_ylim(0,7.7)
    ax.grid(axis='x');ax.tick_params(axis='y',pad=12)
    ax.spines['left'].set_visible(False)
    ax.legend(handles=[Line2D([],[],ls='',marker='o',c=BAD,label='标记暂缓'),Line2D([],[],ls='',marker='s',c=NOW,label='未标记')],ncol=2,loc='upper left',bbox_to_anchor=(-.08,1.19),handletextpad=.3)
    mat=strata[strata.dimension=='route+seed']
    ax=fig.add_axes([.626,.263,.334,.417])
    ax.set_xlim(0,3);ax.set_ylim(4,0)
    seeds=sorted(mat.seed.unique());roads=sorted(mat.route.unique())
    for row in mat.itertuples():
        a=seeds.index(row.seed);b=roads.index(row.route)
        color=GOOD if row.gain_cm>0 else BAD
        ax.add_patch(plt.Rectangle((a+.02,b+.025),.96,.95,facecolor=color,alpha=.055+.31*abs(row.gain_cm)/.40,edgecolor='none'))
        ax.text(a+.5,b+.39,fmt(row.gain_cm,3),fontsize=13,weight='bold',color=DARK,ha='center',va='center')
        ax.text(a+.5,b+.72,f'标记 {row.flags}/{row.n}',fontsize=10,color=LIGHT,ha='center',va='center')
    ax.set_xticks(np.arange(3)+.5,labels=[f'种子 {s}' for s in seeds])
    ax.set_yticks(np.arange(4)+.5,labels=[str(s) for s in roads])
    ax.xaxis.tick_top();ax.tick_params(pad=7)
    for v in ax.spines.values():v.set_visible(False)
    put(fig,.625,.216,'12 趟中 8 趟改善，4 趟变差。每个格子下方为标记数 / 事件数。',10.3,color=LIGHT)
    put(fig,.044,.134,'分组留出检验',12.5,'bold')
    vals=cv.query("test=='choose'").gain_cm.values
    put(fig,.178,.134,'每次仅用训练组选择判据，全部 195 个留出预测合并后的局部收益',11.5,color=LIGHT)
    for x,v,l in zip([.044,.34,.623],vals,['留一路线','留一种子','路线与种子同时留出']):
        put(fig,x,.064,f'{l}     {fmt(v,3)} cm',13,'bold',GOOD if v>0 else BAD)
    fig.savefig(path,dpi=165)
    plt.close(fig)

def create(folder,events,curves,traces,strata,cv):
    config()
    sub=events[events.label!=0]
    pair_ids=next([a.loc[a.label==-1,'id'].iloc[0],a.loc[a.label==1,'id'].iloc[0]]
        for _,a in sub.groupby(['route','seed','turn']) if a.label.nunique()==2)
    pair(folder/'same_turn.png',events,curves,traces,pair_ids,
        '同一趟第 4 弯，权限都回落 30 个百分点，结果相反',
        '路线 102181   /   种子 46337   /   两次分叉相隔 8.6 s',
        '左图深灰虚线为参考，灰蓝为主线实走，蓝段从圆点起算 3.2 s。暂缓分支未存 XY。中、右图在 0 s 前共用历史，1 s 起各自重新仲裁。')
    pair(folder/'same_command.png',events,curves,traces,
        [events.loc[events.delta_cm.idxmin(),'id'],events.loc[events.delta_cm.idxmax(),'id']],
        '两次最大差异都发生在导航速度未更新、首拍命令相同的时刻',
        '种子 62773   /   各自事件内，立即与暂缓首拍命令相同',
        '左图只画主线实际 XY 和参考。菱形为当拍测量，与两路实走横偏的共同起点有距离。这里按 Δ 的最小值和最大值取例，不代表典型幅度。')
    repeat(folder/'groups.png',strata,cv)
