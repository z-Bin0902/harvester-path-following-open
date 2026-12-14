"""Chinese report figures, generated only from saved raw trajectories and audited score tables."""
from common import *
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
from matplotlib import font_manager
fonts={f.name for f in font_manager.fontManager.ttflist}
cjk=next((n for n in ['Hiragino Sans GB','PingFang SC','Noto Sans CJK SC','Microsoft YaHei','WenQuanYi Zen Hei'] if n in fonts),'sans-serif')
mpl.rcParams.update({'font.family':['DejaVu Sans',cjk],'axes.unicode_minus':False,'font.size':10.8,'axes.titlesize':12.5,
    'axes.titleweight':'bold','axes.titlelocation':'left','axes.labelsize':10.5,'legend.fontsize':10.5,'axes.spines.right':False,
    'axes.spines.top':False,'axes.edgecolor':'#b3c4cb','axes.labelcolor':'#304456','text.color':'#183444','xtick.color':'#445d6d',
    'ytick.color':'#445d6d','axes.grid':True,'axes.axisbelow':True,'grid.color':'#e0eaec','grid.linewidth':.7,
    'legend.frameon':False,'xtick.labelsize':10,'ytick.labelsize':10,'lines.linewidth':2,'figure.facecolor':'white'})
F.mkdir(exist_ok=True)
ink='#153951';blue='#2D66A5';green='#008474';red='#BE502B';gold='#AF7408';gray='#637E90';purple='#835795'
def head(f,title,sub,names=(),colors=(),styles=()):
    h=f.get_figheight();f.text(.065,1-.28/h,title,fontsize=17.5,weight='bold',color=ink,va='top')
    f.text(.066,1-.75/h,sub,fontsize=10.7,color=gray,va='top')
    if names:
        styles=styles or ['-']*len(names)
        f.legend([Line2D([0],[0],color=c,lw=2.5,ls=ls) for c,ls in zip(colors,styles)],names,loc='upper left',
                 bbox_to_anchor=(.058,1-1.02/h),ncol=len(names),borderpad=0,handlelength=2.5,columnspacing=1.9)
def export(fig,name,note):
    fig.text(.066,.19/fig.get_figheight(),note,fontsize=9.6,color=gray,va='bottom')
    fig.savefig(F/(name+'.png'),dpi=172,facecolor='white');plt.close(fig)
def case(r,s,m):
    f=archive(r,s) if r in OLD and m=='joint' else path(H,'dev' if r in OLD else 'test',r,s,m)
    return load(f)
def paths():
    f,axs=plt.subplots(4,2,figsize=(13,11.3),gridspec_kw={'height_ratios':[2.25,1,1,1]})
    f.subplots_adjust(top=.834,hspace=.34,wspace=.23,left=.083,right=.967,bottom=.09)
    head(f,'实际割台路径与弯中控制','横偏向行进方向左侧为正，按各自实走里程对齐。上排 XY 等比例，下面三排共用距整弯起点的距离。', 
         ['参考路径','V3 联合调速','V4 几何投影与速度反馈'],[gray,red,green],['--','-','-'])
    for col,(r,s,no,tag) in enumerate([(318263,127157,6,'开发组'),(602317,213019,5,'留出组')]):
        ax=axs[:,col];a=case(r,s,'joint');b=case(r,s,'gservo');g=b['gates'][no-1];ref=b['reference']
        k=(ref[:,0]>=g[0]-2)&(ref[:,0]<=g[3]+2)
        ax[0].plot(*ref[k,1:3].T,color=gray,lw=2.2,ls='--',zorder=5,alpha=.85)
        ax[0].set_title(f'{tag}   {r} / {s}    第 {no} 弯',pad=10)
        ax[0].set_aspect('equal',adjustable='box');ax[0].set_ylabel('Y（m）');ax[0].set_xlabel('X（m）',labelpad=1)
        for p in ax[1:]:
            p.axvspan(g[1]-g[0],g[2]-g[0],facecolor='#EDF3F7',zorder=-1);p.set_xlim(-2,g[3]-g[0]+2)
        ax[1].axhspan(-5,5,color='#d8efe6',zorder=0)
        for d,c in [(a,red),(b,green)]:
            x=d['trace'];j=(x[:,1]>=g[0]-2)&(x[:,1]<=g[3]+2);pos=x[j,1]-g[0]
            ax[0].plot(x[j,4],x[j,5],color=c,lw=2.8 if c==red else 2.0)
            ax[1].plot(pos,100*x[j,2],color=c)
            ax[2].plot(pos,x[j,42:44].mean(axis=1),color=c)
            ax[3].plot(pos,x[j,40],color=c)
        ax[1].set_ylabel('带符号横偏（cm）');ax[2].set_ylabel('平均带速命令（m/s）')
        ax[3].set_ylabel('实际纵向速度（m/s）');ax[3].set_xlabel('距整弯起点（m）')
    export(f,'paths','蓝灰底为长弧，浅绿色为 ±5 cm。左图是上一轮未达标的已知弯，右图选取本轮 V3 峰值最大的留出弯。')
def shifts():
    f,axs=plt.subplots(1,2,figsize=(12.9,5.9));f.subplots_adjust(top=.68,wspace=.23,left=.077,right=.967,bottom=.178)
    a=tab('shifts').dropna(subset=['shift_s']);routes=[318263,402107,226381,267193];colors=[red,blue,green,gold]
    head(f,'把同一段降速指令整体前移，收益能否重复','开发组 4 条路线，各 3 个种子。点为每条路线的三趟均值，正数为延后，负数为提前。', [f'{r} 第 {6 if r==318263 else 5} 弯' for r in routes],colors)
    for ax,label,field in zip(axs,['长弧 RMS（cm）','整弯峰值的均值（cm）'],['arc_cm','peak_cm']):
        ax.axvline(0,color=gray,lw=1.1,ls='--')
        for r,c in zip(routes,colors):
            q=a[a.route==r].groupby('shift_s')[field].mean()
            ax.plot(q.index,q.values,'o-',color=c,ms=6)
        if field=='arc_cm':ax.axhline(11.5,color=gray,lw=1,ls=':')
        ax.set_title(label,pad=11);ax.set_xticks(range(-2,3));ax.set_ylim(bottom=0);ax.set_xlabel('相对 V3 调速的平移量（s）')
    export(f,'timing','0 s 逐拍复现 V3。左图横虚线为长弧 11.5 cm 要求。右图包含转出阶段，暴露提前恢复速度带来的峰值风险。')
def trial():
    p=tab('pairs');p=p[(p.cohort=='test')&(p.left=='gservo')&(p.right=='joint')].sort_values(['route','seed']).reset_index(drop=True)
    f,axs=plt.subplots(1,2,figsize=(12.8,9.5),gridspec_kw={'width_ratios':[1.38,1]})
    f.subplots_adjust(top=.805,wspace=.12,left=.182,right=.965,bottom=.115)
    head(f,'留出组每一趟的精度和额外耗时','24 个配对工况   /   两版均 24 趟完程，144 个计划弯全部联合达标   /   右图每个格为 0.5 s',
         ['V3','V4','V4 增加的作业时间'],[red,green,gold])
    j=np.arange(len(p))
    for a in axs:
        a.set_ylim(len(j)-.5,-.5);a.grid(axis='y',visible=False)
        for y in np.arange(2.5,len(j)-1,3):a.axhline(y,color='#CEDCDE',lw=1,ls='--')
    ax=axs[0];ax.hlines(j,p.whole_RMS_cm_left,p.whole_RMS_cm_right,color='#adc4c9')
    ax.scatter(p.whole_RMS_cm_right,j,c=red,s=26,zorder=3);ax.scatter(p.whole_RMS_cm_left,j,c=green,s=26,zorder=3)
    ax.set_yticks(j,[f'{r}   /   {s}' for r,s in zip(p.route,p.seed)]);ax.tick_params(axis='y',length=0,pad=10)
    ax.set_xlabel('全程割台横偏 RMS（cm）');ax.set_title('路线 / 种子           全程误差',pad=9)
    ax=axs[1];ax.set_yticks([]);ax.barh(j,p.delta_duration_s,color=gold,height=.48);ax.set_xlim(0,2.85)
    ax.set_title('V4 耗时减 V3 耗时',pad=9);ax.set_xlabel('时间差（s）')
    export(f,'holdout','横虚线分隔路线。配对平均时间增加 1.85 s，时间采样间隔 0.2 s。')
def experience():
    g=tab('experience_groups');g=g[g.group=='test'].set_index('mode')
    d=tab('experience');d=d[d.group=='test'].pivot(index=['route','seed'],columns='mode',values='arc_cm')
    f,axs=plt.subplots(1,2,figsize=(13,6.35),gridspec_kw={'width_ratios':[1.14,1]})
    f.subplots_adjust(top=.71,left=.085,right=.97,wspace=.23,bottom=.192)
    head(f,'同样的交互次数，转向经历改变了第二弯表现','8 条留出路线 × 3 个种子。采集时统一为均匀地面、200 kg，测试时在同一大失配状态换入响应模型。', 
        ['直线采集','首弯提前 20 m'],[red,green])
    sec=[10,15,20,30];ax=axs[0]
    for k,c in [('line',red),('bend',green)]:
        mean=[g.at[k+str(i),'rms'] for i in sec]
        ax.plot(sec,mean,'o-',c=c,lw=2.6,ms=6)
        for x,y in zip(sec,mean):
            ax.annotate(f'{y:.2f}',(x,y),textcoords='offset points',xytext=(1,9 if k=='line' else -17),ha='center',color=c,weight='bold')
    ax.set_ylim(0,14);ax.set_xlim(8.6,31.4);ax.set_xticks(sec,[f'{x} s\n{x*5} 次' for x in sec])
    ax.set_title('第二弯长弧 RMS 均值',pad=10);ax.set_ylabel('横偏 RMS（cm）')
    ax=axs[1];u=d.sort_values('line20')
    for _,q in u.iterrows():ax.plot([0,1],[q.line20,q.bend20],color='#adc4c9',lw=1.3)
    ax.scatter(np.zeros(len(u)),u.line20,c=red,s=21,zorder=3);ax.scatter(np.ones(len(u)),u.bend20,c=green,s=21,zorder=3)
    ax.set_xticks([0,1],['直线 20 s','提前入弯 20 s']);ax.set_ylim(bottom=0);ax.set_xlim(-.2,1.2);ax.set_title('100 次交互，24/24 个配对均改善',pad=10)
    ax.set_ylabel('第二弯长弧 RMS（cm）')
    export(f,'experience','不同采集路径只提供响应矩阵，测试时价值项关闭。各分支保留同一 60 s 车辆与估计器历史。右图每条线连接同一路线和种子。')
def learning():
    t=tab('turns');t=t[t.cohort=='test']
    f,axs=plt.subplots(1,2,figsize=(13,6.2));f.subplots_adjust(top=.68,wspace=.24,left=.08,right=.97,bottom=.17)
    modes=['gservo_60','gservo_r60','gservo_v60','gservo'];colors=[red,purple,blue,green]
    head(f,'60 秒后，持续更新保护了哪些弯道','四组前 300 次交互与 60 秒命令逐拍一致。左图各取 24 趟的长弧均值。右图放大冻结后未达标的同一弯。', 
         ['两项均冻结','仅冻结响应','仅冻结价值','两项持续更新'],colors)
    ax=axs[0];x=np.arange(2,7)
    for m,c in zip(modes,colors):
        y=t[t['mode']==m].groupby('turn').arc_RMS_cm.mean().loc[x];ax.plot(x,y,'o-',color=c)
    ax.set_xticks(x);ax.set_xlabel('弯号');ax.set_ylabel('长弧 RMS（cm）');ax.set_ylim(0,4);ax.set_title('全部留出路线',pad=10)
    ax=axs[1];xx=np.arange(3);zz=t[(t.route==947243)&(t.turn==3)]
    for i,(m,c) in enumerate(zip(modes,colors)):
        y=zz[zz['mode']==m].sort_values('seed');ax.bar(xx+(i-1.5)*.19,y.arc_RMS_cm,width=.175,color=c)
    ax.set_xticks(xx,y.seed.astype(str));ax.set_xlabel('种子');ax.set_title('947243 第三弯',pad=10);ax.set_ylim(0,15)
    ax.axhline(11.5,color=ink,ls='--',lw=1.1);ax.set_ylabel('长弧 RMS（cm）')
    export(f,'updates','虚线为 11.5 cm 要求。三个种子在仅冻结响应、两项均冻结时超标，均保持回带。')
def isolation():
    a=tab('isolated_turns');t=a.pivot(index=['route','seed','turn'],columns='mode',values='arc_cm')
    r=947243;seed=270371;g=3
    flagged=(t.index.get_level_values('route')==r)&(t.index.get_level_values('turn')==g)
    f,axs=plt.subplots(1,2,figsize=(13,6.15),gridspec_kw={'width_ratios':[1,1.25]})
    f.subplots_adjust(top=.72,wspace=.20,left=.065,right=.968,bottom=.18)
    head(f,'同一状态进入弯道，三种响应更新方式的后果','留出组事后分叉   /   24 趟 × 后五弯   /   每组价值参数、估计器、积分和车辆起点相同',
         ['60 秒响应','弯前最新响应，随后冻结','弯内持续更新'],[red,blue,green])
    ax=axs[0];ax.plot([0,14],[0,14],lw=1.2,color=gray,ls='--')
    ax.scatter(t.early[~flagged],t.live[~flagged],s=21,alpha=.67,c=gray)
    ax.scatter(t.early[flagged],t.live[flagged],c=green,edgecolor=ink,s=48,zorder=5)
    ax.set_aspect('equal');ax.set_xlim(0,14);ax.set_ylim(0,14)
    ax.text(.55,12.2,'虚线上方为持续更新误差较大',color=gray,fontsize=9.7)
    ax.text(8.15,4.1,'947243 第三弯',color=green,fontsize=10)
    ax.set_xlabel('60 秒响应的长弧 RMS（cm）');ax.set_ylabel('持续更新的长弧 RMS（cm）');ax.set_title('120 组配对，每点一弯',pad=10)
    ax=axs[1]
    for m,c in zip(['early','gate','live'],[red,blue,green]):
        d=load(H/'runs/isolate'/f'r{r}_shock'/str(seed)/('turn3_'+m+'.mat'));z=d['Z'];gate=d['g']
        ax.plot(z[:,1]-gate[0],100*z[:,2],color=c)
    ax.axvspan(gate[1]-gate[0],gate[2]-gate[0],facecolor='#eaf0f4',zorder=-1);ax.axhspan(-5,5,color='#d8efe6',zorder=0)
    ax.set_title('947243 / 270371　第三弯实际割台横偏',pad=10)
    ax.set_xlabel('距整弯起点（m）');ax.set_ylabel('带符号横偏（cm）')
    export(f,'isolation','左图绿色点为 947243 第三弯的三个种子。右图蓝灰底为长弧，绿色带为 ±5 cm。每个弯的三次试验独立恢复到同一初态。')
def loads():
    f,axs=plt.subplots(2,2,figsize=(13,7.4))
    f.subplots_adjust(top=.765,left=.084,right=.967,bottom=.135,hspace=.39,wspace=.20)
    head(f,'弯中变载，去掉负载阶跃后仍有多大偏差','每列 24 个同状态分叉。线为实际横偏绝对值的逐拍中位数，淡色范围为中间 50% 的工况。', 
         ['执行阶跃','保持原载荷'],[red,blue])
    data=tab('conditional')
    for i,m in enumerate(['joint','gservo']):
        for j,event in enumerate(['load','unload']):
            ax=axs[i,j];g=data[(data['mode']==m)&(data.event==event)]
            ts=np.arange(31)/5
            for k,c in [('A',red),('Z',blue)]:
                y=np.array([abs(load(H/path)[k][:,2])*100 for path in g.mat])
                lo,mid,hi=np.percentile(y,[25,50,75],axis=0)
                ax.fill_between(ts,lo,hi,color=c,alpha=.13,lw=0)
                ax.plot(ts,mid,c=c)
            ax.axhline(5,lw=1,ls='--',color=gray);ax.set_ylim(0,11);ax.set_xlim(0,6)
            ax.axvspan(5,6,color='#d8efe6',alpha=.6,zorder=-1);ax.set_ylabel('横偏绝对值（cm）')
            if i:ax.set_xlabel('从变载时钟起（s）')
            ax.set_title(('V3' if i==0 else 'V4')+'　'+('加载' if j==0 else '卸载')+f'　　窗末在带 {g.step_band.sum()}/24 与 {g.keep_band.sum()}/24',pad=8)
    export(f,'loads','窗末在带逐趟检查最后 6 个采样点，图中中位数曲线只用于观察过程。两种方案分别从各自到达的状态开始干预。')

if __name__=='__main__':
    paths();shifts();trial();experience();learning();isolation();loads()
