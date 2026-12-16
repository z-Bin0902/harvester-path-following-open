"""Filenames and metrics used in the Chinese report. Command and response axes have distinct units."""
from aggregate import *
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
from matplotlib import font_manager
fonts={f.name for f in font_manager.fontManager.ttflist}
cjk=next((n for n in ['Hiragino Sans GB','PingFang SC','Noto Sans CJK SC','Microsoft YaHei','WenQuanYi Zen Hei'] if n in fonts),'sans-serif')
ink='#14334B';gray='#4C677D';tint='#E7F4F2';teal='#00796e'
mpl.rcParams.update({'font.family':['DejaVu Sans',cjk],'axes.unicode_minus':False,'font.size':11,'axes.titlesize':13,
    'axes.titleweight':'bold','axes.titlelocation':'left','axes.labelsize':11,'legend.fontsize':10.7,'axes.spines.right':False,
    'axes.spines.top':False,'axes.edgecolor':'#b3c4cb','axes.labelcolor':'#304456','text.color':ink,'xtick.color':'#445d6d',
    'ytick.color':'#445d6d','axes.grid':True,'axes.axisbelow':True,'grid.color':'#e0eaec','grid.linewidth':.7,
    'legend.frameon':False,'xtick.labelsize':10,'ytick.labelsize':10,'figure.facecolor':'white'})

F=H/'figures';F.mkdir(exist_ok=True)

orange='#c35a24';blue='#3767ab';purple='#805d96';sage='#617a8b'
kinds=['后轮转向轮式','差速双履带','单侧制动双履带']
modes=['online','response','stop60','stop12']
labels=['持续学习响应和后续代价','只持续学习车辆响应','学习 60 秒后停止更新','学习 12 秒后停止更新']
colors=[teal,blue,orange,sage]
def frame(title,sub,h):
    f=plt.figure(figsize=(13,h));f.text(.053,1-.20/h,title,fontsize=19,weight='bold',va='top')
    f.text(.054,1-.68/h,sub,color=gray,fontsize=11.7,va='top')
    return f
def finish(f,title,note):
    f.text(.053,.15/f.get_figheight(),note,fontsize=10.5,color=gray,va='bottom')
    f.savefig(F/(title+'.png'),dpi=160);plt.close(f)
def legend(f,keys,cs,styles,y,ncol=None):
    ll=[Line2D([0],[0],color=c,lw=2.5,ls=ls) for c,ls in zip(cs,styles)]
    f.legend(ll,keys,ncol=ncol or len(keys),loc='upper left',bbox_to_anchor=(.044,y),columnspacing=2.3,handlelength=2.5)
def shade(a):
    a.axhspan(-5,5,color=teal,alpha=.09,lw=0)
    a.axhline(0,color=gray,lw=.65)
def performance():
    g=load('totals').query("batch=='wide'").set_index(['kind','mode'])
    f=frame('同一套上位机  /  三种底盘的割台跟踪精度','目标车速 1.2 m/s，较缓的连续四弯。每种底盘 24 个配对起点，图中四个方案各完程 24/24。',5.95)
    aa=f.subplots(1,3,sharey=True)
    f.subplots_adjust(.258,.242,.973,.715,wspace=.16)
    for j,a in enumerate(aa):
        y=np.arange(4)[::-1];z=g.loc[j].loc[modes]
        a.barh(y,z.cm,color=colors,height=.52)
        for i,v in zip(y,z.cm):a.text(v+.47,i,f'{v:.2f}',va='center',weight='bold',fontsize=11.6)
        a.set_title(kinds[j],pad=13);a.set_yticks(y,labels,fontsize=11.5)
        a.set_xlim(0,27);a.set_xticks([0,5,10,15,20,25]);a.tick_params(axis='y',length=0,pad=10)
        a.set_xlabel('全程横偏均方根（cm）',labelpad=8)
        a.grid(axis='y',visible=False)
    finish(f,'performance','每趟先算均方根，再按起点等权平均，越小越好。四个方案只发速度和角速度请求，前 4 秒由同一低阶模型控制。仅仿真。')
def learning():
    g=load('future').query("batch=='wide' and mode=='online'")
    f=frame('学了几秒，能否预测未执行过的动作？','每个时点从同一状态分出 6 条未来命令序列，比较 2 秒后的航向变化。每种底盘 24 个起点，每起点先取六次平均。',6.0)
    aa=f.subplots(1,3,sharey=True);f.subplots_adjust(.077,.226,.97,.642,wspace=.14)
    legend(f,['只用初始响应模型','使用此刻学到的响应模型'],[orange,teal],['--','-'],.815)
    for j,a in enumerate(aa):
        d=g[g.kind==j].sort_values('time')
        for k,c,ls in zip(['prior_deg','fit_deg'],[orange,teal],['--','-']):
            a.plot(range(6),d[k],lw=2.25,marker='o',color=c,ls=ls)
        a.set_xticks(range(6),d.time.astype(int));a.set_xlabel('累计行驶时间（s）',labelpad=8)
        a.set_title(kinds[j],pad=11);a.set_ylim(0,6.3)
    aa[0].set_ylabel('航向变化的平均绝对预测误差（°）')
    finish(f,'learning','横轴为六个离散检查点，间距不代表耗时。每秒 5 次交互。不同时间的测试状态不同，应比较同一时点的两条曲线。')
def pathplot():
    q=load('wide_cases');s=q.query("mode=='online'").copy()
    s['dev']=abs(s.groupby('kind').cm.rank(pct=True)-.5)
    group=3*s.groupby(s.id//3).dev.sum().idxmin()
    assert group==63
    d=q[q.id==group].iloc[0]
    r,g=path(d.path);x0=g[2,0]-5;r=r[r[:,0]>=x0]
    f=frame('同一路线和种子  /  后两次掉头的实际割台轨迹','路线 25300534 镜像，种子 70519。第三弯加载并进入软地。上图为三种底盘持续学习的实走轨迹，等比例绘制。',10.1)
    aa=f.subplots(4,1,gridspec_kw={'height_ratios':[1.55,1,1,1]})
    f.subplots_adjust(.098,.114,.963,.863,hspace=.62)
    xy=aa[0];xy.set_aspect('equal',adjustable='box')
    xy.set_xlabel('X（m）');xy.set_ylabel('Y（m）')
    for j,ax in enumerate(aa[1:]):
        for m,c,ls in [('stop60',orange,'--'),('online',teal,'-')]:
            a=q[(q.id==group+j)&(q['mode']==m)].iloc[0];z=pd.read_csv(H/a.raw);z=z[z.s>=x0]
            if m=='online':xy.plot(z.x,z.y,color=[teal,blue,purple][j],lw=1.8,label=kinds[j])
            ax.plot(z.s,z.ey*100,color=c,lw=1.35,ls=ls,label='持续学习响应和后续代价' if m=='online' else '学习 60 秒后停止更新')
        ax.set_title(kinds[j],fontsize=12.2,pad=5)
        ax.set_ylabel('横偏（cm）');ax.set_xlim(x0,r[-1,0]);shade(ax)
        ax.axvline(d.event,color=ink,ls='--',lw=1.05)
        for gate in g[2:]:ax.axvspan(*gate[2:],color=purple,alpha=.12,lw=0)
        if j==0:ax.legend(loc='lower right',bbox_to_anchor=(1,1.015),ncol=2,fontsize=10)
    xy.plot(r[:,1],r[:,2],color=ink,lw=1.18,ls=':',label='参考线')
    xy.legend(loc='lower center',bbox_to_anchor=(.5,1.015),ncol=4,fontsize=10)
    aa[-1].set_xlabel('沿参考线已行距离（m）')
    finish(f,'path','横偏左正右负，纵轴分别取值。绿色横带为 ±5 cm。竖虚线为加载点，淡紫色为转出段。样例按三种底盘的误差排名距中位数之和选择。')
def hold():
    q=load('hold_cases').query("id==2 and mode=='online'").iloc[0]
    t=pd.read_csv(H/q.raw);t=t[(t.t>=41.6)&(t.t<=46.4)].copy()
    f=frame('命令保持  /  连续两拍没有新命令时发生了什么','单侧制动双履带，第 002 号。43.2 秒与 43.4 秒暂停发送，43.0 秒发出的速度和角速度请求保持到 43.6 秒。',8.15)
    aa=f.subplots(3,1,sharex=True);f.subplots_adjust(.098,.15,.964,.831,hspace=.38)
    for a in aa:
        a.axvspan(43.2,43.6,color='#ffe6bd',alpha=.68,lw=0)
        a.set_xlim(41.6,46.4)
    aa[0].step(t.t,t.held_v,where='post',lw=2,color=teal,label='保持的速度请求')
    aa[0].plot(t.t,t.v,color=blue,lw=1.7,label='车身速度');aa[0].set_ylabel('速度（m/s）')
    aa[1].step(t.t,t.held_omega,where='post',color=teal,lw=2,label='保持的角速度请求')
    aa[1].plot(t.t-.1,np.r_[np.nan,np.diff(np.unwrap(t.psi))/.2],lw=1.9,color=blue,label='车身区间平均角速度')
    aa[1].plot(t.t[t.sent==0],t.request_omega[t.sent==0],ls='none',marker='x',color=orange,ms=9,label='未发送的计划')
    aa[1].set_ylabel('角速度（rad/s）')
    aa[2].step(t.t,t.side,where='post',color=teal,lw=2,label='下层开关指令')
    aa[2].step(t.t+q.lag,t.side,where='post',color=purple,lw=2,ls='--',label='延迟后施加的锁止')
    aa[2].set_yticks([-1,0,1],['右转','直行','左转']);aa[2].set_ylim(-1.25,1.28)
    for a in aa:a.legend(loc='lower left',bbox_to_anchor=(0,1),ncol=3,fontsize=10)
    aa[-1].set_xlabel('从起点开始的时间（s）')
    finish(f,'hold','黄色标出未发送新命令的时间。模拟底层继续保持已接收的命令，车身响应仍在变化。上位机不读取下层开关或锁止状态。')
def mapping():
    x=load('isolate');z=x[x.batch=='wide']
    f=frame('单侧制动  /  同一状态、同一速度与角速度请求','只替换未来 2 秒的底层转换。保留正在执行的指令、机械状态和命令队列。每个时点 24 个起点，各 6 次分叉。',5.95)
    a,b=f.subplots(1,2);f.subplots_adjust(.071,.22,.967,.711,wspace=.27)
    g=z.groupby('ticks').mean(numeric_only=True);t=np.arange(len(g))
    for offset,c,name,desc in [(-.18,blue,'speed_only_abs','只将速度请求缩小 8%'),(.18,orange,'switch_only_abs','只改变开关转换')]:
        a.bar(t+offset,g[name],width=.34,color=c,label=desc)
    a.legend(ncol=2,fontsize=9.5,loc='upper left');a.set_ylim(0,14.2);a.set_xticks(t,g.index//5)
    a.set_xlabel('分叉时刻（s）');a.set_ylabel('航向变化的平均绝对差（°）')
    a.set_title('原宽弯起点的分时结果',pad=12)
    y=x.groupby('batch')[['speed_only_abs','switch_only_abs']].mean().loc[['wide','tight','fresh']]
    b.set_title('在急弯和新路线复查',pad=12);b.set_ylabel('航向变化的平均绝对差（°）')
    for i,c in enumerate([blue,orange]):
        r=np.arange(3)+(i-.5)*.36;v=y.iloc[:,i]
        b.bar(r,v,.34,color=c)
        for j,k in zip(r,v):b.text(j,k+.27,f'{k:.2f}',ha='center',weight='bold')
    b.set_ylim(0,12.3);b.set_xticks(np.arange(3),['原宽弯','原急弯','新宽弯'])
    for ax in [a,b]:ax.grid(axis='x',visible=False)
    finish(f,'mapping','两种开关逻辑均保持到下一次收令。每个路线组有 864 条配对命令序列。差值取决于本次假设的标定幅度和开关规则。')
if __name__=='__main__':pathplot();performance();learning();hold();mapping()
