"""Plot exactly the compared starts. Raw examples are selected in report and verified in check.py."""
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
orange='#c35a24';blue='#3868ab';purple='#825d96';sage='#637b8b'
colors={'unscaled':teal,'unscaledhold':orange,'unscaledmodel':blue,'discrete':purple,'proportional':sage,
        'online':teal,'freeze':orange,'blind':orange,'grid40':blue}
style={'unscaledhold':'--','freeze':'--','unscaledmodel':':','grid40':'-.'}
labels=dict(unscaled='联合规划，持续学习响应与后续代价',unscaledhold='联合规划，60 秒后停止学习',unscaledmodel='联合规划，只持续学习车辆响应',
            online='方向盘目标转角规划，持续学习',freeze='方向盘目标转角规划，60 秒后停止学习')
def frame(title,sub,height,arms=(),ref=False):
    f=plt.figure(figsize=(13,height));y=lambda i:1-i/height
    f.text(.052,y(.20),title,fontsize=19,weight='bold',va='top')
    f.text(.053,y(.66),sub,color=gray,fontsize=11.7,va='top')
    if arms:
        ll=[Line2D([0],[0],color=colors[m],lw=2.6,ls=style.get(m,'-')) for m in arms]
        cap=[labels[m] for m in arms]
        if ref:ll.append(Line2D([0],[0],color='#1e2e3d',ls=':'));cap.append('参考路径')
        f.legend(ll,cap,ncol=3 if len(ll)>4 else 2,loc='upper left',bbox_to_anchor=(.047,y(.94)),columnspacing=2.65,handlelength=2.45)
    return f
def finish(f,title,note):
    f.text(.053,.14/f.get_figheight(),note,fontsize=10.4,color=gray,va='bottom')
    f.savefig(F/(title+'.png'),dpi=165);plt.close(f)
def shade(a):
    a.axhspan(-5,5,color='#039578',alpha=.09,lw=0);a.axhline(0,color=gray,lw=.65)
    for s in [5,-5]:a.axhline(s,color=teal,lw=.7,ls=':')

def performance():
    order=['unscaled','unscaledhold','unscaledmodel','proportional','discrete']
    names=['持续学习车辆响应和后续代价','学习 60 秒后停止更新','只持续学习车辆响应','持续学习，转向模型额外乘车速','持续学习，逐拍搜索离散时长']
    x=table('global')
    f=frame('双履带  /  前进电流与转向通电时长联合规划','假设单侧锁止，20 毫秒脉冲有效。每种方法使用相同 48 个起点，每趟四弯，均完程。',5.7)
    aa=f.subplots(1,2,sharey=True)
    f.subplots_adjust(.316,.214,.973,.723,wspace=.19)
    for j,(ax,b) in enumerate(zip(aa,['locked','lockfast'])):
        d=x[x.batch==b].set_index('mode').loc[order]
        ax.set_title('目标车速  %.1f m/s'%d.speed.iloc[0],pad=13)
        y=np.arange(len(order))[::-1]
        z=d.completed_mean_rms_cm
        ax.barh(y,z,color=[colors[m] for m in order],height=.5)
        for i,v in zip(y,z):ax.text(v+.13,i,f'{v:.2f}',va='center',weight='bold',fontsize=12)
        ax.set_yticks(y,names,fontsize=11.7);ax.set_xlim(0,7.55);ax.set_xlabel('全程割台横偏均方根（cm）  ·  越小越好',labelpad=7)
        ax.tick_params(axis='y',length=0,pad=12);ax.grid(axis='y',visible=False)
    finish(f,'performance','逐趟算均方根后等权平均。各方法都发电流与左转、直行、右转开关命令。只学响应的方案没有学习终端价值。仅为仿真。')
def timing():
    f=frame('双履带  /  控制器能计时，液压阀能否响应？','左图改变允许的通电时长。右图单独改变短脉冲能否生效。两图均用持续学习的电流与转向时长联合规划。',6.05)
    a,b=f.subplots(1,2);f.subplots_adjust(.071,.28,.971,.727,wspace=.32)
    x=table('sensitivity').query("test=='pulse'")
    def bars(ax,v,cs,ns,tt,high,units):
        ax.grid(axis='x',visible=False);ax.set_title(tt,pad=12)
        ax.bar(range(len(v)),v,color=cs,width=.55)
        for i,z in enumerate(v):ax.text(i,z+.025*high,f'{z:.2f}',ha='center',weight='bold',fontsize=12)
        ax.set_ylim(0,high);ax.set_xticks(range(len(ns)),ns,fontsize=11);ax.set_ylabel('全程横偏均方根（cm）')
        ax.set_xlabel(units,labelpad=9)
    bars(a,x.completed_mean_rms_cm,[teal,teal,sage,orange],[str(v) for v in x.q],'每个脉冲都有效  ·  每档 16 趟',20,'通电时长的最小步长（毫秒）')
    y=table('global').query("batch=='minimum' or batch=='locked'").set_index('mode')
    bars(b,y.loc[['unscaled','blind','grid40']].completed_mean_rms_cm,[teal,orange,blue],['20 毫秒一档\n20 毫秒起有效','20 毫秒一档\n40 毫秒起有效','40 毫秒一档\n40 毫秒起有效'],'最短有效时间的影响  ·  每组 48 趟',9.1,'命令与模拟执行器的组合（毫秒）')
    finish(f,'timing','左图固定 120 毫秒延时。右图含三种延时，三组分别有 191、37、69 个出口回带，各 192 个。所有时间参数均待实车验证。')
def pathfig(case,wheel=False):
    arms=['online','freeze'] if wheel else ['unscaled','unscaledhold']
    cols=['#00796e',orange]
    dt=table('field_cases' if wheel else 'locked_cases')
    a=dt[(dt.id==case)&(dt['mode'].isin(arms))].set_index('mode').loc[arms]
    assert a.complete.sum()==2
    q=a.iloc[0];x=np.loadtxt(H/'paths'/(q.path+'.txt'));g=np.loadtxt(H/'paths'/(q.path+'.gates'))
    data={m:pd.read_csv(H/a.loc[m].raw) for m in arms}
    sub='方向盘目标角由控制器下发，后轮角仅来自仿真诊断。' if wheel else ('软地加载' if q.scene=='soft' else '硬地加载')+'。下方动作只展示持续学习控制器的实发命令。'
    f=frame(('轮式  /  方向盘与后轮的转角响应' if wheel else '双履带  /  相同起点的后两次掉头')+f'     ·     第 {case:03d} 号记录',
            '目标 1.2 m/s，附加时延 %.0f 毫秒。'%(q.lag*1000)+sub,9.25,arms,True)
    grid=f.add_gridspec(3,2,left=.084,right=.967,top=.803,bottom=.116,hspace=.56,wspace=.29,height_ratios=[1.21,1,.88])
    xy=f.add_subplot(grid[0,:]);er=f.add_subplot(grid[1,:]);p=f.add_subplot(grid[2,0]);b=f.add_subplot(grid[2,1])
    s0=g[2,0]-6;end=x[-1,0]
    part=x[x[:,0]>=s0]
    xy.plot(part[:,1],part[:,2],color=ink,lw=3,alpha=.42)
    for m,d in data.items():
        u=d[d.s>=s0]
        xy.plot(u.x,u.y,color=colors[m],lw=1.55,ls=style.get(m,'-'))
        er.plot(u.s,u.ey*100,color=colors[m],lw=1.5,ls=style.get(m,'-'))
    xy.plot(part[:,1],part[:,2],color=ink,lw=1.25,ls=':')
    xy.set_aspect('equal',adjustable='box');xy.margins(.03,.16);xy.set_ylabel('Y（m）');xy.set_xlabel('X（m）')
    er.set_xlim(s0,end);shade(er);er.axvline(q.event,color=ink,lw=1.25,ls='--')
    for row in g[2:]:er.axvspan(*row[2:],color=purple,alpha=.115)
    er.set_ylabel('带符号横偏（cm）');er.set_xlabel('沿参考线已行距离（m）    ·    竖虚线为加载，紫色为转出段')
    d=data[arms[0]];t=d.time-q.change_s;cap=(t>=-1)&(t<=15)
    if wheel:
        p.step(t[cap],d.hand_target_deg[cap],where='post',label='方向盘目标',color=teal)
        p.plot(t[cap],d.steering_wheel_deg[cap],label='模拟方向盘',color=blue,lw=1.55,ls='--')
        p.legend(ncol=2,loc='best',fontsize=9.5);p.set_ylabel('方向盘转角（°）')
        b.plot(t[cap],d.rear_deg[cap],color=purple);b.set_ylabel('模拟后轮转角（°）')
    else:
        p.step(t[cap],d.current[cap],where='post',color=teal);p.set_ylabel('前进电流指令（归一化）')
        b.bar(t[cap],(d.ms*d.side)[cap],width=.155,color=teal);b.set_ylabel('左正右负（毫秒）');b.axhline(0,lw=.9,color=gray)
    for ax in [p,b]:
        ax.set_xlabel('相对加载时刻（s）');ax.set_xlim(-1,15);ax.axvline(0,lw=1,ls='--',color=gray)
    name='wheel' if wheel else ('path' if case==22 else 'counterexample')
    finish(f,name,f'等比例实际割台轨迹。绿色横带为 ±5 cm。全程均方根分别为 {q.cm:.2f} 与 {a.iloc[1].cm:.2f} cm。底部为持续学习方案，数据来自 {q.raw}。')
def learning():
    arms=['unscaled','unscaledhold'];e=table('event_history')
    f=frame('双履带  /  加载后，持续学习在哪些地面有效？','每格 24 对。各趟按第三弯加载时刻对齐，每 2 秒算一次均方根，再跨起点平均。',7.7,arms)
    aa=f.subplots(2,2,sharex=True,sharey='row');f.subplots_adjust(.097,.152,.97,.747,hspace=.23,wspace=.14)
    for j,scene in enumerate(['hard','soft']):
        aa[0,j].set_title(['持续硬地，增加载荷','加载时同时切换到软地'][j],pad=11)
        for m in arms:
            d=e[(e['mode']==m)&(e.scene==scene)].groupby('start')
            assert d.size().min()==24
            for ax,key in zip(aa[:,j],['cm','yaw_deg_s']):
                a=d[key].mean();ax.plot(a.index+1,a,color=colors[m],ls=style.get(m,'-'),lw=2.2)
                ax.axvline(0,color=gray,lw=.85);ax.set_xlim(-10,30)
        aa[1,j].set_xlabel('相对加载时刻（s）  ·  每秒 5 次交互')
    for ax in aa[:,0]:ax.set_ylim(bottom=0)
    aa[0,0].set_ylabel('割台横偏均方根（cm）');aa[1,0].set_ylabel('横摆角速度预测误差（°/s）')
    finish(f,'learning','下图按实发命令预测下一拍，用相邻导航航向差核算。两种控制器随后选择的动作可能不同，曲线反映各自的闭环结果。')
def probeplot():
    d=table('locked_probe');p=d.query('input==0 and level==0.45')
    z=d.query('z==0 and age==10');f=frame('同一命令，车辆响应能差多少？','单侧锁止仿真，指令延时 240 毫秒。每次从相同的车辆状态与队列复制两条分支，比较左转和继续直行。',5.65)
    a,b=f.subplots(1,2);f.subplots_adjust(.09,.24,.957,.70,wspace=.29)
    for col,(age,v) in zip([teal,orange],p.groupby('age')):
        a.plot(np.arange(3),v.v0,lw=2,marker='o',label=f'运行 {age} 秒',color=col)
    a.set_xticks([0,1,2],['车辆设定一','车辆设定二','车辆设定三'])
    a.set_ylabel('测得前进速度（m/s）');a.set_ylim(.91,1.78);a.set_title('相同前进电流指令 0.45（归一化）',pad=14);a.legend(ncol=2,loc='upper left')
    for u,c in zip([40,100,200],[sage,teal,orange]):
        s=z[z.input==u];b.plot(s.v0,s.delta_deg,color=c,label=f'{u} 毫秒',lw=2,marker='o')
    b.set_ylim(0,18);b.set_title('相同车，左转通电不同时间',pad=14);b.set_xlabel('命令发出前的车速（m/s）');b.set_ylabel('相对直行的航向增量（°）');b.legend(ncol=3,loc='upper left',fontsize=10)
    finish(f,'probe','右图为发令后 5 秒的航向差，改变车速时也改变了泵工况。此处展示仿真假设的后果，不能用来标定实车。')
if __name__=='__main__':
    pathfig(22);pathfig(19);pathfig(25,True);performance();timing();learning();probeplot()
