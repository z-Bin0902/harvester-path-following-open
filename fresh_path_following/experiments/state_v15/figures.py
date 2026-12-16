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
    k=load('wide_cases')
    modes=['fixed','window','freeze','adaptive','state','novalue']
    names=['固定参数模型预测控制','移动窗估计＋模型预测控制','隐状态与价值学满 60 秒停更','平滑响应与价值持续学习','隐状态与价值持续学习','只学隐状态响应，关闭价值学习']
    cols=[sage,blue,orange,purple,teal,'#54a799']
    f=frame('三种底盘的割台跟踪精度  /  相同起点对比','较缓连续四弯，目标 1.2 m/s。条长为共同完程起点的全程横偏均方根均值，越短越好。',6.65)
    aa=f.subplots(1,3,sharey=True);f.subplots_adjust(.267,.222,.976,.73,wspace=.13)
    rows=[]
    for j,a in enumerate(aa):
        d=k[(k.kind==j)&(k['mode'].isin(modes))]
        ids=d.groupby('id').complete.min().loc[lambda x:x>0].index
        y=np.arange(len(modes))[::-1]
        z=d[d.id.isin(ids)].groupby('mode').cm.mean().loc[modes]
        a.barh(y,z,height=.55,color=cols)
        for m,i,v in zip(modes,y,z):
            a.text(v+.6,i,f'{v:.2f}',va='center',fontsize=11.2,weight='bold')
            rows.append(dict(kind=j,mode=m,complete=d[d['mode']==m].complete.sum(),all_starts=24,common=len(ids),cm=v))
        a.set_title(kinds[j]+f'  ·  {len(ids)} 对',pad=14,fontsize=12.4)
        a.set_yticks(y,names,fontsize=11.4);a.tick_params(axis='y',length=0,pad=10);a.grid(axis='y',visible=False)
        a.set_xlim(0,30);a.set_xticks([0,5,10,15,20,25]);a.set_xlabel('全程横偏均方根（cm）',labelpad=8)
    f.text(.053,.107,'每种底盘 24 个起点。轮式固定参数完程 20/24，其余各组 24/24。下四组均按预测证据调权，60 秒停更后仍用新测量反馈。',color=gray,fontsize=10.4)
    finish(f,'performance','同一上位机只请求前进速度和偏航角速度。隐状态与价值持续学习在单侧制动上的 96 个出口中有 13 个回带。仅仿真。')
    save('performance',rows)
def pathplot():
    d=load('wide_cases');r,g=path(d.loc[d.id==53,'path'].iloc[0]);start=g[2,0]-5
    f=frame('割台实走轨迹与带符号横偏  /  第三、四弯','较缓路线 25300534 原向，种子 70901。第三弯加载并换软地。单侧制动全程误差按升序第 13/24 趟。',10.55)
    aa=f.subplots(4,1,gridspec_kw={'height_ratios':[1.52,1,1,1]});f.subplots_adjust(.095,.105,.962,.865,hspace=.63)
    xy=aa[0];xy.set_aspect('equal',adjustable='box');xy.set_xlabel('X（m）');xy.set_ylabel('Y（m）')
    for j,a in enumerate(aa[1:]):
        for m,c,ls,lab in [('freeze',orange,'--','隐状态与价值学满 60 秒停更'),('state',teal,'-','隐状态与价值持续学习')]:
            q=d[(d.id==51+j)&(d['mode']==m)].iloc[0];z=pd.read_csv(H/q.raw);z=z[z.s>=start]
            if m=='state':xy.plot(z.x,z.y,color=[teal,blue,purple][j],lw=1.6,label=kinds[j])
            a.plot(z.s,z.ey*100,color=c,ls=ls,lw=1.2,label=lab)
        a.set_title(kinds[j],fontsize=12.2,pad=6)
        a.set_ylabel('横偏（cm）');a.set_xlim(start,r[-1,0]);shade(a)
        a.axvline(q.event,color=ink,ls='--',lw=1.1)
        for gate in g[2:]:a.axvspan(*gate[2:],color=purple,alpha=.11,lw=0)
        if j==0:a.legend(loc='lower right',bbox_to_anchor=(1,1.005),ncol=2,fontsize=10)
    r=r[r[:,0]>=start];xy.plot(r[:,1],r[:,2],color=ink,lw=1.1,ls=':',label='参考线')
    xy.legend(loc='lower center',bbox_to_anchor=(.5,1.015),ncol=4,fontsize=10)
    aa[-1].set_xlabel('沿参考线已行距离（m）')
    finish(f,'path','上图等比例显示持续学习的实际割台位置。横偏左正右负，各图纵轴不同。绿色横带为 ±5 cm，虚线为加载，淡紫色为转出。')
def learning():
    t=load('future').query("batch=='wide' and horizon==2")
    f=frame('在线学习多久后，能预见新的动作会怎样改变车身运动？','每个检查点复制同一状态，试 6 条未执行的命令序列，预测未来 2 秒。每种底盘各 24 个起点，每起点先平均。',8.95)
    aa=f.subplots(2,3);f.subplots_adjust(.086,.134,.967,.763,wspace=.32,hspace=.54)
    legend(f,['固定先验','平滑响应，按证据调权','加入隐状态预测'],[orange,purple,teal],['--',':','-'],.877)
    pts=['t0','t4','t8','t16','t32','t60']
    for j in range(3):
        g=t[t.kind==j].set_index('point').loc[pts]
        for row,(metric,label) in enumerate([('deg','航向变化绝对误差（°）'),('cm','割台位移端点误差（cm）')]):
            a=aa[row,j]
            for key,color,ls,mark in [('fixed',orange,'--','o'),('gated',purple,':','s'),('joint',teal,'-','o')]:
                a.plot(range(6),g[key+'_'+metric],color=color,ls=ls,marker=mark,lw=2.1,ms=4.8)
            a.set_title(kinds[j],pad=9);a.set_ylim(bottom=0)
            a.set_xticks(range(6),[0,4,8,16,32,60]);a.set_xlabel('已经行驶（s）')
            a.set_ylabel(label)
    finish(f,'learning','每秒 5 次交互，横轴为离散检查点。轮式和差速的紫线与绿线重合。同一时刻横向对照，检查点间路况与动作历史不同。')
def alternative():
    g=load('totals')
    batches=['new_fresh','new_alternate','new_drift']
    modes=['online','gate4','checked']
    names=['平滑响应与价值持续学习','直接采用隐状态规划','先复核预测再用隐状态规划']
    cols=[purple,orange,teal]
    f=frame('单侧制动  /  换下层转换后，还能不能跑完？','追加检验更换车辆参数、延迟和种子。三组均从第 4 秒起用平滑响应，只有后两组允许隐状态改变计划。',6.9)
    aa=f.subplots(1,3,sharey=True);f.subplots_adjust(.24,.207,.971,.72,wspace=.18)
    for b,a,title in zip(batches,aa,['累积后转向','带滞回的开关转向','速度耦合与标定漂移']):
        z=g[(g.kind==2)&(g.batch==b)].set_index('mode').loc[modes];y=np.arange(3)[::-1]
        a.set_title(title,pad=15);a.barh(y,z.complete,color=cols,height=.44)
        for j,n,r in zip(y,z.complete,z.retained):
            a.text(n-.6,j,f'{n:.0f}/24',va='center',ha='right',color='white',weight='bold',fontsize=11.4)
            a.text(.2,j-.36,f'出口回带 {int(r)}/96',fontsize=10.6,color=gray,va='center')
        a.set_xlim(0,24.5);a.set_ylim(-.64,2.46);a.set_xticks([0,6,12,18,24]);a.set_xlabel('完程趟数（趟）',labelpad=8)
        a.set_yticks(y,names,fontsize=11.5);a.tick_params(axis='y',length=0,pad=9);a.grid(axis='y',visible=False)
    finish(f,'conversion','每种转换 24 个配对起点。未到达的出口计回带失败。复核能减少错误使用隐状态的机会，滞回条件下仍低于平滑响应的完程率。')
def counterexamples():
    d=load('closed')
    f=frame('同一状态，逐拍重新决策  /  两次单侧制动实走分叉','两支从完全一致的状态、学习历史和在途命令开始，用相同的噪声序列。未来 3.2 秒内每 0.2 秒重新规划。',8.8)
    aa=f.subplots(2,2,sharex=True,gridspec_kw={'height_ratios':[1.24,1]})
    f.subplots_adjust(.094,.14,.966,.76,hspace=.28,wspace=.24)
    legend(f,['继续允许复核通过的隐状态参与','暂用已学平滑响应，持续更新'],[teal,orange],['-','--'],.883)
    for j,(batch,num,tick,title) in enumerate([('new_fresh',56,100,'累积转换'),('new_alternate',44,750,'滞回转换')]):
        z=d[(d.batch==batch)&(d.id==num)&(d.tick==tick)].iloc[0]
        t=pd.read_csv(H/z.raw_closed);t=t[t.tick==tick];a,b=aa[:,j]
        for flag,c,ls in [(0,orange,'--'),(1,teal,'-')]:
            v=t[t.chosen==flag]
            a.plot(np.arange(17)/5,np.r_[z.start_cm,v.ey_cm],color=c,ls=ls,lw=2.4)
            b.step(np.arange(17)/5,np.r_[v.first_w,v.first_w.iloc[-1]],where='post',color=c,ls=ls,lw=2)
        a.set_title(f'{title}  ·  从第 {tick/5:.0f} 秒分叉',pad=12);a.set_ylabel('割台横偏（cm）');shade(a)
        b.set_xlabel('分叉后的时间（s）');b.set_ylabel('请求偏航角速度（rad/s）')
        b.set_xticks(np.arange(9)*.4);b.set_xlim(0,3.2)
        b.axhline(0,color=gray,lw=.75)
        a.text(.03,.92,f'横偏均方根 {z.keep_cm:.2f} 对 {z.smooth_cm:.2f} cm',transform=a.transAxes,va='top',fontsize=10.5,
            bbox=dict(facecolor='white',alpha=.93,edgecolor='none'))
        low,hi=a.get_ylim();a.set_ylim(low,hi+.2*(hi-low))
    finish(f,'forks','新参数试验，左为 056 号，右为 044 号。绿线数值在前。曲线包含初始点，均方根只计后续 16 个点。绿色带为 ±5 cm。')
def loop():
    batches=['test_wide','test_tight','new_fresh','new_alternate','new_drift']
    d=load('diagnostic').set_index('batch').loc[batches];e=load('closed_stats').set_index('batch').loc[batches]
    f=frame('继续用隐状态，还是暂用平滑响应？','单侧制动。比较随后 3.2 秒的割台横偏均方根。负数表示使用隐状态更准，正数表示平滑响应更准。',6.9)
    a=f.subplots();f.subplots_adjust(.256,.16,.966,.71)
    y=np.arange(5)[::-1]
    for z,off,c,title in [(d,.17,sage,'按当拍两套计划执行到底'),(e,-.17,teal,'两支继续每 0.2 秒重新规划')]:
        a.barh(y+off,z.delta,height=.29,color=c,label=title)
        for j,v in zip(y+off,z.delta):
            a.text(v+(.17 if v>=0 else -.17),j,f'{v:+.2f}',ha='left' if v>=0 else 'right',va='center',weight='bold')
    a.set_yticks(y,[f'{k}   {v:,} 次' for k,v in zip(['较缓四弯','原尺度急弯','新参数 · 累积转换','新参数 · 滞回转换','新参数 · 速度耦合漂移'],d.n)],fontsize=11.4)
    a.set_xlim(-13.7,6.4);a.axvline(0,color=ink,lw=1);a.grid(axis='y',visible=False);a.tick_params(axis='y',length=0,pad=11)
    a.legend(loc='lower left',bbox_to_anchor=(-.015,1.02),ncol=2,fontsize=11.5)
    a.set_xlabel('含隐状态方案减平滑方案的平均差（cm）',labelpad=8)
    finish(f,'decision','每 5 秒抽查，保留复核通过且首拍转向不同的时刻。每组 24 个起点，滞回组有 21 个起点入选。同一趟可贡献多次分叉。')
def valueplot():
    d=load('wide_cases');q=d[(d.id==53)&(d['mode']=='state')].iloc[0]
    f=frame('在线学习记录  /  车辆响应与后续代价分开检验','单侧制动，较缓四弯 053 号，加载并换软地。上两行看更新过程，末行比较关闭价值学习后的实际跟踪。',9.3)
    aa=f.subplots(3,1,gridspec_kw={'height_ratios':[.9,1,1.3]});f.subplots_adjust(.096,.122,.965,.864,hspace=.72)
    z=pd.read_csv(H/q.raw).iloc[:-1];w=z[z.t<=20]
    aa[0].plot(w.t,w.trust,color=teal,lw=2,label='间歇响应的匹配权重')
    aa[0].plot(w.t,w.weight,color=purple,lw=1.8,label='平滑响应的学习权重')
    aa[0].set_ylabel('权重');aa[0].set_xlim(0,20);aa[0].set_xlabel('起步后时间（s）')
    aa[1].plot(z.t,z.value_e,lw=1.7,color=teal,label='横偏平方项')
    aa[1].plot(z.t,z.value_h,lw=1.7,color=blue,label='航向偏差平方项')
    aa[1].set_ylabel('后续代价系数');aa[1].set_xlim(0,z.t.max());aa[1].axvline(q.change_t,color=ink,ls='--',lw=1)
    aa[1].set_xlabel('起步后时间（s）')
    for m,c,label in [('novalue',orange,'只学习车辆响应'),('state',teal,'同时学习响应与后续代价')]:
        row=d[(d.id==53)&(d['mode']==m)].iloc[0];a=pd.read_csv(H/row.raw)
        aa[2].plot(a.t-row.change_t,a.ey*100,lw=1.55,color=c,label=label)
    shade(aa[2]);aa[2].set_xlim(-3,20);aa[2].axvline(0,color=ink,ls='--',lw=1);aa[2].set_ylabel('割台横偏（cm）')
    aa[2].set_xlabel('相对加载的时间（s）')
    for a,title in zip(aa,['头 20 秒的模型参与','时间差分更新的终端代价','相同起点的加载响应']):
        a.set_title(title,pad=8,fontsize=12.2);a.legend(ncol=2,loc='lower right',bbox_to_anchor=(1,1.001),fontsize=10.5)
    finish(f,'value','权重作用于不同步骤，不需相加为 1。系数有更新只说明发生了学习。单侧制动 24 对中加入价值学习后仅 6 对全程误差降低。')
if __name__=='__main__':
    pathplot();performance();learning();alternative();valueplot();loop();counterexamples()
