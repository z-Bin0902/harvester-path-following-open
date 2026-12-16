"""Figures are generated from the matched raw trajectories and verified tables."""
from common import *
from tables import contenders
sys.path.insert(0,str(P/'experiments/consistency_v9'))
from plots9 import plt,head,ink,gray,mpl,Line2D
from matplotlib.ticker import MaxNLocator
mpl.rcParams.update({'font.size':11,'axes.titlesize':12,'grid.linewidth':.65,'lines.linewidth':1.8})
def header(fig,title,subtitle,ms,ref=False):
    head(fig,title,subtitle,([*['参考路径']] if ref else [])+[names[m] for m in ms],
         (['#172433'] if ref else [])+[colors[m] for m in ms],([':'] if ref else [])+[style.get(m,'-') for m in ms])
def finish(f,n,s):
    f.text(.066,.16/f.get_figheight(),s,fontsize=9.6,color=gray,va='bottom')
    f.savefig(F/(n+'.png'),dpi=172,facecolor='white');plt.close(f)
def sample(co,modes,route=None,seed=3200051):
    q=next(x for x in jobs() if x['cohort']==co and x['seed']==seed and (not route or x['scene']==route))
    return q,{m:mat(file(dict(q,mode=m)),'trace','reference','gates','cuts','additional','result','paramsLog') for m in modes}
def shade(ax):
    ax.axhspan(-5,5,color='#198A67',alpha=.09,lw=0)
    ax.axhline(0,color=gray,lw=.65);ax.axhline(5,color='#289D81',lw=.7,ls=':');ax.axhline(-5,color='#289D81',lw=.7,ls=':')
def show(ax,x,y,m,**kwargs):
    return ax.plot(x,y,color=colors[m],ls=style.get(m,'-'),lw=2 if m=='joint' else 1.55,**kwargs)
def xy(ax,D,bounds,label):
    r=next(iter(D.values()))['reference'];a,b=bounds
    y=r[(r[:,0]>=a)&(r[:,0]<=b)]
    ax.plot(y[:,1],y[:,2],color='#172433',ls=':',lw=2.4,zorder=8)
    for m,d in D.items():
        t=d['trace'];j=t[(t[:,1]>=a)&(t[:,1]<=b)]
        if len(j):show(ax,j[:,4],j[:,5],m)
    ax.set(aspect='equal',xlabel='X（m）',ylabel='Y（m）');ax.set_title(label,pad=8,loc='left')
    ax.xaxis.set_major_locator(MaxNLocator(6));ax.yaxis.set_major_locator(MaxNLocator(5))
def paths(co):
    wheel=co=='wheel';modes=['fixed','mhe','rlhold','rl'] if wheel else ['fixed','mhe','rl','freeze','joint']
    q,D=sample(co,modes,'s969937_r0002' if wheel else None)
    f=plt.figure(figsize=(12,9.2));g=f.add_gridspec(3,2,height_ratios=[1.17,.66,.68],left=.083,right=.97,bottom=.095,top=.81,hspace=.52,wspace=.25)
    title='轮式双 Ω  ·  同一套独立 RL 重新冷启动' if wheel else '硬地加载  ·  割台走过的路径和带符号横偏'
    header(f,title,f"路线 {q['scene']}    /    种子 {q['seed']}    /    上排 XY 等比例，下排左偏为正，浅绿带为 ±5 cm",modes,True)
    gates=D['rl']['gates'];lo=0 if wheel else 2
    for i,label in enumerate(['第一弯','第二弯'] if wheel else ['加载后的第 3 弯','接续的第 4 弯']):
        x=gates[lo+i];xy(f.add_subplot(g[0,i]),D,[x[0]-2,x[-1]+3],label)
    a=f.add_subplot(g[1,:]);b=f.add_subplot(g[2,:]);shade(a);shade(b)
    for j in gates:a.axvspan(j[0],j[-1],color='#6F96B8',alpha=.095,lw=0)
    for m,d in D.items():
        t=d['trace'];show(a,t[:,1],t[:,2]*100,m)
        if wheel:show(b,t[:,0],t[:,2]*100,m)
        elif m in ('rl','freeze','joint'):
            i=switch(q,d)[0];j=t[i-10:i+146];show(b,j[:,0]-t[i,0],j[:,2]*100,m)
    a.margins(x=.005);a.set(xlabel='参考站距（m）',ylabel='横偏（cm）');a.set_title('全程按位置对齐   /   浅蓝区为完整掉头')
    b.set(ylabel='横偏（cm）',xlabel='作业时间（s）' if wheel else '距加载时间（s）')
    if not wheel:b.axvspan(6,20,color='#6F96B8',alpha=.10,lw=0)
    b.margins(x=.005);b.set_title('全程按时间对齐' if wheel else '加载附近放大   /   独立 RL、联合冻结与联合在线，浅蓝区为持续跟踪窗')
    finish(f,'wheel' if wheel else 'path','轮式用实测后轮角，目标纵速 2 m/s。选用按场景名排序后首个四法均完程的种子 3200051 案例。' if wheel else '第三弯入弯后 1.6 m 加载，载荷从 200 kg 变为 2,100 kg。轨迹来自预定清单第一条路线和第一颗种子。')
def longplot():
    ms=['freeze','nomargin','joint']
    f,axs=plt.subplots(3,2,figsize=(12.5,9.5),gridspec_kw={'height_ratios':[1.15,.84,.84]})
    f.subplots_adjust(top=.814,bottom=.10,left=.077,right=.97,hspace=.57,wspace=.22)
    header(f,'连续两弯  ·  同一条路线对调左右方向','路线 23002093    /    种子 3200051    /    第五次进入软地的两次转出，按相对站距对齐',ms,True)
    for i,co in enumerate(['long','mirror']):
        q,D=sample(co,ms);ga=D['joint']['gates'];ax=axs[0,i]
        xy(ax,D,[ga[18,0]-1.5,ga[18,3]+2.5],('原向' if not i else '镜像')+'  /  第 19 弯')
        for j in (0,1):
            h=18+j;ax=axs[j+1,i];a,b,c,l=ga[h];shade(ax);ax.axvspan(c-l,0,color='#e29e4b',alpha=.13,lw=0)
            for m,d in D.items():
                t=d['trace'];y=t[(t[:,1]>=c-3)&(t[:,1]<l+12)];show(ax,y[:,1]-l,y[:,2]*100,m)
            ax.set(xlabel='距完整掉头终点（m）',ylabel='横偏（cm）');ax.set_title(f"第 {h+1} 弯   /   "+('左转' if i==j else '右转'))
            ax.axvline(0,color=gray,ls=':',lw=1);ax.margins(x=.01)
    finish(f,'exits','橙色区从长弧末端到完整掉头终点。绿色为 ±5 cm。相同种子的另一个方向也保留，汇总见逐弯表。')
def speedplot():
    ms=['fixed','mhe','rl','freeze','joint']
    f,ax=plt.subplots(3,1,figsize=(11.8,8.6),sharex=True)
    f.subplots_adjust(top=.78,bottom=.108,left=.09,right=.97,hspace=.40)
    q,D=sample('wave',ms)
    header(f,'纵速波动  ·  滚动阻力和沿车身方向的坡度同时起伏','路线 22000024    /    种子 3200051    /    加载发生在同一位置，扰动按作业时钟施加',ms)
    shade(ax[2])
    for m,d in D.items():
        t=d['trace'];ix=switch(q,d)[0];x=t[:,0]-ix/5
        show(ax[0],x,t[:,40],m)
        if m=='joint':ax[1].step(x,d['additional'][:,1],where='post',color=colors[m])
        if m in ['freeze','joint','rl']:show(ax[2],x,100*t[:,2],m)
    for a,y,title in zip(ax,['纵速（m/s）','目标（m/s）','横偏（cm）'],['各控制器的实际车身纵速','联合在线选择的目标纵速','独立 RL、联合冻结与联合在线的实际误差']):
        a.set(xlim=(-6,32),ylabel=y);a.set_title(title);a.axvline(0,color=gray,ls=':')
        a.axvspan(6,20,color='#6F96B8',alpha=.10,lw=0)
    w=np.concatenate([d['trace'][switch(q,d)[0]-30:switch(q,d)[0]+161,2]*100 for m,d in D.items() if m in ['freeze','joint','rl']])
    ax[2].set_ylim(-max(6,peak(w)*1.1),max(6,peak(w)*1.1));ax[-1].set_xlabel('距加载时间（s）')
    finish(f,'speed','灰色虚线为 200 → 2,100 kg，蓝色区为 6–20 s。坡度幅值 4.5%，周期 13 s。滚阻系数波动幅值 0.020，周期 9 s。')
if __name__=='__main__' and '--path' in sys.argv:
    paths('hard');paths('wheel');longplot();speedplot()
def comparison():
    a=tab('totals');g=tab('shared');n=contenders[::-1]
    a=a[a.cohort=='track'].set_index('mode').loc[n]
    b=g[g.family=='track'].set_index('mode').loc[n]
    total=int(a.n.iloc[0]);same=int(b.n.iloc[0]);turn=int(a.planned.iloc[0])
    fig,ax=plt.subplots(1,3,figsize=(12.8,5.35),sharey=True)
    fig.subplots_adjust(top=.695,left=.139,bottom=.16,right=.985,wspace=.13)
    head(fig,'控制器对比  ·  双履带正常测量、大失配','左、中两列计入所有起跑与未到达的出口。右列仅比较六法共同完程的 '+str(same)+' 个起点，各趟等权。')
    for j,(v,tit,hi) in enumerate([(a.done,'完程数   /   '+str(total)+' 趟',total),(a.kept,'回带数   /   '+str(turn)+' 个出口',turn),(b.whole_cm,'全程 RMS   /   cm',b.whole_cm.max())]):
        z=ax[j];y=np.arange(len(v));z.barh(y,v,color=[colors[m] for m in n],height=.55)
        for k,h in enumerate(v):
            z.text(h+hi*.032,k,f'{h:.2f}' if j==2 else str(int(h)),va='center',ha='left',weight='bold',fontsize=11,color=ink)
        z.set_yticks(y,[names[m] for m in n]);z.set_xlim(0,hi*1.26)
        z.set_title(tit,pad=13);z.spines[['bottom','left']].set_visible(False);z.tick_params(length=0,pad=8)
        z.set_xticks([]);z.grid(False);z.axvline(0,color='#bac9d1')
    finish(fig,'performance','冻结组先在线学习 60 s（300 次交互）。独立 RL 从首拍控制，联合控制同时使用 MHE-MPC 和调速。回带要求掉头结束后 6 s 窗末连续 1 s 在 ±5 cm 内。')
def learning():
    curves=tab('learning');e=tab('exam_groups')
    fig,axes=plt.subplots(2,2,figsize=(12.3,8),sharex=True)
    fig.subplots_adjust(left=.085,bottom=.125,right=.965,top=.767,hspace=.34,wspace=.22)
    header(fig,'在线学习  ·  预测变准后，割台能否跟得更稳','每列 4 条路线 × 3 颗种子。上排用未参与训练的 156 个起点考查 1 s 预测，下排用闭环仿真轨迹。',['rlhold','rl','freeze','joint'])
    for col,(co,modes) in enumerate([('hard',['rlhold','rl']),('soft',['freeze','joint'])]):
        for row,k in enumerate(['RMS_cm','actual_cm']):
            a=axes[row,col];a.set_title(('硬地加载   /   独立 RL' if not col else '软地加载   /   联合控制')+('，预测误差' if row==0 else '，实际横偏'))
            a.set(xlim=(0,20),ylabel='预测 RMS（cm）' if row==0 else '横偏 RMS（cm）')
            a.axhline(5,ls=':',lw=1.2,color=gray)
            for m in modes:
                sub=curves[(curves.cohort==co)&(curves['mode']==m)]
                v=sub.pivot(index='elapsed_s',columns=['route','seed'],values=k)
                assert v.shape==(101,12)
                y=v.mean(1) if row==0 else np.sqrt((v**2).mean(1))
                show(a,v.index,y,m)
            if row==1:a.set_xlabel('变化后时间（s）    /    交互次数');a.set_xticks([0,4,8,12,16,20],['0 / 0','4 / 20','8 / 40','12 / 60','16 / 80','20 / 100'])
            a.set_ylim(bottom=0)
    finish(fig,'learning','上排先逐趟计算 RMS 再取均值，下排为同一相对时刻 12 趟横偏的均方根。灰线为 5 cm。不同列的底盘工况、预测器不同，只在列内比较。')
def values():
    f,a=plt.subplots(2,2,figsize=(12.1,7.4),sharex=True)
    f.subplots_adjust(left=.088,right=.97,top=.75,bottom=.13,wspace=.22,hspace=.35)
    ms=['rlhold','rl','rlmodel'];q,D=sample('hard',ms)
    header(f,'独立 RL  ·  响应和价值何时更新','硬地加载    /    路线 22000024    /    种子 3200051    /    每 0.2 s 接收一次新响应',ms)
    for m,d in D.items():
        t=d['trace'];x=t[:,0];idx=x<=181
        for ax,y in zip(a.flat,[t[:,27],t[:,28],np.linalg.norm(d['paramsLog'][:,18:34],axis=1),t[:,2]*100]):
            show(ax,x[idx],y[idx],m)
    for ax,label in zip(a.flat,['累计慢响应重估（次）','累计价值更新（次）','价值权重的二范数','割台带符号横偏（cm）']):
        ax.axvline(60,color=gray,ls=':',lw=1.2);ax.axvline(switch(q,D['rl'])[0]/5,color='#AF690C',ls=':',lw=1.2)
        ax.set_title(label);ax.set(xlim=(0,180))
    for ax in a[-1]:ax.set_xlabel('作业时间（s）')
    finish(f,'values','灰线为 60 s 冻结点，棕线为在线组加载时刻。慢响应每 10 拍重估，快速修正每拍更新。权重范数仅表示参数变化，不能代表跟踪质量。')
def diagnosis():
    g=tab('groups');ms=['freeze','servo','nomargin','expected','nomemory','joint'];ms2=ms[1:]
    f,axs=plt.subplots(2,2,figsize=(12.5,8));f.subplots_adjust(left=.15,right=.965,top=.80,bottom=.12,wspace=.42,hspace=.42)
    head(f,'联合控制  ·  硬地转出、软地连续两弯和时间代价','每个方向、每个工况各 12 个配对起点。下排只比较共同完程的调速与记忆消融，左右方向分别计算。')
    for j,(co,met,title) in enumerate([('hard','t3out','硬地第 3 弯转出 RMS（cm）'),('hard','seconds','硬地全程用时（s）'),('long','t19','原向软地转出 RMS（cm）'),('mirror','t19','镜像软地转出 RMS（cm）')]):
        a=axs.flat[j];modes=(ms if j<2 else ms2)[::-1];q=g[g.cohort==co].set_index('mode').loc[modes];y=np.arange(len(q))
        a.grid(axis='y',visible=False);a.set_title(title,pad=9)
        if j<2:
            x=q[met].to_numpy();lo=0 if not j else int(x.min())-2;span=max(x)-lo
            a.hlines(y,lo,x,color='#CEDCE1');a.scatter(x,y,c=[colors[m] for m in modes],s=63,zorder=4)
            for i,v in enumerate(x):a.text(v+span*.044,i,f'{v:.2f}' if not j else f'{v:.1f}',va='center',fontsize=10)
            a.set_xlim(lo,max(x)+.23*span)
        else:
            a.hlines(y,q.t19,q.t20,color='#BDCCD4');a.scatter(q.t19,y,color='#057865',label='第 19 弯',s=56,zorder=4)
            a.scatter(q.t20,y,color='#C35425',marker='D',label='第 20 弯',s=42,zorder=4)
            a.set_xlim(0,max(q.t19.max(),q.t20.max())*1.09)
            a.legend(ncol=2,loc='lower left',bbox_to_anchor=(.02,1.10),fontsize=9.5)
        a.set_yticks(y,[names[m] for m in modes]);a.tick_params(axis='y',length=0,pad=6)
    finish(f,'mechanism','转出取长弧结束至完整掉头结束。仅滑移反馈保留共同带速补偿，目标固定为 2 m/s。两种余量代价分别按最坏时点和平均时点评估。')
if __name__=='__main__' and '--path' not in sys.argv:
    paths('hard');paths('wheel');longplot();speedplot();comparison();learning();values();diagnosis()
