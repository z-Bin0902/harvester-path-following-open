"""All plots use paired archived runs, signed left-positive header errors and SI units."""
from data10 import *
from plots9 import plt,head,export as unused,blue,green,gold,purple,gray,red,ink,MaxNLocator,Line2D
F.mkdir(exist_ok=True)
core=['sync','direct','observer','flat10','deep']
COL=dict(sync=blue,direct=purple,observer=gold,flat10=red,deep=green,fixed10=gray,trust='#02668b',reserve='#b04624',recover='#007a59')
NAMES=dict(sync='V8.1',direct='V9',observer='状态预测 1 s',flat10='无驱动记忆 2 s',deep='V10 · 2 s',fixed10='固定衰减 2 s',trust='V10.1',reserve='V10.2',recover='V10.3')
def export(fig,name,note):
    fig.text(.066,.19/fig.get_figheight(),note,fontsize=9.6,color=gray,va='bottom')
    fig.savefig(F/(name+'.png'),dpi=160,facecolor='white');plt.close(fig)
def get(k,r,seed,p,m):
    if m=='trust' and k not in ('confirm','hardtest','retest'):k='plus'+k
    if m=='recover' and k!='retest':k='redo'+k
    if m=='reserve' and k not in ('hardtest','retest'):k='safe'+k
    return load(path(next(q for q in jobs(k) if q['route']==r and q['seed']==seed and q['mode']==m and q['pattern']==p)))
def track(k='load',route=13500230,seed=2170259,pat='AHA',name='load',ms=('sync','direct','observer','deep')):
    switch=k not in ('long','mirror');title='硬地加载后的持续跟踪' if pat=='AHA' else '进入软地后的快速适应'
    if not switch:title='末次软地两弯转出   /   '+('镜像' if k=='mirror' else '原向')
    fig,axes=plt.subplots(4,2,figsize=(12.2,10.6),gridspec_kw={'height_ratios':[1.6,1.15,1,1]})
    fig.subplots_adjust(left=.091,right=.97,bottom=.1,hspace=.55,wspace=.23,top=.807)
    head(fig,title,f'路线 {route}，种子 {seed}。上排为等比例割台实际 XY，左偏为正。'+('分开查看前 10 s 和随后 10 s。' if switch else '蓝色阴影为长弧结束至掉头结束。'),
        ['参考路径']+[NAMES[m] for m in ms],[gray]+[COL[m] for m in ms],['--']+['-']*len(ms))
    for m in ms:
        d=get(k,route,seed,pat,m);t=d['trace'];g=d['reference'];b=switches(d['job'],d)[0]
        for j in range(2):
            a=axes[:,j]
            if switch:
                i=np.arange(b+50*j,b+50*j+51)
                u=t[i,0]-t[b,0];l=(g[:,0]>=t[i[0],1])&(g[:,0]<=t[i[-1],1])
                if m==ms[0]:
                    a[0].set_title(['前 10 s','第 10–20 s'][j]);a[1].axhspan(-5,5,color='#e3f2ec')
                xlabel='切换后时间（s）'
            else:
                h=18+2*(pat[0]=='B')+j;y=d['gates'][h];ell=y[3]-y[2]
                i=(t[:,1]>=y[2]-6.4)&(t[:,1]<=y[3]+4);l=(g[:,0]>=y[2]-6.4)&(g[:,0]<=y[3]+4)
                u=t[i,1]-y[2];xlabel='距长弧结束的站距（m）'
                if m==ms[0]:
                    a[0].set_title(f'全程第 {h+1} 弯   ·   '+(['左转','右转'][j^int(k=='mirror')]))
                    for ax in a[1:]:ax.axvspan(0,ell,color='#e1ecf5',zorder=-2)
            if m==ms[0]:
                a[0].plot(*g[l,1:3].T,ls='--',color=gray,lw=1.1,zorder=7);a[0].set_aspect('equal',adjustable='box')
                a[0].set_xlabel('X（m）');a[0].set_ylabel('Y（m）');a[3].set_xlabel(xlabel);a[1].axhline(0,lw=.6,color=gray)
            a[0].plot(*t[i,4:6].T,color=COL[m],lw=1.7)
            for ax,w,lab in zip(a[1:],[t[i,2]*100,t[i,15],t[i,40]],['割台横偏（cm）','实发半差（m/s）','车速（m/s）']):
                ax.plot(u,w,lw=1.7,color=COL[m]);ax.set_ylabel(lab);ax.margins(x=0)
    export(fig,name,'绿底为 ±5 cm，6–20 s 连续在带要求全部 71 点达标。各面板单独缩放。' if switch else '横偏、半差、车速各自缩放。规划器只从实发命令和测量学习，弯号与长弧终点只在评分时使用。')
def bars(ax,x,groups,labels,modes,title,metric='割台横偏 RMS（cm）',note=''):
    ax.set_title(title,pad=12);ax.set_ylabel(metric);ax.grid(axis='x',visible=False)
    w=.72/len(modes);loc=np.arange(len(groups));hi=0
    for j,m in enumerate(modes):
        vals=[x.loc[(g,m),c] for g,c in groups];hi=max(hi,max(vals))
        rect=ax.bar(loc+(j-(len(modes)-1)/2)*w,vals,w*.91,color=COL[m],zorder=3)
        ax.bar_label(rect,labels=[f'{v:.2f}' for v in vals],padding=3,color=COL[m],fontsize=10.1,fontweight='bold')
    ax.set_xticks(loc,labels);ax.set_ylim(0,hi*1.28);ax.yaxis.set_major_locator(MaxNLocator(5))
    if note:ax.text(.98,.95,note,ha='right',va='top',fontsize=9.6,color=gray,transform=ax.transAxes)
def performance():
    a=tab('groups').set_index(['group','mode']);z=tab('changes');ms=['direct','deep','trust']
    fig,ax=plt.subplots(2,2,figsize=(12.5,8.85));fig.subplots_adjust(left=.085,right=.968,top=.765,bottom=.11,wspace=.23,hspace=.48)
    head(fig,'连续两弯转出与换地后的跟踪精度','双履带仿真，正常测量。每趟冷启动，按路线与种子配对。柱高为逐趟 RMS 的均值，越低越好。',[NAMES[m] for m in ms],[COL[m] for m in ms])
    for j,(g,t) in enumerate([('long','原向'),('mirror','镜像')]):
        b=z[(z.group==g)&(z.base=='direct')].set_index('mode')
        bars(ax[0,j],a,[(g,'last_out_cm'),(g,'last_second')],['第一弯 · '+['左转','右转'][j],'第二弯 · '+['右转','左转'][j]],ms,t+'末次软地转出   /   每法 24 趟',
             note='两弯同时优于 V9   '+str(int(b.loc['deep','both']))+'/24、'+str(int(b.loc['trust','both']))+'/24')
    for j,(g,t) in enumerate([('confirm_ABA','进入软地'),('confirm_AHA','硬地加载')]):
        counts='、'.join(f"{int(a.loc[(g,m),'stable'])}/12" for m in ms)
        bars(ax[1,j],a,[(g,'new6'),(g,'rms620')],['0–6 s','6–20 s'],ms,t+'   /   独立确认，每法 12 趟',note='6–20 s 持续在带   '+counts)
    export(fig,'performance','转出从长弧末端算至掉头结束。持续在带要求 6–20 s 全 71 点在 ±5 cm 内。图内计数按图例顺序排列，各面板独立缩放。')
def sustained():
    a=tab('groups').set_index(['group','mode']);ms=['direct','trust','reserve']
    fig,ax=plt.subplots(2,2,figsize=(12.5,8.85));fig.subplots_adjust(left=.085,right=.968,top=.765,bottom=.11,wspace=.23,hspace=.5)
    head(fig,'转向晚一拍的风险能否帮助选择车速','追加四条未见急转路线，同起点、同约束，每种工况每法 12 趟。下排给出持续在带趟数和整趟工时。',[NAMES[m] for m in ms],[COL[m] for m in ms])
    for j,(g,t) in enumerate([('hardtest_AHA','硬地加载'),('hardtest_ABA','进入软地')]):
        bars(ax[0,j],a,[(g,'new6'),(g,'rms620')],['0–6 s','6–20 s'],ms,t+'   /   逐趟横偏 RMS 均值')
    for i,(c,t,unit) in enumerate([('stable','6–20 s 全窗持续在带','达标趟数（共 12 趟）'),('duration_s','整趟平均用时','作业时间（s）')]):
        b=ax[1,i];b.grid(axis='x',visible=False);b.set_title(t,pad=10);b.set_ylabel(unit)
        for j,m in enumerate(ms):
            vals=[a.loc[(g,m),c] for g in ['hardtest_AHA','hardtest_ABA']]
            bars0=b.bar(np.arange(2)+(j-1)*.245,vals,.22,color=COL[m])
            b.bar_label(bars0,labels=[(str(int(v)) if not i else f'{v:.1f}') for v in vals],padding=3,color=COL[m],fontsize=10.5,weight='bold')
        b.set_xticks([0,1],['硬地加载','进入软地']);b.set_ylim(0,14 if not i else 1.1*b.get_ylim()[1]);b.yaxis.set_major_locator(MaxNLocator(6,integer=True))
    export(fig,'sustained','V10.2 对每档速度比较正常执行与晚一拍执行的代价。车上未施加额外延时。持续在带要求 71 点都在 ±5 cm 内。')
def paired():
    fig,ax=plt.subplots(1,2,figsize=(12.4,8.8));fig.subplots_adjust(left=.185,right=.96,top=.803,bottom=.12,wspace=.26)
    head(fig,'哪几条路线能同时改善两次转出','V10.1 减 V9。色块中的数为逐对差（cm），绿色表示误差降低。每行左右两图共用噪声、车辆和地面顺序。')
    from matplotlib.colors import LinearSegmentedColormap
    cmap=LinearSegmentedColormap.from_list('paired',['#00675f','#cbe7dd','#f2f5f6','#f1dacd','#bb4f33'])
    y=tab('pairs').query("mode=='trust' and base=='direct'")
    for j,g in enumerate(['long','mirror']):
        a=ax[j];x=y[y.group==g].sort_values(['route','pattern','seed'])
        v=x[['last_out_cm','last_second','last_pair']].to_numpy()
        a.imshow(v,aspect='auto',vmin=-.95,vmax=.95,cmap=cmap);a.grid(False)
        a.set_title(['原向    /    左转后右转','镜像    /    右转后左转'][j],pad=13)
        a.set_xticks([0,1,2],['第一弯','第二弯','合并 RMS']);a.xaxis.tick_top()
        a.set_yticks(np.arange(len(x)),[f"{r.route}    {r.pattern[0]}    {r.seed}" if j==0 else '' for _,r in x.iterrows()],fontsize=9)
        for i,row in enumerate(v):
            if i and not i%3:a.axhline(i-.5,lw=1.1 if i%6 else 2,color='white')
            for c,b in enumerate(row):a.text(c,i,f'{b:+.3f}',ha='center',va='center',fontsize=9.1,color='white' if abs(b)>.72 else ink)
        a.set_xlabel('两弯同时下降   '+str(int(x.both.sum()))+'/24',labelpad=9)
    export(fig,'paired','行标签依次为路线、起始地面和种子。A 为硬地轻载，B 为软地重载。色阶在 ±0.95 cm 处饱和，数值保留原差。')
def branchplot():
    z=tab('branch_groups');ms=['trust','static','stage','joint','slow','light']
    labs=['V10.1','状态不递推','只用首轮计划','三档各自复算','固定 1.8 m/s','保持轻载']
    c=[COL['trust'],purple,gray,green,gold,'#478bbf']
    fig,a=plt.subplots(2,2,figsize=(12.4,8.8));fig.subplots_adjust(left=.155,right=.96,top=.822,bottom=.105,wspace=.40,hspace=.29)
    head(fig,'从相同的历史和车辆状态出发，换一个决定','硬地加载后第三弯的转出。每格 12 个配对起点，包含原本通过的案例。只改变对应因素，分支继续按实发命令闭环学习。')
    for i,(k,n) in enumerate([('confirm','确认组'),('plussharp','急转组')]):
        x=z[(z.cohort==k)&(z.target=='H')].set_index('branch').loc[ms]
        for j,(col,label) in enumerate([('out_cm','割台横偏 RMS（cm）'),('delta_exit_s','到掉头结束的用时变化（s）')]):
            ax=a[i,j];vals=x[col];ax.set_title(n+'   /   '+label,pad=10);ax.grid(axis='y',visible=False)
            h=ax.barh(np.arange(len(ms)),vals,color=c,height=.62);ax.invert_yaxis()
            ax.bar_label(h,labels=[f'{u:.2f}' if j==0 else f'{u:+.3f}' for u in vals],padding=4,fontsize=10)
            ax.set_xlim((0,3.5) if not j else (-.58,1.97));ax.set_yticks(np.arange(len(ms)),labs,fontsize=9.8);ax.axvline(0,color=gray,lw=.8)
    export(fig,'intervention','同一站距的转出 RMS 排除了慢行时 20 s 观察窗截短造成的假改善。固定中档和去除载荷均为离线诊断干预。')
def learning():
    x=tab('confirm_bench');ms=['direct','deep','trust']
    fig,ax=plt.subplots(2,2,figsize=(12.3,8.7));fig.subplots_adjust(left=.09,right=.965,top=.765,bottom=.11,wspace=.22,hspace=.46)
    head(fig,'模型何时学准，割台何时走稳','独立确认组，每法每工况 12 趟。上排用独立驾驶信号检验 1 s 横向位移预测，下排为实际跟踪。',[NAMES[m] for m in ms],[COL[m] for m in ms])
    y=tab('confirm_series')
    for j,(g,lab) in enumerate([('B','进软地'),('H','硬地加载')]):
        for m in ms:
            v=x[(x.target==g)&(x['mode']==m)].groupby('sec').rms_cm.median()
            a=y[(y.target==g)&(y['mode']==m)].groupby('sec').ey_cm.apply(lambda z:rms(z.to_numpy()))
            ax[0,j].plot(v.index,v.values,color=COL[m]);ax[1,j].plot(a.index,a.values,color=COL[m])
        for i in [0,1]:
            v=ax[i,j];v.set_title(lab+'    /    '+['预测 RMS 的逐时刻中位数','横偏的逐时刻跨趟 RMS'][i],pad=9);v.set_xlabel('变化后时间（s）');v.set_ylabel(['位移误差（cm）','横偏（cm）'][i])
            v.axhline(5,ls='--',lw=1.1,color=gray);v.margins(x=0);v.set_ylim(bottom=0);v.set_xticks(range(0,21,4));v.axvspan(6,20,color='#e8f5ef',zorder=-3)
    export(fig,'learning','预测确认按每趟独立计算，前 10 s 内连续 6 个时点过线。跨趟 RMS 不等于单趟持续通过率。阴影为 6–20 s。')
def response():
    x=tab('response_groups');ms=['direct','flat10','fixed10','deep','static'];names=['V9 响应模型','无驱动记忆','固定衰减','V10 递推','冻结内部状态'];col=[purple,red,gray,green,gold]
    fig,ax=plt.subplots(2,2,figsize=(12.5,8.6));fig.subplots_adjust(left=.085,right=.96,top=.77,bottom=.11,wspace=.24,hspace=.46)
    head(fig,'同一前缀下，预测计划与预测改令的效果','上排为原向末次软地第一弯的 552 个起点，下排为硬地加载 6–20 s 的 432 个起点。逐趟求 RMS 后取平均。',names,col)
    for i,(k,p,t) in enumerate([('long','first','软地第一弯'),('load','following','硬地加载')]):
        for j,(v,name) in enumerate([('plan_cm','复算计划'),('diff_cm','复算计划减保持半差')]):
            a=ax[i,j]
            for m,c in zip(ms,col):
                z=x[(x.cohort==k)&(x.phase==p)&(x.model==m)].sort_values('seconds');a.plot(z.seconds,z[v],color=c,lw=2)
            a.set_title(t+'    /    '+name,pad=10);a.set_ylabel('割台横移预测 RMS（cm）');a.set_xlabel('预测时长（s）');a.set_ylim(bottom=0);a.margins(x=0);a.set_xticks([.2,.6,1,1.4,1.8,2])
    export(fig,'response','每个起点沿相同的共同带速命令分叉。V9 在 1 s 后为外推诊断，不代表其在线预测时长。软地 24 趟，加载 12 趟。')
def force():
    from response10 import analyze
    q=next(q for q in jobs('long') if q['mode']=='deep' and q['pattern'][0]=='A' and q['route']==12505197 and q['seed']==2104153)
    ix,phase,U,y,F0,dbg=analyze(q,True);d=load(path(q));t=d['trace']
    j=np.flatnonzero(phase=='first');j=j[np.argmin(abs(t[ix[j],1]-d['gates'][18,2]))];s=np.arange(1,11)/5
    fig,ax=plt.subplots(2,2,figsize=(12.4,8.6));fig.subplots_adjust(left=.095,right=.96,top=.765,bottom=.11,wspace=.23,hspace=.48)
    names=['仿真真值','V10 递推','固定衰减','冻结内部状态'];cols=[ink,green,purple,gold];ls=['-','--','-.',':']
    head(fig,'同一内部状态下，维持和改变转向会发生什么','原向路线 12505197，种子 2104153。取最接近第 19 弯长弧终点的采样。驱动力的单位换算只在离线评估中使用。',names,cols,ls)
    for col,(b,name) in enumerate([(2,'保持当前半差'),(1,'复算后的转向计划')]):
        h=F0[j,b];fr=[h]+[dbg[m][1][j,b] for m in ['deep','fixed10','static']]
        yy=[y[j,b]]+[dbg[m][0][j,b] for m in ['deep','fixed10','static']]
        for k,c in enumerate(cols):
            ax[0,col].plot(s,fr[k][:,1]-fr[k][:,0],color=c,ls=ls[k],lw=2.3)
            ax[1,col].plot(s,yy[k],color=c,ls=ls[k],lw=2.3)
        for i in [0,1]:
            a=ax[i,col];a.set_title(name+'    /    '+['驱动力差','割台横移'][i],pad=9);a.set_xlabel('分叉后时间（s）')
            a.set_ylabel(['右减左驱动力（kN）','相对原航向的横移（cm）'][i]);a.margins(x=0);a.set_xticks([.2,.6,1,1.4,1.8,2])
    export(fig,'force','真值不进入学习或决策。图中的横移相对分叉时航向，区别于相对参考线的横偏。两条动作的共同带速序列完全相同。')
def recovery():
    x=tab('groups').set_index(['group','mode']);ms=['direct','trust','reserve','recover']
    fig,ax=plt.subplots(2,2,figsize=(12.9,8.9));fig.subplots_adjust(left=.082,right=.97,top=.77,bottom=.115,wspace=.195,hspace=.49)
    head(fig,'新急转路线上的控制器性能','最后一组独立验证，每法每工况 4 条路线 × 3 个种子。上排比较割台横偏，下排比较持续通过与作业耗时。',[NAMES[m] for m in ms],[COL[m] for m in ms])
    for j,(g,t) in enumerate([('retest_AHA','硬地加载'),('retest_ABA','进入软地')]):
        bars(ax[0,j],x,[(g,'new6'),(g,'rms620')],['0–6 s','6–20 s'],ms,t+'   /   横偏 RMS 均值')
    for i,(c,t,unit) in enumerate([('stable','6–20 s 连续在带','达标趟数（共 12 趟）'),('duration_s','整趟平均工时','仿真时间（s）')]):
        b=ax[1,i];b.grid(axis='x',visible=False);b.set_title(t,pad=10);b.set_ylabel(unit)
        for j,m in enumerate(ms):
            vals=[x.loc[(g,m),c] for g in ['retest_AHA','retest_ABA']]
            rect=b.bar(np.arange(2)+(j-1.5)*.205,vals,.19,color=COL[m])
            b.bar_label(rect,labels=[str(int(v)) if not i else f'{v:.1f}' for v in vals],padding=3,color=COL[m],fontsize=9.6,weight='bold')
        b.set_xticks([0,1],['硬地加载','进入软地']);b.set_ylim(0,14 if not i else 1.1*b.get_ylim()[1]);b.yaxis.set_major_locator(MaxNLocator(6,integer=True))
    export(fig,'recovery','V10.1 按历史覆盖度调整远期预测。V10.2 考虑整段延迟，V10.3 允许受限追赶。持续通过要求 71 个采样点都在 ±5 cm 内。')
def transfer():
    x=tab('groups').set_index(['group','mode']);ms=['direct','trust','reserve','recover']
    fig,ax=plt.subplots(2,2,figsize=(12.9,8.9));fig.subplots_adjust(left=.083,right=.97,top=.765,bottom=.11,wspace=.21,hspace=.49)
    head(fig,'调速改善了重载转出，能否同时改善连续两弯','同一批 22 弯复查，固定硬地起步。每方向每法 4 条路线 × 3 个种子。上排最后一次软地的两个转出，下排全程。',[NAMES[m] for m in ms],[COL[m] for m in ms])
    gs=['return_'+k+'_ABABABABABA' for k in ['long','mirror']]
    for j,(g,n) in enumerate(zip(gs,['原向','镜像'])):
        bars(ax[0,j],x,[(g,'last_out_cm'),(g,'last_second')],['第一弯 · '+['左转','右转'][j],'第二弯 · '+['右转','左转'][j]],ms,n+'   /   逐弯转出')
    bars(ax[1,0],x,[(g,'whole_RMS_cm') for g in gs],['原向','镜像'],ms,'全程横偏 RMS 均值')
    a=ax[1,1];a.grid(axis='x',visible=False);a.set_title('相对 V9 多用的时间',pad=12);a.set_ylabel('整趟用时差（s）')
    for j,m in enumerate(ms):
        v=[x.loc[(g,m),'duration_s']-x.loc[(g,'direct'),'duration_s'] for g in gs]
        b=a.bar(np.arange(2)+(j-1.5)*.2,v,.185,color=COL[m]);a.bar_label(b,labels=[f'{i:.1f}' for i in v],padding=4,color=COL[m],weight='bold',fontsize=9.6)
    a.set_xlim(-.52,1.52);a.set_ylim(-8,57);a.axhline(0,color=gray,lw=.6)
    a.set_xticks([0,1],['原向','镜像'])
    export(fig,'transfer','每种方法每个方向均为 12/12 完程，264/264 出口联合通过。这里的 12 趟是完整 24 趟集合的子集，不能重复计数。')
def main():
    track('confirm',17015251,2503103,'AHA','load',('direct','deep','trust','reserve'))
    track('confirm',16805214,2503103,'ABA','soft',('direct','deep','trust','reserve'))
    track('mirror',12400349,2081931,'ABABABABABA','exit_mirror',('direct','deep','trust','reserve'))
    track('long',12505197,2104153,'ABABABABABA','exit_long',('direct','deep','trust','reserve'))
    track('hardtest',18501585,2683019,'AHA','new_load',('direct','trust','reserve'))
    track('hardtest',18501585,2683019,'ABA','new_soft',('direct','trust','reserve'))
    track('retest',19800259,2938007,'AHA','retest_load',('direct','trust','reserve','recover'))
    track('retest',19800259,2938007,'ABA','retest_soft',('direct','trust','reserve','recover'))
    track('hardtest',18650657,2712287,'ABA','early',('direct','trust','reserve','recover'))
    performance();sustained();recovery();transfer();learning();paired();branchplot();response();force()
if __name__=='__main__':main()
