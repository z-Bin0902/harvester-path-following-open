from fig12 import *
def bends():
    rows=[]
    for j in manifest('test'):
        if j['cohort'] not in ('long','mirror'):continue
        d=mat(path(j),'reference','gates','trace')
        t=d['trace'];g=d['gates'];ref=d['reference'];s=t[:,1]
        for i in [18,19]:
            f=(s>=g[i,2])&(s<g[i,3]);sign=np.sign(np.interp(g[i,1]+1,ref[:,0],ref[:,4]))
            rows.append(dict(key(j),turn=i+1,direction='左转' if sign>0 else '右转',rms_cm=rms(100*t[f,2]),
                speed=t[f,40].mean(),peak_cm=peak(100*t[f,2]),slew=sum(abs(t[f,45])>=.105-1.e-8)))
    df=write('direction',rows);p=df.pivot(index=ID+['direction','turn'],columns='mode',values='rms_cm')
    d=[]
    for m in dual[1:]:
        for field in ['direction','scene','seed','cohort']:
            for code,v in p.groupby(field):
                delta=v.linked-v[m]
                d.append(dict(reference=m,by=field,key=code,n=len(v),wins=sum(delta<0),linked=v.linked.mean(),other=v[m].mean(),delta=delta.mean()))
    print(write('bend_effect',d).query("by=='direction'").round(4).to_string(index=False))
    f=frame('把转出方向对齐后，左右弯的收益不同','原向和镜像各 12 趟。每趟取末次软地的第 19、20 弯。每种方向 24 个转出段，按实际曲率正负划分。',6.94,['separate','split','linked'])
    g=f.add_gridspec(1,2,wspace=.19,left=.082,right=.965,top=.694,bottom=.191)
    for i,b in enumerate(['左转','右转']):
        a=f.add_subplot(g[0,i]);u=p.xs(b,level='direction')
        mm=['separate','split','linked']
        a.set(xlim=(-.46,2.46),ylim=(0,1.45),xticks=range(3),xticklabels=['恒定目标\n独立调速','预留余量\n独立调速','预留余量\n联合规划'])
        a.set_title(f'{b}转出  ·  联合规划优于恒定目标 {sum(u.linked<u.separate)}/24',pad=10,loc='left')
        a.set_ylabel('横偏均方根误差（cm）')
        for j,m in enumerate(mm):
            v=u[m].mean();a.bar(j,v,width=.60,color=colors[m])
            a.text(j,v+.035,f'{v:.3f}',ha='center',color=colors[m],weight='bold',fontsize=13)
    finish(f,'direction','三种方法均使用物理模型和在线学习。恒定目标为 2 m/s。预留余量让调速器在转向变化快时降低目标速度。')
def fork():
    D={};cols=['linked','hold_rl','hold_drive','change_ref']
    for m,co,lab in [('hold_rl','#A24D2A','暂停强化学习和调速斜率更新'),('hold_drive','#8855a6','暂停追加驱动模型样本'),('change_ref','#4175B6','改用平均需求预减速')]:
        labels[m]=lab;colors[m]=co
    style.update(hold_drive='--',change_ref='-.')
    for m in cols:
        z=H/'runs'/('test' if m=='linked' else 'forks')/'mirror/r26002560/4511111'/m/'trajectory.mat'
        d=mat(z,'trace','cuts','additional','drive');t=d['trace'];i=np.argmax(t[:,1]>=d['cuts'][0])
        D[m]=t[i-5:i+101]
    f=frame('同一段历史，换一种更新方式会怎样','镜像长路 26002560，种子 4511111。首次进入重载软地。0 秒的命令相同，0.2 秒开始改变一种计算方式。',8.4,cols)
    grid=f.add_gridspec(3,1,left=.094,right=.97,top=.735,bottom=.11,hspace=.60,height_ratios=[1.4,1,1])
    for j,(k,mul,cap,unit) in enumerate([(2,100,'实际割台横偏，左偏为正','横偏（cm）'),(15,1,'下发的左右履带速度半差','半差（m/s）'),(40,1,'车身实际纵向速度','速度（m/s）')]):
        a=f.add_subplot(grid[j])
        if k==2:shade(a)
        for m in cols[::-1]:
            v=D[m];show(a,v[:,0]-v[5,0],mul*v[:,k],m)
        a.axvline(.2,ls=':',lw=1,c=gray);a.axvspan(6,20,color='#365995',alpha=.04)
        a.set(xlim=(-1,20),xticks=range(0,21,2),ylabel=unit)
        a.set_title(cap,pad=5,loc='left')
        if j==2:a.set_xlabel('首次加载后经过时间（s）')
    finish(f,'fork','本图取主控制器最大峰值所在的一趟。分叉时刻来自仿真器，专用于因果诊断。停更后仍接收测量并调用历史知识。')
if __name__=='__main__':bends();fork()
