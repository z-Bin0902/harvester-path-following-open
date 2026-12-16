from plots11 import *
def intervention():
    data=tab('intervention')
    f,ax=plt.subplots(3,2,figsize=(12.5,8.9),sharex='col')
    f.subplots_adjust(top=.80,bottom=.108,left=.087,right=.966,hspace=.45,wspace=.24)
    head(f,'同状态分叉  ·  让共同带速命令暂缓上升 1 秒','左列为起伏加载组中原先越界的一趟，右列为同一路线与种子的平地软土。路线 22000024，种子 3200101。',['正常联合控制','仅仿真暂缓升速'],['#037865','#C7532B'],['-','--'])
    for c,co in enumerate(['wave','soft']):
        row=data[(data.cohort==co)&(data.route==22000024)&(data.seed==3200101)].iloc[0]
        f1=H/row.raw;f0=H/row.raw.replace('intervention/','')
        for i,source in enumerate([f0,f1]):
            t=mat(source,'trace')['trace'];a=t[:,0]-row.fork_s;j=(a>=-1.5)&(a<=4.5)
            for h,y in enumerate([t[:,2]*100,t[:,40],t[:,42:44].mean(1)]):
                ax[h,c].plot(a[j],y[j],color=['#037865','#C7532B'][i],ls=['-','--'][i],lw=2)
        for h,k in enumerate(['割台横偏（cm）','实际纵速（m/s）','共同带速命令（m/s）']):
            z=ax[h,c];z.axvspan(0,1,color='#DF9A1B',alpha=.12,lw=0);z.set_title(scene[co]+'  /  '+k);z.margins(x=.01)
        shade(ax[0,c]);ax[2,c].set_xlabel('距分叉时间（s）')
    finish(f,'intervention','橙色区内只约束共同带速命令不增加，转向和其他反馈继续更新。以真实站距触发，仅用于辨别机制。')
def failure():
    modes=['rlhold','rl','joint'];q,D=sample('mirror',modes,'r23150583')
    f=plt.figure(figsize=(12,7.8));g=f.add_gridspec(2,2,left=.082,right=.967,top=.77,bottom=.12,wspace=.25,hspace=.51)
    header(f,'独立 RL 中止  ·  镜像路线 23150583','种子 3200051    /    另外两颗种子也在 198.6 s 中止。曲线到中止时截止。',modes,True)
    gates=D['rl']['gates'];end=D['rl']['trace'][-1,1];h=np.argmin(abs(gates[:,3]-end));a,b,c,l=gates[h]
    xy(f.add_subplot(g[0,0]),D,[a-4,l+4],f'第 {h+1} 弯  /  等比例 XY')
    for k,(row,col,y,ylabel) in enumerate([(0,1,2,'横偏（cm）'),(1,0,15,'带速半差命令（m/s）'),(1,1,40,'车身纵速（m/s）')]):
        ax=f.add_subplot(g[row,col])
        for m,d in D.items():
            t=d['trace'];j=(t[:,1]>=a-4)&(t[:,1]<=l+8);show(ax,t[j,1]-l,t[j,y]*(100 if y==2 else 1),m)
        ax.set_xlabel('距完整掉头终点（m）');ax.set_title(ylabel);ax.axvspan(c-l,0,color='#df952e',alpha=.11,lw=0)
    finish(f,'failure','橙色为转出区。可完成的轨迹也可能偏差很大。两种独立控制的目标均为 2 m/s，联合控制还会按预测调整车速。')
if __name__=='__main__':intervention();failure()
