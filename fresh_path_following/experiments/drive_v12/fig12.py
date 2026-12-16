"""Figures from the head, trajectory, command and independent prediction records."""
from common12 import *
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
style.update(linked='-',split=(0,(5,2)),separate=(0,(2,1.4)),meanrisk='-.',kinematic=':')
labels['freeze']='带速与转向联合规划（60 秒后停止学习）'
labels['rlhold']='独立强化学习转向（60 秒后停止学习）'
def show(a,x,y,m,**kw):
    return a.plot(x,y,color=colors[m],ls=style.get(m,'-'),lw=2.0 if m=='linked' else 1.65,**kw)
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
    p=table('performance').set_index('mode').loc[main];k=p.common.iloc[0];rc=table('common').cohort.unique()
    f=frame('双履带收获机  /  六种控制方式用同一批起点测试',
             '完成趟数越多越好，横向误差越小越好。前两行同时使用物理模型和强化学习，第三、四行仅由强化学习决定转向。',6.48)
    g=f.add_gridspec(1,2,left=.348,right=.979,bottom=.208,top=.746,wspace=.19,width_ratios=[1,1.11])
    for j,ax in enumerate([f.add_subplot(g[0,i]) for i in [0,1]]):
        a=p.done if j==0 else p.cm
        xl=max(a);max_x=xl*(1.21 if j==0 else 1.23)
        ax.set(xlim=(0,max_x),ylim=(5.6,-.6),yticks=[],xlabel='完成趟数（共 72 趟）' if j==0 else '割台横偏均方根误差（cm）')
        if j==0:ax.set_xticks([0,18,36,54,72])
        ax.set_title('全部 72 个起点的完程数' if j==0 else f'共同完程的 {k} 趟全程误差',pad=10,loc='left')
        for i,(m,x) in enumerate(a.items()):
            if not j:
                ax.text(-.052,i,labels[m],ha='right',va='center',transform=ax.get_yaxis_transform(),fontsize=12.1,
                    color=teal if i==0 else ink,weight='bold' if i==0 else 'normal')
            ax.barh(i,x,color=colors[m],height=.48)
            ax.text(x+.022*xl,i,(str(int(x))+'/72') if j==0 else f'{x:.3f}',va='center',weight='bold',fontsize=11.5,color=colors[m])
        for p0 in [1.5,3.5]:ax.axhline(p0,c='#cadadd',lw=.8)
    f.text(.052,.095,'只有前两行同时规划两侧履带的平均速度和速度差。其余四行单独调速，目标均为 2 m/s。',fontsize=11,color=ink)
    finish(f,'performance','共同完程样本覆盖'+'、'.join(scene[x] for x in rc)+'。先算每趟误差再取平均，提前结束的轨迹只计完程和已观察到的事件。')
def get(co,route,seed,modes):
    return {m:mat(H/'runs'/('test' if m in dual else 'bench')/co/('r'+str(route))/str(seed)/m/'trajectory.mat',
                  'trace','reference','gates','additional','cuts','drive','longitudinal','audit') for m in modes}
def path_plot(co,route,seed,turns,arms,title,output):
    D=get(co,route,seed,arms);d=D['linked'];g=d['gates'];ref=d['reference']
    f=frame(title,f'路线 {route}，种子 {seed}。上排为等比例割台实迹，下排按参考里程对齐。左偏为正，浅绿带为 ±5 cm。',9.8,arms,True)
    grid=f.add_gridspec(3,2,top=.78,bottom=.097,left=.085,right=.975,hspace=.63,wspace=.27,height_ratios=[1.30,.78,.85])
    for i,j in enumerate(turns):
        a=f.add_subplot(grid[0,i]);s,b,c,end=g[j-1];beg=s-2;last=end+3
        u=ref[(ref[:,0]>=beg)&(ref[:,0]<=last)]
        for m,q in D.items():
            t=q['trace'];x=t[(t[:,1]>=beg)&(t[:,1]<=last)];show(a,x[:,4],x[:,5],m)
        a.plot(u[:,1],u[:,2],lw=2.1,ls=':',c='#172433')
        a.set(aspect='equal',xlabel='X（m）',ylabel='Y（m）');a.set_title(f'第 {j} 弯实际路径',loc='left',pad=8)
        a.xaxis.set_major_locator(MaxNLocator(6));a.yaxis.set_major_locator(MaxNLocator(5))
    lo=g[turns[0]-1,0]-5;hi=g[turns[-1]-1,-1]+12
    for i,mm in enumerate([arms,[x for x in arms if x in dual]]):
        if i and output=='bends':
            for ii,num in enumerate(turns):
                a=f.add_subplot(grid[2,ii]);c0,end=g[num-1,2:4];shade(a)
                a.axvspan(c0,end,color='#EDBB67',alpha=.23,lw=0)
                for m in ['separate','split','linked']:
                    z=D[m]['trace'];v=z[(z[:,1]>=c0-2)&(z[:,1]<=end+2)]
                    show(a,v[:,1]-c0,100*v[:,2],m)
                a.set(xlim=(-1.6,end-c0+1.6),xlabel='从转出起算的距离（m）',ylabel='横偏（cm）')
                a.set_title(f'第 {num} 弯转出，三种持续学习方法',loc='left',pad=6)
            continue
        a=f.add_subplot(grid[1+i,:]);shade(a)
        for j in turns:
            a.axvspan(*g[j-1,2:4],color='#EDBB67',alpha=.23,lw=0)
        for m in mm:
            z=D[m]['trace'];v=z[(z[:,1]>=lo)&(z[:,1]<=hi)];show(a,v[:,1],100*v[:,2],m)
        a.set(xlim=(lo,hi),ylabel='横偏（cm）')
        a.set_title('各控制器的带符号横向误差' if i==0 else '放大观察联合规划的两种学习方式' if 'freeze' in mm else '放大观察转出段',loc='left',pad=8)
        if i:a.set_xlabel('参考路径里程（m）')
    finish(f,output,'橙色区间表示长圆弧结束至整次掉头结束。路径图里重叠的实迹可通过横偏图辨别。曲线保留各控制器实际走过的距离。')
def learning(all_four=False):
    modes=['linked','freeze','rl','rlhold'] if all_four else ['linked','freeze']
    e=table('learning');z=table('exam');co=['hard','soft']
    f=frame('学到的响应能否预测下一秒的侧向位移','上排用未参与训练的固定动作测预测，下排是车辆实际跟踪。横轴从首次加载算起，每 0.2 s 交互一次。',8.38,modes)
    grid=f.add_gridspec(2,2,top=.735,bottom=.165,left=.084,right=.973,hspace=.43,wspace=.24)
    for i,c in enumerate(co):
        valid=z[z.cohort==c].pivot(index=ID,columns='mode',values='valid')[modes].min(axis=1)
        sub=e.set_index(ID).loc[valid.index[valid==1]].reset_index()
        for k in range(2):
            a=f.add_subplot(grid[k,i]);a.axvspan(6,20,color=teal,alpha=.05)
            for m in modes[::-1]:
                t=sub[sub['mode']==m].copy();t['sq']=t.actual_cm**2
                r=t.groupby('elapsed_s')[['sq','RMS_cm']].mean()
                show(a,r.index,np.sqrt(r.sq) if k else r.RMS_cm,m)
            if k==0:a.axhline(5,color=gray,lw=1,ls=':')
            a.set(xlim=(0,20),ylim=(0,None),xticks=np.arange(0,21,4),ylabel='实际横偏均方根（cm）' if k else '预测均方根误差（cm）')
            a.set_title(scene[c]+f'  ·  共同观察 {sum(valid)}/12 趟'+('，实际横偏' if k else '，预测误差'),pad=7,loc='left')
            if k:a.set_xlabel('加载后经过时间（s）')
    f.text(.053,.068,'每个时点使用 156 个重叠测试窗口，上排先按每趟计算预测误差，再等权平均。下排按同一时点跨趟计算均方根。',fontsize=10.4,color=ink)
    finish(f,'learning_all' if all_four else 'learning','点线为预测误差 5 cm，浅绿区是加载后 6–20 s。停止学习组已在开车满 60 s 时停更，仍按新测量查用原有参数。')
if __name__=='__main__':
    path_plot('hard',25000387,4511083,[3,4],['fixed','mhe','rl','freeze','linked'],'平坦硬地加载  /  割台怎样完成连续两弯','path')
    path_plot('mirror',26002560,4511083,[19,20],['separate','split','freeze','linked'],'连续镜像路线  /  末次软地转出','bends')
    performance();learning();learning(True)
