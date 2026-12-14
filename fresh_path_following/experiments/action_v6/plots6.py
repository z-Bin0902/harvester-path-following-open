"""Chinese report figures, generated only from saved raw trajectories and audited score tables."""
from data6 import *
from matrix import A,NEW,FREE,SPEED,GATE,SHORT,LONG,NO_VALUE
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

def scene(pairs,methods,labels,colors,title,name,note):
    f,ax=plt.subplots(4,2,figsize=(12.6,10.9),gridspec_kw={'height_ratios':[2.05,1,1,1]})
    f.subplots_adjust(left=.086,bottom=.098,right=.971,top=.809,hspace=.45,wspace=.22)
    head(f,title,'上排为实际割台位置，X 与 Y 等比例。下排按各自实走里程对齐，横偏向行进方向左侧为正。',['参考路径',*labels],[gray,*colors],['--']+['-']*len(labels))
    for col,(r,p,s,cohort,j,why) in enumerate(pairs):
        a=ax[:,col];fork=cohort=='fork'
        if fork:
            d=load(M/f'runs/longrun/r{r}_{p}/{s}/adaptive/trajectory.mat')
        else:d=get(cohort,r,s,p,A)
        g=d['gates'][j-1];ref=d['reference'];k=g[2];length=g[3]-k
        a[0].set_title(f'{why}     {r}  /  {s}  ·  第 {j} 弯',pad=6)
        r0=-5 if fork or len(p)>3 else g[0]-k-1
        i=(ref[:,0]>=k+r0)&(ref[:,0]<=g[3]+2)
        a[0].set_aspect('equal',adjustable='box');a[0].plot(*ref[i,1:3].T,color=gray,ls='--',lw=1.55,zorder=6)
        a[0].set_xlabel('X（m）',labelpad=0);a[0].set_ylabel('Y（m）')
        for z in a[1:]:
            z.axvspan(0,length,color='#e8eff5',zorder=-2);z.axvline(0,color=gray,lw=1);z.set_xlim(r0,length+2)
            if r0<-5:z.axvline(g[0]+1.6-k,color=purple,ls=':')
        a[1].axhspan(-5,5,color='#d9eee5',zorder=-1)
        for m,c in zip(methods,colors):
            if fork:t=load(H/f'runs/fork/r{r}_{p}/{s}/point2_{m}.mat')['Z']
            else:t=get("continued" if cohort=="transfer" and m=="joint" else cohort,r,s,p,m)['trace']
            i=(t[:,1]>=k+r0-.1)&(t[:,1]<=g[3]+2.1);x=t[i,1]-k
            a[0].plot(t[i,4],t[i,5],color=c,lw=2.7 if m==A else 1.8)
            for z,y in zip(a[1:],[t[i,2]*100,t[i,15],t[i,42:44].mean(1)]):z.plot(x,y,color=c,lw=1.8)
        for z,l in zip(a[1:],['带符号横偏（cm）','半差指令（m/s）','共同带速指令（m/s）']):z.set_ylabel(l)
        a[3].set_xlabel('距长弧末端的里程（m）')
    export(f,name,note)
def fork_fig():
    scene([(1791047,'ABABABABABA',401117,'fork',19,'硬地起步'),(2073581,'BABABABABAB',489131,'fork',21,'软地起步')],[A,GATE,SPEED,NEW],['V5 持续写回','只改适用权重','只改速度反馈','V6 联合方案'],[red,purple,blue,green],'相同状态进入转出，割台为什么走出不同轨迹','forks','固定取两端路线和种子。蓝灰底为转出，浅绿带为 ±5 cm。共同带速指令是左右两侧指令均值，和实际车速有别。')
def primary():
    scene([(3458311,'ABABABABABA',683213,'transfer',19,'硬地起步'),(3861821,'BABABABABAB',751027,'transfer',21,'软地起步')],[A,NEW,'joint'],['V5 持续写回','V6 动作覆盖与调速','V6.1 按经验调速'],[red,blue,green],'反复换地后的最后一次软地转出','paths','追加连续组，固定取首末路线和种子。蓝灰底为长弧结束到完整掉头结束，浅绿带为 ±5 cm。三条轨迹均从各自冷启动开始。')
def switch_plot():
    f,axs=plt.subplots(4,2,figsize=(12.7,10.3),gridspec_kw={'height_ratios':[1.6,1.12,.92,1]})
    f.subplots_adjust(top=.814,left=.085,right=.967,bottom=.10,hspace=.35,wspace=.22)
    head(f,'第一次换地，误差与速度如何变化','同一条新路线 4179529、种子 813137。实线取各自完整闭环，时间按仿真地面变化对齐。',['V5','V6','V6.1','V6.1 的速度偏好'],[red,blue,green,gold],['-','-','-','--'])
    for col,p in enumerate(['ABA','BAB']):
        a=axs[:,col];a[0].set_title(['硬地轻载 → 软地重载','软地重载 → 硬地轻载'][col],pad=8)
        for ax in a:
            ax.axvline(0,color=gray,lw=1.3);ax.set_xlim(-2,10);ax.axvspan(5,6,color='#e3ebf3',zorder=-2)
        a[0].axhspan(-5,5,color='#d9eee5',zorder=-1)
        for m,c in [(A,red),(NEW,blue),('joint',green)]:
            d=get('speedtest',4179529,813137,p,m);i=switches(d['job'],d)[0];j=np.arange(i-10,i+51);t=d['trace'][j];u=(j-i)/5
            a[0].plot(u,t[:,2]*100,color=c)
            a[1].plot(u,t[:,40],color=c)
            a[2].plot(u,t[:,15],color=c)
            if m=='joint':
                a[1].plot(u,2-.4*d['caution'][j],color=gold,ls='--',lw=1.6)
                a[3].plot(u,d['caution'][j],color=gold,label='知识缺口')
                a[3].plot(u,d['supportLog'][j,:16].mean(1),color=green,label='近期权重')
        a[3].set_ylim(-.02,1.04);a[3].legend(loc='lower right',ncol=2,fontsize=8.6,frameon=True)
        a[3].set_xlabel('距第一次切换的时间（s）')
        for ax,l in zip(a,['带符号横偏（cm）','车速（m/s）','转向半差（m/s）','16 拍均值（无量纲）']):ax.set_ylabel(l)
    export(f,'switch','蓝灰底为第 5–6 s。左例的最小横偏为 −5.64 cm，仍计未通过。速度偏好是代价函数的中心，车速曲线是实际车体纵速。')
def risk_fig():
    f,axs=plt.subplots(1,2,figsize=(12.3,5.5),sharey=True);f.subplots_adjust(left=.135,top=.665,bottom=.235,right=.956,wspace=.15)
    head(f,'过去的有符号残差能否指出哪些动作该用近期修正','同起点的两个动作，一个使用修正后更准，一个变差。横轴为把更高分给前者的比例。',['按动作与状态覆盖','用历史残差估计收益'],[blue,green])
    z=tab('confirmation_rank');rows=[('new','B'),('mature','B'),('new','A')]
    for ax,m,title in zip(axs,[A,NEW],['V5 行驶历史','V6 行驶历史']):
        ax.set_title(title);ax.set_xlim(0,110);ax.set_xticks(np.arange(0,101,20));ax.set_xlabel('动作配对判断正确率（%）')
        ax.axvline(50,ls=':',color=gray);ax.set_yticks([2,1,0],['首次软地','末次软地','首次硬地'])
        for k,(st,t) in enumerate(rows):
            q=z[(z.history==m)&(z.stage==st)&(z.target==t)].set_index('score')
            for h,method,c in [(.17,'weight',blue),(-.17,'transport',green)]:
                p=100*q.loc[method,'conditional'];ax.barh(2-k+h,p,.27,color=c);ax.text(p+1,2-k+h,f'{p:.1f}',va='center',fontsize=10.5)
    export(f,'rank','每列首次各 12 趟，末次 24 趟。左列由上至下为 4,678、13,446、1,886 对，右列为 5,820、14,284、2,640 对。重叠窗口不独立。')
def paired_fig():
    f,axs=plt.subplots(1,3,figsize=(13.0,6.05),gridspec_kw={'width_ratios':[1,1,1.15]})
    f.subplots_adjust(top=.687,left=.096,right=.97,bottom=.222,wspace=.43)
    head(f,'同一条路线换种子，改善能否重复','每行一条路线。浅色点是一趟，深色竖线是路线均值。按各自场景配对，横轴越小越好。',['V5','V6','V6.1'],[red,blue,green])
    for k,(ax,tit) in enumerate(zip(axs,['首次软地 · 前 6 s','首次硬地 · 前 6 s','末次软地 · 转出'])):
        if k<2:
            p=['ABA','BAB'][k];q=tab('speedtest_cases');q=q[q.pattern==p];col='new6'
        else:
            q=pd.concat([tab('transfer_cases'),tab('continued_cases')]);col='last_out_cm'
        ids=np.sort(q.route.unique());ys=np.arange(4)[::-1];ax.set_yticks(ys,[str(w) for w in ids],fontsize=9.5)
        for m,c,dy in [(A,red,.215),(NEW,blue,0.),('joint',green,-.215)]:
            for y,r in zip(ys,ids):
                z=q.loc[(q.route==r)&(q['mode']==m),col].to_numpy()
                ax.scatter(z,y+dy+np.linspace(-.045,.045,len(z)),color=c,alpha=.5,s=29,edgecolors='none')
                ax.plot([z.mean()]*2,[y+dy-.09,y+dy+.09],color=c,lw=2.5)
        ax.set_ylim(-.52,3.52);ax.set_title(tit);ax.set_xlabel('横偏 RMS（cm）');ax.set_xlim(left=0)
    export(f,'paired','前两图每种方法各 4 条路线 × 3 个种子。右图每种方法各 4 条路线 × 3 个种子 × 2 个顺序。两批路线分别统计。')
def action_fig():
    f,axs=plt.subplots(1,3,figsize=(12.7,5.75),sharey=True)
    f.subplots_adjust(top=.665,left=.105,right=.964,bottom=.23,wspace=.18)
    head(f,'同一状态换动作，哪套动力学预测更准','V5 历史上的独立 1 s 动作试题。用当前测量起步，公共带速命令固定，仿真真值只供评分。',['长期预测','加全部近期修正','逐拍按覆盖加权'],[blue,red,green])
    z=tab('action_groups')
    for ax,(st,c,tit) in zip(axs,[('new','B','首次软地'),('mature','B','末次软地'),('new','A','首次硬地')]):
        v=z[(z.stage==st)&(z.target==c)].set_index('action').loc[['hold','increase','release','reverse','proposal']]
        y=np.arange(5)[::-1]
        for name,col,dy in [('none_cm',blue,.24),('all_cm',red,0),('both_cm',green,-.24)]:ax.barh(y+dy,v[name],height=.205,color=col)
        ax.set_yticks(y,['维持','同向增大','减小','反向','RL 提案']);ax.set_xlabel('横移预测 RMS（cm）');ax.set_title(tit)
        ax.set_xlim(0,11);ax.set_xticks(np.arange(0,11,2))
    export(f,'actions','每个起点分叉 5 个固定增量及 1 条 RL 提案，共 5,257 个状态、31,542 条分叉。动作类别由一秒末命令与上拍命令比较得到。')
if __name__=='__main__':
    fork_fig();primary();switch_plot();risk_fig();paired_fig();action_fig()
