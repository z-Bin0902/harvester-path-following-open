"""Plots from true header XY, signed measured-against-path error, and commands."""
from aggregate import *
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
mpl.rcParams.update({'font.family':['DejaVu Sans','Hiragino Sans GB'],'axes.unicode_minus':False,'font.size':10.5,'axes.titlesize':12.5,'axes.titleweight':'bold','axes.titlelocation':'left','axes.labelsize':10.5,'legend.fontsize':10.5,'axes.spines.right':False,'axes.spines.top':False,'axes.edgecolor':'#b3c4cb','axes.labelcolor':'#304456','text.color':'#183444','xtick.color':'#445d6d','ytick.color':'#445d6d','axes.grid':True,'axes.axisbelow':True,'grid.color':'#e3eaec','grid.linewidth':.7,'legend.frameon':False,'xtick.major.size':3,'ytick.major.size':3,'lines.linewidth':2,'figure.facecolor':'white'})
F=HERE/'figures';F.mkdir(exist_ok=True)
ink='#153951';blue='#286DA7';green='#008576';red='#C24E25';gold='#B1790D';gray='#718695';purple='#795799'
def get(r,s,mode,group='holdout'):
    return loadmat(HERE/'runs'/group/f'r{r}_shock'/str(s)/mode/'trajectory.mat',simplify_cells=True)
def export(fig,name):
    fig.savefig(F/(name+'.png'),dpi=168,facecolor='white');plt.close(fig)
def head(f,t,sub):
    f.text(.065,.961,t,fontsize=17.5,weight='bold',color=ink,va='top')
    f.text(.066,.961-0.49/f.get_figheight(),sub,fontsize=10.8,color=gray,va='top')
def legend(f,names,colors,top):
    f.legend([Line2D([0],[0],color=c,lw=2.7) for c in colors],names,loc='upper left',bbox_to_anchor=(.058,top),ncol=len(names),borderpad=0,handlelength=2.2,columnspacing=1.8)
def paths():
    fig,ax=plt.subplots(4,2,figsize=(13,11),gridspec_kw={'height_ratios':[1.92,.95,.93,.86]})
    fig.subplots_adjust(top=.804,hspace=.41,wspace=.23,left=.087,right=.965,bottom=.07)
    head(fig,'两条留出路线，一次达标与一次超出长弧要求','种子 127157   /   实际割台 XY 等比例   /   向路径左侧为正   /   上两排含 V2 离开路径前全部观测，末两排放大控制过程')
    legend(fig,['参考路径','V2（叉号为中止）','同预测，目标固定 2 m/s','联合调速','联合版速度目标（虚线）'],[gray,red,blue,green,purple],.879)
    for col,(r,turn,t0,t1) in enumerate([(402107,5,236,258),(318263,6,314,336)]):
        x=ax[:,col]
        x[0].set_title(f'{r}  ·  第 {turn} 弯  ·  '+('联合版达标' if col==0 else '联合版回带，长弧未达标'),pad=10)
        for mode,color in [('online',red),('progress',blue),('joint',green)]:
            d=get(r,127157,mode);t=d['trace'];g=d['gates'][turn-1]
            ref=d['reference'];sel=ref[(ref[:,0]>=g[0]-2)&(ref[:,0]<=g[-1]+3)]
            h=t[(t[:,1]>=g[0]-2)&(t[:,1]<=g[-1]+3)]
            y=t[(t[:,0]>=t0)&(t[:,0]<=t1)]
            if mode=='online':
                x[0].plot(sel[:,1],sel[:,2],ls='--',color=gray,lw=3.4,alpha=.75)
                x[0].scatter(*h[-1,4:6],marker='x',color=red,s=68,lw=2.1,zorder=6)
                x[1].scatter(t[-1,0],t[-1,2]*100,marker='x',color=red,s=48,lw=2,zorder=6)
            x[0].plot(h[:,4],h[:,5],color=color,lw=1.85)
            x[1].plot(y[:,0],y[:,2]*100,color=color,lw=2.05)
            if mode!='online':
                x[2].plot(y[:,0],y[:,2]*100,color=color,lw=2.05)
                x[3].plot(y[:,0],y[:,40],color=color,lw=2.05)
            if mode=='joint':
                target=d['additional'][:,1];x[3].step(t[:,0],target,color=purple,ls='--',lw=1.45,where='post')
                first=t[np.flatnonzero(t[:,1]>=g[1])[0],0];end=t[np.flatnonzero(t[:,1]>=g[2])[0],0]
                for a in x[1:]:a.axvspan(first,end,color='#edf3f7',zorder=-3)
        x[0].set_aspect('equal',adjustable='box');x[0].set_xlabel('X  (m)',labelpad=0);x[0].set_ylabel('Y  (m)')
        for a,l in zip(x[1:],['横偏  (cm)','横偏放大  (cm)','纵向速度  (m/s)']):
            a.set_xlim(t0,t1);a.set_ylabel(l);a.xaxis.set_major_locator(MaxNLocator(8,integer=True))
        x[2].axhspan(-5,5,color='#d3eee1',zorder=-2)
        x[3].set_xlabel('作业时间  (s)')
    fig.text(.065,.008,'灰蓝底为联合版长弧时段，绿色带为 ±5 cm。各方案按各自里程投影，在同一作业时钟上显示。',color=gray,fontsize=9.5)
    export(fig,'paths')
def learning():
    s=table('snap_turn2');p=s.pivot(index=['route','seed'],columns='budget_s',values='arc_RMS_cm')
    fig,x=plt.subplots(1,2,figsize=(13,6.5));fig.subplots_adjust(left=.085,right=.94,top=.682,bottom=.19,wspace=.25)
    head(fig,'以相同车辆状态进入第二弯，比较不同训练时长','留出组 12 个组合   /   每趟先运行到 60.2 s，再使用本趟较早时保存的响应和价值参数，保持冻结')
    routes=GROUPS['holdout'][0]
    legend(fig,[str(r) for r in routes],[blue,red,green,gold],.816)
    for j,(r,c) in enumerate(zip(routes,[blue,red,green,gold])):
        z=p.loc[r];x[0].plot(z.columns,z.mean(axis=0),marker='o',lw=2.1,color=c)
        for _,row in z.iterrows():x[1].plot(z.columns,row.values,color=c,alpha=.70,marker='.',lw=1.35)
    for i,a in enumerate(x):
        a.set_title(['各路线三种子均值','逐趟结果，两个组合的早期偏差较大'][i],pad=12)
        a.set_ylabel('第二弯长弧横偏 RMS  (cm)')
        a.set_xticks([10,20,30,40,60],['10\n50','20\n100','30\n150','40\n200','60\n300'])
        a.set_xlabel('取样时间 (s)  /  对应交互数 (次)',labelpad=7);a.set_ylim(bottom=0)
        a.axhline(11.5,color=gray,ls='--',lw=1.25)
    fig.text(.067,.02,'虚线是长弧 11.5 cm 要求。五种预算的第二弯出口均 12/12 回带。本图检验固定速度原型的学习参数，未将学习速度等同于首弯作业用时。',color=gray,fontsize=9.4)
    export(fig,'learning')
def causal():
    q=table('interventions');fig,x=plt.subplots(2,2,figsize=(13.1,8.6));fig.subplots_adjust(left=.087,right=.955,top=.757,bottom=.115,hspace=.49,wspace=.26)
    head(fig,'在同一拍分开改变速度和转向','开发组 226381 与 267193 的六次第五弯   /   从联合版首次调速起干预 8 s，然后恢复联合控制并跟至完程')
    labels=['两路均按原目标','只改速度','只改转向','两路联合'];colors=[red,blue,gold,green]
    legend(fig,labels,colors,.837)
    for m,c in zip(['neither','speedOnly','turnOnly','joint'],colors):
        d=get(226381,51193,m,'attribution');z=d['trace'];f=d['longitudinal']
        x[0,0].plot(z[:,0],z[:,2]*100,color=c,lw=1.8)
        x[0,1].step(z[:,0],f[:,0],color=c,lw=1.75,where='post')
        x[1,0].plot(z[:,0],z[:,40],color=c,lw=1.8)
    for ax,title,lab in [(x[0,0],'实际割台横偏','横偏  (cm)'),(x[0,1],'左右履带平均命令','平均命令  (m/s)'),(x[1,0],'实际纵向速度','车速  (m/s)')]:
        ax.set_title(title,pad=9);ax.axvspan(252,260,color='#edf3f7',zorder=-3);ax.set_xlim(249,263);ax.set_xlabel('作业时间  (s)');ax.set_ylabel(lab)
    ax=x[1,1];g=q.pivot(index=['route','seed'],columns='mode',values='arc5_cm')
    for i,(name,c) in enumerate(zip(['neither','speedOnly','turnOnly','joint'],colors)):
        v=g[name].values;ax.scatter(i+np.linspace(-.12,.12,6),v,s=35,c=c,edgecolor='white',zorder=4)
        ax.hlines(v.mean(),i-.22,i+.22,color=ink,lw=1.65)
    ax.set_xticks(range(4),['均固定','只改速度','只改转向','联合']);ax.grid(axis='x',visible=False)
    ax.set_title('六次第五弯的长弧 RMS',pad=9);ax.axhline(11.5,color=gray,lw=1.35,ls='--');ax.set_ylabel('长弧 RMS  (cm)');ax.set_ylim(bottom=0)
    fig.text(.067,.022,'三张时序图取 226381 / 51193。灰蓝底为干预时段。右下每点为一次实际分叉，短横线为六弯均值。固定方案按 2 m/s 目标重新计算，并未锁死转向。',color=gray,fontsize=9.4)
    export(fig,'channels')
def paired():
    c=table('cases');c=c[(c.cohort=='holdout')&(c.batch=='holdout')]
    fig,x=plt.subplots(1,2,figsize=(13,7.3),gridspec_kw={'width_ratios':[1.25,1]})
    fig.subplots_adjust(left=.175,right=.95,top=.722,bottom=.135,wspace=.20)
    head(fig,'相同起点，逐趟核对精度与作业时间','每行一个留出组合，分隔线区分路线。对照方案同样按预测里程取曲率，速度目标保持 2 m/s。')
    legend(fig,['固定目标','联合调速'],[blue,green],.841)
    key=['route','seed'];r=c.pivot(index=key,columns='mode',values='whole_RMS_cm');t=c.pivot(index=key,columns='mode',values='duration_s')
    ids=np.arange(len(r))
    x[0].hlines(ids,r.joint,r.progress,lw=1.4,color='#aabac8')
    for m,co in [('progress',blue),('joint',green)]:x[0].scatter(r[m],ids,s=46,color=co,edgecolor='white',lw=.6,zorder=5)
    x[0].set_yticks(ids,[f'{a}  /  {b}' for a,b in r.index]);x[0].set_xlabel('实走横偏 RMS  (cm)');x[0].set_title('整趟误差，越低越好',pad=10)
    dv=t.joint-t.progress;x[1].barh(ids,dv,color=np.where(dv>0,gold,green),height=.47);x[1].axvline(0,color=ink,lw=.9)
    x[1].set_xlabel('额外作业时间  (s)');x[1].set_title('联合版耗时减固定目标耗时',pad=10);x[1].set_yticks([])
    for a in x:
        a.set_ylim(11.6,-.6);a.grid(axis='y',visible=False)
        for k in (2.5,5.5,8.5):a.axhline(k,color='#c2d0d9',lw=1.,ls='--')
    fig.text(.068,.016,'两种方案都 12/12 完程。未删除困难组合。左侧标签为路线号 / 种子，耗时以 0.2 s 为采样间隔。',color=gray,fontsize=9.4)
    export(fig,'holdout')
if __name__=='__main__':paths();learning();causal();paired()
