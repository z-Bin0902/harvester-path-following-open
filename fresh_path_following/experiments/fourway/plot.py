"""Scientific figures only. Raw run selection precedes looking at aggregate results."""
import os, sys, logging
from run import Path, HERE, folder, json
import numpy as np
import pandas as pd
from scipy.io import loadmat
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt,font_manager
from matplotlib.lines import Line2D
logging.getLogger("matplotlib.font_manager").setLevel(logging.ERROR)
C=['paired','new']; group=['原路线组','新路线组'];M=['fixed','mhe','freeze10','online']
colors=['#596c80','#b37218','#ab4981','#006e88']
labels=['Fixed-MPC','MHE-MPC','10 s 后冻结','持续更新']
dark='#183452';muted='#48647c';teal='#008378';orange='#c65822'
fonts={f.name for f in font_manager.fontManager.ttflist}
cn=next(x for x in ['Hiragino Sans GB','Noto Sans CJK SC','Microsoft YaHei','SimHei','PingFang SC','Songti SC','DejaVu Sans'] if x in fonts)
plt.rcParams.update({'font.family':['DejaVu Sans',cn],'font.size':11,'axes.edgecolor':'#cbd5e1','axes.spines.top':False,'axes.spines.right':False,
 'axes.grid':True,'grid.color':'#e6edf4','axes.axisbelow':True,'grid.linewidth':.7,'axes.titlelocation':'left',
 'axes.titlepad':8,'text.color':dark,'axes.labelcolor':muted,'xtick.color':muted,'ytick.color':muted,'legend.frameon':False})
F=HERE/'figures';F.mkdir(exist_ok=True)
def finish(fig,name):
    fig.savefig(F/(name+'.png'),dpi=170,facecolor='white')
    plt.close(fig)
def title(fig,h,sub):
    fig.text(.067,.965,h,fontsize=19,va='top',weight='bold')
    fig.text(.067,.903,sub,fontsize=11.5,va='top',color=muted)
def caseplots(n):
    plan=json.loads((HERE/'schedule.json').read_text())
    for c,g in zip(C,group):
        j=next(k for k in plan if k['cohort']==c)
        mat=[loadmat(folder(dict(j,mode=m),n if m in ['freeze10','online'] else HERE)/'trajectory.mat',simplify_cells=True,
                 variable_names=['names','trace','reference','gates','result']) for m in M]
        data=[pd.DataFrame(d['trace'],columns=d['names']) for d in mat]
        fig=plt.figure(figsize=(13.4,9.4))
        gs=fig.add_gridspec(5,1,height_ratios=[2.8,1,1,1,1],top=.81,bottom=.103,left=.145,right=.932,hspace=.22)
        title(fig,g+'    /    同一起点的四条割台实走轨迹',f"路线 {j['route']}    ·    种子 {j['seed']}    ·    正常测量    ·    每 0.2 秒一拍    ·    下方带符号横偏以路径左侧为正")
        main=fig.add_subplot(gs[0])
        ref=mat[0]['reference']
        main.plot(ref[:,1],ref[:,2],lw=4.5,color='#becbd5',label='参考中心线')
        amp=max(abs(z.ey).max() for z in data)*100
        r=max(10,np.ceil(amp/10)*10)
        for i,(z,col,label) in enumerate(zip(data,colors,labels)):
            main.plot(z.x,z.y,linewidth=1.35,color=col,label=label,ls=['-',':','--','-'][i])
            a=fig.add_subplot(gs[i+1])
            a.axhspan(-5,5,color='#d4f0e6',lw=0,zorder=-1)
            for x1,x2 in mat[i]['gates'][:,1:3]:
                if z.station.max()>=x1:a.axvspan(*np.interp([x1,x2],z.station,z.t),lw=0,alpha=.64,color='#dae5f8',zorder=-2)
            a.axhline(0,color='#adc4ca',lw=.7)
            for at in mat[i]['result']['change_s']:a.axvline(at,color=orange,ls=':',lw=1.3)
            a.plot(z.t,z.ey*100,color=col,lw=1.35)
            a.set_ylim(-r*1.06,r*1.06);a.set_yticks([-r,0,r]);a.set_xlim(0,max(q.t.iloc[-1] for q in data))
            a.text(-.065,.59,label,ha='right',va='center',transform=a.transAxes,color=col,fontsize=11.8,weight='bold')
            a.text(-.065,.27,'横偏 (cm)',ha='right',va='center',transform=a.transAxes,color=muted,fontsize=10)
            if i!=3:a.tick_params(labelbottom=False)
            else:a.set_xlabel('从起步起的仿真时间 (s)')
        main.set_aspect('equal');main.set_ylabel('Y (m)')
        main.text(1.012,-.017,'X (m)',transform=main.transAxes,va='top',color=muted);main.margins(.018,.08)
        fig.legend(*main.get_legend_handles_labels(),ncol=5,loc='upper center',bbox_to_anchor=(.52,.866))
        fig.text(.07,.022,'上图 X、Y 等比例，轨迹接近时重合。下图共用纵轴。浅蓝为各自实走的长弧，浅绿为 ±5 cm，橙色虚线为加卸载时刻。',fontsize=10.6,color=muted)
        finish(fig,'xy_'+c)
def panels():
    g=pd.read_csv(HERE/'summary/groups.csv')
    fig,axs=plt.subplots(2,2,figsize=(13.5,8.4),gridspec_kw={'width_ratios':[.97,1.25]})
    fig.subplots_adjust(top=.782,left=.147,bottom=.146,right=.934,wspace=.20,hspace=.48)
    title(fig,'四种控制方案    /    精度和达标率要一起看','每组 4 条路线 × 3 个种子，每趟连续六次掉头。左列只比较四种方法均完程的相同趟次，右列保留全部计划弯。')
    for i,(co,cn) in enumerate(zip(C,group)):
        a,b=axs[i];q=g[g.cohort==co].set_index('mode').loc[M];n=q.common_n.iloc[0]
        a.set_title(f'{cn}   ·   全程 RMS (cm)   /   同场 {n} 趟',fontsize=12.2)
        b.set_title(f'{cn}   ·   单弯联合达标   /   72 个计划弯',fontsize=12.2)
        ypos=np.arange(4)[::-1]
        for ax,xm in [(a,16.8),(b,81)]:
            ax.set_ylim(-.65,3.7);ax.set_xlim(0,xm);ax.grid(False,axis='y');ax.set_yticks(ypos)
            ax.spines['left'].set_visible(False);ax.spines['bottom'].set_visible(False);ax.tick_params(length=0,pad=8)
        a.set_xticks([0,4,8,12,16]);b.set_xticks([0,12,24,36,48,60,72])
        a.set_yticklabels(labels);b.set_yticklabels(['']*4)
        for y,(_,r),col in zip(ypos,q.iterrows(),colors):
            a.barh(y,r.common_mean_cm,height=.55,color=col);a.text(r.common_mean_cm+.27,y,f'{r.common_mean_cm:.2f}',va='center',color=col,fontsize=11.5,weight='bold')
            b.barh(y,72,height=.55,color='#ecf0f4')
            b.barh(y,r.joint,height=.55,color=col);b.text(74,y,f'{int(r.joint)}/72',ha='left',va='center',color=col,fontsize=11.3,weight='bold')
    fig.text(.071,.061,'单弯联合达标要求长弧 RMS ≤11.5 cm，且完整掉头后 6 s 窗末连续在 ±5 cm 内至少 1 s。原路线组 MHE-MPC 有 3/12 趟中止。',fontsize=10.8,color=muted)
    fig.text(.071,.024,'新路线组 Fixed-MPC 虽有 72/72 个出口回带，长弧精度却均未过线。所有方法使用同一车速控制器，正常测量，微探测关闭。',fontsize=10.8,color=muted)
    finish(fig,'four')
def budgets():
    g=pd.read_csv(HERE/'summary/groups.csv');cases=pd.read_csv(HERE/'summary/cases.csv')
    fig,axs=plt.subplots(2,2,figsize=(13.7,9.2),gridspec_kw={'height_ratios':[1.07,1.0]})
    fig.subplots_adjust(left=.107,right=.953,top=.79,bottom=.115,hspace=.59,wspace=.25)
    title(fig,'学过第一弯后，继续更新还有多少收益？','统一比较第 2–6 长弧。先合并每趟这五段的采样求 RMS，再对 12 趟等权平均。60 s 时所有主线都已完成首弯验证。')
    for i,(co,cn) in enumerate(zip(C,group)):
        a,b=axs[:,i];df=cases[cases.cohort==co];q=g[g.cohort==co].set_index('mode')
        vals=q.loc[['freeze10','freeze30','freeze60','online'],'late_arc_RMS_cm'];cols=['#9e79a5','#916891','#803f74','#006e88']
        a.set_title(cn+'    ·    不同冻结时点与持续更新',fontsize=12.5)
        a.bar(range(4),vals,width=.60,color=cols)
        a.set_xticks(range(4),['10 s 冻结\n50 次','30 s 冻结\n150 次','60 s 冻结\n300 次','持续更新\n全趟'])
        a.set_ylim(0,17);a.set_yticks(np.arange(0,17,4));a.set_ylabel('第 2–6 长弧 RMS (cm)');a.grid(False,axis='x')
        for j,x in enumerate(vals):a.text(j,x+.4,f'{x:.2f}',color=cols[j],ha='center',weight='bold',fontsize=12)
        r=df.pivot_table(index=['route','seed'],columns='mode',values='late_arc_RMS_cm')
        d=r.online-r.freeze60
        b.set_title(f'持续更新减 60 s 冻结    ·    {int((d<0).sum())}/12 趟更低',fontsize=12.5)
        b.axvline(0,color=dark,lw=1.2);b.grid(False,axis='y')
        for y,(route,delta) in enumerate(d.groupby(level=0)):
            yy=3-y
            for j,x in enumerate(delta):
                b.scatter(x,yy+.15*(1-j),marker=['o','s','^'][j],c=teal if x<0 else orange,s=43,edgecolor='white',lw=.55,zorder=5)
            b.vlines(delta.mean(),yy-.31,yy+.31,lw=2.4,color=dark)
        b.set_yticks(range(4),sorted(df.route.unique(),reverse=True));b.set_ylim(-.5,3.5)
        b.set_xticks([-14,-12,-10,-8,-6,-4,-2,0]);b.set_xlim(-14,1.4);b.set_xlabel('同一趟的长弧 RMS 差 (cm)，负数表示持续更新更准')
    fig.text(.067,.02,'下排每条路线的 3 个标记对应 3 个种子，短竖线为该路线的平均差。降幅在不同路线上差异较大，不能把 24 趟当成 24 种独立车辆。',color=muted,fontsize=10.5)
    finish(fig,'learning')
if __name__=='__main__':
    caseplots(Path(sys.argv[1]).expanduser().resolve()/'experiments/normal_measurement_v2');panels();budgets()
