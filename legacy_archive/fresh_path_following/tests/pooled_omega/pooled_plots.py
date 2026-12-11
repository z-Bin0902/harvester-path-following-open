"""Native held-out learning curves, sensor-history evidence and a reserved blind trajectory."""
import csv
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
from matplotlib.lines import Line2D
import h5py
import numpy as np
from train_pool import OUT, ROOT, read
from verify_pool import legacy

FOLDER=OUT/'figures'
COLOR={'warm':'#0a6c82','scratch':'#b75a2b'}
NAMES={'warm':'PPO15 起步','scratch':'全网络随机起步'}


def setup():
    font='/System/Library/Fonts/Supplemental/Arial Unicode.ttf'
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(),'font.size':10.5,
                         'axes.spines.top':False,'axes.spines.right':False,'axes.unicode_minus':False,
                         'axes.titlecolor':'#203343','axes.labelcolor':'#30414c','axes.edgecolor':'#7f8c94',
                         'text.color':'#203343','axes.axisbelow':True,'figure.facecolor':'white'})
    FOLDER.mkdir(exist_ok=True)


def save(fig,name):
    fig.savefig(FOLDER/name,dpi=175,bbox_inches='tight',pad_inches=.2);plt.close(fig)


def clocks():
    setup()
    base=ROOT/'results/online_omega_bends_20261207/runs/acute'
    fig,axes=plt.subplots(1,2,figsize=(11.8,4.4));fig.subplots_adjust(left=.09,right=.98,top=.83,bottom=.20,wspace=.31)
    ax=axes[0]
    for i,f in enumerate(sorted(base.glob('*/probe/trajectory.csv'))):
        z=np.genfromtxt(f,delimiter=',',names=True);x=np.diff(z['rear_command_rad']);y=np.diff(z['rear_actual_rad'])
        a=[np.corrcoef(x[:len(x)-k],y[k:])[0,1] for k in range(13)]
        ax.plot(.2*np.arange(13),a,color=COLOR['warm'],alpha=.45,lw=1.4)
        ax.plot(.2*np.argmax(a),max(a),'o',color=COLOR['warm'],ms=3)
    ax.axvline(.8,color='#808890',ls=':',lw=1)
    ax.set(xlabel='实际轮角变化相对命令变化的滞后（s）',ylabel='相关系数',title='八个历史工况的峰值均在 0.8 秒')
    ax=axes[1];time=np.linspace(0,28,150)
    for gamma,color,title in [(.97,'#8d7661','上一轮　每拍 0.97'),(.995,COLOR['warm'],'联合训练　每拍 0.995')]:
        ax.plot(time,gamma**(time/.2),label=title,color=color,lw=1.9)
    ax.set(xlabel='动作到随后奖励的时间（s）',ylabel='这项奖励在该动作回报中的权重',title='整弯内的奖励怎样传回早先动作')
    ax.legend(frameon=False)
    for ax in axes:ax.grid(alpha=.21)
    fig.suptitle('转向动作需要多长的历史，出口奖励能传多远',x=.09,ha='left',y=.98,fontsize=15)
    save(fig,'误差时间窗口.png')


def curves():
    setup();p=read(OUT/'protocol.json')
    fig,axes=plt.subplots(2,2,figsize=(11.5,7.9));fig.subplots_adjust(top=.84,bottom=.10,hspace=.41,wspace=.26)
    axes=axes.ravel()
    labels=[('objective','含未完程代价的验证分（越低越好）'),('complete','到达终点的验证路线（共 3 条）'),
            ('progress','三条验证路线的平均完成比例'),('retained','持续回到 ±5 cm 的出口（共 9 个）')]
    for origin in p['origins']:
        for si,seed in enumerate(p['seeds']):
            rec=read(OUT/f'chains/{origin}/{seed}/finished.json')
            h=rec['history'];x=np.array([v['steps'] for v in h])/1000
            for ax,(key,title) in zip(axes,labels):
                y=[v['score'][key] for v in h]
                ax.plot(x,y,ls=['-','--',':'][si],marker=['o','s','^'][si],ms=3.6,lw=1.55,color=COLOR[origin],alpha=.88)
                ax.plot(x[-1],y[-1],marker='x',ms=8,color=COLOR[origin])
                ax.set(ylabel=title,xlabel='本策略实际训练交互（千步）');ax.grid(alpha=.23)
    axes[1].set_yticks([0,1,2,3]);axes[2].set_ylim(-.025,1.025);axes[3].set_ylim(-.2,9.3)
    handles=[Line2D([],[],color=COLOR[k],lw=2.5,label=NAMES[k]) for k in p['origins']]
    handles.extend(Line2D([],[],color='#6e767d',ls=s,ms=4,marker=m,label=f'种子 {n}') for n,s,m in zip(p['seeds'],['-','--',':'],['o','s','^']))
    fig.suptitle('同一联合失配分布上的长期学习',x=.12,ha='left',y=.987,fontsize=16)
    fig.legend(handles=handles,loc='upper left',bbox_to_anchor=(.11,.952),ncol=5,frameon=False,fontsize=9)
    fig.text(.12,.875,'各点为当时策略关闭探索和更新后的三条验证路线成绩。叉号为实际停止位置。',fontsize=10)
    save(fig,'联合失配学习曲线.png')


def example():
    setup();p=read(OUT/'protocol.json');seed=p['seeds'][0];scene=p['test'][0]
    fig,axes=plt.subplots(2,2,figsize=(12.4,7.4),gridspec_kw={'width_ratios':[1.05,1.32]})
    fig.subplots_adjust(top=.80,bottom=.11,hspace=.43,wspace=.19)
    names={'initial':'初始策略','selected':'验证选出的策略'}
    for i,origin in enumerate(p['origins']):
        xy,err=axes[i];ref_done=False
        for branch,ls,col in [('initial','-','#b88a5f'),('selected','--',COLOR['warm'])]:
            folder=OUT/f'runs/blind/{branch}/{origin}/{seed}/{scene["id"]}'
            if not (folder/'trajectory.csv').exists():continue
            tr=np.genfromtxt(folder/'trajectory.csv',delimiter=',',names=True,ndmin=1)
            if not ref_done:
                with h5py.File(folder/'run.mat') as f:
                    route=f['r/path/samples']
                    xy.plot(route['X'][()].ravel(),route['Y'][()].ravel(),':',lw=1.8,color='#263a44',label='全程参考',zorder=4)
                ref_done=True
            xy.plot(tr['x_m'],tr['y_m'],ls,color=col,lw=2.4 if branch=='initial' else 1.6,label=names[branch])
            err.plot(tr['station_m'],tr['ey_cm'],ls,color=col,lw=2.1 if branch=='initial' else 1.45,label=names[branch])
            if not read(folder/'result.json')['complete']:
                xy.plot(tr['x_m'][-1],tr['y_m'][-1],'x',color=col,ms=7)
                err.plot(tr['station_m'][-1],tr['ey_cm'][-1],'x',color=col,ms=7)
        xy.set_aspect('equal',adjustable='box');xy.set(xlabel='X （m）',ylabel='Y （m）')
        xy.set_title(NAMES[origin]+'　割台实际轨迹',loc='left')
        q=OUT/f'runs/blind/selected/{origin}/{seed}/{scene["id"]}/segments.csv'
        sg=np.loadtxt(q,delimiter=',',ndmin=2)
        for j in range(scene['turns']):
            err.axvspan(sg[4+8*j,0],sg[5+8*j,0],color='#f2dca6',alpha=.48,zorder=-2)
        err.axhspan(-5,5,color='#a8ceaf',alpha=.48);err.axhline(0,color='#94a19f',lw=.7)
        err.set(xlabel='参考里程（m）',ylabel='有符号割台横偏（cm）',title='同一路段上的跟踪误差')
        xy.grid(alpha=.18);err.grid(axis='y',alpha=.2)
    fig.suptitle('保留新路线上的全程割台轨迹与横偏',x=.085,y=.98,ha='left',fontsize=16)
    fig.legend(handles=[Line2D([],[],ls=':',color='#263a44',label='全程参考'),
                        Line2D([],[],color='#b88a5f',label='初始策略'),
                        Line2D([],[],ls='--',color=COLOR['warm'],label='验证选出的策略')],
               loc='upper left',bbox_to_anchor=(.08,.944),ncol=3,frameon=False)
    fig.text(.085,.866,f'登记的第一条双 Ω，训练种子 {seed}。浅黄为长圆弧，水平绿带为 ±5 cm，叉号是提前终止的位置。',fontsize=10)
    save(fig,'保留新路线实轨.png')

def rewards():
    setup();p=read(OUT/'protocol.json')
    with (OUT/'scores/policy_updates.csv').open(encoding='utf-8-sig') as src:
        updates=list(csv.DictReader(src))
    fig,axs=plt.subplots(1,2,figsize=(11.8,4.6))
    fig.subplots_adjust(top=.78,bottom=.19,left=.09,right=.97,wspace=.30)
    for org in p['origins']:
        for j,seed in enumerate(p['seeds']):
            h=read(OUT/f'chains/{org}/{seed}/finished.json')['history']
            xx=[v['steps']/1000 for v in h]
            yy=[float(np.mean([c['reward'] for c in v['cases']])) if all(c['known'] for c in v['cases']) else np.nan for v in h]
            axs[0].plot(xx,yy,color=COLOR[org],lw=1.5,ls=['-','--',':'][j],marker=['o','s','^'][j],ms=4)
            us=[r for r in updates if r['origin']==org and int(r['seed'])==seed]
            axx=[];ayy=[]
            for a,b in zip([0]+[v['steps'] for v in h[1:-1]],[v['steps'] for v in h[1:]]):
                y=[float(r['ppo_loss']) for r in us if a<int(r['steps'])<=b]
                if y:axx.append(b/1000);ayy.append(np.median(y))
            axs[1].plot(axx,ayy,color=COLOR[org],lw=1.5,ls=['-','--',':'][j],marker=['o','s','^'][j],ms=4)
    axs[0].set(ylabel='每条独立验证路线的累计奖励',title='任务回报（越高越好）')
    axs[1].set(ylabel='PPO 裁剪代理损失',title='两个检查点间实际更新的中位损失')
    for a in axs:a.set_xlabel('本策略实际训练交互（千步）');a.grid(alpha=.22)
    fig.suptitle('验证任务回报与训练损失',x=.09,ha='left',y=.985,fontsize=16)
    fig.legend(handles=[Line2D([],[],color=COLOR[k],label=NAMES[k]) for k in p['origins']],
               loc='upper left',bbox_to_anchor=(.08,.947),ncol=2,frameon=False)
    fig.text(.085,.02,'三种线型对应三个训练种子。独立验证中遇求解器异常的检查点留空。每次训练更新的原始损失另外保存。',fontsize=9)
    save(fig,'任务回报与策略损失.png')


if __name__=='__main__':
    clocks();curves();example();rewards()
