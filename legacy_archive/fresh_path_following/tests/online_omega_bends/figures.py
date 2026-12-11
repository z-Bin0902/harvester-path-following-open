"""Render the native trajectories, paired ablations and held-out learning curves."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
import numpy as np

from analyze import OUT, ROOT, ARMS, LABEL, read, arr, csvrows
from score_final import table

PLOTS=OUT/'figures'
INK='#243244'; CONTROL='#bb6929'; GAE='#106d8a'; REF='#343940'
COL=dict(short='#8f704f',penalty='#be6b28',turn='#715997',critic='#398461',gae=GAE,band='#ab405c',probe=CONTROL)
def setup():
    font='/System/Library/Fonts/Supplemental/Arial Unicode.ttf'
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(),
                         'font.size':10.5,'axes.labelcolor':INK,'text.color':INK,'axes.titlecolor':INK,
                         'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#87929b',
                         'axes.unicode_minus':False,'axes.axisbelow':True,'figure.facecolor':'white'})
    PLOTS.mkdir(exist_ok=True);(PLOTS/'cases').mkdir(exist_ok=True)
def save(fig,path):
    fig.savefig(path,dpi=175,bbox_inches='tight',pad_inches=.18);plt.close(fig)
def get_trace(f):
    return np.genfromtxt(f/'trajectory.csv',delimiter=',',names=True,ndmin=1)
def route_plot(section,case,turnrows,show_ablations=False):
    folder=OUT/'runs'/section/case; ref=np.genfromtxt(OUT/'geometry'/f'{case}.csv',delimiter=',',names=True)
    methods=list(ARMS) if show_ablations else ['probe','gae']
    traces={a:get_trace(folder/a) for a in methods}
    styles={'probe':(CONTROL,'-',3.0,'PPO15 同探索，不更新'),
            'short':(COL['short'],':',1.9,'4 秒回报'),
            'penalty':(COL['penalty'],(0,(3,2)),1.9,'4 秒回报＋失败代价'),
            'turn':(COL['turn'],'-.',1.7,'整弯回报'),
            'critic':(COL['critic'],':',2.0,'整弯＋Critic'),
            'gae':(GAE,'--',1.7,'整弯＋Critic＋GAE'),
            'band':(COL['band'],'-',1.1,'GAE＋回带奖励')}
    if show_ablations and np.array_equal(traces['short'],traces['penalty']):
        methods.remove('short')
        color,dash,width,_=styles['penalty']
        styles['penalty']=(color,dash,width,'4 秒回报／加入失败代价（重合）')
    index={(r['arm'],int(r['turn'])):r for r in turnrows if r['section']==section and r['case']==case}
    n=read(folder/'probe/request.json')['scene']['turns']
    fig,axs=plt.subplots(n,2,figsize=(12.3,n*3.35+.85),gridspec_kw={'width_ratios':[.95,1.5]})
    header=1.43 if show_ablations else 1.1
    fig.subplots_adjust(top=1-header/(n*3.35+.85),bottom=.50/(n*3.35+.85),hspace=.48,wspace=.19)
    fig.suptitle(f'{case}　连续 {n} 次掉头的割台实轨与有符号横偏',x=.085,y=.995,ha='left',fontsize=16,weight='bold')
    legend=[Line2D([],[],color=REF,ls=':',lw=2,label='参考路径')]
    for arm in methods:
        col,dash,width,name=styles[arm]
        legend.append(Line2D([],[],color=col,ls=dash,lw=width,label=name))
    fig.legend(handles=legend,loc='upper left',bbox_to_anchor=(.08,1-.24/(n*3.35+.85)),ncol=4 if show_ablations else 3,frameon=False)
    for j in range(1,n+1):
        xy,er=axs[j-1];base=index['probe',j]
        a,b,c,d=[float(base[k+'_m']) for k in ('turn_in','arc_in','arc_out','turn_out')]
        probe=traces['probe']
        end=np.interp(float(base['turn_out_s'])+6,probe['t_s'],probe['station_m'])
        beg=a-3
        mask=(ref['s_m']>=beg)&(ref['s_m']<=end)
        xy.plot(ref['x_m'][mask],ref['y_m'][mask],':',color=REF,lw=2.15,zorder=4)
        for akey in methods:
            tr=traces[akey];row=index[akey,j]
            if not row['turn_in_s']:continue
            st=float(row['turn_in_s'])-1.5
            et=float(row['turn_out_s'])+6 if row['turn_out_s'] else tr['t_s'][-1]
            keep=(tr['t_s']>=st)&(tr['t_s']<=et+1e-9)
            color,dash,width,_=styles[akey]
            line=dict(color=color,lw=width,ls=dash)
            xy.plot(tr['x_m'][keep],tr['y_m'][keep],**line)
            er.plot(tr['station_m'][keep]-a,tr['ey_cm'][keep],**line)
        for mark,sym in ((b,'^'),(c,'o'),(d,'s')):
            xy.plot(np.interp(mark,ref['s_m'],ref['x_m']),np.interp(mark,ref['s_m'],ref['y_m']),
                    marker=sym,ms=5,mfc='white',mec=INK,ls='',zorder=5)
        xy.set_aspect('equal',adjustable='box');xy.set(xlabel='X（m）',ylabel='Y（m）')
        xy.set_title(f'第 {j} 弯　实际割台位置',loc='left',fontsize=11)
        er.axvspan(b-a,c-a,color='#f5dfae',alpha=.54,zorder=-2)
        er.axvspan(d-a,end-a,color='#e0ede7',alpha=.64,zorder=-2)
        er.axhspan(-5,5,color='#a0c9b3',alpha=.42,zorder=-1);er.axhline(0,color='#59646a',lw=.65)
        for pos,lab in ((b-a,'长弧入口'),(c-a,'离开长弧'),(d-a,'掉头结束')):
            er.axvline(pos,color='#889188',lw=.7,ls=':')
            er.text(pos+.3,.97,lab,transform=er.get_xaxis_transform(),va='top',fontsize=8.2)
        er.set_title('同一路段的横向误差',loc='left',fontsize=11)
        er.set(xlabel='距本次入弯的参考里程（m）',ylabel='有符号横偏（cm）')
        xy.grid(alpha=.2);er.grid(axis='y',alpha=.2);er.margins(y=.27)
    save(fig,PLOTS/'两次掉头_全部学习方案.png' if show_ablations else PLOTS/'cases'/f'{case}.png')
def overview(case='K_wave'):
    f=OUT/'runs/multi'/case;r=np.genfromtxt(OUT/'geometry'/f'{case}.csv',delimiter=',',names=True)
    fig,ax=plt.subplots(figsize=(12.3,5.0),layout='constrained')
    ax.plot(r['x_m'],r['y_m'],':',lw=2,color=REF,label='参考路径',zorder=4)
    for a,col,ls,lw in [('probe',CONTROL,'-',3.0),('gae',GAE,'--',1.8)]:
        t=get_trace(f/a);ax.plot(t['x_m'],t['y_m'],ls,color=col,lw=lw,label=LABEL[a] if a=='probe' else '整弯＋Critic＋GAE')
    sg=arr(f/'probe/segments.csv',4)
    for j in range(4):
        center=sg[4+8*j,0]+sg[4+8*j,1]*.5
        x,y=[np.interp(center,r['s_m'],r[k]) for k in ['x_m','y_m']]
        ax.annotate(f'第 {j+1} 弯',(x,y),xytext=(0,7),textcoords='offset points',ha='center',fontsize=10)
    ax.set_aspect('equal');ax.set(xlabel='X（m）',ylabel='Y（m）')
    ax.set_title('连续四 Ω　同一辆车从第一行驶到第五行',loc='left',weight='bold',fontsize=15)
    ax.legend(loc='upper center',bbox_to_anchor=(.5,-.13),ncol=3,frameon=False);ax.grid(alpha=.2)
    save(fig,PLOTS/'四Ω_全程轨迹.png')
def draw_learning():
    data=csvrows(OUT/'scores/learning.csv')
    fig,axs=plt.subplots(1,2,figsize=(12.0,4.7));fig.subplots_adjust(top=.83,bottom=.24,wspace=.28)
    fig.suptitle('同一条独立验证路线上的学习曲线',x=.08,y=.98,ha='left',fontsize=16,weight='bold')
    identical=all(x['score']==next(y['score'] for y in data if y['arm']=='short' and y['seed']==x['seed'] and y['stage']==x['stage']) for x in data if x['arm']=='penalty')
    for name in ['short','penalty','turn','critic','gae','band']:
        if name=='short' and identical:continue
        label='4 秒回报／加失败代价（重合）' if name=='penalty' and identical else LABEL[name]
        records=[r for r in data if r['arm']==name]
        for ax,metric in zip(axs,['score','whole_cm']):
            xs=[];ys=[]
            for step in [0,2,4,6]:
                rows=[r for r in records if int(r['stage'])==step and r[metric]]
                if not rows:continue
                xx=np.array([float(r['steps']) for r in rows]);yy=np.array([float(r[metric]) for r in rows])
                xs.append(xx.mean());ys.append(yy.mean())
                if name=='gae' and len(yy)>1:ax.vlines(xx.mean(),yy.min(),yy.max(),color=GAE,lw=3,alpha=.19)
            ax.plot(xs,ys,marker={'short':'.','penalty':'s','turn':'^','critic':'d','gae':'o','band':'x'}[name],
                    color=COL[name],ms=5,lw=2.1 if name=='gae' else 1.45,label=label)
    for ax,lab in zip(axs,['整趟任务回报（越高越好）','全程割台 RMS（cm，越低越好）']):
        ax.set(xlabel='累计训练交互步数（每步 0.2 s）',ylabel=lab);ax.grid(alpha=.23)
    fig.legend(*axs[0].get_legend_handles_labels(),loc='lower center',ncol=3,frameon=False,fontsize=9)
    save(fig,PLOTS/'学习曲线.png')
def losses():
    p=read(OUT/'protocol.json');arm='gae';seed=p['learning_seeds'][0]
    curves=csvrows(OUT/'scores/loss.csv')
    fig,axs=plt.subplots(1,3,figsize=(13.0,4.2),layout='constrained')
    steps=0;update=[];pl=[];vf=[];va=[]
    for i in range(1,7):
        key=f'train/{arm}/s{seed}/t{i}';fold=OUT/'runs'/key
        for q in [x for x in curves if x['path']==key]:
            update.append(steps+round(float(q['time_s'])/.2));pl.append(float(q['actor_loss']))
            vf.append(float(q['value_mse_before']));va.append(float(q['value_mse_after']))
        steps+=read(fold/'result.json')['steps']
    axs[0].plot(update,pl,'o-',color=GAE,ms=4);axs[0].set(xlabel='累计训练交互步数',ylabel='PPO 代理损失',title='实际策略更新')
    axs[1].plot(update,vf,'o-',color=CONTROL,ms=3,label='更新前')
    axs[1].plot(update,va,'o--',color=GAE,ms=3,label='更新后');axs[1].legend(frameon=False)
    axs[1].set(xlabel='累计训练交互步数',ylabel='窗内价值目标均方误差',title='价值拟合')
    folder=OUT/f'runs/evaluation/{arm}/s{seed}/e6'
    x=arr(folder/'value_features.csv',20);w=read(folder/'request.json')['value'];t=arr(folder/'ticks.csv',17)
    v=x@np.asarray(w);y=np.zeros(len(t));gamma=p['learner']['gamma']
    for k in range(len(t)-2,-1,-1):y[k]=t[k+1,14]+gamma*y[k+1]
    ids=t[:,3]>.5;axs[2].plot(t[ids,0],y[ids],color=CONTROL,label='实际后续折扣回报')
    axs[2].plot(t[ids,0],v[ids],'--',color=GAE,label='Critic 预测');axs[2].legend(frameon=False,fontsize=8)
    axs[2].set(xlabel='验证趟时间（s）',ylabel='状态价值／回报',title='第六趟后，独立验证路线')
    for ax in axs:ax.grid(alpha=.23)
    fig.suptitle(f'PPO＋GAE　训练种子 {seed} 的损失与价值',fontsize=15,weight='bold')
    np.savetxt(OUT/'scores/heldout_value.csv',np.c_[t[:,0],v,y,ids],delimiter=',',header='time_s,predicted,realized_discounted_return,valid',comments='')
    save(fig,PLOTS/'损失与价值.png')
def effects():
    summary=csvrows(OUT/'scores/summary.csv'); rows=[r for r in summary if r['section']=='acute']; names=[r['arm'] for r in rows]
    fig,axs=plt.subplots(1,2,figsize=(11.3,4.9),layout='constrained');y=np.arange(len(rows))
    for ax,key,title in [(axs[0],'b2_turn_rms_cm_delta','第二弯 RMS 减去同探索不更新（cm）'),(axs[1],'retained','持续回带次数（16 个计划出口）')]:
        val=[float(r[key]) for r in rows];bars=ax.barh(y,val,color=[COL[a] for a in names],height=.61)
        ax.set_yticks(y,[LABEL[a] for a in names]);ax.invert_yaxis();ax.axvline(0,color='#525e68',lw=.7)
        ax.set_title(title,loc='left',fontsize=11);ax.grid(axis='x',alpha=.16)
        if key=='retained':ax.set_xlim(0,17.5)
        else:ax.margins(x=.24)
        ax.bar_label(bars,labels=[str(int(v)) if key=='retained' else f'{v:+.2f}' for v in val],padding=3,fontsize=9)
    fig.suptitle('八个双 Ω 工况的弯间学习效果',weight='bold',fontsize=15)
    save(fig,PLOTS/'分步对照.png')
def all_stages():
    case='G_wave';folder=OUT/'runs/acute'/case
    base=get_trace(folder/'probe');sg=arr(folder/'probe/segments.csv',4)
    start,arc_in,arc_out,end=sg[[9,12,13,16],0]
    end_time=np.interp(end,base['station_m'],base['t_s'])+6
    ss=np.linspace(start-2,np.interp(end_time,base['t_s'],base['station_m']),500);xe=ss-start
    def aligned(a):
        tr=get_trace(folder/a)
        return np.interp(ss,tr['station_m'],tr['ey_cm'])
    control=aligned('probe')
    fig,axs=plt.subplots(2,1,sharex=True,figsize=(11.3,6.4));fig.subplots_adjust(left=.095,right=.97,top=.86,bottom=.22,hspace=.30)
    for ax in axs:
        ax.axvspan(arc_in-start,arc_out-start,color='#f5dfae',alpha=.48,zorder=-2)
        ax.axvspan(end-start,xe[-1],color='#e0ede7',alpha=.64,zorder=-2)
        ax.axhline(0,color='#758188',lw=.7);ax.grid(alpha=.19,axis='y')
    axs[0].axhspan(-5,5,color='#a0c9b3',alpha=.4)
    axs[0].plot(xe,control,color='#38444a',lw=2.5,label='不更新（同探索）')
    equal=np.array_equal(aligned('short'),aligned('penalty'))
    for a,sty in [('short',':'),('penalty',(0,(3,2))),('turn','-.'),('critic',':'),('gae','--'),('band','-')]:
        if a=='short' and equal:continue
        y=aligned(a);lab='4 秒／加失败代价（重合）' if a=='penalty' and equal else LABEL[a]
        axs[0].plot(xe,y,lw=1.35,ls=sty,color=COL[a],label=lab)
        axs[1].plot(xe,y-control,lw=1.7,ls=sty,color=COL[a])
    axs[0].set_ylabel('割台有符号横偏（cm）');axs[1].set_ylabel('与不更新的差（cm）');axs[1].set_xlabel('距第二弯入口的参考里程（m）')
    for x,lab in [(arc_in-start,'长弧入口'),(arc_out-start,'离开长弧'),(end-start,'掉头结束')]:
        axs[0].text(x+.2,.97,lab,transform=axs[0].get_xaxis_transform(),va='top',fontsize=9)
    axs[0].margins(y=.23)
    fig.suptitle('G_wave 第二弯　各项改动在哪里改变了割台误差',x=.095,y=.98,ha='left',fontsize=15,weight='bold')
    fig.legend(*axs[0].get_legend_handles_labels(),loc='lower center',ncol=3,frameon=False,fontsize=9)
    save(fig,PLOTS/'第二弯_各方案横偏.png')
def run():
    setup();ts=csvrows(OUT/'scores/turns.csv');p=read(OUT/'protocol.json')
    for section in ['acute','multi']:
        for c in p[section]:route_plot(section,c['id'],ts)
    route_plot('acute','G_wave',ts,show_ablations=True)
    overview();draw_learning();losses();effects();all_stages()
if __name__=='__main__':run()
