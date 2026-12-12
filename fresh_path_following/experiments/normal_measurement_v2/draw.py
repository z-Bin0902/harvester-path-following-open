"""Draw measured-outcome plots from local MATLAB records."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib import font_manager
import numpy as np, pandas as pd
from scipy.io import loadmat
from study import HERE,COHORTS,jobs,folder
S=HERE/'summary'; F=HERE/'figures';F.mkdir(exist_ok=True)
blue='#1266ac'; orange='#d35d23'; green='#00866f'; grey='#536477';ink='#172d43'; light='#ecf0f5'
fonts={f.name for f in font_manager.fontManager.ttflist}
cn=next((s for s in ['Hiragino Sans GB','Noto Sans CJK SC','Microsoft YaHei','PingFang SC','SimHei','Source Han Sans SC','Songti SC'] if s in fonts),'sans-serif')
plt.rcParams.update({'font.family':['DejaVu Sans',cn],'font.size':11,'axes.spines.top':False,'axes.spines.right':False,
'axes.titlelocation':'left','axes.titlesize':12.5,'axes.titlepad':9,'axes.edgecolor':'#c7d2de','text.color':ink,'axes.labelcolor':ink,
'xtick.color':grey,'ytick.color':grey,'axes.axisbelow':True,'grid.color':'#e4ebf1','grid.linewidth':.65,
'axes.grid':True,'legend.frameon':False,'lines.linewidth':1.6,'axes.unicode_minus':True,'figure.facecolor':'white'})
co={'paired':'配对组','new':'新路线组'}
def header(fig,title,sub,ly=.921):
    fig.text(.063,.967,title,va='top',fontsize=19,weight='bold')
    fig.text(.064,ly,sub,va='top',fontsize=11.5,color=grey)
def save(fig,name):
    fig.savefig(F/(name+'.png'),dpi=170,facecolor='white');plt.close(fig)
def read(j,m):
    d=loadmat(folder(dict(j,mode=m))/'trajectory.mat',simplify_cells=True,variable_names=['trace','names','gates','reference','result'])
    return d,pd.DataFrame(d['trace'],columns=d['names'])
def band(ax):
    ax.axhspan(-5,5,color='#d5eee5',alpha=.85,lw=0,zorder=0)
    ax.axhline(0,color='#8b9aaa',lw=.85,zorder=1)
def examples():
    for j in (jobs()[0],jobs()[12]):
        d,p=read(j,'online');_,alt=read(j,'freeze10')
        action=d['result']['change_s'];g=d['gates'];ref=d['reference']
        fig=plt.figure(figsize=(13,10.2));gg=fig.add_gridspec(4,1,height_ratios=[1.5,1.1,1.2,.86],left=.086,right=.968,top=.845,bottom=.088,hspace=.45)
        header(fig,f"{co[j['cohort']]}    |    六次掉头的割台轨迹与实际转向权",f"路线 {j['route']}    ·    种子 {j['seed']}    ·    正常测量，关闭探测    ·    载荷 200 → 2,100 → 200 kg    ·    蓝色阴影为持续更新组的长弧")
        top,err,zoom,weight=[fig.add_subplot(gg[k]) for k in range(4)]
        lines=[]
        lines+=top.plot(ref[:,1],ref[:,2],lw=3.2,color='#9caaba',label='参考中心线')
        for z,c,ls,name in [(alt,orange,'--','第 10 s 冻结响应和价值'),(p,blue,'-','持续更新')]:
            lines+=top.plot(z.x,z.y,ls,color=c,lw=1.3,label=name)
            for ax in [err,zoom]:ax.plot(z.t,z.ey*100,ls,c=c,lw=1.25 if ax==err else 1.6)
            weight.step(z.t,z.alpha*100,ls=ls,c=c,where='post',lw=1.4)
        top.set_aspect('equal',adjustable='box');top.margins(.015,.05);top.set_xlabel('X (m)',labelpad=1);top.set_ylabel('Y (m)')
        lines+=[Line2D([0],[0],marker='D',lw=0,ms=6,color=green,label='加载 / 卸载'),Line2D([0],[0],c='#b6dece',lw=7,label='±5 cm')]
        fig.legend(handles=lines,ncol=5,loc='upper center',bbox_to_anchor=(.51,.896),columnspacing=1.7)
        ti=p.t.to_numpy();si=p.station.to_numpy()
        for a in [err,zoom,weight]:
            for l,r in g[:,1:3]:
                a.axvspan(*np.interp([l,r],si,ti),color='#e4eef9',lw=0,zorder=-1)
            for ti0 in action:a.axvline(ti0,c=green,ls=':',lw=1.6)
        for a in [err,zoom]:band(a);a.set_ylabel('带符号横偏 (cm)')
        for k,ti0 in enumerate(action):
            r=p.iloc[round(float(ti0)*5)]
            top.scatter(r.x,r.y,c=green,s=37,marker='D',zorder=4)
            zoom.annotate(('加载' if k==0 else '卸载')+f' {ti0:g} s',xy=(ti0,.99),xycoords=('data','axes fraction'),xytext=(4,-3),textcoords='offset points',ha='left',va='top',color=green,backgroundcolor='white',fontsize=10)
        err.set_xlim(0,max(ti[-1],alt.t.iloc[-1]));err.set_title('全程    /    仿真时间 (s)')
        zoom.set_title('前两次掉头    /    横偏向路径左侧为正');weight.set_ylabel('RL 权限 (%)');weight.set_xlabel('从冷启动起的时间 (s)');weight.set_ylim(-5,105)
        for a in [zoom,weight]:a.set_xlim(15,110)
        v=max(abs(q.ey[q.t.between(15,110)]).max() for q in [alt,p])*100
        zoom.set_ylim(-v*1.08,v*1.36)
        fig.text(.086,.022,'上图 X、Y 等比例，接近的轨迹会重合。横偏来自两条独立闭环实走轨迹，阴影和标记按持续更新组对齐。',fontsize=10,color=grey)
        save(fig,'trajectory_'+j['cohort'])

def tab(name):return pd.read_csv(S/(name+'.csv'))
def same_turn():
    ex=tab('examples'); curves=tab('withdrawal_curves')
    for c in COHORTS:
        sel=ex[ex.cohort==c];r=sel.iloc[0]
        j=next(j for j in jobs() if j['route']==r.route and j['seed']==r.seed)
        d,z=read(j,'online');ref=d['reference']
        fig,axes=plt.subplots(2,3,figsize=(14,7.9),gridspec_kw={'width_ratios':[1,1.25,1.15]})
        fig.subplots_adjust(left=.064,right=.978,top=.749,bottom=.144,wspace=.30,hspace=.52)
        header(fig,f"{co[c]}    |    同一弯里，立即降权的效果可以相反",f"路线 {r.route}    ·    种子 {r.seed}    ·    第 {r.turn} 弯    ·    每行从同一状态分叉，竖虚线为暂缓结束时刻",.903)
        for row,(_,v) in enumerate(sel.iterrows()):
            a,b,e=axes[row];y=curves[(curves.route==v.route)&(curves.seed==v.seed)&(curves.start_s==v.start_s)]
            p=ref[(ref[:,0]>=y.now_s_m.min()-.35)&(ref[:,0]<=max(y.now_s_m.max(),y.hold_s_m.max())+.35)]
            a.plot(p[:,1],p[:,2],c='#a8b3be',lw=3.8,label='参考路径')
            band(b)
            for tag,col,style,lb in [('now',blue,'-','立即降权'),('hold',orange,'--','暂缓 1 s')]:
                a.plot(y[tag+'_x_m'],y[tag+'_y_m'],style,color=col,label=lb)
                b.plot(y.dt_s,y[tag+'_cm'],style,c=col,marker='o' if tag=='now' else 's',ms=3.0,lw=1.75)
                e.step(y.dt_s,100*y[tag+'_alpha'],where='post',c=col,ls=style,lw=1.8)
                e.scatter(y.dt_s.iloc[-1],100*y[tag+'_alpha'].iloc[-1],c=col,s=16)
            a.set_aspect('equal',adjustable='datalim');a.set_xlabel('X (m)');a.set_ylabel('Y (m)')
            a.set_title(f"{v.start_s:.1f} s    {'立即有害' if v.harm else '立即有益'}",color=orange if v.harm else green)
            a.scatter(y.now_x_m.iloc[0],y.now_y_m.iloc[0],c=ink,s=25,zorder=5)
            b.set_title(f"横偏 RMS    {v.now_RMS_cm:.2f} / {v.hold_RMS_cm:.2f} cm");b.set_ylabel('带符号横偏 (cm)')
            e.set_title(f"实际 RL 权限    Δ = {v.delta_cm:+.2f} cm");e.set_ylabel('RL 权限 (%)');e.set_ylim(-5,105)
            for ax in [b,e]:
                ax.axvline(1,c=grey,ls=':',lw=1.15);ax.set_xlabel('分叉后时间 (s)');ax.set_xlim(-.02,3.22);ax.set_xticks([0,.8,1.6,2.4,3.2])
        fig.legend(*axes[0,0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.48,.861),ncol=3)
        fig.text(.064,.028,'左图为割台等比例 XY，黑点是分叉起点。绿色为 ±5 cm。Δ 按立即减暂缓计算，每支使用 0 至 3.2 s 的 17 个实走点。',fontsize=10.5,color=grey)
        save(fig,'fork_'+c)

def overview():
    df=tab('paired_cases');t=tab('turns');g=tab('groups')
    fig,axs=plt.subplots(2,2,figsize=(13.5,9.3),gridspec_kw={'height_ratios':[1,1.05]})
    fig.subplots_adjust(left=.098,right=.968,top=.798,bottom=.115,hspace=.49,wspace=.27)
    header(fig,'继续更新的收益与六弯精度','上排按相同路线和种子配对，差值为持续更新减对照，负值代表持续更新更准。下排每个点为 12 趟等权平均。',.91)
    for idx,c in enumerate(COHORTS):
        a=axs[0,idx];b=axs[1,idx]
        for sel,clr,symbol,lb,offset in [('freeze10',blue,'o','对照为 10 s 后冻结',.13),('half',orange,'s','对照为固定 50%',-.13)]:
            xx=df[(df.other==sel)&(df.cohort==c)];routes=COHORTS[c][0]
            for k,r in enumerate(routes):
                y=xx[xx.route==r].online_minus_other_whole_RMS_cm
                a.scatter(y,np.repeat(3-k+offset,3),color=clr,marker=symbol,s=30,alpha=.6,label=lb if k==0 else None,edgecolor='white',lw=.4)
                a.vlines(y.mean(),3-k+offset-.115,3-k+offset+.115,color=clr,lw=2.6)
        a.axvline(0,lw=1.2,c=ink);a.set_yticks(range(4),routes[::-1]);a.set_ylim(-.5,3.5)
        vals=df[df.other.isin(['freeze10','half'])].online_minus_other_whole_RMS_cm
        a.set_xlim(np.floor(vals.min()-.15),np.ceil(vals.max()+.15));a.set_xlabel('全程 RMS 差 (cm)')
        a.set_title(co[c]+'    /    每行 3 个种子，短竖线为均值')
        for m,clr,sym,lab in [('freeze10',grey,'^','10 s 后冻结'),('half',orange,'s','固定 50%'),('online',blue,'o','持续更新')]:
            vv=t[(t.cohort==c)&(t['mode']==m)].groupby('turn').arc_RMS_cm.mean()
            b.plot(vv.index,vv.values,c=clr,marker=sym,label=lab,lw=2.2 if m=='online' else 1.55,ls='-' if m=='online' else '--')
        b.set_ylim(0,26);b.set_xticks(np.arange(1,7));b.set_xlabel('掉头序号');b.set_ylabel('长弧 RMS (cm)');b.axhline(11.5,c=green,ls=':',lw=1.5)
        b.text(1,12.6,'比较线 11.5 cm',color=green,fontsize=10)
        xy=g[(g.cohort==c)&(g['mode']=='online')].iloc[0]
        b.set_title(f"持续更新    /    {xy.joint}/72 弯达标，{xy.all_turns}/12 趟六弯全过")
    fig.legend(*axs[0,0].get_legend_handles_labels(),bbox_to_anchor=(.49,.881),loc='upper center',ncol=2)
    fig.legend(*axs[1,0].get_legend_handles_labels(),bbox_to_anchor=(.5,.06),loc='upper center',ncol=3)
    save(fig,'learning')

def shocks():
    sh=tab('shock_curves')
    fig,axes=plt.subplots(2,2,figsize=(12.4,7.6),sharex=True)
    fig.subplots_adjust(left=.088,right=.969,top=.765,bottom=.14,hspace=.44,wspace=.21)
    header(fig,'弯中加卸载    |    从同一状态取消阶跃会怎样','新路线 208127    ·    种子 51193    ·    两个窗口各自从主线复制车辆与控制器，右图只取消卸载。',.902)
    for i,h in enumerate(['load','unload']):
        x=sh[(sh.route==208127)&(sh.seed==51193)&(sh.event==h)]
        a,b=axes[:,i];band(a)
        for w,lab,col,style in [('actual','实际阶跃',blue,'-'),('cancel','保持变载前的载荷',orange,'--')]:
            a.plot(x.dt_s,x[w+'_cm'],label=lab,c=col,ls=style,lw=1.8)
            b.step(x.dt_s,x[w+'_alpha']*100,where='post',c=col,ls=style,lw=1.65)
        for ax in [a,b]:
            ax.axvspan(5,6,color='#fbe0ad',alpha=.45,zorder=0);ax.set_xlim(0,6);ax.axvline(5,c='#c29136',ls=':',lw=1.4)
        a.set_title(['第一弯    /    29.6 s 加载 1,900 kg','第二弯    /    82.2 s 卸载 1,900 kg'][i])
        a.set_ylabel('带符号横偏 (cm)');b.set_ylabel('RL 权限 (%)');b.set_ylim(-5,105);b.set_xlabel('阶跃后时间 (s)');a.set_ylim(-18,12)
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.863),ncol=2)
    fig.text(.088,.032,'浅绿色为 ±5 cm。淡黄色为判定用的最后 1 s，6 个点需全部在带内。两次阶跃的窗口均使用 31 个真实采样点。',color=grey,fontsize=10.5)
    save(fig,'shock')
def fifth():
    j=next(v for v in jobs() if v['route']==226381 and v['seed']==51193)
    d,z=read(j,'online');p=d['reference'];g=d['gates'][4]
    left,right=np.interp([g[1],g[2]],z.station,z.t)
    fl=loadmat(folder(j)/'trajectory.mat',simplify_cells=True,variable_names=['fieldLog'])['fieldLog']
    fig=plt.figure(figsize=(13.5,9.4));gg=fig.add_gridspec(3,2,height_ratios=[1.3,1.1,.96],width_ratios=[1,1.72],left=.075,right=.965,bottom=.111,top=.83,wspace=.25,hspace=.45)
    header(fig,'第五弯    |    两个候选都到上限时，分权改变不了这一拍','路线 226381    ·    种子 51193    ·    持续更新    ·    浅橙底为实发带速半差触及 1.05 m/s 的时段，虚线指向长弧绝对横偏峰值。',.905)
    a=fig.add_subplot(gg[:2,0]);b=fig.add_subplot(gg[0,1]);c=fig.add_subplot(gg[1,1]);e=fig.add_subplot(gg[2,1]);f=fig.add_subplot(gg[2,0])
    mask=z.station.between(g[1],g[2]);z0=z[mask];t0=z0.t;ix=z0.ey.abs().idxmax();sat=(z0.command.abs()>=1.05-1e-10)
    sel=(p[:,0]>g[0])&(p[:,0]<g[3]);q=z[z.station.between(g[0],g[3])]
    a.plot(p[sel,1],p[sel,2],c=grey,ls='--',label='参考中心线',lw=1.5);a.plot(q.x,q.y,color=blue,label='实际割台',lw=1.7)
    a.scatter(z0.x[sat],z0.y[sat],s=14,c=orange,zorder=6,label='命令到上限')
    a.scatter(z.x[ix],z.y[ix],s=58,c=ink,marker='D',zorder=7,label='长弧峰值')
    a.set_aspect('equal');a.set_title('完整掉头    /    等比例 XY');a.set_xlabel('X (m)');a.set_ylabel('Y (m)');a.margins(.08,.12)
    a.legend(loc='upper center',bbox_to_anchor=(.5,-.22),ncol=2,fontsize=10)
    for ax in [b,c,e]:
        for t in t0[sat]:ax.axvspan(t,t+.2,color='#fde5cc',lw=0,zorder=-1)
        ax.axvline(z.t[ix],c=ink,ls=':',lw=1.3)
        ax.set_xlim(t0.min(),t0.max()+.2)
    b.plot(t0,z0.ey*100,c=blue,lw=2.1);band(b);b.set_ylabel('横偏 (cm)');b.set_title('长弧内实走横偏    /    最后触限后 2.0 s 到达正峰')
    b.scatter(z.t[ix],z.ey[ix]*100,c=ink,s=30,marker='D');b.annotate(f"+{z.ey[ix]*100:.1f} cm",(z.t[ix],z.ey[ix]*100),xytext=(-22,-5),textcoords='offset points',ha='right',va='top',color=ink)
    c.set_title('两支路当拍给出的带速半差与实发量');c.set_ylabel('半差 (m/s)')
    for k,l,col,ls,lw in [('uBase','基线候选',green,'-',2.8),('uRL','RL 候选',orange,'--',2.1),('command','实发',blue,'-',1.3),('actual','实际响应',ink,':',1.65)]:
        c.step(t0,z0[k],where='post',label=l,c=col,ls=ls,lw=lw)
    c.set_ylim(-.1,1.48);c.legend(loc='upper left',ncol=4,fontsize=9.8,columnspacing=1.1)
    e.step(t0,z0.alpha*100,c=blue,where='post',lw=1.65);e.set_ylim(-5,105);e.set_ylabel('RL 权限 (%)');e.set_xlabel('仿真时间 (s)');e.set_title('实际转向权限')
    f.plot(t0,fl[mask,0],c=green,label='左履带');f.plot(t0,fl[mask,1],c=orange,label='右履带')
    f.set_xlabel('仿真时间 (s)');f.set_ylabel('附着系数');f.set_title('地面附着    /    仅供事后诊断');f.legend(loc='lower left',fontsize=9.5);f.set_ylim(0,.67)
    fig.text(.075,.025,'地面附着系数由仿真器记录，控制器看不到。时序只能定位误差出现的位置，尚未检验提前减速会产生怎样的效果。',fontsize=10.5,color=grey)
    save(fig,'fifth')
if __name__=='__main__':
    examples();same_turn();overview();shocks();fifth()
