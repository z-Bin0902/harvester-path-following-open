"""Measured header positions, load step counterfactuals and checkpoint performance."""
import csv
import json
import h5py
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
from score_fleet import OUT,SCORE,P,EXTRA,VEH,road,load_ticks

FIG=OUT/'figures';FIG.mkdir(exist_ok=True)
fontfile='/System/Library/Fonts/Supplemental/Arial Unicode.ttf'
font_manager.fontManager.addfont(fontfile)
plt.rcParams.update({'font.family':font_manager.FontProperties(fname=fontfile).get_name(),'font.size':10,'axes.unicode_minus':False,
                     'axes.spines.top':False,'axes.spines.right':False,'axes.titlelocation':'left','axes.titlepad':6,
                     'axes.edgecolor':'#63707a','legend.frameon':False,'xtick.color':'#34434a','ytick.color':'#34434a','axes.labelcolor':'#283740'})
colors=['#066a91','#ad5428'];arms=P['arms'];zh={'shared':'共享价值函数','independent':'各自学习'};ls={'shared':'-','independent':(0,(4,2))}
testid=P['test_environments'][0];base=OUT/'chain1';ref,gates,maneuvers,en=road(testid)
def rows(file):return list(csv.DictReader((SCORE/file).open(encoding='utf-8-sig')))
def grid(ax):ax.grid(True,linewidth=.55,color='#dfe5e7');ax.set_axisbelow(True)
def band(ax):ax.axhspan(-5,5,color='#d8eedd',linewidth=0,zorder=-1);ax.axhline(0,c='#86958c',lw=.5)
def curve(ax,x,y,v,arm,**kw):return ax.plot(x,y,color=colors[v],ls=ls[arm],label=VEH[v]+' · '+zh[arm],**kw)
def handles():
    return [Line2D([],[],color=colors[i],ls=ls[arm],lw=1.8,label=VEH[i]+' · '+zh[arm]) for i in range(2) for arm in arms]
def save(fig,name):
    fig.savefig(FIG/name,dpi=145,bbox_inches='tight',pad_inches=.15);plt.close(fig)
def example():
    d={}
    for arm in arms:
        folder=base/arm/'test06'/str(testid);z,_=load_ticks(folder)
        with h5py.File(folder/'fine.mat') as f:
            d[arm]=[(z[i],f[k][:].T) for i,k in enumerate(['track','wheel'])]
    return d
def path_figures():
    d=example();fig,axes=plt.subplots(3,1,figsize=(10.8,9.5),height_ratios=[1.65,1,1],layout='constrained')
    ax=axes[0];ax.plot(ref[::15,1],ref[::15,2],ls=(0,(1,2)),color='#505a60',lw=3)
    for i in range(2):
        for arm in arms:
            _,fine=d[arm][i];curve(ax,fine[::15,1],fine[::15,2],i,arm,lw=1)
    ax.set(aspect='equal',xlabel='东向位置 X（m）',ylabel='北向位置 Y（m）',title='留出路线 278017 · 4.56 km · 实际割台轨迹')
    for pos,t,offs in [(0,'起点',(6,4)),(-1,'终点',(4,-12))]:
        ax.scatter(ref[pos,1],ref[pos,2],c='#263740',s=16,zorder=5);ax.annotate(t,ref[pos,1:3],xytext=offs,textcoords='offset points',fontsize=9)
    ax.legend(handles=[Line2D([],[],color='#505a60',lw=2,ls=':',label='参考路径')]+handles(),loc='upper left',bbox_to_anchor=(1.01,1),fontsize=9)
    for i,ax in enumerate(axes[1:]):
        band(ax)
        for g in gates:ax.axvspan(g[1],g[2],color='#8799b4',alpha=.18,lw=0)
        for arm in arms:
            z,_=d[arm][i];curve(ax,z['station_m']/1.,z['ey_m']*100,i,arm,lw=.92)
        ax.set(xlim=(0,ref[-1,0]),ylabel='有符号横偏（cm）',title=VEH[i]+' · 蓝灰区为各 Ω 中间长圆弧，绿区为 ±5 cm')
        grid(ax)
    axes[-1].set_xlabel('参考路径里程（m）')
    save(fig,'整趟实际轨迹与横偏.png')
    fig,axes=plt.subplots(2,2,figsize=(11.2,7.4),width_ratios=[.95,1.65],layout='constrained')
    for j,(ax,err) in enumerate(axes):
        g=gates[j];a=g[0]-5;b=g[3]+13;use=(ref[:,0]>=a)&(ref[:,0]<=b)
        origin=ref[np.searchsorted(ref[:,0],g[0]),1:3];ax.plot(ref[use,1]-origin[0],ref[use,2]-origin[1],c='#5b6466',ls=':',lw=2.3)
        for i in range(2):
            for arm in arms:
                z,f=d[arm][i];hint=np.interp(f[:,0],z['time_s'],z['station_m']);mask=(hint>=a)&(hint<=b)
                curve(ax,f[mask,1]-origin[0],f[mask,2]-origin[1],i,arm,lw=1.05)
                take=(z['station_m']>=a)&(z['station_m']<=b)
                curve(err,z['station_m'][take]-g[0],z['ey_m'][take]*100,i,arm,lw=1.15)
        ax.set(aspect='equal',ylabel='局部 Y（m）',xlabel='局部 X（m）',title=f'第 {j+1} 个 Ω · 割台实际轨迹');grid(ax)
        band(err);err.axvspan(g[1]-g[0],g[2]-g[0],color='#9badca',alpha=.24,lw=0)
        err.axvline(g[3]-g[0],color='#656e74',lw=.85,ls=':');err.set(xlim=(a-g[0],b-g[0]),xlabel='距该掉头起点（m）',ylabel='有符号横偏（cm）',
            title='阴影为长圆弧，竖虚线为完整掉头出口');grid(err)
    fig.legend(handles=[Line2D([],[],c='#5b6466',ls=':',lw=2,label='参考路径')]+handles(),ncol=3,loc='outside lower center')
    save(fig,'两个Ω局部轨迹与误差.png')
def shock_plot():
    folder=base/'shared'/'test06'/str(testid);z,b=load_ticks(folder)
    fig=plt.figure(figsize=(10.3,7.4),layout='constrained')
    gs=fig.add_gridspec(3,2,height_ratios=[.85,1,1]);top=fig.add_subplot(gs[0,:]);top.step(z[0]['time_s']/60,z[0]['payload_kg']/1000,where='post',c='#483c60',lw=1.5)
    top.set(xlabel='本趟作业时间（min）',ylabel='真实负载（t）',title='同一场地两辆车的真实负载 · 留出路线 278017');grid(top)
    for j,tick in enumerate(en['events'][:2]):
        t=tick*.2;top.plot(t/60,en['levels'][j+1]/1000,'o',ms=5,c=colors[j]);top.annotate('加' if j==0 else '卸',(t/60,en['levels'][j+1]/1000),xytext=(6,1),textcoords='offset points')
        for i in range(2):
            ax=fig.add_subplot(gs[i+1,j]);v=z[i];mask=(v['time_s']>=t-3-1e-8)&(v['time_s']<=t+6+1e-8)
            branch=b[(b[:,0]==j+1)&(b[:,1]==i+1)];band(ax)
            ax.plot(v['time_s'][mask]-t,v['ey_m'][mask]*100,c=colors[i],lw=1.7,label='实际阶跃')
            ax.plot(branch[:,3],branch[:,5]*100,ls=(0,(4,2)),c='#4e545a',lw=1.4,label='保留突变前负载')
            ax.axvline(0,c='#69727a',lw=.8,ls=':');grid(ax)
            ax.set(xlim=(-3,6),xlabel='相对突变时刻（s）',ylabel='有符号横偏（cm）',title=f"{VEH[i]} · {en['levels'][j]} → {en['levels'][j+1]} kg")
            if i==0 and j==0:ax.legend(loc='best',fontsize=8.5)
    save(fig,'负载台阶与同状态对照.png')
def learning():
    groups=json.loads((OUT/'summary.json').read_text())['heldout']
    fig,axes=plt.subplots(3,2,figsize=(9.6,7.6),sharex=True,layout='constrained')
    for i,vehicle in enumerate(VEH):
        for j,(metric,label) in enumerate([('rms_cm','全程横向 RMS（cm）'),('arc_cm','长圆弧横向 RMS（cm）'),('retained','持续回带出口数 / 40')]):
            ax=axes[j,i];grid(ax)
            for arm in arms:
                g=[v for v in groups if v['arm']==arm and v['vehicle']==vehicle]
                curve(ax,[v['round'] for v in g],[v[metric] for v in g],i,arm,marker='o' if arm=='shared' else 's',ms=5,lw=1.5)
            ax.set(xticks=[0,3,6],ylabel=label)
            if j==0:ax.set_title(vehicle+' · 两条留出路线 × 两次随机起步')
            if j==2:ax.set(xlabel='已完成训练轮数',ylim=(0,40))
            else:ax.set_ylim(bottom=0)
            if j==0:ax.legend(loc='lower right',fontsize=8)
    save(fig,'六轮训练留出复验.png')
    raw=rows('各轮学习曲线.csv');fig,axes=plt.subplots(3,2,figsize=(10.5,7.9),sharex=True,layout='constrained')
    for i,vehicle in enumerate(VEH):
        for j,(metric,label) in enumerate([('mean_step_reward','平均单步回报'),('td_rmse','12 步 TD 误差 RMS'),('mean_V','估计状态价值 V')]):
            ax=axes[j,i];grid(ax)
            for arm in arms:
                q=[v for v in raw if v['stage']=='训练' and v['chain']=='1' and v['vehicle']==vehicle and v['arm']==arm]
                for n in range(1,7):
                    group=[v for v in q if int(v['round'])==n];x=[float(v['local_transitions_total'])/1000 for v in group];y=[float(v[metric]) for v in group]
                    ax.plot(x,y,c=colors[i],ls=ls[arm],lw=1.05)
                    if n>1 and arm=='shared':ax.axvline((x[0]-.6),c='#89969c',lw=.5,ls=':')
            ax.set_ylabel(label);ax.yaxis.set_major_locator(MaxNLocator(4))
            if j==0:ax.set_title(vehicle+' · 训练链 1，每个点汇总两分钟');ax.legend(handles=handles()[i*2:i*2+2],fontsize=8)
            if j==2:ax.set_xlabel('本车累计交互步数（千步）')
    save(fig,'在线回报和价值曲线.png')
def worst_exit():
    from score_fleet import project,lasting_return,crossed,dump
    audit=json.loads((OUT/'learning_audit.json').read_text())['worst_shared_final']
    id=audit['environment'];ch=audit['chain'];v=VEH.index(audit['vehicle'])
    ref,gg,_,e=road(id);index=np.flatnonzero((gg[:,0]<audit['station_m'])&(audit['station_m']<gg[:,3]))[0];g=gg[index]
    fig,axes=plt.subplots(1,2,figsize=(11.3,4.05),width_ratios=[.92,1.9],layout='constrained')
    ax,err=axes;site=ref[np.searchsorted(ref[:,0],g[3]),1:3];q=(ref[:,0]>=g[0]-3)&(ref[:,0]<=g[3]+15)
    ax.plot(ref[q,1]-site[0],ref[q,2]-site[1],c='#566166',ls=':',lw=2.5,label='参考路径')
    metadata={}
    for arm in arms:
        folder=OUT/f'chain{ch}'/arm/'test06'/str(id);z=load_ticks(folder)[0][v]
        with h5py.File(folder/'fine.mat') as f:fine=f[['track','wheel'][v]][:].T
        t=fine[:,0];s,ey=project(fine,np.interp(t,z['time_s'],z['station_m']),ref)
        ex=crossed(t,s,g[3]);incl=(s>=g[0]-3)&(s<=g[3]+15);tm=t-ex
        color=colors[0] if arm=='shared' else '#a5542e'
        ax.plot(fine[incl,1]-site[0],fine[incl,2]-site[1],color=color,ls=ls[arm],lw=1.2,label=zh[arm])
        q=(tm>=-13)&(tm<=6);err.plot(tm[q],ey[q],c=color,ls=ls[arm],lw=1.6,label=zh[arm])
        if arm=='shared':
            j=np.flatnonzero(q)[np.argmax(abs(ey[q]))];err.scatter(tm[j],ey[j],color=color,s=24)
            err.annotate(f'{ey[j]:+.1f} cm',(tm[j],ey[j]),xytext=(-10,-15),ha='right',textcoords='offset points',fontsize=9)
            ax.scatter(fine[j,1]-site[0],fine[j,2]-site[1],color=color,s=24)
            err.axvline(crossed(t,s,g[2])-ex,c='#70777c',lw=.8,ls=':')
        ret=lasting_return(t,ey,ex);clip=(s>=g[0])&(s<=g[3]);j=np.flatnonzero(clip)[np.argmax(abs(ey[clip]))]
        metadata[arm]=dict(peak_signed_cm=ey[j],time=t[j],station_m=s[j],relative_to_exit_s=tm[j],long_end_station_m=g[2],full_exit_station_m=g[3],return_s=ret['retained_s'])
    ax.set(aspect='equal',xlabel='距出口的局部 X（m）',ylabel='局部 Y（m）',title=f'双履带 · 路线 {id} 第 {index+1} 个 Ω');grid(ax);ax.legend(fontsize=8)
    band(err);err.axvline(0,c='#45484a',lw=.9);err.axvspan(0,6,color='#a7b8c9',alpha=.15,lw=0)
    err.set(xlim=(-13,6),xlabel='距完整掉头出口的时间（s）',ylabel='有符号横偏（cm）',title='竖虚线为共享组长弧出口，0 秒为各自完整掉头出口');grid(err);err.legend(fontsize=9)
    save(fig,'最大偏差对应的掉头.png');dump(OUT/'worst_exit.json',metadata)
def mixed_routes():
    fig,axs=plt.subplots(2,2,figsize=(10.7,7.8),layout='constrained')
    for j,(ax,id) in enumerate(zip(axs.flat,P['test_environments']+EXTRA['environments'])):
        ref,gates,m,_=road(id);folder=base/'shared'/('test06' if j<2 else 'extra06')/str(id)
        ax.plot(ref[::6,1],ref[::6,2],ls=':',color='#536268',lw=2.6)
        z=load_ticks(folder)[0]
        for k in range(2):ax.plot(z[k]['header_x'][::2],z[k]['header_y'][::2],c=colors[k],lw=.8,ls='-' if k==0 else (0,(4,2)))
        ax.scatter(ref[0,1],ref[0,2],s=20,marker='o',color='#20664c',zorder=5)
        ax.scatter(ref[-1,1],ref[-1,2],s=23,marker='x',color='#393e42',zorder=5)
        counts=[sum(m[:,2]==q) for q in (1,2,3,4)]
        ax.set(aspect='equal',xlabel='X（m）',ylabel='Y（m）',title=f"{id} · {ref[-1,0]/1000:.2f} km   |   {counts[0]} Ω、{counts[1]} U、{counts[2]} S、{counts[3]} 圆弧转向")
        grid(ax);ax.xaxis.set_major_locator(MaxNLocator(6));ax.yaxis.set_major_locator(MaxNLocator(5))
    legend=[Line2D([],[],ls=':',color='#536268',label='参考路径'),Line2D([],[],c=colors[0],label='双履带实际轨迹'),
            Line2D([],[],c=colors[1],ls=(0,(4,2)),label='轮式实际轨迹'),Line2D([],[],marker='o',linestyle='none',c='#20664c',label='起点'),Line2D([],[],marker='x',linestyle='none',c='#393e42',label='终点')]
    fig.legend(handles=legend,loc='outside lower center',ncol=5,fontsize=9)
    save(fig,'四条混合路线实际轨迹.png')
if __name__=='__main__':path_figures();shock_plot();learning();worst_exit();mixed_routes()
