"""Scientific figures from audited native test data, with matched phase denominators."""
import csv
from pathlib import Path
from shared_plan import ARMS, OUT, SPEEDS, SW, WAVES, read
from omega_score import series
from score_fluctuation import parse_csv
from selfdrive_figures import plt, style
from matplotlib.colors import TwoSlopeNorm
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np

FIG=OUT/'figures'
COL=dict(before='#7d659a',trained='#006f82',fixed='#bd622e',mhe='#40484d')
MARK=dict(before='s',trained='o',fixed='^',mhe='D')
LINE=dict(before='--',trained='-',fixed='-.',mhe=':')
ZH=dict(before='训练前 RL',trained='共享权重 RL',fixed='Fixed-MPC',mhe='MHE-MPC')
WL=dict(B='无附加波动',W1='较小波动',W2='较大波动',all='三种条件合计')
PH=dict(initial='上线前 6 s',straight='稳定直线',switch='四段换向',middle='中间长圆弧',
        turns='两个完整掉头',exit='两次出弯后各 6 s',turns_exit='掉头及出弯',**{f'switch{i}':f'第{i}次换向' for i in range(1,5)})
SP=['0.8','1.0','1.25','2.0']


def table(name):
    with (OUT/(name+'.csv')).open() as f:return [{k:parse_csv(v) for k,v in r.items()} for r in csv.DictReader(f)]


def handles():
    return [Line2D([],[],color=COL[a],marker=MARK[a],ls=LINE[a],lw=1.85,label=ZH[a],ms=5) for a in ARMS]


def write(fig,name):
    FIG.mkdir(exist_ok=True)
    for ext in ('png','svg'):fig.savefig(FIG/(name+'.'+ext),dpi=185)
    plt.close(fig)


def high_reversals(means):
    fig,axs=plt.subplots(1,3,figsize=(11.7,4.3),sharey=True)
    vals=[means[2.,w,k][a+'_cm'] for w in WAVES for k in SW for a in ARMS]
    for ax,w in zip(axs,WAVES):
        x=np.arange(1,5)
        for a in ARMS:ax.plot(x,[means[2.,w,k][a+'_cm'] for k in SW],marker=MARK[a],color=COL[a],ls=LINE[a],ms=5.5,lw=1.9)
        den=[int(means[2.,w,k]['n']) for k in SW]
        ax.set_title(WL[w]);ax.set_xticks(x,[f'{j}\n({n}/8)' for j,n in zip(x,den)])
        ax.set_xlabel('换向次序（四方均有记录的路径数）',fontsize=9)
        ax.set_xlim(.72,4.28);ax.grid(axis='y',alpha=.19);ax.set_ylim(0,1.13*max(vals))
    axs[0].set_ylabel('横向误差 RMS（cm）')
    fig.suptitle('2.0 m/s 双 Ω 的四次换向',fontsize=15,fontweight='bold',y=.975)
    fig.legend(handles=handles(),ncol=4,loc='upper center',bbox_to_anchor=(.5,.916),frameon=False)
    fig.subplots_adjust(left=.07,right=.99,bottom=.22,top=.70,wspace=.11)
    write(fig,'01_高速四次换向')


def full_stages(means):
    fig,axs=plt.subplots(2,3,figsize=(11.35,6.7))
    for ax,ph in zip(axs.flat,['initial','straight','switch','middle','turns','exit']):
        x=np.arange(4);rr=[means[v,'all',ph] for v in SPEEDS]
        for a in ARMS:ax.plot(x,[r[a+'_cm'] for r in rr],marker=MARK[a],ls=LINE[a],color=COL[a],lw=1.8,ms=4.8)
        ax.set_title(PH[ph]);ax.set_xticks(x,[f'{v}\n({int(r["n"])})' for v,r in zip(SP,rr)])
        ax.set_xlim(-.15,3.16);ax.set_ylim(bottom=0);ax.grid(axis='y',alpha=.20)
    for ax in axs[:,0]:ax.set_ylabel('横向误差 RMS（cm）')
    fig.suptitle('四档目标车速下的分阶段跟踪精度',fontsize=15,fontweight='bold',y=.982)
    fig.legend(handles=handles(),ncol=4,loc='upper center',bbox_to_anchor=(.5,.945),frameon=False)
    fig.text(.5,.027,'目标车速（m/s）。括号为四方共同完成该阶段的工况数，每档最多 24 个。',ha='center',fontsize=10)
    fig.subplots_adjust(left=.07,right=.985,bottom=.12,top=.815,hspace=.48,wspace=.22)
    write(fig,'02_四档分阶段误差')


def retention(pairs):
    fig,axs=plt.subplots(1,3,figsize=(10.7,4.65))
    for j,(ax,ph) in enumerate(zip(axs,['turns_exit','exit','straight'])):
        A=np.array([[pairs[v,w,ph,'before']['delta_cm'] for w in WAVES] for v in SPEEDS])
        vmax=max(.1,np.max(abs(A)))
        im=ax.imshow(A,norm=TwoSlopeNorm(vmin=-vmax,vcenter=0,vmax=vmax),cmap='RdBu_r',aspect='auto')
        for i,v in enumerate(SPEEDS):
            for h,w in enumerate(WAVES):
                r=pairs[v,w,ph,'before'];tol=None
                if v<2:tol=max(.15 if ph=='straight' else .25,.05*r['reference_cm'])
                elif ph=='exit':tol=max(.75,.03*r['reference_cm'])
                fail=tol is not None and A[i,h]>tol+1e-9
                label=f'{A[i,h]:+.2f}'+(' *' if fail else '')
                ax.text(h,i,label,ha='center',va='center',color='white' if abs(A[i,h])/vmax>.58 else '#17242c',fontsize=10,fontweight='bold' if fail else 'normal')
        ax.set_xticks(range(3),['无波动','较小','较大']);ax.set_yticks(range(4),SP if not j else [])
        ax.tick_params(length=0);ax.set_title(PH[ph])
        for a in ax.spines.values():a.set_visible(False)
        ax.set_xlabel('车速波动')
    axs[0].set_ylabel('目标车速（m/s）')
    fig.suptitle('同一路径上，共享权重训练改变了多少误差',fontsize=15,fontweight='bold',y=.96)
    fig.text(.5,.085,'数值为训练后减训练前的 RMS（cm）。负值表示精度提高，星号表示超过预设的退步容限。',ha='center',fontsize=10)
    fig.subplots_adjust(left=.08,right=.985,top=.78,bottom=.22,wspace=.18)
    write(fig,'03_低中速精度与出弯保持')


def signed_example(p):
    scene=next(c for c in p['test'] if c['case_id']=='H04v4_W2')
    bundle={}
    for a in ARMS:
        folder=OUT/'test'/scene['level']/scene['case_id']/a
        if (folder/'series.csv').is_file():
            tr=series(folder);seg=np.loadtxt(folder/'segments.csv',delimiter=',');bundle[a]=tr
    fig=plt.figure(figsize=(11.,7.1))
    grid=fig.add_gridspec(3,2,height_ratios=[.86,1.0,.90],hspace=.55,wspace=.20)
    xy=fig.add_subplot(grid[0,:]);err=fig.add_subplot(grid[1,:]);ex=[fig.add_subplot(grid[2,i]) for i in range(2)]
    from omega_score import numeric_log
    ref_folder=OUT/'test'/scene['level']/scene['case_id']/'trained'
    path_keys=['/r/path/samples/X','/r/path/samples/Y']
    ref=numeric_log(ref_folder/'run.mat',path_keys)
    xy.plot(ref[path_keys[0]].ravel(),ref[path_keys[1]].ravel(),color='#a8acad',lw=2.5,ls='--',label='参考路径')
    for a,tr in bundle.items():
        rx,ry,yaw=tr['ref_x_m'],tr['ref_y_m'],tr['ref_psi_rad']
        if 'header_x_m' in tr.dtype.names:x,y=tr['header_x_m'],tr['header_y_m']
        else:
            # Reconstruct tracked header XY via its native position, never use center of mass.
            f=OUT/'test'/scene['level']/scene['case_id']/a
            ds=numeric_log(f/'run.mat',['/r/logs/truth/t','/r/logs/truth/values']);tt=ds['/r/logs/truth/t'].ravel();q=ds['/r/logs/truth/values']
            yaw=np.interp(tr['t_s'],tt,np.unwrap(q[2]));lever=4-np.interp(tr['t_s'],tt,q[39])
            x=np.interp(tr['t_s'],tt,q[0])+lever*np.cos(yaw);y=np.interp(tr['t_s'],tt,q[1])+lever*np.sin(yaw)
        xy.plot(x,y,color=COL[a],ls=LINE[a],lw=1.05)
        err.plot(tr['s_truth_m'],100*tr['ey_truth_m'],color=COL[a],ls=LINE[a],lw=1.32)
        for panel,i in zip(ex,(8,16)):
            ids=np.flatnonzero(tr['s_truth_m']>=seg[i,0])
            if len(ids):
                idx=ids[0];sl=slice(idx,idx+30)
                panel.plot(tr['t_s'][sl]-tr['t_s'][idx],100*tr['ey_truth_m'][sl],color=COL[a],ls=LINE[a],lw=1.4)
    for idx in (3,5,11,13):err.axvspan(seg[idx,0],seg[idx,0]+seg[idx,1],facecolor='#ead9a8',alpha=.56,zorder=-3)
    xy.set_aspect('equal',adjustable='datalim');xy.set_ylabel('纵坐标 y（m）');xy.set_xlabel('横坐标 x（m）',labelpad=0)
    xy.grid(alpha=.14);err.set_xlabel('沿路径行驶距离（m）',labelpad=0);err.set_ylabel('横向误差（cm）');err.grid(axis='y',alpha=.18)
    for i,ax in enumerate(ex,1):
        ax.axhspan(-5,5,color='#c8e1d1',alpha=.62,zorder=-3)
        ax.set_title(f'第 {i} 次出弯');ax.set_xlim(0,5.8);ax.set_xlabel('距出弯时间（s）');ax.grid(axis='y',alpha=.18)
    both=[ax.get_ylim() for ax in ex];lim=(min(a for a,b in both),max(b for a,b in both))
    for ax in ex:ax.set_ylim(*lim)
    ex[0].set_ylabel('横向误差（cm）')
    fig.suptitle('新路径 H04 · 2.0 m/s · 较大速度波动',fontsize=15,fontweight='bold',y=.988)
    hh=[Line2D([],[],ls='--',color='#a8acad',label='参考路径')]+[h for h,a in zip(handles(),ARMS) if a in bundle]+[Patch(color='#ead9a8',label='换向段'),Patch(color='#c8e1d1',label='±5 cm')]
    fig.legend(handles=hh,loc='upper center',bbox_to_anchor=(.5,.945),ncol=len(hh),frameon=False,fontsize=9)
    fig.subplots_adjust(left=.08,right=.98,top=.86,bottom=.075)
    write(fig,'04_双Ω轨迹与两次出弯')


def speed_plot(p):
    from score_fluctuation import speed_series
    fig,axs=plt.subplots(2,2,figsize=(10,5.7),sharex=True)
    colors={'B':'#555a59','W1':'#4d78a8','W2':'#ad5b1d'}
    styles={'B':':','W1':'--','W2':'-'}
    for ax,v in zip(axs.flat,SPEEDS):
        group=[c for c in p['test'] if c['source_id'].startswith('H04') and c['speed_mps']==v]
        for c in group:
            folder=OUT/'test'/c['level']/c['case_id']/'trained'
            tr,actual,_=speed_series(folder)
            sel=tr['t_s']<=50
            ax.plot(tr['t_s'][sel],actual[sel],color=colors[c['wave']],ls=styles[c['wave']],lw=1.55)
        ax.axhline(v,color='#93938a',lw=.65)
        ax.set_title(f'目标 {v:g} m/s');ax.grid(axis='y',alpha=.18)
        ax.set_xlim(0,50)
    hh=[Line2D([],[],color=colors[w],ls=styles[w],label=WL[w],lw=1.8) for w in WAVES]
    fig.suptitle('同一组 RL 权重实际经历的速度波动',fontsize=15,fontweight='bold',y=.986)
    fig.legend(handles=hh,loc='upper center',bbox_to_anchor=(.5,.94),ncol=3,frameon=False)
    for ax in axs[:,0]:ax.set_ylabel('车辆实速（m/s）')
    for ax in axs[-1]:ax.set_xlabel('仿真时间（s）')
    fig.text(.5,.023,'新路径 H04，起步后前 50 s。灰色细线为该次作业的目标车速。',ha='center')
    fig.subplots_adjust(left=.08,right=.985,top=.80,bottom=.14,wspace=.18,hspace=.30)
    write(fig,'06_同一权重的实际车速')

def learning_plot(lock):
    records={r['name']:r for r in lock['candidates']}
    names=list(records);names.sort(key=lambda n:0 if n=='before' else int(n[-2:]) if n.startswith('search') else 12+int(n[-2:]) if n.startswith('ppo') else 33 if n=='step50' else 34)
    xx={k:i for i,k in enumerate(names)};selected=lock['selected']['name']
    fig,axs=plt.subplots(1,2,figsize=(11.0,4.5))
    groups=[['before','search04','search08','search12'],[lock['ppo_parent'],'ppo05','ppo10','ppo15','ppo20']]
    for ax,field,title in zip(axs,('high','protection'),('2.0 m/s 四段换向','低中速掉头及出弯')):
        def metric(n):
            if field=='high':return records[n]['high_cm']['switch']
            raw=read(OUT/'development'/(n+'.json'))['means'];return np.mean([raw[f'{v}/{w}']['turns_exit'] for v in SPEEDS[:-1] for w in WAVES])
        for group in groups:ax.plot([xx[n] for n in group],[metric(n) for n in group],color='#8ba4a8',lw=1.25,zorder=0)
        for n in names:
            ax.scatter(xx[n],metric(n),s=130 if n==selected else 37,marker='*' if n==selected else 'o',
                       color='#ab541f' if n==selected else '#006f82',zorder=2)
        ax.axhline(metric('before'),ls=':',lw=1,color='#777');ax.set_title(title)
        labs=['初始' if n=='before' else n[4:]+'%改动' if n.startswith('step') else n.replace('search','S').replace('ppo','P') for n in names]
        ax.set_xticks(range(len(names)),labs,rotation=40,ha='right');ax.grid(axis='y',alpha=.18)
    axs[0].set_ylabel('验证路径横向误差 RMS（cm）')
    fig.suptitle('共享权重在独立选模路径上的表现',fontsize=15,fontweight='bold',y=.96)
    fig.text(.5,.10,'S 为闭环回报搜索，P 为 PPO 更新。末两点只保留部分权重改动。星号为冻结权重。',ha='center',fontsize=10)
    fig.subplots_adjust(left=.075,right=.99,top=.78,bottom=.26,wspace=.21)
    write(fig,'05_自主学习与选模')


def main():
    style()
    means={(r['speed'],r['wave'],r['phase']):r for r in table('phase_means')}
    pairs={(r['speed'],r['wave'],r['phase'],r['reference']):r for r in table('paired_changes')}
    high_reversals(means);full_stages(means);retention(pairs);signed_example(read(OUT/'protocol.json'));learning_plot(read(OUT/'lock.json'));speed_plot(read(OUT/'protocol.json'))


if __name__=='__main__':main()
