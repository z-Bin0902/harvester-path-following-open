"""Single-column plots for the trajectory, estimation, and policy sections."""
from functools import lru_cache
import json
import re

import h5py
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.colors import TwoSlopeNorm
import numpy as np

import figures_final as F
from launch_final import ROOT

ART = ROOT / 'results/rl13_shared_omega_20261130'
CORE = 'paper / P1B / 2.0 m/s'
COLORS = ('#244f93', '#ba5c24', '#14765b', '#705484')
ARMS = F.ARMS


def small(nrows, height, legend=True):
    fig, axes = plt.subplots(nrows, 1, figsize=(3.49, height), squeeze=False,
                             layout='constrained')
    fig.get_layout_engine().set(w_pad=.027, h_pad=.025, rect=(0, 0, 1, .932 if legend else .995))
    for ax in axes.flat:
        ax.grid(axis='y', lw=.42, color='#d8dcdf')
    return fig, list(axes.flat)


def legend(fig, entries=None, cols=3):
    entries = F.handles() if entries is None else entries
    fig.legend(handles=entries, loc='upper center', ncol=cols, fontsize=7,
               handlelength=1.65, columnspacing=.9, borderpad=0, bbox_to_anchor=(.5, 1.0))


def keys(names, colors=COLORS):
    return [Line2D([], [], lw=1.2, color=c, label=k) for k, c in zip(names, colors)]


def line(ax, x, y, arm):
    ax.plot(x, y, color=F.PALETTE[arm], ls=F.LINE[arm], lw=1.0)


@lru_cache(maxsize=150)
def route(case, arm):
    return F.rows_for(case, arm)


def components(case, arm, group, fields):
    with h5py.File(F.folder(case, arm) / 'run.mat') as h:
        g = h['r/logs/' + group]
        if 'named' in g:
            values=[g['named/' + k][()].ravel() for k in fields]
        else:
            assert group=='truth' and g['values'].shape[0]==43
            schema=(ROOT/'src/plant_unknown_public_interface_schema.m').read_text()
            names=re.findall(r'"([^"]+)"',schema.split('schema.truth43.names = [',1)[1].split('];',1)[0])
            assert len(names)==43
            values=[g['values'][names.index(k)] for k in fields]
        return [g['t'][()].ravel(),*values]


def plots_reference():
    fig1, axes1 = small(4, 4.0, legend=False)
    fig2, axes2 = small(4, 4.0)
    for j, path in enumerate(F.PATHS):
        case = F.arg_id('P1B', path, 2.)
        ax = axes1[j]
        tr, sg = route(case, 'fixed')
        # Use the analytic segment definition, including both endpoints of each ramp.
        for s, length, k0, k1 in sg:
            ax.plot([s, s + length], [k0, k1], color=COLORS[0], lw=1.4)
        for k in range(1, len(sg)):
            ax.plot([sg[k,0]]*2, [sg[k-1,3], sg[k,2]], color=COLORS[0], lw=.65)
        ax.set(title=F.PN[path], ylabel='曲率（1/m）')
        ax = axes2[j]
        F.bandplot(ax, sg)
        for arm in ARMS:
            tr, _ = route(case, arm)
            line(ax, tr['s_truth_m'], np.rad2deg(tr['epsi_truth_rad']), arm)
        ax.set(title=F.PN[path], ylabel='航向误差（°）')
    for axes in (axes1, axes2):
        axes[-1].set_xlabel('参考路径里程（m）')
    legend(fig2)
    F.save(fig1,'fig23_path_curvature','四类作业路径的有符号曲率',CORE+' / segments.csv 的各段长度与端点曲率')
    F.save(fig2,'fig24_heading','四类路径的航向跟踪误差',CORE+' / 四类路径的 epsi_truth_rad')


def plots_s():
    case = F.arg_id('P1B', 's_bend', 2.)
    for exit_plot in (False, True):
        fig, axes = small(2, 3.28)
        for arm in ARMS:
            tr, sg = route(case, arm)
            bends = [r for r in sg if np.max(np.abs(r[2:])) > 1e-9]
            assert len(bends) == 2
            for j, (ax, seg) in enumerate(zip(axes, bends)):
                boundary = seg[0] + (seg[1] if exit_plot else 0.)
                t0 = tr['t_s'][np.flatnonzero(tr['s_truth_m'] >= boundary-1e-10)[0]]
                dt = tr['t_s']-t0
                selected = ((dt >= -.001) & (dt < 5.999)) if exit_plot else ((dt >= -3.001) & (dt <= 3.001))
                line(ax, dt[selected], 100*tr['ey_truth_m'][selected], arm)
                if arm == ARMS[0]:
                    ax.axvline(0, lw=.55, c='#53585c')
                    ax.axhline(0, lw=.55, c='#53585c')
                    if exit_plot: ax.axhspan(-5,5,color='#e5f0eb',zorder=-5)
                    ax.set(title='第一段圆弧' if j==0 else '第二段圆弧', ylabel='横向误差（cm）')
        axes[-1].set_xlabel(('相对出弯' if exit_plot else '相对入弯')+'时间（s）')
        legend(fig)
        F.save(fig,'fig26_s_exit' if exit_plot else 'fig25_s_entry',
               'S 弯两次出弯后 6 s' if exit_plot else 'S 弯两次入弯前后 3 s',
               CORE+' / S 弯 / 对齐每条轨迹穿越相应边界的首个控制拍')


def plots_dynamics():
    case = F.arg_id('P1B', 'compound_omega', 2.)
    fig1, rate = small(2, 3.35)
    fig2, (phase,) = small(1, 3.35)
    fig3, tire = small(2, 3.12)
    for arm in ARMS:
        tr, sg = route(case, arm)
        t = tr['t_s']
        fields = ['deltaDot','vx','vy','r','alphaEffFL','alphaEffFR','alphaEffRL','alphaEffRR','FyFL','FyFR','FyRL','FyRR']
        tt, raw_rate, vx, vy, yaw, *wheel = components(case, arm, 'truth', fields)
        xy = [np.interp(t, tt, v) for v in (vx,vy,yaw,*wheel)]
        vx5,vy5,yaw5 = xy[:3]
        steer_rate = np.rad2deg(np.diff(tr['delta_cmd_rad'])) / np.diff(t)
        line(rate[0],tr['s_truth_m'][1:],steer_rate,arm)
        line(rate[1],tr['s_truth_m'],np.rad2deg(np.interp(t,tt,raw_rate)),arm)
        masks,flags = F.phase_masks(t,tr['s_truth_m'],sg,True)
        assert flags['turn']
        for seg in ('turn1','turn2'):
            m=masks[seg]
            line(phase,np.rad2deg(np.arctan2(vy5[m],vx5[m])),np.rad2deg(yaw5[m]),arm)
        for j,ax in enumerate(tire):
            alpha = np.rad2deg((xy[3+2*j]+xy[4+2*j])*.5)
            force = (xy[7+2*j]+xy[8+2*j])/1000.
            m = masks['turn']
            ax.scatter(alpha[m],force[m],s=2.2,alpha=.42,color=F.PALETTE[arm],edgecolors='none')
    for ax,title in zip(rate,['转角命令的拍间速率','实际后轮瞬时角速率']):
        ax.axhline(16,c='#5b5960',ls=':',lw=.85)
        ax.axhline(-16,c='#5b5960',ls=':',lw=.85)
        ax.set(title=title,ylabel='转向速率（°/s）')
    rate[-1].set_xlabel('参考路径里程（m）')
    phase.set(xlabel='车身侧偏角 β（°）',ylabel='横摆角速度（°/s）')
    for ax,title in zip(tire,['前轴','后轴']):
        ax.set(title=title,ylabel='轴侧向力（kN）')
    tire[-1].set_xlabel('左右轮平均有效侧偏角（°）')
    for fig in (fig1,fig2,fig3): legend(fig)
    F.save(fig1,'fig27_rates','命令增量与后轮实际转向速率',CORE+' / 双 Ω / 控制命令以及原生 deltaDot')
    F.save(fig2,'fig28_sideslip','两次掉头的车身侧偏角与横摆角速度',CORE+' / 双 Ω / 仅完整掉头区间，实测车辆真值')
    F.save(fig3,'fig29_tires','软胎前后轴的侧偏角与轮胎侧向力',CORE+' / 双 Ω / 每个控制拍的有效侧偏角与轮胎坐标系 Fy')


def paper_statistics():
    fig1,(tails,) = small(1,3.12)
    fig2,(act,) = small(1,3.12)
    fig3,(dwell,) = small(1,3.1)
    ticks = np.zeros((3,4))
    counts = np.zeros(3)
    for j,arm in enumerate(ARMS):
        tail,peak = [],[]
        for case in F.ids('paper'):
            tr,sg = route(case,arm)
            t = tr['t_s']; s = tr['s_truth_m']
            m,done = F.phase_masks(t,s,sg,True)
            assert done['turn']
            bend=m['turn']; e=100*tr['ey_truth_m'][bend]
            cmd=np.rad2deg(tr['delta_cmd_rad']); dt=np.diff(t)
            increment=np.abs(np.diff(cmd)/dt)
            q=bend[:-1]&bend[1:]
            assert q.any()
            act.scatter(increment[q].mean(),np.sqrt(np.mean(e**2)),marker=F.MARK[arm],
                        s=12,color=F.PALETTE[arm],linewidth=.3,edgecolor='white',alpha=.75)
            tail.append(np.quantile(abs(e),.95));peak.append(np.max(abs(e)))
            tt,wheel,wheelrate=components(case,arm,'truth',['delta','deltaDot'])
            w=np.abs(np.rad2deg(np.interp(t[1:],tt,wheel)))
            wr=np.abs(np.rad2deg(np.interp(t[1:],tt,wheelrate)))
            ticks[j]+=np.array([np.sum(np.abs(cmd[1:])>=31.95),np.sum(w>=32.95),
                                np.sum(increment>=15.95),np.sum(wr>=15.95)])
            counts[j]+=len(t)-1
        for arr,ls in [(tail,'-'),(peak,'--')]:
            tails.step(np.sort(arr),np.arange(1,len(arr)+1)/len(arr),where='post',lw=1.1,ls=ls,color=F.PALETTE[arm])
        x=np.arange(4)
        dwell.bar(x+(j-1)*.25,100*ticks[j]/counts[j],width=.24,color=F.PALETTE[arm])
    tails.set(xlabel='单场弯段误差统计量（cm）',ylabel='累计工况比例',ylim=(0,1.03))
    tails.annotate('实线 95 分位\n虚线 最大值',(.97,.09),xycoords='axes fraction',ha='right',fontsize=7.2)
    act.set(xlabel='弯内平均绝对命令变化率（°/s）',ylabel='弯段横向 RMS（cm）')
    dwell.set(xticks=np.arange(4),xticklabels=['命令角','实际角','命令速率','实际速率'],ylabel='接近限值的拍数占比（%）')
    legend(fig1,keys([F.NAMES[a] for a in ARMS],[F.PALETTE[a] for a in ARMS]))
    legend(fig2);legend(fig3)
    F.save(fig1,'fig30_tails','48 场完整弯段横向误差的尾部', 'paper / 每场 95 分位和绝对峰值 / 48 对三方记录')
    F.save(fig2,'fig31_activity','48 场弯段的转向变化率与跟踪精度','paper / 只取连续两拍均在弯内的命令差')
    F.save(fig3,'fig32_constraints','48 场中转向命令与实际轮角接近约束的拍数','paper / 误差容差 0.05° 或 0.05°/s / 排除各场首拍')


def estimation():
    case=F.arg_id('P1B','compound_omega',2.)
    tr,_=route(case,'mhe')
    fig1,st=small(2,3.1,legend=False)
    fig2,ac=small(2,3.1)
    fig3,(obj,)=small(1,3.1)
    tt,vy,r=components(case,'mhe','truth',['vy','r'])
    t,valid,vyhat,rhat=components(case,'mhe','mhe/estimate',['valid','vy','r'])
    good=(valid>.5)&(t<=tr['t_s'][-1]);s=np.interp(t[good],tr['t_s'],tr['s_truth_m'])
    for ax,true,hat,factor,label in zip(st,(vy,r),(vyhat,rhat),(100.,180./np.pi),('横向速度残差（cm/s）','横摆角速度残差（°/s）')):
        ax.plot(s,(hat[good]-np.interp(t[good],tt,true))*factor,c=COLORS[2],lw=1)
        ax.axhline(0,lw=.5,c='#444');ax.set_ylabel(label)
    st[-1].set_xlabel('参考路径里程（m）')
    t,valid,wn,zeta,updates=components(case,'mhe','mhe/actuator',['valid','wn','zeta','updates'])
    good=(valid>.5)&(t<=tr['t_s'][-1]);s=np.interp(t[good],tr['t_s'],tr['s_truth_m'])
    for ax,signal,prior,actual,label in zip(ac,(wn,zeta),(2.217,.565),(2.671,.503),('固有频率（rad/s）','阻尼比')):
        ax.plot(s,signal[good],color=COLORS[2],lw=1.1)
        ax.axhline(prior,ls='--',lw=.8,color='#626978');ax.axhline(actual,ls=':',lw=1,color='#bd652c')
        change=np.r_[True,np.diff(updates[good])>0]
        ax.scatter(s[change],signal[good][change],s=3,color=COLORS[2])
        ax.set_ylabel(label)
    ac[-1].set_xlabel('参考路径里程（m）')
    legend(fig2,[Line2D([],[],c=c,ls=ls,label=lab) for c,ls,lab in [(COLORS[2],'-','估计'),('#626978','--','先验'),('#bd652c',':','车辆设定')]])
    t,valid,arr,meas,process,total=components(case,'mhe','mhe/diagnostic',['valid','arrivalCost','measurementCost','processCost','objective'])
    good=(valid>.5)&(t<=tr['t_s'][-1]);s=np.interp(t[good],tr['t_s'],tr['s_truth_m'])
    assert np.allclose((arr+meas+process)[good],total[good],rtol=1e-6,atol=1e-7)
    names=['到达项','测量项','过程项']
    for v,c in zip((arr,meas,process),COLORS):
        # Zero terms cannot be represented on a logarithmic axis.
        y=v[good];obj.plot(s,np.where(y>0,y,np.nan),lw=.72,c=c)
    obj.set(yscale='log',xlabel='参考路径里程（m）',ylabel='MHE 目标函数分项')
    legend(fig3,keys(names))
    F.save(fig1,'fig33_mhe_states','MHE 横向速度与横摆角速度估计残差',CORE+' / 双 Ω / estimate.valid / 估计减车辆真值')
    F.save(fig2,'fig34_actuator_id','双 Ω 中转向执行器的在线辨识',CORE+' / 双 Ω / mhe.actuator.wn、zeta、updates')
    F.save(fig3,'fig35_mhe_cost','沿程 MHE 到达、测量与过程代价',CORE+' / 双 Ω / 三项之和逐拍核对原生 objective')


def heatmap():
    fig,axes=small(2,3.12,legend=False)
    maps=[]
    for other in ('fixed','mhe'):
        arr=np.empty((3,16))
        for j,cond in enumerate(('K0','P2','P1B')):
            for k,path in enumerate(F.PATHS):
                for h,v in enumerate(F.SP):
                    case=F.arg_id(cond,path,v)
                    arr[j,4*k+h]=F.data(case,'rl')['phases']['turn']['cm']-F.data(case,other)['phases']['turn']['cm']
        maps.append(arr)
    lim=max(abs(z).max() for z in maps)
    for ax,other,arr in zip(axes,('Fixed-MPC','MHE-MPC'),maps):
        ax.grid(False)
        im=ax.imshow(arr,aspect='auto',cmap='RdBu_r',norm=TwoSlopeNorm(vmin=-lim,vcenter=0,vmax=lim))
        ax.set(yticks=[0,1,2],yticklabels=['空载','满载','软胎'],
               xticks=[1.5,5.5,9.5,13.5],xticklabels=['左 90°','右 90°','S 弯','双 Ω'],title='RL 减 '+other)
        for b in (3.5,7.5,11.5):ax.axvline(b,c='white',lw=1.15)
    cbar=fig.colorbar(im,ax=axes,orientation='horizontal',shrink=.9,aspect=36)
    cbar.set_label('弯段 RMS 差（cm）')
    F.save(fig,'fig36_case_heatmap','论文 48 场中 RL 对两套 MPC 的逐场差值','paper / 每种路径内部按 0.8、1.0、1.25、2.0 m/s 从左到右')


def training():
    jread=lambda path:json.loads((ART/path).read_text())
    fig,axes=small(2,3.28,legend=False)
    search=[jread(f'search/u{k:02d}/update.json') for k in range(1,13)]
    ppo=[jread(f'ppo/u{k:02d}/update.json') for k in range(1,21)]
    for x,z in enumerate(search,1):
        scores=np.array(z['scores'],dtype=float)
        # Compare candidates only inside their own matched batch.
        scores=scores[np.isfinite(scores)]
        axes[0].scatter([x]*len(scores),scores,marker='.',color='#85a8ba',s=13)
        axes[0].scatter(x,z['scores'][z['winner']],marker='s',color=COLORS[0],s=10)
    axes[0].axhline(1,lw=.7,color='#62656a',ls='--')
    axes[0].set(yscale='log',xlabel='闭环回报搜索轮次',ylabel='同批相对代价',xticks=[1,4,8,12])
    gain=[z['objective_gain'] for z in ppo]
    axes[1].bar(np.arange(1,21),gain,color=COLORS[2],width=.77)
    axes[1].set(xlabel='PPO 更新轮次',ylabel='代理目标增益',xticks=[1,5,10,15,20])
    F.save(fig,'fig37_policy_training','冻结策略此前的闭环搜索与 PPO 更新','11 月 30 日训练 / search/u01…u12、ppo/u01…u20 的 update.json')
    fig,axes=small(2,3.28,legend=False)
    names=['before','search12','ppo05','ppo10','ppo15','ppo20'];xx=np.arange(len(names))
    vals=[jread(f'development/{n}.json')['means'] for n in names]
    for ax,metric,label,speeds in [(axes[0],'switch','高速四次换向（cm）',[2.]),(axes[1],'exit','低中速出弯（cm）',[.8,1.,1.25])]:
        for k,level in enumerate(('B','W1','W2')):
            y=[np.mean([m[f'{v:.1f}/{level}' if v!=1.25 else '1.25/'+level][metric] for v in speeds]) for m in vals]
            ax.plot(xx,y,lw=1,color=COLORS[k],marker=['o','s','^'][k],ms=2.9)
        ax.axvline(4,color='#3a4041',ls=':',lw=.9)
        ax.set(xticks=xx,xticklabels=['起点','搜索12','P5','P10','P15','P20'],ylabel=label)
    axes[-1].set_xlabel('验证检查点（P 表示 PPO）')
    axes[0].legend(keys(['0 N','1500 N','3000 N']),['0 N','1500 N','3000 N'],loc='best',ncols=3,fontsize=6.1,handlelength=1.0,columnspacing=.6)
    assert jread('lock.json')['selected']['name']=='ppo15'
    F.save(fig,'fig38_policy_choice','按未参与更新的开发路径选择共享权重','11 月 30 日选模 / development/*.json、lock.json / 同一组三条几何、36 个工况')


def render_details():
    start=len(F.registered)
    with plt.rc_context({'font.size':7.7,'axes.titlesize':8.1,'axes.labelsize':7.4,
                         'xtick.labelsize':6.8,'ytick.labelsize':6.8}):
        plots_reference();plots_s();plots_dynamics();paper_statistics()
        estimation();heatmap();training()
    result=F.registered[start:]
    assert len(result)==16 and len({r['file'] for r in result})==16
    return result


if __name__=='__main__':
    F.style()
    print('Rendered',len(render_details()),'additional single-column figures.')
