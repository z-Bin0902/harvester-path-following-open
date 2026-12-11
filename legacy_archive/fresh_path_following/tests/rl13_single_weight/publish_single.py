"""Publish paired single-actor results and figures from the audited trajectories."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np
from pathlib import Path

from single_weight import MODELS, OUT, POLICIES, WAVES, baseline, read
from score_single import load_table
from omega_score import series, write_table
from selfdrive_figures import style

NAMES={'low_only':'固定低中速权重','high_only':'固定高速权重','fixed':'Fixed-MPC','mhe':'MHE-MPC'}
WL={'B':'无附加扰动','W1':'较小波动','W2':'较大波动'}
PH={'initial':'上线 0–6 s','straight':'稳定直线','switch':'四段换向','middle':'中间长圆弧',
    'turns':'完整掉头','exit':'出弯后 6 s','turns_exit':'掉头含出弯'}
COLORS=dict(zip(MODELS,('#086b91','#8b3f83','#4b555a','#b45524')))
LINE=dict(zip(MODELS,('-','--',':','-.')))
MARK=dict(zip(MODELS,('o','D','^','s')))
FIG=OUT/'figures'


def fnum(v):
    return '—' if v is None else f'{v:.2f}'


def handles():
    return [Line2D([],[],c=COLORS[a],ls=LINE[a],lw=1.6,marker=MARK[a],ms=5,label=NAMES[a]) for a in MODELS]


def speeds_plot(same):
    fig,axs=plt.subplots(2,2,figsize=(9,6.3))
    for k,(speed,ax) in enumerate(zip(baseline.SPEEDS,axs.flat)):
        group=[same[speed,w,'turns_exit'] for w in WAVES]
        for a in MODELS:
            ax.plot(range(3),[r[a+'_cm'] for r in group],color=COLORS[a],marker=MARK[a],ms=5,
                    ls=LINE[a],lw=1.8)
        ax.set_title(f'{chr(97+k)}   {speed:.2f} m/s（共同路径 {int(group[0]["n"])}/8）',loc='left')
        ax.set_xticks(range(3),[WL[x] for x in WAVES]);ax.set_xlim(-.12,2.12)
        ax.set_ylim(bottom=0);ax.grid(axis='y',alpha=.22)
        if k%2==0:ax.set_ylabel('割台横向误差 RMS / cm')
    upper=max(ax.get_ylim()[1] for ax in axs.flat[:3])
    for ax in axs.flat[:3]:ax.set_ylim(0,upper)
    fig.legend(handles=handles(),loc='upper center',ncol=4,frameon=False,
               title='每套权重独立覆盖四档目标速度，计入两个掉头及各自出弯后 6 s')
    fig.subplots_adjust(left=.10,right=.98,top=.83,bottom=.09,hspace=.49,wspace=.23)
    return fig


def high_plot(stages,rows):
    fig,(left,right)=plt.subplots(1,2,figsize=(11.5,4.75),gridspec_kw={'width_ratios':[.90,1.23]})
    xx=[]
    for z,a in enumerate(MODELS):
        vals=[stages[2.,'W2',ph][a+'_cm'] for ph in PH]
        xx.extend(x for x in vals if x is not None)
        left.plot(vals,np.arange(len(PH))+(z-1.5)*.14,ls='',c=COLORS[a],marker=MARK[a],ms=6,zorder=4)
    for j in range(0,len(PH),2):left.axhspan(j-.47,j+.47,facecolor='#f1f4f5',lw=0,zorder=1)
    left.set_yticks(range(len(PH)),[f'{s}（{int(stages[2.,"W2",k]["n_four"])}/8）' for k,s in PH.items()])
    left.set_ylim(len(PH)-.5,-.55);left.set_xlim(0,10*np.ceil((max(xx)+4)/10))
    left.set_xlabel('割台横向误差 RMS / cm');left.grid(axis='x',alpha=.23)
    left.set_title('a   同一路径的分阶段误差',loc='left')
    selected={r['arm']:r for r in rows if r['condition_id']=='N04v4_W2'}
    seg=np.loadtxt(Path(selected['high_only']['source'])/'segments.csv',delimiter=',')
    for i in (1,9):right.axvspan(seg[i,0],seg[i+7,0],color='#e3ebef',lw=0)
    for i in (3,5,11,13):right.axvspan(seg[i,0],sum(seg[i,:2]),color='#b6cbd6',lw=0)
    right.axhline(0,lw=.7,c='#6b7477')
    for a in POLICIES:
        r=selected[a]
        if not r['known_diagnostics']:continue
        tr=series(Path(r['source']))
        right.plot(tr['s_truth_m'],100*tr['ey_truth_m'],c=COLORS[a],ls=LINE[a],lw=1.8)
        if not r['completed']:right.plot(tr['s_truth_m'][-1],100*tr['ey_truth_m'][-1],'x',c=COLORS[a],ms=8)
    right.margins(x=.01);right.set_xlabel('沿参考路径的投影里程 / m');right.set_ylabel('割台横向误差 / cm')
    right.grid(axis='y',alpha=.21);right.set_title('b   N04 路径，两套 RL 权重的实际横偏',loc='left')
    hs=handles()+[Patch(facecolor='#e3ebef',label='掉头段'),Patch(facecolor='#b6cbd6',label='换向段')]
    fig.legend(handles=hs,loc='upper center',ncol=6,frameon=False,title='2.0 m/s 作业目标，较大速度波动',
               handlelength=2.1,columnspacing=1.,fontsize=9.4)
    fig.subplots_adjust(left=.135,right=.985,bottom=.15,top=.80,wspace=.24)
    return fig


def overall(rows):
    out=[]
    for wavegroup in ('all',*WAVES):
        for ph in PH:
            group=[r for r in rows if r['phase']==ph and (wavegroup=='all' or r['wave']==wavegroup)]
            common=[r for r in group if all(r[a+'_cm'] is not None for a in POLICIES)]
            rec=dict(wave=wavegroup,phase=ph,total=len(group),n=len(common))
            for a in (*POLICIES,'scheduled'):
                vals=[r[a+'_cm'] for r in common]
                rec[a+'_cm']=float(np.mean(vals)) if vals else None
                rec[a+'_worst_path_cm']=max(vals,default=None)
            rec['low_wins']=sum(r['low_only_cm']<r['high_only_cm']-baseline.EPS for r in common)
            rec['high_wins']=sum(r['high_only_cm']<r['low_only_cm']-baseline.EPS for r in common)
            out.append(rec)
    write_table(OUT/'overall_rl.csv',out)
    return {(r['wave'],r['phase']):r for r in out}


def report(stages,overall_rl):
    data=read(OUT/'audit.json')
    counts=load_table(OUT/'completion.csv')
    p=load_table(OUT/'versus_mpc.csv')
    pair={(r['speed'],r['wave'],r['phase'],r['arm'],r['reference']):r for r in p}
    lines=[]
    add=lines.append
    def table(head,entries):
        add('| '+' | '.join(head)+' |')
        add('| '+' | '.join(['---']+['---:']*(len(head)-1))+' |')
        for entry in entries:add('| '+' | '.join(str(x) for x in entry)+' |')
        add('')
    add('# 四档作业速度共用一套 RL 权重的双 Ω 对照')
    add('')
    add('## 总结')
    add('')
    op=overall_rl['all','turns_exit']
    finished={a:sum(r['complete'] for r in counts if r['arm']==a) for a in MODELS}
    add(f'固定低中速权重完成 {int(finished["low_only"])}/96 场，固定高速权重完成 {int(finished["high_only"])}/96 场。对 {int(op["n"])} 个两套 RL 均完整完成评分阶段的工况等权平均，两个掉头及每次出弯后 6 s 的割台横向均方根误差分别为 {fnum(op["low_only_cm"])} 和 {fnum(op["high_only_cm"])} cm。原分速方案在同一组工况上为 {fnum(op["scheduled_cm"])} cm。这个平均值给予四档速度、三档扰动和八条路径相同权重。')
    add('')
    lower=[stages[v,w,'turns_exit'] for v in baseline.SPEEDS[:3] for w in WAVES]
    high=stages[2.,'W2','turns_exit'];bend=stages[2.,'W2','turns'];ex=stages[2.,'W2','exit']
    add(f'若作业目标是四档速度共用一套 RL，同时重视掉头和回到直线后的精度，优先保留现有低中速权重。它在低中速 {int(sum(r["low_wins"] for r in lower))}/{int(sum(r["n_rl"] for r in lower))} 个配对工况的误差更小。在 2.0 m/s 较大波动下，高速权重在完整掉头上胜 {int(bend["high_wins"])}/{int(bend["n_rl"])}，低中速权重在出弯恢复上胜 {int(ex["low_wins"])}/{int(ex["n_rl"])}。将两阶段合并，低中速权重与高速权重分别为 {fnum(high["rl_pair_low_only_cm"])} 和 {fnum(high["rl_pair_high_only_cm"])} cm，各有 {int(high["low_wins"])} 和 {int(high["high_wins"])} 条路径更准。该判断适用于这两套现有权重和这批双 Ω 工况。')
    add('')
    add('低中速权重是上轮分配给 0.8、1.0、1.25 m/s 的双 Ω 基线 PPO 第 16 轮，高速权重是上轮分配给 2.0 m/s 的换向专项策略搜索第 15 轮。本次让每份权重独立覆盖所有速度和扰动。两者均按 0.2 s 控制周期读取实测速度、更新未来 2.6 s 的 13 个预瞄点并输出后轮转向增量。')
    add('')
    add('## 两套固定权重在各档作业速度的表现')
    add('')
    add('单位为 cm。每条路径先合并两个完整掉头及两次出弯后各 6 s 的采样计算 RMS，再对路径等权平均。以下表格保留两套 RL 共同完成该阶段的路径，表内次序为固定低中速权重 / 固定高速权重。')
    add('')
    entries=[]
    for v in baseline.SPEEDS:
        line=[f'{v:.2f}']
        for w in WAVES:
            r=stages[v,w,'turns_exit']
            line.append(' / '.join(fnum(r['rl_pair_'+a+'_cm']) for a in POLICIES)+f'（{int(r["n_rl"])}/8）')
        entries.append(line)
    table(['作业目标 / (m/s)',*[WL[w] for w in WAVES]],entries)
    add('## 同时与两套 MPC 比较')
    add('')
    add('下表为较大速度波动下，四种方案均完整完成两个掉头及出弯评分的同一批路径。原分速方案在前三档等同于固定低中速权重，在 2.0 m/s 等同于固定高速权重。')
    add('')
    table(['目标 / (m/s)','共同路径',*[NAMES[a]+' / cm' for a in MODELS]],[
        [f'{v:.2f}',f'{int(r["n_four"])}/8',*[fnum(r[a+'_cm']) for a in MODELS]] for v in baseline.SPEEDS
        for r in [stages[v,'W2','turns_exit']]])
    add('## 高速较大波动时的分段成绩')
    add('')
    add('每个阶段只纳入四种方案均走完该段的路径。中途终止的试验计入完成率分母。掉头合并含两个完整掉头，出弯单独取两个各 6 s 的窗口。')
    add('')
    table(['阶段','共同路径',*[NAMES[a]+' / cm' for a in MODELS]],
          [[s,f'{int(r["n_four"])}/8',*[fnum(r[a+'_cm']) for a in MODELS]] for ph,s in PH.items()
           for r in [stages[2.,'W2',ph]]])
    add('与每个 MPC 单独配对时可利用更多完整路径。下表报告 RL 误差较小的场数，分母为两者均完成该阶段的路径数。')
    add('')
    wins=[]
    for ph in ('switch','middle','turns','exit','turns_exit'):
        rec=[PH[ph]]
        for a in POLICIES:
            for ref in ('fixed','mhe'):
                r=pair[2.,'W2',ph,a,ref];rec.append(f'{int(r["wins"])}/{int(r["n"])}')
        wins.append(rec)
    table(['阶段','低中速权重胜 Fixed','低中速权重胜 MHE','高速权重胜 Fixed','高速权重胜 MHE'],wins)
    add('## 完成情况和核验')
    add('')
    diagnostics=[]
    for a in MODELS:
        rr=[r for r in counts if r['arm']==a]
        cols=('complete','clean','fault_count','fallback_runs','command_angle_violations','command_rate_violations',
              'wheel_angle_violations','wheel_rate_violations')
        diagnostics.append([NAMES[a],*[int(sum(r[k] for r in rr)) for k in cols]])
    table(['控制器','到达终点 / 96','无故障回退越限且到终点','故障拍','回退场数','指令角越限','指令角速率越限','轮角越限','轮角速率越限'],diagnostics)
    add('使用上轮 8 条双 Ω 验证路径、相同的初始姿态与车辆参数。无附加纵向力、上限 1.5 kN 和上限 3.0 kN 的时变纵向力分别对应三档扰动。波形由周期 16 s 与 5 s 的分量叠加，各组共享相同外力输入，实际车速由车辆动力学产生。')
    add('')
    add(f'本次新增 88 场闭环仿真，另复用 104 条 RL 和 192 条 MPC 原始轨迹，共核对 {data["independent_runs"]} 场。原分速成绩取自相应权重的同一条轨迹。已核对每场的权重身份、路径、初始物理状态、纵向力时序和转向约束。从车辆真值重建割台横偏的最大差为 {data["max_rebuilt_error_difference_m"]:.2g} m。逐拍回算 {data["replayed_policy_actions"]:,} 个 RL 动作，转向命令最大差为 {data["max_policy_replay_diff_deg"]:.2g}°。训练更新为 0。')
    add('')
    add('## 图和数据')
    add('')
    add('[两张矢量图 PDF](figures/单权重双Omega对照.pdf) · [四档速度对照](figures/01_四档速度单权重对照.png) · [高速分段和实际轨迹横偏](figures/02_高速分段与横偏.png)')
    add('')
    add('[每条路径的分段成绩](per_path.csv) · [按速度和扰动汇总](phases.csv) · [与两套 MPC 分别配对](versus_mpc.csv) · [完成与约束](completion.csv) · [各工况等权的 RL 成绩](overall_rl.csv) · [冻结权重与试验条件](protocol.json)')
    add('')
    (OUT/'REPORT.md').write_text('\n'.join(lines))


def main():
    style();FIG.mkdir(exist_ok=True)
    stages={(r['speed'],r['wave'],r['phase']):r for r in load_table(OUT/'phases.csv')}
    same={(r['speed'],r['wave'],r['phase']):r for r in load_table(OUT/'same_paths_all_strengths.csv')}
    rows=load_table(OUT/'native_scores.csv')
    totals=overall(load_table(OUT/'per_path.csv'))
    with PdfPages(FIG/'单权重双Omega对照.pdf') as pdf:
        for name,f in [('01_四档速度单权重对照',speeds_plot(same)),('02_高速分段与横偏',high_plot(stages,rows))]:
            f.savefig(FIG/(name+'.png'),dpi=300,facecolor='white');pdf.savefig(f,facecolor='white');plt.close(f)
    report(stages,totals)


if __name__=='__main__':main()
