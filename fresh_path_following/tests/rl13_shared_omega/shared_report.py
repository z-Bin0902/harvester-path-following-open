"""Write the Chinese evidence report only after the native comparison and replay audit."""
from pathlib import Path
from collections import Counter
import numpy as np
from shared_plan import ARMS,CODE,OUT,SPEEDS,START,SW,WAVES,digest,read
from shared_figures import WL,PH,ZH,table

def number(x):
    return '—' if x is None else f'{x:.2f}'

def mdtable(header,rows):
    return '| '+' | '.join(header)+' |\n| '+' | '.join(['---']*len(header))+' |\n'+'\n'.join('| '+' | '.join(map(str,r))+' |' for r in rows)

def write_report():
    a=read(OUT/'audit.json');p=read(OUT/'protocol.json');lock=read(OUT/'lock.json');verify=read(OUT/'verification/result.json')
    assert p['start_sha256']==digest(START) and a['mat_sha256']==digest(OUT/'candidate.mat')
    means={(r['speed'],r['wave'],r['phase']):r for r in table('phase_means')}
    pairs={(r['speed'],r['wave'],r['phase'],r['reference']):r for r in table('paired_changes')}
    guard=table('retention');status=table('completion');recovery=table('exit_recovery')
    logs=table('phase_scores')
    search=[read(f) for f in sorted((OUT/'search').glob('u*/update.json'))]
    ppo=[read(f) for f in sorted((OUT/'ppo').glob('u*/update.json'))]
    gc=Counter((g['speed']==2,g['passes']) for g in guard)
    bad=[g for g in guard if not g['passes']]
    diffs=[pairs[2.,'all',k,'before']['delta_cm'] for k in SW]
    ref=pairs[2.,'all','switch','before']
    high_after=sum(d<0 for d in diffs)
    totals={arm:[r for r in status if r['arm']==arm and r['wave']=='all'] for arm in ARMS}
    lines=['# 一套 RL 权重在四档车速下的双 Ω 路径跟踪','',
       f'冻结策略 {lock["selected"]["name"]} 来自原低中速 RL。整个作业使用同一组神经网络参数，实际车速仍是每 0.2 s 更新的一项观测。','',
       '## 总结','',
       f'- 2.0 m/s 换向合并 RMS 由 {ref["reference_cm"]:.2f} cm 变为 {ref["trained_cm"]:.2f} cm。逐次比较，四个阶段均值中有 {high_after} 个改善。逐工况合并换向比较，改善 {int(ref["wins"])}/{int(ref["n"])} 个。',
       '- 同场高速换向的四方平均为'+ '、'.join(f'{ZH[k]} {means[2.,"all","switch"][k+"_cm"]:.2f} cm' for k in ARMS)+'。这组平均只含四方都完成换向的工况。',
       f'- 低中速精度与高速出弯共 {len(guard)} 项预设保持要求，满足 {len(guard)-len(bad)} 项。三个较低速度满足 {gc[False,True]}/27 项，高速出弯满足 {gc[True,True]}/3 项。',
       f'- 共享权重 RL 完整到达终点 {sum(int(x["completed"]) for x in totals["trained"])}/96 次，完成且无故障、回退和四项转向超限 {sum(int(x["safe"]) for x in totals["trained"])}/96 次。','',
       '## 工况与学习方法','',
       '测试使用 8 条新路径。每条包含两个方向相反的 180° 地头掉头，内部共四段曲率换向。每条路径分别以 0.8、1.0、1.25 和 2.0 m/s 行驶。初始横向误差为正负 30 或 60 cm，车头偏差为正负 5° 或 10°。每个工况的四个控制器共用路径、姿态、随机种子、目标速度和施加在车身纵向的力。空载质量为 7800 kg，轮胎和转向执行器参数与 MPC 标称参数匹配。','',
       '速度波动由车身纵向外力产生。扰动系数为 0、1500 和 3000 N，波形为周期 16 s 与 5 s 的两项正弦之和，系数分别为 0.68 和 0.32，头 4 s 平滑加载。每条路径的初相位独立。仿真保留了原纵向速度控制，因此车辆实际速度可以偏离目标，控制器看得到测得的速度。','',
       f'网络接收 22 项观测（含 13 个曲率预瞄点，间隔 0.2 s，最远 2.6 s），隐藏层各 64 个单元，输出一个归一化后轮转角增量。每拍允许命令变化 3.2°，命令范围 ±32°，实际轮角范围 ±33°，两者速率上限均为 16°/s。沿用左右镜像结构及输入归一化。起点已有历史示教训练，本轮新增示教样本和模仿更新均为零。','',
       f'先做 {len(search)} 轮闭环回报搜索，参数方向来自初始策略自己行驶时的观测和对输出权重的灵敏度。再做 {len(ppo)} 轮 PPO，每轮 6 条新自主轨迹，其中 3 条以 2.0 m/s 行驶，另外三档各 1 条。搜索实际新增 {sum(r["rollouts"] for r in search)} 条试跑，另有 24 条起点训练参考、1 条探索核验。PPO 记录 {sum(len(batch) for batch in p["ppo"])} 条探索轨迹，实际执行 {sum(bool(r.get("update_applied")) for r in ppo)} 次更新，累计 {sum(r.get("ticks",0) for r in ppo):,} 个有动作的采样点。MPC 仅参加独立测试。','',
       '高速训练按四次换向 RMS 的均值、最大值、出弯、整个掉头、稳定直线、上线分别赋予 0.48、0.17、0.24、0.08、0.02、0.01 权重。较低速度对掉头含出弯、出弯、换向、稳定直线、上线的权重为 0.62、0.25、0.08、0.04、0.01。分阶段误差来自策略可用的传感器投影。同档的原策略训练回报用于归一化。无法正常完成的探索回合计入失败代价。','',
       f'选模使用另外 3 条路径的 36 个工况，最终冻结 {lock["selected"]["name"]}。PPO 从 {lock["ppo_parent"]} 出发，两个缩小改动幅度的候选以 {lock["interpolation_parent"]} 为终点。验证集全部保护条件和四段高速改善要求'+('均满足。' if lock['selected']['eligible'] else '未同时达到，按预设顺序选出已训练候选再做盲测。'),
       f'冻结后的 MATLAB 权重在 {int(verify["traces"])} 条独立测试日志上重放了 {int(verify["actions"]):,} 个动作，最大归一化动作差为 {verify["max_action_error"]:.2g}。','',
       '## 高速四次换向','',
       '每条路径先按割台跟踪点的真实横向误差计算 RMS，再对共同完成相应阶段的工况等权平均。四段合并值按各段原始采样点计算。单位均为 cm。','',
       mdtable(['波动','阶段','同场数',*[ZH[a] for a in ARMS],'同时优于两套 MPC'],[
        [WL[w],PH[ph],f'{int(q["n"])}/{int(q["total"])}',*[number(q[a+"_cm"]) for a in ARMS],int(q['wins_vs_both_mpc'])]
        for w in (*WAVES,'all') for ph in (*SW,'switch') for q in [means[2.,w,ph]]]),'',
       '## 低中速精度与出弯恢复','',
       '以下训练前后使用两套 RL 都有完整阶段的全部配对。掉头及出弯将两个掉头与其后各 6 s 的采样合并。正差表示训练后误差增加。','',
       mdtable(['目标车速（m/s）','阶段','同场数','训练前（cm）','训练后（cm）','差值（cm）'],[
        [f'{v:g}',PH[ph],int(q['n']),number(q['reference_cm']),number(q['trained_cm']),f'{q["delta_cm"]:+.2f}']
        for v in SPEEDS for ph in ('initial','straight','switch','middle','turns','exit','turns_exit') for q in [pairs[v,'all',ph,'before']]]),'',
       '保持要求逐档、逐波动强度检查。较低速度的掉头含出弯及出弯 RMS 允许上升 0.25 cm 或 5%，取较大值。稳定直线允许 0.15 cm 或 5%。高速出弯允许 0.75 cm 或 3%。表中保留实际变化。','']
    if bad:
        lines += ['以下工况超出预设容限。','',mdtable(['目标车速','波动','阶段','原 RMS','新 RMS','上升（cm）','容限（cm）'],[
            [g['speed'],WL[g['wave']],PH[g['phase']],number(g['before_cm']),number(g['trained_cm']),number(g['delta_cm']),number(g['limit_increase_cm'])] for g in bad]),'']
    else:
        lines+=['所有按速度、按波动分开的保持指标均在预设容限内。','']
    lines+=['出弯计时从驶出掉头的首个控制采样点开始。进入 ±5 cm 后，直到 6 s 窗末持续留在带内，并至少观察到 1 s，才算确认回带。以下为两次出弯合计的确认次数，每个速度最多 48 次。原始表另有分出口的确认数和已确认样本的中位时间。','',
        mdtable(['速度（m/s）',*[ZH[a] for a in ARMS]],[[v,*[
            f'{sum(int(r["retained_5cm"]) for r in rs)}/{sum(int(r["completed_exit"]) for r in rs)}' for arm in ARMS for rs in [[r for r in recovery if r['speed']==v and r['wave']=='all' and r['arm']==arm]]]] for v in SPEEDS]),'',
        '## 实际车速、完成情况与同场性','',
        '以下实测车速取启动 4 s 后的样本。每条路径先取第 5 和第 95 百分位，再对路径取均值，展示训练后 RL 实际经历的波动。','',
        mdtable(['目标车速（m/s）',*[WL[w]+' P05–P95（m/s）' for w in WAVES]],[
            [v,*[f'{q["mean_actual_p05"]:.2f}–{q["mean_actual_p95"]:.2f}' for w in WAVES for q in [next(r for r in status if r["speed"]==v and r["wave"]==w and r["arm"]=="trained")]]] for v in SPEEDS]),'',
        mdtable(['控制器','完整到终点 / 96','完成且无故障回退超限','发生回退的运行数','缺可用日志的运行数'],[
            [ZH[arm],*[sum(int(q[k]) for q in totals[arm]) for k in ('completed','safe','fallback_runs','unknown')]] for arm in ARMS]),'',
        f'共 {a["conditions"]} 个同场条件，独立执行 {a["runs"]} 次。保存 {a["usable_native_logs"]} 套可审计轨迹。按可用日志核对初始物理状态与参考曲线，对两个 RL 逐拍复算共 {a["policy_actions_replayed"]:,} 个动作，同时用车辆姿态和割台位置独立重建跟踪误差。保留未到终点、控制回退和转向超限的记录；仅共同完成的阶段进入对应均值。所有结果限于上述空载、参数匹配的仿真及波形。','',
        '## 图和数据','']
    i=lines.index('## 工况与学习方法')
    low_arc=[pairs[v,'all','middle','before'] for v in SPEEDS[:-1]]
    high_exit=pairs[2.,'all','exit','before']
    fixed_turn=pairs[2.,'all','turns','fixed'];mhe_turn=pairs[2.,'all','turns','mhe']
    def band(a):
        rr=[r for r in recovery if r['speed']==2 and r['wave']=='all' and r['arm']==a]
        return f'{sum(int(r["retained_5cm"]) for r in rr)}/{sum(int(r["completed_exit"]) for r in rr)}'
    lines[i:i]=[
        f'高速四段换向比训练前平均改善 {-100*ref["delta_cm"]/ref["reference_cm"]:.1f}%。与两套 MPC 各自配对时，新 RL 的换向误差只在 {int(pairs[2.,"all","switch","fixed"]["wins"])}/{int(pairs[2.,"all","switch","fixed"]["n"])} 个工况低于 Fixed-MPC，在 {int(pairs[2.,"all","switch","mhe"]["wins"])}/{int(pairs[2.,"all","switch","mhe"]["n"])} 个工况低于 MHE-MPC。完整掉头则在 {int(fixed_turn["wins"])}/{int(fixed_turn["n"])} 个配对工况都优于 Fixed-MPC。与 MHE-MPC 的 {int(mhe_turn["n"])} 个配对工况中，新 RL 赢 {int(mhe_turn["wins"])} 个，平均 RMS 为 {mhe_turn["trained_cm"]:.2f} cm，MHE-MPC 为 {mhe_turn["reference_cm"]:.2f} cm。','',
        f'高速出弯后 6 s 的误差从 {high_exit["reference_cm"]:.2f} 降到 {high_exit["trained_cm"]:.2f} cm。在四方都有完整记录的出弯中，新 RL 确认持续回到 ±5 cm 的次数为 {band("trained")}，训练前为 {band("before")}，Fixed-MPC 为 {band("fixed")}，MHE-MPC 为 {band("mhe")}。整段 RMS 衡量全部 6 s 的偏差，持续回带还要求窗末留在误差带内。','',
        '低中速存在局部退步。0.8、1.0、1.25 m/s 的中间长圆弧 RMS 分别从 '+ '、'.join(f'{r["reference_cm"]:.2f}' for r in low_arc)+' cm 升至 '+ '、'.join(f'{r["trained_cm"]:.2f}' for r in low_arc)+' cm。中间长圆弧未单列为选模的保持要求。三档车速下，稳定直线、完整掉头和出弯的平均误差均下降。','']
    i=lines.index('## 低中速精度与出弯恢复')
    lines[i:i]=['## 四个控制器对完整掉头和出弯的跟踪精度','',
        '三档波动合并。每行只比较四方共同完成该阶段的工况。单位为 cm。','',
        mdtable(['车速（m/s）','阶段','同场数',*[ZH[a] for a in ARMS]],[
            [v,PH[ph],f'{int(q["n"])}/{int(q["total"])}',*[number(q[a+"_cm"]) for a in ARMS]]
            for v in SPEEDS for ph in ('initial','straight','middle','turns','exit','turns_exit') for q in [means[v,'all',ph]]]),'',
        '2.0 m/s 时，同一套权重在不同波动强度下的表现如下。','',
        mdtable(['波动','阶段','同场数',*[ZH[a] for a in ARMS]],
            [[WL[w],PH[ph],f'{int(q["n"])}/{int(q["total"])}',*[number(q[a+"_cm"]) for a in ARMS]]
             for w in WAVES for ph in ('middle','turns','exit','turns_exit') for q in [means[2.,w,ph]]]),'']
    unc=[r for r in table('paired_path_uncertainty') if r['speed']==2. and r['phase']=='switch']
    lines[-2:]=['## 路径之间的差异','',
        '将每条新路径的三种波动条件一起重抽样 10,000 次，估计 2.0 m/s 四段换向的配对均值差。下列 95% 区间描述这 8 条路径上的抽样不确定性。负值表示新 RL 更准。','',
        mdtable(['参照','配对工况','按路径平均后改善','训练后减参照（cm）','95% 区间（cm）'],[
           [ZH[r['reference']],int(r['paired_conditions']),str(int(r['geometries_improved']))+'/'+str(int(r['different_geometries'])),number(r['delta_cm']),
             number(r['percentile_025_cm'])+' 至 '+number(r['percentile_975_cm'])] for r in unc]),'','## 图和数据','']
    steering=[]
    for w in WAVES:
        ids=means[2.,w,'switch']['paired_ids'].split()
        for arm in ARMS:
            group=[r for r in logs if r['case_id'] in ids and r['arm']==arm]
            if group:
                steering.append([WL[w],ZH[arm],len(group),*[number(np.mean([r[k] for r in group])) for k in
                    ('switch_mean_abs_command_rate_deg_s','switch_at_command_rate_limit_pct','switch_cmd_wheel_rms_deg')]])
    lines[-2:]=['## 高速换向时的转向动作','',
        '按相同路径比较命令变化速度、达到 16°/s 命令速率上限的采样占比，以及命令轮角与实际轮角的差值。','',
        mdtable(['波动','控制器','共同路径数','平均绝对命令速率（°/s）','达到速率上限（%）','命令和实际轮角差 RMS（°）'],steering),'','## 图和数据','']
    for f in sorted((OUT/'figures').glob('*.png')):lines+=['!['+f.stem+'](figures/'+f.name+')','']
    lines+=['同目录提供每次仿真的阶段成绩、四方共同均值、与每个基准的逐对差值、逐条件保持判定、出弯回带记录和完成情况。每幅 PNG 另附同名 SVG，供论文排版。','']
    (OUT/'结果报告.md').write_text('\n'.join(lines).replace('的记录；仅','的记录。仅'))


if __name__=='__main__':write_report()
