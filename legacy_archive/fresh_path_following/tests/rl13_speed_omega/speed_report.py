"""Produce a results report from the locked paired tests and replay checks."""
from statistics import mean
from pathlib import Path

import numpy as np

from speed_omega import ARMS, EPS, OUT, SPEEDS, read
from omega_score import series, table
from speed_score import MAIN, OVERVIEW

ARML={'before':'原 RL','scheduled':'分速 RL','fixed':'Fixed-MPC','mhe':'MHE-MPC'}
PH={'switch':'四段换向合计','middle1':'首个掉头的中间长圆弧','middle2':'第二个掉头的中间长圆弧',
    'middle':'两段中间长圆弧合计','turns':'两个完整掉头','initial':'上线前 6 s','straight':'稳定直线',
    'omega1':'第一个完整掉头','omega2':'第二个完整掉头','exit1':'第一次出弯后 6 s',
    'exit2':'第二次出弯后 6 s','exit':'两次出弯后各 6 s',**{f'switch{i}':f'第 {i} 次换向' for i in range(1,5)}}


def f(x,d=2):
    return '—' if x is None or x=='' else f'{float(x):.{d}f}'


def make():
    p=read(OUT/'protocol.json');qa=read(OUT/'audit.json');scores=table(OUT/'phase_scores.csv')
    four={(float(r['speed']),r['phase']):r for r in table(OUT/'four_controllers.csv')}
    pairs={(float(r['speed']),r['phase'],r['reference']):r for r in table(OUT/'paired.csv')}
    safety={(float(r['speed']),r['arm']):r for r in table(OUT/'completion.csv')}
    d={(r['case_id'],r['arm']):r for r in scores};low=table(OUT/'low_replay.csv')
    def cells(row):return ' | '.join(f(row[a+'_cm']) for a in ARMS)
    def wins(ph,ref,speed=2.):
        x=pairs[speed,ph,ref];return f"{x['wins']}/{x['n']}"
    def both(row):return f"{row['beats_both']}/{row['n']}"
    def verdict(row):
        if not int(row['n']):return '没有四方共同完成的路径'
        d=[ARML[ref] for ref in ('fixed','mhe') if float(row['scheduled_cm'])<float(row[ref+'_cm'])-EPS]
        return '均值低于两套 MPC' if len(d)==2 else '均值低于 '+d[0] if d else '均值未低于任一 MPC'
    ns=[c['case_id'] for c in p['test'] if c['speed_mps']==2.]
    finished=sum(int(r['completed']) for r in safety.values());total=sum(int(r['total']) for r in safety.values())
    joint=next(q for q in qa['joint'] if q['speed']==2. and q['comparison']=='all_three')
    lines=['# 按作业目标车速选择冻结 RL 权重的双 Ω 同场对照','', '## 总结','',
        f"8 条新路径在 4 档固定目标车速下分别运行原 RL、分速 RL、Fixed-MPC 和 MHE-MPC。{total} 场独立闭环仿真中 {finished} 场到达终点。冻结权重在仿真前锁定，训练更新为 0。",'']
    for ph in OVERVIEW:
        r=four[2.,ph];lines.append(f"- 2.0 m/s 的{PH[ph]}，原 RL、分速 RL、Fixed-MPC 和 MHE-MPC 的割台横向 RMS 分别为 {f(r['before_cm'])}、{f(r['scheduled_cm'])}、{f(r['fixed_cm'])}、{f(r['mhe_cm'])} cm。分速 RL {verdict(r)}，逐场同时胜两套 MPC 为 {both(r)}。")
    after=four[2.,'exit']
    full_ids=[i for i in ns if all(d[i,a]['turns_cm'] and d[i,a]['exit_cm'] for a in ARMS)]
    through_exit={}
    for i in full_ids:
        for a in ARMS:
            row=d[i,a]; n,m=(int(row[k+'_ticks']) for k in ('turns','exit'))
            through_exit[i,a]=((n*float(row['turns_cm'])**2+m*float(row['exit_cm'])**2)/(n+m))**.5
    extended=[f(mean(through_exit[i,a] for i in full_ids)) if full_ids else '—' for a in ARMS]
    lines+=['',f"两次出弯后各 6 s 单独计分，原 RL、分速 RL、Fixed-MPC 和 MHE-MPC 分别为 {f(after['before_cm'])}、{f(after['scheduled_cm'])}、{f(after['fixed_cm'])}、{f(after['mhe_cm'])} cm。",
        '',f"补充复算将每次掉头的评分终点延长到进入下一条直线后 6 s。同一路径中先合并两个掉头与两段出弯的误差平方和及采样数，再将 {len(full_ids)} 条路径等权平均。沿用上述控制器顺序，得到 {'、'.join(extended)} cm。该项用于说明出弯恢复对作业精度的影响。", 
        '',f"三项指标均在同一条路径上同时低于两套 MPC 的场数为 {joint['simultaneous_wins']}/{joint['n']}。低中速 {qa['low_parity_cases']} 个独立配对中有 {qa['retained_low']} 个保持原精度，其中 {qa['identical_low']} 个的控制和车辆数据逐值相同。",'',
        '## 2.0 m/s 分阶段比较','',
        '以原生车辆日志重建割台位置，在控制采样时刻计算其对参考线的横向误差。每条路径先算 RMS，然后对路径等权平均。阶段合计先合并该路径的全部相关采样。表中单位为 cm，数值越小，跟踪越准。', '',
        '| 高速阶段 | 四方共同完成 | 原 RL | 分速 RL | Fixed-MPC | MHE-MPC | 胜原 RL | 胜 Fixed | 胜 MHE | 同时胜两套 MPC |',
        '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for ph in (*MAIN,'omega1','omega2','initial','straight','exit1','exit2'):
        r=four[2.,ph];lines.append(f"| {PH[ph]} | {r['n']}/{r['total']} | {cells(r)} | {wins(ph,'before')} | {wins(ph,'fixed')} | {wins(ph,'mhe')} | {both(r)} |")
    lines+=['','两次方向相反的 180° 掉头各有两段曲率连续过零，编号 1 至 4。两段换向之间各有一段恒曲率长圆弧。按割台沿参考线的投影里程取窗。各窗含起点、不含终点。完整掉头还包括进入和离开的过渡段。上线为起步后前 6 s，稳定直线排除上线和两个出弯后各 6 s。', '',
        '逐对胜数的分母是两方都跑完整个阶段的路径数。四列均值和同时胜数采用四方共同完成的相应阶段，回退记录仍计入。差值绝对值在 0.000001 cm 内计为持平。','',
        '![高速分阶段比较](figures/01_高速分阶段精度.png)','',
        '### 每条高速路径','',
        '每一格依次为分速 RL、Fixed-MPC、MHE-MPC 的割台横向 RMS，单位为 cm。', '',
        '| 新路径 | 最小半径 / m | 初始横偏 / cm | 初始航向误差 / ° | 四段换向合计 | 中间长圆弧合计 | 两个完整掉头 |',
        '|---|---:|---:|---:|---|---|---|']
    for c in (c for c in p['test'] if c['speed_mps']==2.):
        i=c['case_id'];trios=[' / '.join(f(d[i,a][ph+'_cm']) for a in ('scheduled','fixed','mhe')) for ph in OVERVIEW]
        lines.append(f"| {i[:3]} | {c['R_m']:.5f} | {100*c['ey_m']:+.0f} | {c['heading_deg']:+.0f} | "+' | '.join(trios)+' |')
    lines+=['','![逐条路径与两套 MPC 的差值](figures/02_高速逐条路径与两套MPC的差值.png)','',
        '轨迹图使用事先指定的新路径 N04。各控制器的实际割台轨迹和带符号的横向误差均按各自实际经过的里程对齐。竖虚线标出掉头终点，右侧画到该控制器出弯后的第 30 个控制采样。','',
        '![实际割台轨迹和横偏](figures/03_双Omega实际轨迹与误差.png)','',
        '## 低中速独立复跑','',
        '| 车速 / (m/s) | 阶段 | 原 RL / cm | 分速 RL / cm | Fixed-MPC / cm | MHE-MPC / cm | 四方共同完成 |',
        '|---:|---|---:|---:|---:|---:|---:|']
    for v in SPEEDS[:3]:
        for ph in OVERVIEW:
            r=four[v,ph];lines.append(f"| {v:g} | {PH[ph]} | {cells(r)} | {r['n']}/{r['total']} |")
    lines+=['', '| 车速 / (m/s) | 独立配对 | 逐值相同 | 保住精度且均到达终点 | 最大分段 RMS 差 / cm | 对照控制拍数 |',
            '|---:|---:|---:|---:|---:|---:|']
    for v in SPEEDS[:3]:
        group=[r for r in low if float(r['speed'])==v];e=[float(r['max_phase_rms_diff_cm']) for r in group if r.get('max_phase_rms_diff_cm')]
        lines.append(f"| {v:g} | {len(group)} | {sum(r['exact']=='True' for r in group)} | {sum(r['retained']=='True' for r in group)} | {f(max(e,default=None),8)} | {sum(int(r['ticks']) for r in group):,} |")
    lines+=['',f"对照逐拍覆盖 {qa['low_actions']:,} 个低中速控制拍以及 {qa['low_plant_samples']:,} 个物理车辆采样时刻，核对了观测、输出动作、转向命令、实际轮角、18 个物理状态、横向误差、到达状态和运行约束。",'',
        '![低中速精度复验](figures/04_低中速精度复验.png)','',
        '## 完成、求解回退与约束','',
        '| 车速 / (m/s) | 控制器 | 到达终点 | 完成且参考有效、无故障回退或越限 | 回退场数 / 拍数 | 故障拍数 | 命令角 / 角速率越限 | 实际角 / 角速率越限 |',
        '|---:|---|---:|---:|---:|---:|---:|---:|']
    for v in SPEEDS:
        for a in ARMS:
            q=safety[v,a]
            lines.append(f"| {v:g} | {ARML[a]} | {q['completed']}/{q['total']} | {q['clean']}/{q['total']} | {q['fallback_paths']} / {q['fallback_count']} | {q['fault_count']} | {q['command_angle_violations']} / {q['command_rate_violations']} | {q['wheel_angle_violations']} / {q['wheel_rate_violations']} |")
    for r in scores:
        if not int(r.get('command_rate_violations') or 0):continue
        tr=series(Path(r['source']));cmd=np.rad2deg(tr['delta_cmd_rad']);t=tr['t_s']
        rate=np.abs(np.r_[cmd[0]/.2,np.diff(cmd)/np.diff(t)])
        lines.extend(['',f"{r['case_id']} 的 {ARML[r['arm']]} 命令角速率最大为 {rate.max():.8f} °/s，名义上限为 16 °/s。表中保留工程原有数值容差下的计数。"])
    lines+=['','### 无故障、回退或越限的高速配对','',
            '下表是补充核对，仅包含该对控制器均全程满足运行条件的路径。每格为分速 RL 与相应 MPC 的成对均值，单位为 cm。','',
            '| 对照 | 配对数 / 8 | 四次换向 | 中间长圆弧 | 两个完整掉头 |','|---|---:|---|---|---|']
    for a in ('fixed','mhe'):
        ids=[i for i in ns if d[i,a]['safe']=='True' and d[i,'scheduled']['safe']=='True']
        vals=[' / '.join(f(mean(float(d[i,arm][ph+'_cm']) for i in ids) if ids else None) for arm in ('scheduled',a)) for ph in OVERVIEW]
        lines.append(f"| {ARML[a]} | {len(ids)}/8 | "+' | '.join(vals)+' |')
    lines+=['','## 控制器和试验范围','',
        '每场任务开始时按给定车速选一次权重。0.8–1.25 m/s 使用原双 Ω 专项的 PPO 第 16 轮网络，2.0 m/s 使用随后四段换向策略搜索第 15 轮网络。高速权重在原先三条选模路径的换向 RMS 为 9.56 cm。本次所有结果来自另外八条路径。两版 RL 维持对称的十三点曲率预瞄，每 0.2 s 取一点、总长 2.6 s，输出后轮指令增量。', '',
        '空载质量为 7800 kg，名义轮胎、质心位置、横摆惯量与两套 MPC 使用的名义车辆参数相同。后轮自然频率为 2.217 rad/s，阻尼比为 0.565。理想同步传感器，外加侧向力为零。命令转角上限 ±32°，每拍最多变化 3.2°，实际轮角上限 ±33°，角速率上限 16°/s。Fixed-MPC 和 MHE-MPC 保留各速度档的冻结配置。', '',
        f"预先登记 8 组几何，按半径分层抽取，直线长度、行距和曲率过渡长度随路径改变。核对了 {qa['excluded_manifests']} 份归档清单中的 {qa['archived_geometries']} 组既有双 Ω 几何，并由 MATLAB 原生生成器验证全部新路径。每种几何的四个速度共用同一起始姿态，含 ±30、±60 cm 和 ±5、±10°。每个控制器与工况均单独运行。未对车辆行驶中跨速度切换、参数失配或田间实车作测试。", '',
        f"逐场核对四方原生参考和车辆初值，保留 {qa['native_logs']}/{qa['test_runs']} 条原生轨迹。独立重算两版 RL 的 {qa['actor_commands_verified']:,} 拍有效转向命令，最大差 {qa['max_replayed_command_deg']:.2g}°。按车辆真值重建割台横偏，最大差 {qa['max_error_rebuild_m']:.2g} m。",'',
        '[四张矢量图](figures/分速RL双Omega同场对照.pdf) · [逐场分阶段成绩](phase_scores.csv) · [高速逐路径成绩](high_paths.csv) · [配对胜负和差值](paired.csv) · [低中速逐拍复验](low_replay.csv) · [完成状态与回退](completion.csv) · [冻结权重、几何与试验定义](protocol.json)']
    return '\n'.join(lines)+'\n'


if __name__=='__main__':
    (OUT/'REPORT.md').write_text(make(),encoding='utf-8')
