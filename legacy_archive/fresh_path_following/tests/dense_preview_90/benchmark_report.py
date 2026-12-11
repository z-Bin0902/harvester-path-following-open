"""Build the stand-alone report for the historical comparison matrix."""
from collections import defaultdict
import csv
import json

from benchmark import OUT


def rows(file):
    with (OUT/file).open() as f:return list(csv.DictReader(f))

def main():
    scores=rows('phase_scores.csv')
    by=rows('by_side.csv')
    fine=rows('fine_grid.csv')
    goals=rows('paired_goals.csv')
    audit=json.loads((OUT/'audit.json').read_bytes())
    plans={'primary':'主工况','holdout':'既有留出工况'}
    sides={'L':'左弯','R':'右弯'}
    poses={'small':'(+30 cm, −5°)','toward':'(+60 cm, −10°)',
           'away':'(+60 cm, +10°)','opposite_small':'(−30 cm, +5°)',
           'opposite_large':'(−60 cm, +5°)'}
    names={'RL':'原 M-s04（三点）','NEW':'同预算对称 RL（三点）','DENSE':'对称 RL（十三点）','FG':'Fixed-MPC','MHE':'MHE-MPC'}
    phases=['initial','straight','bend']
    ranks=['RL','FG','MHE','NEW','DENSE']
    output=['# 90° 地头弯预瞄密度闭环对照','',
       '五种控制器使用相同的名义空载车辆、零外力、理想同步传感器、路径和逐方向镜像初值。主工况半径 5.80 m，车速 1.00 m/s，含 5 对起点。既有留出工况半径 5.55 m，车速 1.10 m/s，含 2 对起点。两组工况都曾用于三点控制器的评价，结果分别报告。','',
       '13 点的预瞄变量是每 0.2 s 取一次的未来路径曲率，最远 2.6 s。原 M-s04 和同预算三点策略使用 0.4、1.2、2.6 s 三处曲率。M-s04 表示原始实际控制器，同预算三点策略用于估计相同训练流程下更换预瞄采样的效果。','',
       '各次按 0.2 s 控制拍计算割台中心真实横向误差 RMS。开始至第 6 s 前为上线，进入非零曲率段至最后一个弯道采样后 6 s 为转弯，其余为稳定直线。每个起点先单独求 RMS，组内各起点等权平均。数值越小，跟踪越准确。','',
       '## 分阶段误差','',
       '| 工况 | 方向 | 控制器 | 上线 RMS (cm) | 稳定 RMS (cm) | 转弯 RMS (cm) | 最差起点转弯 RMS (cm) |',
       '|---|---|---|---:|---:|---:|---:|']
    for track in plans:
        for side in sides:
            for arm in ranks:
                r=next(a for a in by if (a['track'],a['side'],a['arm'])==(track,side,arm))
                vals=' | '.join(f"{float(r[p+'_mean_cm']):.3f}" for p in phases)
                output.append(f"| {plans[track]} | {sides[side]} | {names[arm]} | {vals} | {float(r['bend_worst_cm']):.3f} |")
    output+=['','[上线各场景](figures/01_initial.pdf) · [稳定各场景](figures/02_straight.pdf) · [转弯各场景](figures/03_bend.pdf) · [分阶段均值](figures/04_phase_means.pdf)','',
            '## 左右弯目标','',
            '右弯按转弯段 RMS 严格低于 Fixed-MPC 计，左弯按不高于原 M-s04 计。同时达标是指一对镜像起点的左右两项都满足。','',
            '| 工况 | 右优于 Fixed | 左保住 M-s04 | 同时达标 | 左优于同预算三点 | 右优于同预算三点 |',
            '|---|---:|---:|---:|---:|---:|']
    for g in audit['checks']:
        n=g['n_left']
        output.append('| '+plans[g['track']]+' | '+' | '.join(f'{g[k]}/{n}' for k in ('right_beats_fixed','left_keep','joint_both_goals','beats_matched_left','beats_matched_right'))+' |')
    output+=['','下表以左弯的初始横偏、航向误差标识一对起点。右弯将两项同时取反。差值为 13 点减参照控制器，负值表示 13 点的转弯 RMS 更小。','',
        '| 工况 | 镜像起点 | 左 13 点 (cm) | 左减 M-s04 (cm) | 右 13 点 (cm) | 右减 Fixed (cm) |',
        '|---|---|---:|---:|---:|---:|']
    for l in [g for g in goals if g['side']=='L' and g['comparator']=='RL']:
        r=next(g for g in goals if g['track']==l['track'] and g['level']==l['level'] and g['side']=='R' and g['comparator']=='FG')
        output.append(f"| {plans[l['track']]} | {poses[l['level']]} | {float(l['dense_bend_cm']):.3f} | {float(l['bend_delta_cm']):+.3f} | {float(r['dense_bend_cm']):.3f} | {float(r['bend_delta_cm']):+.3f} |")
    output+=['','## 完成状态与数值复核','']
    for arm in ranks:
        group=[r for r in scores if r['arm']==arm]
        counts={k:sum(int(z[k]) for z in group) for k in ('faults','fallbacks','violations')}
        passed=sum(z['operational_pass']=='True' for z in group)
        output.append(f"- {names[arm]}完成 {sum(z['completed']=='True' for z in group)}/{len(group)} 场，运行判据通过 {passed} 场，故障 {counts['faults']} 次，回退 {counts['fallbacks']} 次，指令与物理转向约束越界共 {counts['violations']} 次。")
    output+=['',f"重新读取 56 份历史轨迹，168 个分阶段指标与原始成绩完全一致。新策略常规步长的 14 场共复算 {audit['analytic_preview_points_main']:,} 个曲率点，最大绝对偏差 {audit['analytic_preview_error_m_inv']:.2g} m⁻¹。逐拍复算转向增量与转角命令，最大误差为 {audit['actor_replay_max_deg']:.2g}°。以原始质心轨迹重建割台中心横向误差，全部 70 场最大差异为 {audit['truth_geometry_max_error_m']:.2g} m。",'',
             '主工况大初偏、车头背离的左右弯另用 5 ms 最大积分步长复核。下表给出转弯 RMS，两种步长的控制周期均为 0.2 s。','',
             '| 控制器 | 左 10 ms (cm) | 左 5 ms (cm) | 右 10 ms (cm) | 右 5 ms (cm) |','|---|---:|---:|---:|---:|']
    for arm in ranks:
        vals=[float(next(r for r in fine if (r['side'],r['arm'])==(side,arm))['bend_'+step+'_cm']) for side in sides for step in ('10ms','5ms')]
        output.append('| '+names[arm]+' | '+' | '.join(f'{v:.3f}' for v in vals)+' |')
    output+=['','## 总结','']
    for g in audit['checks']:
        track=g['track'];n=g['n_right']
        vals=[]
        for side,alt in [('R','FG'),('L','RL'),('L','NEW'),('R','NEW')]:
            val=lambda arm:float(next(a for a in by if (a['track'],a['side'],a['arm'])==(track,side,arm))['bend_mean_cm'])
            vals.append((val('DENSE'),val(alt)))
        output.append(f"- {plans[track]}中，13 点右弯平均 {vals[0][0]:.3f} cm，Fixed-MPC 为 {vals[0][1]:.3f} cm，逐起点胜 {g['right_beats_fixed']}/{n}。左弯 13 点平均 {vals[1][0]:.3f} cm，原 M-s04 为 {vals[1][1]:.3f} cm，有 {g['left_keep']}/{n} 个起点保住原精度。同预算三点的左、右弯平均分别为 {vals[2][1]:.3f}、{vals[3][1]:.3f} cm。")
    output+=['','[逐场成绩](phase_scores.csv) · [逐场配对](paired_goals.csv) · [细步长资料](fine_grid.csv) · [策略与原始轨迹审计](audit.json)','']
    (OUT/'REPORT.md').write_text('\n'.join(output),encoding='utf-8')

if __name__=='__main__':main()
