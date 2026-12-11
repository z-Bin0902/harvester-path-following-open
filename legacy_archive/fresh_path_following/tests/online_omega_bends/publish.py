"""Publish the Chinese report and the full per-run table from verified native scores."""
from pathlib import Path
from statistics import mean
import numpy as np
from analyze import OUT,ROOT,read,csvrows,ARMS,LABEL

def num(x,d=2):
    return '—' if x is None or x=='' else f'{float(x):.{d}f}'
def sign(x,d=2):
    return '—' if x is None or x=='' else f'{float(x):+.{d}f}'
def keep(r):return r.get('retained')=='True'
def publish():
    sc=OUT/'scores'
    allsum=csvrows(sc/'summary.csv');s={(v['section'],v['arm']):v for v in allsum}
    p=read(OUT/'protocol.json');r=read(OUT/'verification.json');br=read(OUT/'readout_verification.json')
    sel=read(OUT/'readout_selection.json');chosen=LABEL[sel['method']]
    ro={v['group']:v for v in csvrows(sc/'readout_summary.csv')}; pairs=csvrows(sc/'readout_pairs.csv')
    trows=csvrows(sc/'turns.csv');cases=csvrows(sc/'cases.csv')
    tb={(v['section'],v['case'],v['arm'],int(v['turn'])):v for v in trows}
    cc={(v['section'],v['case'],v['arm']):v for v in cases if v['section'] in ('acute','multi','stress')}
    index=['# 每条路径、每次掉头的原生成绩','',
        '各单元格按第一、第二、第三、第四弯的顺序以斜线分隔。RMS 和最大横偏均以 cm 计。持续回带时间从完整掉头出口计，单位 s。未在 6 秒内达到并保持至窗末记为「未回」，未观察到完整窗口记为「未观」。','']
    for section in ['acute','multi','stress']:
        for scene in p[section]:
            key=scene['id'];arms=[a for a in ARMS if (section,key,a) in cc]
            index.extend([f'## {key}　{scene["turns"]} 次连续掉头','',
                  f'目标 2.0 m/s，空载，转弯半径 {scene["geometry"]["radius"]:.3f} m，纵向力标称幅值 {scene["force_n"]} N。'+
                  (f'[割台实轨与横偏](figures/cases/{key}.png)' if section!='stress' else '此工况用于检查较大初始偏差。'),'',
                  '| 规则 | 完程 | 各弯 RMS | 各弯最大横偏 | 各长弧 RMS | 各出口持续回带时间 | 原始记录 |',
                  '|---|---|---|---|---|---|---|'])
            for a in arms:
                v=cc[section,key,a];tr=[tb[section,key,a,j] for j in range(1,scene['turns']+1)]
                def join(k):return ' / '.join(num(t.get(k)) for t in tr)
                times=' / '.join(num(t['retained_s']) if keep(t) else ('未回' if t['exit_observed']=='True' else '未观') for t in tr)
                finish='到达' if v['complete']=='True' else '未到'
                index.append(f'| {LABEL[a]} | {finish} | {join("turn_rms_cm")} | {join("turn_max_cm")} | {join("arc_rms_cm")} | {times} | [轨迹]({v["path"]}/trajectory.csv) · [MAT]({v["path"]}/run.mat) |')
            index.append('')
    index.extend(['## 独立新路线 M、N','',
        '每条几何分别跑无附加纵向力和车速波动，每个工况有三个探索种子。P0、P1 从 PPO15 起步，T0、T1 从本种子的六趟学习检查点起步。名称尾数 1 表示在第一弯出口窗结束时更新一次。四组此后均按策略均值驾驶。','',
        '| 新工况 | 种子 | 组别 | 第一弯 RMS / 峰值（cm） | 第二弯 RMS / 峰值（cm） | 第二长弧 RMS（cm） | 第一 / 第二弯回带时间（s） | 原生记录 |',
        '|---|---:|---|---|---|---:|---|---|'])
    rts={(v['case'],v['seed'],v['group'],int(v['turn'])):v for v in csvrows(sc/'readout_turns.csv')}
    for v in csvrows(sc/'readout_cases.csv'):
        q=[rts[v['case'],v['seed'],v['group'],i] for i in [1,2]]
        times=' / '.join(num(t['retained_s']) if keep(t) else ('未回' if t['exit_observed']=='True' else '未观') for t in q)
        index.append(f'| {v["case"]} | {v["seed"]} | {v["group"]} | {num(q[0].get("turn_rms_cm"))} / {num(q[0].get("turn_max_cm"))} | {num(q[1].get("turn_rms_cm"))} / {num(q[1].get("turn_max_cm"))} | {num(q[1].get("arc_rms_cm"))} | {times} | [逐拍]({v["path"]}/trajectory.csv) · [MAT]({v["path"]}/run.mat) |')
    (OUT/'逐场成绩.md').write_text('\n'.join(index)+'\n')

    a=s['acute','gae'];b=s['acute','probe'];m=s['multi','gae'];mc=s['multi','probe']; band=s['acute','band']
    lines=['# 独立 RL 从第一弯学到的转向能否改善第二弯','',
           f'**八个双 Ω 工况中，第一弯后在线 PPO＋Critic＋GAE 把第二弯割台横向 RMS 从 {num(b["b2_turn_rms_cm"])} 降到 {num(a["b2_turn_rms_cm"])} cm，{a["b2_turn_rms_cm_wins"]}/{a["b2_turn_rms_cm_pairs"]} 工况改善。第二长圆弧误差降低 {num(-float(a["b2_arc_rms_cm_delta"]))} cm。两组都完成 8/8，持续回带各 {a["retained"]}/{a["planned"]}。** 四 Ω 中，在第四弯看到了累计学习的精度收益，持续回带次数下降。[逐场和逐弯成绩](逐场成绩.md) · [成对原始差值](scores/paired_turns.csv)','',
           f'在最后两条新路径上，把第二弯探索关闭，从 PPO15 起步多做一次整弯更新，第二弯均值从 {num(ro["P0"]["b2_turn_rms_cm"],3)} 到 {num(ro["P1"]["b2_turn_rms_cm"],3)} cm。第二长弧从 {num(ro["P0"]["b2_arc_rms_cm"])} 到 {num(ro["P1"]["b2_arc_rms_cm"])} cm，第二出口持续回带从 {ro["P0"]["b2_retained"]}/12 到 {ro["P1"]["b2_retained"]}/12。两条新路径各跑两种纵向扰动条件，每个工况用三个探索种子配对。[新路径实轨与逐米误差](figures/新路径_两次掉头.png)','',
           '## 从同一第一弯分出更新和不更新两条路线','',
           '当前 18 状态收获机，2.0 m/s，空载，标称匹配，13 点预瞄，后轮转角和转速约束相同。主对照沿用已有工程基线 G–J 四条双 Ω 几何，每条各跑无附加纵向力和车速波动，同一几何的两种条件共享探索种子。每个方法从相同 PPO15 出发，一直开到终点。第一弯结束后再等完 6 秒才更新，第二弯直接继承。主体各组每一拍均采用相同的探索噪声，更新后车辆状态允许自然分开。','',
           '![G 路径车速波动时两个掉头的实际割台轨迹与带符号横偏](figures/cases/G_wave.png)','',
           '黄色区域是中间长圆弧，绿色区域以不更新车辆的实际里程标出完整掉头结束后 6 秒的观察窗。每条轨迹按本车的 6 秒窗截取。横向绿色带为 ±5 cm。第一弯两条线重合。三角、圆、方依次标记长弧入口、长弧出口、完整掉头出口。[全部学习方案的两弯实轨与横偏](figures/两次掉头_全部学习方案.png) · [放大各方案的第二弯误差差值](figures/第二弯_各方案横偏.png)','',
           '| 添加的学习机制 | 第二弯 RMS（cm） | 相对上一步（cm） | 相对不更新（cm） | 第二长弧 RMS（cm） | 第一 / 第二弯回带 |',
           '|---|---:|---:|---:|---:|---|']
    prev=None
    for arm in ARMS:
        v=s['acute',arm];val=float(v['b2_turn_rms_cm'])
        lines.append(f'| {LABEL[arm]} | {num(val,3)} | {sign(val-prev,3) if prev is not None else "—"} | {sign(v["b2_turn_rms_cm_delta"],3)} | {num(v["b2_arc_rms_cm"])} | {v["b1_retained"]}/8 · {v["b2_retained"]}/8 |');prev=val
    lines.extend(['','负差表示更准。每个工况先用实际割台横偏的平方和计算路段 RMS，再给工况等权。回带以真正最后一次进入 ±5 cm 且至少保持 1 秒至出口 6 秒窗末为准。双 Ω 全部 56/56 趟完程。单列两弯合并长弧时，不更新为 '+num(b['arc_rms_cm'])+' cm，GAE 为 '+num(a['arc_rms_cm'])+' cm；此前同八工况零探索 PPO15 为 42.88 cm、回带 8/16，探索条件会改变绝对成绩。[原始无探索基线](../fusion_continuous_20261202/结果报告.md) · [分步对照图](figures/分步对照.png)','',
        '4 秒版与整弯版均在同一出口边界更新，使用相同数量的本策略动作、相同 65 个输出层参数和 PPO 步幅。4 秒版本只在计算回报时每 20 拍截断，以单独测量回报长度。原部署方案每 4 秒还会改一次策略，以上数字对应这里的同更新频率对照。整弯分支使用实测入弯至出弯 6 秒内的所有有效动作。各组折扣均为 0.97。Critic 使用 20 项因果特征和可训练价值头，在单独六条训练轨迹上初始化，在作业中更新；只加 Critic 的组取 λ=1，GAE 组取 λ=0.98。最后一组另给持续回带一次 +2 奖励，其余设置等同于 GAE。','',
        '主对照没有出现失去参考，加失败代价这一步在这些路线上的转向和成绩完全一致。另用两条历史仿真中实际失去参考的传感器日志，在原生 MATLAB 中重放相同动作，均把 311.482 分终止代价落到了失效前 0.2 秒的有效动作，改变了随后提交的策略参数。两条重放只验证信号传递。[终止重放数值与来源](terminal_replay.json)','',
        '尽管整弯版用到了出口，按每拍 0.97 折扣，10 秒后一个奖励对当前动作的权重约为 0.22，20 秒后约为 0.048。这是现有参数对迟到奖励的实际加权程度，对它与有限回带收益之间的因果关系尚未单独做对照。','',
        '## 再连续多开两个 Ω','',
        'K、L 两条新几何，每条两种纵向力条件。每次一口气从第一行驶到第五行，四次掉头之间车辆状态、策略参数和 Critic 都继承。七组共 28/28 趟完成。[四个弯的实轨与误差](figures/cases/K_wave.png)','',
        '![四 Ω 全程等比例轨迹](figures/四Ω_全程轨迹.png)','',
        '| 弯次 | 不更新 RMS（cm） | GAE RMS（cm） | 差值（cm） | 长弧差值（cm） | 出口回带，不更新 / GAE |','|---|---:|---:|---:|---:|---|'])
    for j in range(1,5):
        k=f'b{j}_'
        lines.append(f'| {j} | {num(mc[k+"turn_rms_cm"])} | {num(m[k+"turn_rms_cm"])} | {sign(m[k+"turn_rms_cm_delta"])} | {sign(m[k+"arc_rms_cm_delta"])} | {mc[k+"retained"]}/4 · {m[k+"retained"]}/4 |')
    lines.extend(['',f'四弯合并长弧 RMS 从 {num(mc["arc_rms_cm"])} 到 {num(m["arc_rms_cm"])} cm，按均值保住了弧内精度。出口持续回带从 {mc["retained"]}/16 到 {m["retained"]}/16。每弯只有四个同场对，不能从第四弯一项推断越开越好。[各工况全部方法](逐场成绩.md)','',
        '## 六趟累计学习与独立验证','',
        '独立的三个种子各从 PPO15 出发，连续学习六趟。第 0、2、4、6 趟检查点在固定验证路线 V_wave 上关探索、关更新。横坐标只计训练交互；所有方法以相同实测任务回报和全程割台横向 RMS 评分。图上粗线为三种子均值，GAE 淡色竖线为三个值的范围。初始确定性评估共用一次。[逐种子、逐检查点数值](scores/learning.csv)','',
        '![留出路线回报与割台误差学习曲线](figures/学习曲线.png)','',
        '| 学习方法 | 初始 / 第六趟全程 RMS（cm） | 第六趟长弧 RMS（cm） | 第六趟回带 / 计划出口 |','|---|---:|---:|---:|'])
    vv=sel['validation']; orig=sel['initial']
    for arm in ARMS[1:]:
        v=vv[arm];lines.append(f'| {LABEL[arm]} | {num(orig["whole"])} / {num(v["whole"])} | {num(v["arc"])} | {v["recoveries"]}/6 |')
    lines.extend(['','GAE 在六趟后的验证均值没有同时改善全程和长弧精度。损失是算法诊断，任务回报和割台偏差用于比较作业成绩。[实际更新的 PPO 损失、Critic 损失与预测价值](figures/损失与价值.png) · [逐更新损失](scores/loss.csv) · [留出趟预测和真实折扣回报](scores/heldout_value.csv)','',
        '## 两条新路径上，第二弯关闭探索','',
        f'在主要分步试验之后登记了独立补充验证。按 V_wave 的完程、保住原长弧 RMS、持续回带次数及第二弯误差排序，选出「{chosen}」，保留全部三个训练种子。随后首次运行 M、N 两条新几何、两种纵向力条件。在每个配对中，第一弯采用相同探索，过完第一弯及 6 秒窗后第二弯按策略均值转向，且整个车辆状态连续。四个工况各有三个配对种子。[登记](readout_protocol.json) · [选择依据](readout_selection.json) · [逐场记录](逐场成绩.md)','',
        '| 第二弯的控制方式 | 完程 | 第二弯 RMS（cm） | 第二长弧 RMS（cm） | 第二出口回带 | 两出口回带 |','|---|---:|---:|---:|---:|---:|'])
    names={'P0':'PPO15，第一弯不更新','P1':'PPO15，第一弯后更新','T0':'已学六趟，第一弯不再更新','T1':'已学六趟，第一弯后再更新'}
    for g in names:
        v=ro[g];lines.append(f'| {names[g]} | {v["complete"]}/{v["runs"]} | {num(v["b2_turn_rms_cm"])} | {num(v["b2_arc_rms_cm"])} | {v["b2_retained"]}/12 | {v["retained"]}/24 |')
    def effect(k):
        values=[float(v['b2_turn_rms_cm_delta']) for v in pairs if v['pair']==k and v.get('b2_turn_rms_cm_delta')]
        return f'{sign(mean(values))} cm，{sum(q< -1e-8 for q in values)}/{len(values)} 对更准'
    lines.extend(['',f'同一初值下只开第一弯更新，P1−P0 为 {effect("P1-P0")}。从已经学过六趟的参数出发，T1−T0 为 {effect("T1-T0")}。累计学习和本趟更新一起计算，T1−P0 为 {effect("T1-P0")}。[成对差值](scores/readout_pairs.csv) · [新路径实际轨迹索引](逐场成绩.md)','',
        '![在 M 的波动工况上两次掉头的割台实际轨迹、横偏和同里程绝对误差差值](figures/新路径_两次掉头.png)','',
        '图取登记顺序中的第一条波动工况和第一个种子。右列将两个控制器对齐到同一参考里程，负值表示本次更新在该处减小了绝对横偏。','',
        '## 原始记录、失败和复核','',
        f'分步、校准和各检查点共 {r["native_runs"]} 个原生 MATLAB/Simulink 闭环，完成 {r["complete"]} 趟。补充确认 {br["native_runs"]} 趟，完成 {br["complete"]} 趟。训练阶段 Critic 组 T1 的一个种子在 84.61 秒遇到原生求解器错误，保留失败及错误发生前的 423 个交互步和已提交的一次更新；无法从缺失的完整物理日志核实该趟的限位与回退。G–J、K/L 主体试验分别完成 56/56、28/28。在 76 个成对分支中，首次更新前所有记录的车辆真值与下发命令最大差均为 0。补充试验另核对 24 对的相同初值分支及第二弯探索量为 0。','',
        '[逐场成绩及原生 MAT](逐场成绩.md) · [所有场次](scores/cases.csv) · [逐弯 RMS、最大偏差与回带时间](scores/turns.csv) · [同状态分支核对](scores/counterfactual.csv) · [失败、故障、回退及超限行](scores/incidents.csv) · [完整性复核](verification.json) · [补充复核](readout_verification.json) · [主试验登记](protocol.json) · [原生学习和复现代码](../../tests/online_omega_bends/)','',
        '## 总结','',
        f'已知双 Ω 在相同探索下，GAE 平均改善第二弯 0.55 cm，持续回带仍是 {a["retained"]}/16。第二弯关闭探索的独立新路径上，整弯回报带来 {num(float(ro["P0"]["b2_turn_rms_cm"])-float(ro["P1"]["b2_turn_rms_cm"]),3)} cm 的平均改善，第二出口从 {ro["P0"]["b2_retained"]}/12 回到 {ro["P1"]["b2_retained"]}/12。长圆弧的平均精度保住了，在线更新对持续回带的改善还不稳定。六趟验证以整弯回报的全程精度最好，本轮保留它为学习候选，继续使用原 PPO15 作为比较起点。'])
    (OUT/'结果报告.md').write_text('\n'.join(lines)+'\n')
if __name__=='__main__':publish()
