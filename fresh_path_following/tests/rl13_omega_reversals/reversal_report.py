"""Write the measured findings and the predeclared retention verdict in Chinese."""
from statistics import mean, median

import numpy as np

from reversal_plan import OUT, SPEEDS, read
from omega_score import series, table

ARMS=("before","trained","fixed","mhe")
ZH={"before":"训练前 RL","trained":"换向训练 RL","fixed":"Fixed-MPC","mhe":"MHE-MPC"}
PHASE={"initial":"上线（前 6 s）","straight":"稳定直线","omega1":"第一次 Ω 掉头","omega2":"第二次 Ω 掉头",
       "turns":"两次完整掉头","switch":"四段换向合计","other_turn":"其余掉头段",
       "exit1":"第一次出弯后 6 s","exit2":"第二次出弯后 6 s","exit":"两次出弯后各 6 s",
       **{f"switch{i}":f"第 {i} 次换向" for i in range(1,5)}}


def f(value,dec=2):
    return "—" if value in ("",None) else f"{float(value):.{dec}f}"


def label(name):
    if name=="before":return "训练前"
    if name.startswith("search"):return f"策略搜索第 {int(name[6:])} 轮"
    if name.startswith("ppo"):return f"PPO 第 {int(name[3:])} 轮"
    return f"训练前与高速验证最优权重之间的 {int(name[5:])}% 插值"


def report():
    cfg=read(OUT/"protocol.json");qa=read(OUT/"audit.json");lk=read(OUT/"lock.json")
    stages={(r["speed"],r["phase"]):r for r in table(OUT/"four_controllers.csv")}
    pairs={(r["speed"],r["phase"],r["reference"]):r for r in table(OUT/"paired.csv")}
    safety={(r["speed"],r["arm"]):r for r in table(OUT/"completion.csv")}
    per_case={(r["case_id"],r["arm"]):r for r in table(OUT/"phase_scores.csv")}
    q=stages["2.0","switch"];h=pairs["2.0","switch","before"];train=qa["training"];ret=qa["clean_low_speed_retention"]
    best=lk["test_trained"];eligible=best["eligible"]
    def scores(row):
        return " | ".join(f(row[a+"_cm"]) for a in ARMS)
    def beats(ref,stage="switch",v="2.0"):
        d=pairs[v,stage,ref];return f"{d['wins']}/{d['n']}"
    def cov(row):
        return f"{row['n']}/{row['total']}"
    delta=float(h["mean_delta_cm"]) if h["mean_delta_cm"] else None
    change=("下降" if delta<0 else "增加") if delta is not None else ""
    size=f(abs(delta)) if delta is not None else "—"
    pct=f(100*abs(delta)/float(h["before_or_mpc_cm"]),1) if delta is not None and float(h["before_or_mpc_cm"]) else "—"
    kept="、".join(f"{v['speed']:g}" for v in ret if v["retained"])
    lost="、".join(f"{v['speed']:g}" for v in ret if not v["retained"])
    low_verdict=[]
    if kept:low_verdict.append(f"{kept} m/s 达到两项平均误差都未增加且没有丢失完成场次的标准。")
    if lost:low_verdict.append(f"{lost} m/s 未达到这一保持标准。" if kept else f"{lost} m/s 均未能同时保住两项精度和完成场次。")
    window_change=[]
    for j in range(1,5):
        d=pairs["2.0",f"switch{j}","before"]
        if d["mean_delta_cm"]:
            window_change.append(float(d["mean_delta_cm"]))
    if len(window_change)==4 and max(window_change)<0:
        change_line="按行驶顺序，四个换向段的平均误差分别下降了 "+"、".join(f(-x) for x in window_change)+" cm。"
    else:
        change_line="四段换向的逐项成绩见下表。"
    lines=["# 参数匹配的双 Ω 四段换向训练","",
           "## 总结","",
           f"在 2.0 m/s 的六条新路径上，两版 RL 共有 {cov(h)} 条可完整比较四段换向。训练前后割台横向 RMS 从 {f(h['before_or_mpc_cm'])} 变为 {f(h['trained_cm'])} cm，{change} {size} cm（{pct}%）。逐场优于训练前 RL {beats('before')}、Fixed-MPC {beats('fixed')}、MHE-MPC {beats('mhe')}。四方都有完整换向记录的 {cov(q)} 场，Fixed-MPC 和 MHE-MPC 的均值分别为 {f(q['fixed_cm'])}、{f(q['mhe_cm'])} cm。","",
           change_line,"",
           f"低中速按四段换向和两次完整掉头的横向 RMS 逐档与训练前 RL 比较。{''.join(low_verdict)}","",
           "## 高速四段的同场跟踪","",
           "六种未用于训练或选模的地头几何各在四档车速下运行。所有试验均无外加侧向力，使用相同的理想同步传感器。物理车辆与两个 MPC 的空载质量、横摆惯量、质心位置、前后轴名义轮胎侧偏刚度，以及后轮固有频率 2.217 rad/s 和阻尼比 0.565 均匹配。车辆保留十八状态动力学。两个 MPC 沿用工程冻结配置，0.8、1.0 和 1.25 m/s 使用低中速版，2.0 m/s 使用高速版。MHE-MPC 每场从相同的名义初值开始在线估计。","",
           "双 Ω 包含两个方向相反的 180° 掉头。每个掉头内部有两个曲率连续过零的过渡段，依行驶顺序编号 1 至 4。每场按割台真实投影里程切分，在左端点至右端点之前的全部控制拍上计算横向 RMS。合计值先在每条路径上合并四段采样，再将各条路径等权平均。表内单位为 cm，数值越小越好。","",
           "| 2.0 m/s 阶段 | 四方可比 | 训练前 RL | 换向训练 RL | Fixed-MPC | MHE-MPC | 新 RL 胜训练前 | 新 RL 胜 Fixed | 新 RL 胜 MHE |",
           "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for ph in ("switch1","switch2","switch3","switch4","switch","other_turn","omega1","omega2","turns","initial","straight","exit1","exit2"):
        r=stages["2.0",ph]
        lines.append(f"| {PHASE[ph]} | {cov(r)} | {scores(r)} | {beats('before',ph)} | {beats('fixed',ph)} | {beats('mhe',ph)} |")
    lines+=["", "上线指起步后前 6 s，稳定直线取这段和两次出弯后各 6 s 之外的直线。两次掉头各自按完整的几何起止点评分。均值采用四方共同完成相应阶段的场次。逐场胜数按该对控制器的共同完整场次计算，数值相差不超过 0.000001 cm 记为持平。提前终止的运行仍计入完成率。","",
            "![六条新路径的高速换向成绩](figures/01_高速四次换向.png)","",
            "| 高速四段换向 | 训练前 RL | 换向训练 RL | Fixed-MPC | MHE-MPC |","|---|---:|---:|---:|---:|"]
    for key,zh in (("peak_cm","最大绝对横偏 / cm"),("worst_rms_cm","最差单条路径 RMS / cm"),("within5_pct","处于 ±5 cm 内的平均采样比例 / %")):
        lines.append("| "+zh+" | "+" | ".join(f(q[a+"_"+key]) for a in ARMS)+" |")
    lines+=["","### 六条路径分别比较","",
            "| 路径 | 半径 / m | 行距 / m | 初始横偏 / cm | 初始航向误差 / ° | 训练前 RL / cm | 换向训练 RL / cm | Fixed-MPC / cm | MHE-MPC / cm |",
            "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for c in cfg["test"]:
        if c["speed_mps"]!=2.:continue
        scores4=" | ".join(f(per_case[c["case_id"],a]["switch_cm"]) for a in ARMS)
        lines.append(f"| {c['case_id'][:3]} | {c['R_m']:.4f} | {c['spacing_m']:.2f} | {100*c['ey_m']:+.0f} | {c['heading_deg']:+.0f} | {scores4} |")
    lines+=["", "每条新路径还有各自的直线长度、行距和起始姿态，逐路径图以最小半径标识对应场景。预先指定第 4 条新路径展示实际轨迹。误差子图按真实里程对齐，零点为参考曲率过零处。灰色条带覆盖完整换向段。","",
            "![代表路径的实际割台轨迹和四段真实横向误差](figures/02_新路径四段误差曲线.png)","",
            "![同一高速路径上四个控制器的转向指令与实际后轮角](figures/04_高速转向命令与后轮响应.png)","",
            "## 低中速精度是否保住","",
            "对每一档速度分别比较两版 RL，要求六条新路径均有完整记录、没有丢失完成场次，且四段换向和两次掉头的平均误差都不增加。数值容差为 0.000001 cm。逐条退化的次数和最差差值一并报告，正差值表示训练后误差较大。","",
            "| 速度 / (m/s) | 阶段 | 训练前 RL / cm | 换向训练 RL / cm | Fixed-MPC / cm | MHE-MPC / cm | 新减旧 / cm | 逐场更准 / 持平 / 变差 | 单场最大差值 / cm |",
            "|---:|---|---:|---:|---:|---:|---:|---|---:|"]
    for v in SPEEDS[:3]:
        for ph in ("switch","turns","initial","straight","exit"):
            r=stages[str(v),ph];pair=pairs[str(v),ph,"before"]
            lines.append(f"| {v:g} | {PHASE[ph]} | {scores(r)} | {f(pair['mean_delta_cm'])} | {pair['wins']} / {pair['ties']} / {pair['worse']} | {f(pair['worst_delta_cm'])} |")
    for r in ret:
        flag="保住" if r["retained"] else "未全部保住"
        lines.append(f"\n{r['speed']:g} m/s 的两项主要精度{flag}。")
    lines+=["","![三档低中速四控制器的阶段精度](figures/03_低中速精度.png)","",
            "## RL 自主训练与选模","",
            "训练前 RL 是上一轮双 Ω 专项的 PPO 第 16 轮冻结策略。整个速度范围使用同一张左右对称的 22–64–64–1 网络，输出后轮转向增量。控制器每 0.2 s 接收未来 2.6 s 的 13 点曲率预瞄。指令上限 ±32°、每拍最多变化 3.2°，实际后轮角上限 ±33°，速率上限 16°/s。","",
            f"自主训练 {train['total']} 个回合，其中 {train['speeds']['2.0']} 个在 2.0 m/s。策略参数的成对扰动搜索使用 {train['search']} 个回合，全网络 PPO 使用 {train['ppo']} 个回合并完成 {train['gradient_updates']}/24 次更新、{train['ppo_valid_actions']:,} 个有效控制动作。另有 {train['original_low_reference_runs']} 场训练前 RL 低速复跑，用其自身跟踪成绩估计退化。训练中 {train['complete']} 场到达终点。模仿学习更新为 0。两套 MPC 的轨迹和命令只用于冻结后的同场比较。","",
            "所有训练回合都从正常起点闭环驾驶完整双 Ω，直至终点或原工程停止条件。高速的专项代价由四个换向段各自 RMS 的均值（65%）、最差段 RMS（15%）和原有回合代价（20%）组成。低中速使用原回合代价。各次 PPO 更新只用当前策略自己探索所得的观测、动作和结果。换向段身份只参与训练评分，部署时网络沿用原有观测。","",
            "3 条独立开发路径各跑 4 档速度。选模优先保证完整运行和转向约束，并检查低中速各档的换向与整段掉头均值，以及高速整段掉头均值。通过后按高速的平均换向误差与四段中最差者选优。所有六条新测试路径在权重锁定后才评分。","",
            f"送测权重来自 {label(best['name'])}，开发集保持条件{'通过' if eligible else '未全部通过'}。全网络 PPO 的起点为{label(lk['ppo_start'])}的权重。权重插值候选使用训练前权重与{label(lk['blend_parent'])}，按相同开发标准评估。"]
    if lk["selected"]["sha256"]!=best["sha256"]:
        lines+=["","预先登记的选模规则将训练前策略列为第一。在已更新且完整跑完开发场次的候选中，先比较各项保持指标中最大的相对退步，再比较高速换向成绩。此次四方对照使用按此规则排在首位的新权重。"]
    parent=next(r for r in lk["checkpoints"] if r["name"]==lk["blend_parent"])
    if parent["sha256"]!=best["sha256"] and not parent["eligible"] and parent["max_guard_regression"]>0:
        worst=max(parent["guard"],key=lambda v:v["relative"])
        lines+=["",f"单看高速目标，候选{label(parent['name'])}的换向 RMS 为 {f(parent['means']['2.0']['switch'])} cm。其最大的保持指标退化发生在 {worst['speed']:g} m/s 的{PHASE[worst['metric']]}，由 {f(worst['before_cm'])} 增至 {f(worst['mean_cm'])} cm。"]
    lines+=["","| 开发检查点 | 合格 / 12 | 高速换向 RMS / cm | 高速整段掉头 RMS / cm | 保持条件 |",
            "|---|---:|---:|---:|---|"]
    for record in lk["checkpoints"]:
        high=record["means"]["2.0"]
        lines.append(f"| {label(record['name'])} | {record['clean']} | {f(high['switch'])} | {f(high['turns'])} | {'通过' if record['eligible'] else '未通过'} |")
    lines+=["","![各个候选策略的训练与开发验证](figures/05_自主训练和选模.png)","",
            "## 完成状态与复算","",
            "| 范围 | 控制器 | 到达终点 | 完成且参考有效、无故障回退和越限 | 有回退的场数 | 回退拍数 | 指令角 / 角速率越限拍数 | 实际轮角 / 角速率越限采样数 |",
            "|---|---|---:|---:|---:|---:|---|---|"]
    for speed,text_speed in (("2.0","2.0 m/s"),("low","低中速"),("all","全部速度")):
        for a in ARMS:
            s=safety[speed,a]
            lines.append(f"| {text_speed} | {ZH[a]} | {s['completed']}/{s['n']} | {s['clean']}/{s['n']} | {s['paths_with_fallback']} | {s['fallback_count']} | {s['command_angle_violations']} / {s['command_rate_violations']} | {s['wheel_angle_violations']} / {s['wheel_rate_violations']} |")
    for (case,arm),row in per_case.items():
        if not int(row.get("command_rate_violations") or 0):continue
        trace=series(OUT/"test"/row["level"]/case/arm)
        cmd=np.rad2deg(trace["delta_cmd_rad"]);t=trace["t_s"]
        rate=np.abs(np.r_[cmd[0]/.2,np.diff(cmd)/np.diff(t)])
        lines.extend(["",f"{case} 的 {ZH[arm]} 指令角速率最高为 {rate.max():.8f} °/s，名义上限为 16 °/s。表中保留原核对容差下的超限拍数。"])
    timing=table(OUT/"reversal_timing.csv")
    lines+=["","### 后轮实际换向的时刻","",
            "参考曲率的过零时刻为时间零点，负值表示提前。转向指令按实际发布的 0.2 s 控制拍计时，实际后轮角按车辆积分网格插值。后轮转向的预期换向方向与参考曲率相反。只对窗内出现一次目标方向过零的记录取中位数，同时列出分母。","",
            "| 控制器 | 指令单次过零 / 完整窗口 | 指令相对时刻中位数 / s | 后轮单次过零 / 完整窗口 | 实际后轮相对时刻中位数 / s | 四段平均指令速率绝对值 / (°/s) |",
            "|---|---:|---:|---:|---:|---:|"]
    for a in ARMS:
        rows=[r for r in timing if r["arm"]==a]
        delays=[[float(r[k+"_delay_s"]) for r in rows if r[k+"_delay_s"]] for k in ("command","wheel")]
        rates=[float(r["switch_mean_abs_command_rate_deg_s"]) for (name,arm),r in per_case.items()
               if arm==a and r["speed"]=="2.0" and r.get("switch_mean_abs_command_rate_deg_s")]
        lines.append(f"| {ZH[a]} | {len(delays[0])}/{len(rows)} | {f(median(delays[0]) if delays[0] else None)} | {len(delays[1])}/{len(rows)} | {f(median(delays[1]) if delays[1] else None)} | {f(mean(rates) if rates else None)} |")
    check=qa["export_verification"];native=read(OUT/"native_geometry.json")
    terms="、".join(f"{k} {v} 场" for k,v in train["terminations"].items())
    lines+=["",f"全部 24 个新工况共 96 个控制器与工况组合，其中 {qa['logged']} 个保存了可复算的原生轨迹。训练终止记录为 {terms}。无轨迹的数值失败采用原失败代价 1000，并保留在场次分母中。","",
            f"预跑时路径库拦住了一条超出 5.8 m 的初拟半径。在首次权重更新和新测试前修正 32 组训练几何、1 组选模几何和 1 组测试几何的越界半径，其余参数、分组和随机种子保留。修正后的 {native['count']} 组几何全部用原生路径生成器验证。237 组训练几何、3 组选模几何、6 组测试几何互不重复。初次预跑独立归档。","",
            f"逐场核对四个控制器的完整车辆初值、参考路径、零外力和转向参数。由车辆真值重建割台横偏的最大差为 {qa['max_truth_rebuild_m']:.2g} m。两版 RL 的传感器观测独立回算了 {qa['verified_rl_actions']:,} 拍操作。重载交付的策略文件，复算 {check['actions']:,} 拍送测策略的转向输出，最大归一化动作差 {check['max_action_error']:.2g}。在完整有效的 RL 轨迹上，以真实投影与训练评分分别重算阶段 RMS，最大差为 {qa['max_training_vs_ground_truth_phase_rms_difference_cm']:.2g} cm。","",
            "结论覆盖这六种地头几何、四档速度和所列匹配车辆的仿真。","",
            "[五张矢量图](figures/双Omega四段换向.pdf) · [送测权重](candidate.mat) · [四控制器分阶段成绩](four_controllers.csv) · [逐条路径成绩](phase_scores.csv) · [逐对胜数与差值](paired.csv) · [实际换向时刻](reversal_timing.csv) · [完成和回退](completion.csv) · [训练与测试工况](protocol.json)"]
    return "\n".join(lines)+"\n"


if __name__=="__main__":
    (OUT/"REPORT.md").write_text(report(),encoding="utf-8")
