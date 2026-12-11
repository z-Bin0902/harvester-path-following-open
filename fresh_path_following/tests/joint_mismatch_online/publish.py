"""Chinese tables with paired denominators; trace and manuscript assets point to native runs."""
from collections import Counter
import numpy as np
from analyze import ARMS, LABELS, OUT, ROOT, average, read, table, write

def num(x,d=2):return "—" if x is None else f"{x:.{d}f}"
def pct(x):return f"{x:+.2f}"
def mdrow(*cols):return "| "+" | ".join(str(c) for c in cols)+" |"
def heading(cols):return [mdrow(*cols),mdrow(*(["---"]*len(cols)))]
def group_results(runs):
    inventory={(r["id"],r["arm"]):r for r in runs};routes=sorted({r["route"] for r in runs})
    summary=[];gap_pairs=[]
    for condition in ("nom","gap"):
        shared=[k for k in routes if all(inventory[k+"_"+condition,a]["complete"] for a in ARMS)]
        for a in ARMS:
            g=[inventory[k+"_"+condition,a] for k in routes]
            def common(metric):
                return average([inventory[k+"_"+condition,a][metric] for k in shared])
            valid=[r for r in g if r["complete"]]
            summary.append(dict(condition=condition,arm=a,total=len(g),complete=len(valid),clean=sum(r["clean"] for r in g),
                observed=sum(r["observed_exits"] for r in g),planned=sum(r["planned_exits"] for r in g),retained=sum(r["retained"] for r in g),
                all_arm_shared=len(shared),shared_routes=" ".join(shared),shared_whole_cm=common("whole_cm"),
                shared_turn_cm=common("turn_cm"),available_whole_cm=average([r["whole_cm"] for r in valid]),
                worst_complete_peak_cm=max((r["whole_peak_cm"] for r in valid),default=None),
                known=sum(r["known"] for r in g),faults=sum(r["faults"] or 0 for r in g),fallback=sum(r["fallback"] or 0 for r in g),
                violations=sum(r["angle_rate_violations"] or 0 for r in g),updates=sum(r["updates"] for r in g),
                effect_ticks=sum(r["changed_issued_ticks"] or 0 for r in g)))
    for a in ARMS:
        common=[k for k in routes if all(inventory[k+"_"+cond,a]["complete"] for cond in ("nom","gap"))]
        means=[average([inventory[k+"_"+cond,a]["whole_cm"] for k in common]) for cond in ("nom","gap")]
        gap_pairs.append(dict(arm=a,n=len(common),nominal_cm=means[0],gap_cm=means[1],delta_cm=means[1]-means[0] if common else None,routes=" ".join(common)))
    return summary,gap_pairs

def main():
    p=read(OUT/"protocol.json");v=read(OUT/"verification.json"); sc=read(OUT/"scores/scored.json")
    runs=sc["runs"];exits=sc["exits"];pair=sc["paired"];s,delta=group_results(runs);out=OUT/"scores"
    table(out/"controller_summary.csv",s);table(out/"paired_gap.csv",delta)
    lookup={(x["condition"],x["arm"]):x for x in s}
    completed_gap = {(r["route"], r["arm"]): r["whole_cm"] for r in runs
                     if r["condition"] == "gap" and r["complete"]}
    joint_routes = [route for route, arm in completed_gap
                    if arm == "fusion_online" and (route, "mhe") in completed_gap]
    fusion_rms = average([completed_gap[route, "fusion_online"] for route in joint_routes])
    mhe_rms = average([completed_gap[route, "mhe"] for route in joint_routes])
    loadings=[r for r in runs if r["arm"].endswith("_online") and r["first_update_s"] is not None]
    risk=[r for r in runs if not r["complete"]]
    times=[r['first_update_s'] for r in loadings]
    onset=f"{min(times):g} s" if max(times)==min(times) else f"{min(times):g}–{max(times):g} s"
    lines=["# 作业内学习与联合失配的闭环对照","",
        f"**作业内学习已改变转向命令，联合失配下的跟踪精度尚未超过单用 MHE-MPC。** 在两者共同完成的 {len(joint_routes)} 条路线上，在线融合与 MHE-MPC 的全程割台横向 RMS 分别为 {num(fusion_rms)} 和 {num(mhe_rms)} cm。十个计划出口中，两者分别有 5 个和 8 个持续回到 ±5 cm。冻结和仅探索两组用于量化作业内更新的作用。","",
        "引入联合失配后，六条匹配路径原本全部到达，冻结融合到达五条，独立 RL 到达四条。第一轮高速双 Ω 中融合开完全程，独立 RL 在第一弯失去有效参考。第三轮高速双 Ω 的八种控制均提前结束。MHE-MPC 在失配下到达 5/6，8 个可观察出口全部持续回带，占计划出口的 8/10。","",
        "每条路径都分别用匹配车辆和联合失配车辆从起点连续驾驶。评分使用割台实际位置。下表先回答能否走完，再用相同的已完成路径比较精度。","",
        *heading(["控制器","匹配到达 / 6","失配到达 / 6","失配共同路线全程 RMS（cm）","失配共同路线弯内 RMS（cm）","失配持续回带 / 计划出口","可观察出口"])]
    for a in ARMS:
        n,g=[lookup[k,a] for k in ("nom","gap")]
        lines.append(mdrow(LABELS[a],f"{n['complete']}/6",f"{g['complete']}/6",num(g["shared_whole_cm"]),num(g["shared_turn_cm"]),
                           f"{g['retained']}/{g['planned']}",g["observed"]))
    common=lookup["gap","mhe"]
    lines+=["",f"失配精度列按八种控制均到达的 {common['all_arm_shared']}/6 条路径等权平均（{common['shared_routes']}）。每条路径先对整段的真实割台横偏算 RMS。未能观察到完整出口的工况保留在计划出口分母。持续回带要求最后一次进入 ±5 cm 后至少保持 1 s，并保持到出弯后 6 s 窗口结束。","",
        "## 在线学习改变了什么","",
        f"独立 RL 与融合 RL 各自在本趟车上收集观测和回报，更新 PPO15 最后 65 个输出参数。每 20 拍（4 s）有一次更新机会。实际首次更新出现在 {onset}。两种在线版本共更新 {sum(r['updates'] for r in loadings)} 次。有 {v['total_effective_steering_ticks']} 拍可以在相同观测、探索量、MPC 候选角和融合权重下，复算确认策略更新改变了下发转角（阈值 10⁻⁸ rad）。每种含 RL 的方案在每个工况都重新从 PPO15 起步。","",
        "在同一条路线比较在线和仅探索版本，可以把随机探索本身的影响从成绩变化中区分出来。负差表示在线误差较小。","",
        *heading(["失配同场对照","共同完整路线 / 6","在线全程 RMS（cm）","对照全程 RMS（cm）","在线减对照（cm）","在线误差更小"])]
    for row in (r for r in pair if r["condition"]=="gap" and r["metric"]=="whole_cm"):
        lines.append(mdrow(LABELS[row["online"]]+" 对 "+LABELS[row["control"]],f"{row['n']}/6",num(row["online_mean"]),num(row["base_mean"]),num(row["delta_cm"]),f"{row['wins']}/{row['n']}"))
    lines+=["","融合内的 RL 只使用自身实际有转向权的样本更新。完整双 Ω 掉头结束后的 6 s 仍由 MHE-MPC 独控。每次更新之后，下一拍起使用新参数。冻结组没有探索，仅探索组用与在线组相同的逐拍随机数并固定策略。两类对照都记录了策略动作、下发命令和车轮实际转角。","",
        "## 同一条路引入联合失配以后","",
        *heading(["控制器","匹配与失配均到达 / 6","匹配 RMS（cm）","失配 RMS（cm）","差（cm）","配对路线"])]
    for d in delta:lines.append(mdrow(LABELS[d["arm"]],f"{d['n']}/6",num(d["nominal_cm"]),num(d["gap_cm"]),num(d["delta_cm"]),d["routes"]))
    lines+=["","每一行仅配对该控制器在两种条件下都完成的路线。未走完全程的差异见第一张表。独立 RL 只读取传感器和参考路径，控制器标称参数的变化作用于 Fixed-MPC、MHE-MPC 和融合中的模型分支。","",
        "## 实际轨迹与横向误差","",
        "同为 2.0 m/s，第一轮双 Ω 中独立在线 RL 在约 39 s 终止，冻结和在线融合均通过两次掉头。第三轮双 Ω 中所有方式均提前终止。图中保留了失去有效参考前的实际轨迹。","",
        "![两个联合失配双 Ω 中的割台实际轨迹和失效位置](figures/联合失配双Ω.png)","",
        "第一轮双 Ω 在登记时选为主图。左图按相同的 X、Y 比例绘制割台轨迹，右图给出同一路段有方向的误差。叉号标记提前结束位置。","",
        "![第一轮双 Ω 联合失配的实际轨迹和带符号误差](figures/R1_O_gap_tracks.png)","",
        "![连续两次掉头分别放大的轨迹、带符号误差及出弯后六秒](figures/R1_O_gap_turns.png)","",
        "## 工况与学习口径","",
        *heading(["轮次与路径","目标速度（m/s）","路径长度（m）","实车模型 / 标称轮胎倍率¹","实际转向 ωn / ζ","标称级别","载荷设定（kg）²","侧向峰值 / 纵向幅值（N）"])]
    for c in (z for z in p["scenes"] if z["condition"]=="gap"):
        folder=OUT/"runs"/c["id"]/"fixed";length=np.loadtxt(folder/"segments.csv",delimiter=",",ndmin=2)[:,1].sum()
        lines.append(mdrow(c["route"]+" "+{"compound_omega":"双 Ω","s_bend":"S","turn_left":"左 90°","turn_right":"右 90°"}[c["path"]],
            num(c["speed_mps"]),num(length),f"{c['tire']:.3f} / {c['nom_tire']:.3f}",f"{c['wn']:.2f} / {c['zeta']:.2f}",
            "K"+str(c["controller_level"])," → ".join(str(v) for v in c["loads"]),f"{abs(c['side_n'])} / {c['force_n']}"))
    lines+=["","¹ 倍率相对于基础轮胎参数。匹配工况的实际与标称倍率均为 1.10，采用 K0、空载和零附加外力。标称转向的自然频率和阻尼比分别为 2.217 和 0.565（K0/K1/K3），或 1.50 和 0.90（K2/K4）。K3/K4 另有 1.5° 标称零位偏置。具体标称增益和执行器见各程序原始记录的 mpc_prior。","",
        "² 载荷节点是仿真时限的 0%、30%、68%、100%，线性变化。到达终点或提前结束时的实际载荷均可从原始记录读取。每趟同时施加分段正负侧向力和双频纵向力，路径间初始姿态和扰动相位有变化。配对组间共用起点、理想同步测量和种子。转角限幅 ±32°，单拍最大变化 3.2°。","",
        "RL 的两层隐藏网络及 13 点预瞄保持定版配置。独立和融合版本都以本车传感器测得的分段横向 RMS 形成回报，用相邻时刻累计成本的下降量作单步奖励。沿用旧 PPO 的分段权重和各车速归一化。90° 和 S 弯没有双 Ω 的四段换向，这些缺席项计零。单趟学习采用 20 拍有限窗、折扣 0.97、3 次 PPO 裁剪更新、KL 上限 0.018 和输出层参数最大位移 0.12。以前的跨趟筛选和终点失败罚分只在整趟结束后才有定义，本次把失败作为独立结局统计。","",
        "## 失败、回退与核验","",
        *heading(["条件","有原生诊断 / 48","观测控制拍","到达 / 48","到达且无故障回退或超限 / 48","回退次数","约束超限次数","控制器故障次数"])]
    for cond in ("nom","gap"):
        v1=[q for q in s if q["condition"]==cond]
        lines.append(mdrow("联合失配" if cond=="gap" else "匹配基准",sum(q["known"] for q in v1),sum(round(r["logical_end_s"]/.2)+1 for r in runs if r["condition"]==cond and r["known"]),*(sum(q[k] for q in v1) for k in ("complete","clean","fallback","violations","faults"))))
    hist=Counter((r["condition"],r["reason"]) for r in risk)
    lines+=["","提前终止记录按原因计数："+"，".join(f"{'联合失配' if k[0]=='gap' else '匹配'} {k[1]} 共 {n} 趟" for k,n in hist.items())+"。真值数据仅在评分端读取。","",
        "3 拍命令速率超限都发生在参考失效的终止拍。第一轮双 Ω 的 Fixed-MPC、第三轮双 Ω 的 Fixed-MPC 和 MHE-MPC 分别在 62.8、25.6 和 25.8 s 的单拍命令速率绝对值达到 160°/s，限值为 16°/s。所有独立 RL 与融合的命令都在约束内，96 趟中实际轮角与轮角速度均未超限。","",
        f"24 组在线与仅探索对照在第一次更新之前下发命令最大差为 {v['worst_preupdate_command_rad']:.2g} rad。对 {v['native_replayed']} 趟有 RL 的日志按每次更新后的真实网络参数重放，执行器输入最大差为 {v['worst_actuator_command_replay_rad']:.2g} rad。已记录两次完整转弯入口的在线轨迹均核对了策略版本从第一弯延续至第二弯。","",
        "这些结果可判断控制器对已施加的车辆参数、标称参数、载荷和外力组合是否敏感。样本为六条留出路径。试验采用理想同步测量。真实土壤侧滑、定位延迟和实际作业精度仍需用田间数据验证。","",
        "[逐场成绩与各场轨迹](逐场成绩.md) · [全部分段成绩](scores/phases.csv) · [逐个出口及恢复用时](scores/exits.csv) · [回退及中止明细](scores/incidents.csv) · [逐拍与仿真原始记录](runs/) · [试验登记](protocol.json) · [执行核验](verification.json) · [实现与复现程序](../../tests/joint_mismatch_online/)"]
    (OUT/"结果报告.md").write_text("\n".join(lines)+"\n")
    detail=["# 逐场闭环成绩","", "每个场景均从同一初始条件出发。精度单位为厘米。短线表示相应整段未观察完整。每个控制器名称链接到该次运行的轨迹、执行器记录及原生 MATLAB 文件。",""]
    for c in p["scenes"]:
        ident=c["id"]; detail+=["## "+ident+"　"+("联合失配" if c["condition"]=="gap" else "匹配基准"),"",
            "[本场实际轨迹和带符号误差](figures/"+ident+"_tracks.png)","",
            *heading(["控制器","结果","全程 RMS","全程最大偏差","完整弯 RMS","出弯 6 s RMS","回带 / 观察 / 计划","更新","回退 / 超限"])]
        for q in (r for r in runs if r["id"]==ident):
            a=q["arm"]; detail.append(mdrow(f"[{LABELS[a]}](runs/{ident}/{a}/)",q["reason"],num(q["whole_cm"]),num(q["whole_peak_cm"]),
                num(q["turn_cm"]),num(q["exit_cm"]),f"{q['retained']} / {q['observed_exits']} / {q['planned_exits']}",q["updates"],
                f"{num(q['fallback'],0)} / {num(q['angle_rate_violations'],0)}"))
        detail+=["",*heading(["控制器","第几弯","完整弯 RMS","最大偏差","完整弯结束里程（m）","出弯 6 s RMS","持续回带时间（s）"])]
        for e in (r for r in exits if r["id"]==ident):
            state=num(e["return_s"]) if e["retained"] else ("窗内未持续回带" if e["observed"] else "未观察完整")
            detail.append(mdrow(LABELS[e["arm"]],e["turn"],num(e["turn_rms_cm"]),num(e["peak_cm"]),num(e["turn_end_m"]),num(e["exit_rms_cm"]),state))
        detail.append("")
    (OUT/"逐场成绩.md").write_text("\n".join(detail)+"\n")
    write(out/"summary.json",dict(controllers=s,paired_gap=delta))
if __name__=="__main__":main()
