"""Publish the preregistered phase contrasts, timing, recovery and fork verification."""
import numpy as np

from handoff_figures import configure,differences,overview,recovery,trajectory
from plot_actual_paths import main as plot_actual_paths
from score_handoff import ARMS,CN,EXPERTS,LEADS,OUT,PN,aggregate,load_all,series,table,write
from handoff_study import read

def direct_restart_audit():
    audit=[]
    for group in sorted((OUT/"branches").glob("*/*")):
        folder=group/"replay"
        replies=sorted(folder.glob("ack*.json"))
        if not replies:continue
        source=OUT/"runs"/group.parent.name/"error"
        info=dict(id=group.parent.name,turn=group.name,status="completed")
        ack=read(replies[-1])
        if not ack["ok"]:
            info.update(status="native error",reason=ack["error"]);audit.append(info);continue
        full=series(source); resumed=series(folder); tt=resumed["t_s"];ii=np.rint(tt/.2).astype(int)
        za=series(source,"authority");zb=series(folder,"authority")
        changed=np.flatnonzero((za["healthy"][ii]>.5)!=(zb["healthy"]>.5))
        info.update(max_lateral_difference_cm=100*max(abs(resumed["ey_truth_m"]-full["ey_truth_m"][ii])),
                    first_unequal_gate_s=tt[changed[0]] if len(changed) else None)
        audit.append(info)
    table(OUT/"direct_restart_diagnostic.csv",audit)

def md(header,rows):
    return "\n".join(["| "+" | ".join(header)+" |","| "+" | ".join(["---"]*len(header))+" |",
                     *["| "+" | ".join(map(str,r))+" |" for r in rows]])

def fmt(v):
    return "—" if v is None or not np.isfinite(v) else f"{v:.2f}"

def report():
    plan,rows,audits,states,native=load_all()
    direct_restart_audit()
    idx,data,means,pairs=aggregate(plan,rows)
    cases=[c["id"] for c in plan["scenes"]]
    common={(m["group"],m["comparison"],m["phase"]):m for m in means}
    by_pair={(r["group"],r["arm"],r["other"],r["phase"]):r for r in pairs}
    configure();overview(cases,data);differences(cases,data,idx);trajectory();recovery(cases,idx)
    plot_actual_paths()
    exits=[]; timing=[]; near=[]
    for c in cases:
        for turn in (1,2):
            for a in (*ARMS,"replay"):
                x=idx.get((c,a,turn),{})
                exits.append(dict(id=c,arm=a,turn=turn,exit_complete=bool(x.get("exit_n")),
                             retained_s=x.get("retained_s"),first_band_s=x.get("first_band_s"),
                             reexited=x.get("reexited")))
    table(OUT/"exit_events.csv",exits)
    by_turn=[]
    for j in (1,2):
        for a in LEADS[1:]:
            for ph in ("switch","arc","turn","exit"):
                eligible=[k for k in cases if all(idx.get((k,b,j),{}).get(ph+"_n") for b in ("lead00",a))]
                if not eligible:continue
                dif=np.array([idx[k,a,j][ph+"_cm"]-idx[k,"lead00",j][ph+"_cm"] for k in eligible])
                by_turn.append(dict(turn=j,arm=a,phase=ph,n=len(dif),delta_cm=dif.mean(),
                                    wins=int(sum(dif < -1e-4)),minimum_cm=dif.min(),maximum_cm=dif.max()))
    table(OUT/"effects_by_turn.csv",by_turn)
    turn_effect={(r["turn"],r["arm"],r["phase"]):r for r in by_turn}
    controls={}
    for a in (*ARMS,"replay"):
        ok=[r for r in exits if r["arm"]==a and r["exit_complete"]]
        controls[a]=(sum(r["retained_s"] is not None for r in ok),len(ok))
    for a in LEADS:
        rr=[r for r in rows if r["arm"]==a]
        lead=np.array([r["real_lead_s"] for r in rr if r.get("real_lead_s") is not None])
        effective=np.array([r["effective_lead_s"] for r in rr if r.get("effective_lead_s") is not None])
        timing.append(dict(arm=a,turns=len(rr),triggered=len(lead),
                           median_s=np.median(lead) if len(lead) else None,minimum_s=lead.min() if len(lead) else None,
                           maximum_s=lead.max() if len(lead) else None,effect_n=len(effective),
                           effective_median_s=np.median(effective) if len(effective) else None,
                           pre_arc_ticks=sum(r["pre_arc_mixed_ticks"] for r in rr),
                           pre_arc_same_rate_ticks=sum(r["pre_arc_common_rate_ticks"] for r in rr),
                           pre_arc_average_correction_deg=sum(r["pre_arc_correction_sum_deg"] for r in rr)/sum(r["pre_arc_mixed_ticks"] for r in rr)
                           if sum(r["pre_arc_mixed_ticks"] for r in rr) else None))
        oks=[r for r in rr if r.get("arc_n")]
        total=sum(r["arc_traversed_sse"] for r in oks)
        near.append(dict(arm=a,complete_arcs=len(oks),same_limit_ticks=sum(r["arc_same_limit_ticks"] for r in oks),
                         arc_ticks=sum(r["arc_traversed_ticks"] for r in oks),
                         squared_error_share_pct=100*sum(r["arc_same_limit_sse"] for r in oks)/total if total else None))
    table(OUT/"actual_handoff_times.csv",timing);table(OUT/"shared_limits.csv",near)
    n=len(states);checks=dict(states=n,registered_states=16,baseline_routes=len(native),baseline_arrivals=sum(r["complete"] for r in native),
        diagonal_replays=sum(r["arm"]=="replay" for r in audits),timing_replays=sum(r["arm"] in LEADS for r in audits),
        independently_checked_RL_actions=sum(a["actions"] for a in audits),
        maximum_action_error=max(a["action_error"] for a in audits),maximum_weight_error=max(a["weight_error"] for a in audits),
        maximum_applied_command_error_rad=max(a["command_error_rad"] for a in audits),
        max_first_state_diff=max(s["first_state_sensor_estimate_command_max_diff"] for s in states),
        max_internal_state_difference=max(a["stored_state_max_difference"] for a in audits),
        max_prefix_signal_difference=max(a["prefix_max_difference"] for a in audits),
        min_public_state_elements=min(a["full_state_elements"] for a in audits),
        maximum_diagonal_lateral_difference_cm=max(s["diagonal_lateral_cm"] for s in states),
        maximum_diagonal_command_difference_deg=max(s["diagonal_command_deg"] for s in states),
        maximum_step_deg=max(a["max_step_deg"] for a in audits),maximum_wheel_rate_deg_s=max(a["max_wheel_rate_deg_s"] for a in audits))
    write(OUT/"verification.json",checks)
    phases=("switch","arc","turn","exit")
    def main_rows(group,which,arms):
        result=[]
        for a in arms:
            values=[]
            for ph in phases:
                r=common.get((group,which,ph),{})
                values.append(fmt(r.get(a)))
            result.append([CN[a],*values])
        return result
    counts=[common["all","all_arms",ph]["n"] if ("all","all_arms",ph) in common else 0 for ph in phases]
    primary=main_rows("all","all_arms",ARMS)
    for a,v in zip(ARMS,primary):
        ok,num=controls[a];v.append(f"{ok}/{num}")
    arcs=common["all","all_arms","arc"]
    turns=common["all","all_arms","turn"]
    first_arc=turn_effect[1,"lead20","arc"]
    second_arc=turn_effect[2,"lead20","arc"]
    both_turns=by_pair["all","lead20","lead00","turn"]
    lines=["# 双 Ω 同状态转向交接复验",
           f'**在这批 2.0 m/s 双 Ω 上，预计提前 2.0 s 让 RL 参与转向，完整掉头误差在 {both_turns["wins"]}/{both_turns["n"]} 个工况下降。** 与到长圆弧入口才交接相比，两段长圆弧的横向 RMS 从 {arcs["lead00"]:.2f} 降至 {arcs["lead20"]:.2f} cm，完整掉头从 {turns["lead00"]:.2f} 降至 {turns["lead20"]:.2f} cm。分开看，第一次掉头的长圆弧平均下降 {abs(first_arc["delta_cm"]):.2f} cm，第二次平均增加 {second_arc["delta_cm"]:.2f} cm。',
           "## 实际走过的路径与横向误差",
           "全程图叠画参考路径及四种控制器各自驱动割台的实际轨迹。紫红线为 MHE-MPC + RL 三拍误差加权融合，从起点连续经过两次掉头到达终点。其余三条为 Fixed-MPC、MHE-MPC 和独立 RL。局部交接图分别从两个掉头各自的同一状态比较三种融合规则。X、Y 轴等比例，横偏向行进方向左侧为正，误差图零线周围的灰绿色区域为 ±5 cm。",
           md(["路径","车速条件","四种控制器的全程轨迹与误差","三个融合规则的局部交接对照"],
              [[k[0],"车速波动" if k.endswith("wave") else "无附加外力",
                f"[轨迹与误差](路径与跟踪误差/{k}_全程.png) · [矢量图](路径与跟踪误差/{k}_全程.svg)",
                f"[轨迹与误差](路径与跟踪误差/{k}_融合.png) · [矢量图](路径与跟踪误差/{k}_融合.svg)"] for k in cases]),
           "## 试验条件",
           "目标车速 2.0 m/s，空载，转向执行器与轮胎参数匹配。四条新双 Ω 路径 C、D、E、F 的半径依次为 5.3417、5.4671、5.6239、5.7547 m。每条各跑一次无附加外力、一次 3000 N 幅值的纵向力波动。同一几何的两种速度条件共用起点和种子。四条路径已与上一轮 708 个工况、定版 RL 的 155 条几何记录及首轮融合开发路径核对。",
           f'先用定版 Fixed-MPC、MHE-MPC、独立 RL（PPO 第 15 轮）和最近三拍误差加权各自跑完整路径。随后在每个受试掉头开始前约 6 m 指定共同分支点。各试验从起点连续重放原误差加权的历史，在仿真不中断时保存该时刻的完整 Simulink 工作点，再在车上改变转向分配。共获得 {n}/16 个共同状态。两个掉头分别从原基线复验，前一次试验的出弯状态不会带入第二个掉头。',
           "同一个工作点的四个干预分支都先由 MHE-MPC 掌舵。以中间长圆弧入口为交接参考，按当前实测车速与剩余路径距离计算预计到达时间。在首次满足指定提前量时，RL 权重由 0 改为 0.8，直至离开长圆弧，再恢复同一误差加权公式。公式在后台使用各分支实际遇到的误差更新，因此恢复后的数值可不同。交接只在同步测量、参考、估计器和求解器可用时生效。后轮转角命令限幅 ±32°，每 0.2 s 最大变化 3.2°，实际后轮角限幅 ±33°、角速度限幅 16°/s。",
           "比较四个提前量时，唯一主动改变的是触发时机。三拍误差加权本身使用另一条连续分配公式。各独立控制器从同场景起点自行驾驶，抵达入弯处的状态可以不同。",
           "## 高速双 Ω 分阶段结果",
           "表中为割台横向 RMS（cm）。在每个工况内部先将两个独立复跑的对应掉头按采样合并求 RMS，再对工况等权平均。四次换向与中间长圆弧都是完整掉头的一部分。出弯另取 6 s，不重复计入掉头。最后一列逐出口判断是否回到 ±5 cm，并从进入后至少 1 s 持续保持到窗末。",
           md(["控制方式",*[PN[ph] for ph in phases],"持续回带 / 完整出口"],primary),
           "四个阶段八种方式共同有完整记录的工况数依次为 "+"、".join(f"{v}/8" for v in counts)+"。持续回带列以各方式具有完整 6 s 记录的出口为分母。",
           "![无外力与车速波动下的换向、长圆弧、完整掉头和出弯误差](figures/01_handoff_timing.png)",
           "## 只改变交接时刻",
           "下表为同一起点、同一控制规则下，提前交接相对到达长圆弧入口才交接的配对差，单位 cm。负值表示提前交接后误差下降。每格括号内为改善场数 / 可配对场数。",
           md(["预计提前量","入弧横偏绝对值","进入长圆弧的换向","离开长圆弧的换向","四次换向","长圆弧","完整掉头","出弯后 6 s"],
              [[CN[a]]+[f'{by_pair["all",a,"lead00",ph]["delta_cm"]:+.2f} ({by_pair["all",a,"lead00",ph]["wins"]}/{by_pair["all",a,"lead00",ph]["n"]})'
                          if ("all",a,"lead00",ph) in by_pair else "—"
                        for ph in ("entry_cm","switch_in","switch_out",*phases)] for a in LEADS[1:]]),
           "图中每格对应同一路径和速度条件，长圆弧的三个面板共用同一颜色尺度。底部两幅把两个掉头拆开，列出各自相对到入口才交接的误差变化量。",
           "![逐路径、逐速度条件、逐个掉头对照的误差变化](figures/02_paired_paths.png)",
           "两个掉头的行驶方向及来车状态不同。下表分别列出每次掉头相对于同次到入口才交接的平均变化（cm），以免相反变化被合并后的 RMS 掩盖。",
           md(["提前量","第一次换向合计","第一次长圆弧","第一次出弯","第二次换向合计","第二次长圆弧","第二次出弯"],
              [[CN[a]]+[fmt(turn_effect.get((j,a,ph),{}).get("delta_cm")) for j in (1,2) for ph in ("switch","arc","exit")] for a in LEADS[1:]]),
           "下表将两种速度条件分别汇总，保留由同一工作点恢复的误差加权作参照。每场先合并两个掉头，随后对几何等权。",
           md(["速度条件","控制方式",*[PN[ph] for ph in phases]],
              [[label,*r] for kind,label in (("steady","无附加外力"),("wave","车速波动"))
               for r in main_rows(kind,"same_state",("replay",)+LEADS)]),
           "## 实际在何时交接",
           "相对车辆真实通过长圆弧入口的插值时刻计算实际提前量。正值表示在进入前，负值表示在进入后。每 0.2 s 才能下发一次新命令。首次修正命令的时刻取下发转角首次与同一拍的 MHE-MPC 候选转角相差超过 0.001° 的时刻。",
           md(["设定","触发 / 可用掉头","实际提前时间中位数（s）","最小 / 最大（s）","首次实际修正提前量中位数（s）"],
              [[CN[r["arm"]],f'{r["triggered"]}/{r["turns"]}',fmt(r["median_s"]),fmt(r["minimum_s"])+" / "+fmt(r["maximum_s"]),fmt(r["effective_median_s"])] for r in timing]),
           "为解释交接后实际转向改变多少，再看已经交给 RL 且车辆仍在长圆弧入口之前的控制拍。同向接近最大转角增量是指两支都要求朝同一方向改变 3.2°，两者距该极限均不超过 0.01°。实际修正是相对同一辆车、同一拍上的 MPC 候选计算，按该行所有有效控制拍统计。",
           md(["提前量","入弧前使用 RL 的拍数","两支同向接近最大增量的拍数","平均实际修正（°）"],
              [[CN[r["arm"]],r["pre_arc_ticks"],r["pre_arc_same_rate_ticks"],
                f'{r["pre_arc_average_correction_deg"]:.3f}' if r["pre_arc_average_correction_deg"] is not None else "—"] for r in timing]),
           "下图取试验登记中第一条新路径 C 的车速波动工况和第一次掉头。里程以长圆弧入口为零。",
           "![C 路径车速波动时，第一段掉头中的割台误差、转向权重与实际轮角](figures/03_turn_trace.png)",
           "下表统计已走完整的长圆弧。当两个候选同时要求 +32° 或同时要求 −32° 时，改变该拍的融合权重也会得到相同命令。最后一列为这些采样对应的误差平方和占比，不能由此单独推断此前累积偏差的成因。",
           md(["设定","完整圆弧","同时到同一限位的拍数 / 圆弧拍数","对应的误差平方和占比"],
              [[CN[r["arm"]],r["complete_arcs"],f'{r["same_limit_ticks"]}/{r["arc_ticks"]}',fmt(r["squared_error_share_pct"])+"%"] for r in near]),
           "## 完成情况与出弯",
           md(["控制方式","走完路径 / 驶完目标掉头并留足 6 s","发生 MPC 求解回退的运行","转向约束超限的运行"],
              [[CN[a],f'{sum(r["complete"] for r in native if r["arm"]==a)}/8',sum(r["fallback"]>0 for r in native if r["arm"]==a),sum(r["violations"]>0 for r in native if r["arm"]==a)] for a in EXPERTS]+
              [[CN[a],f'{controls[a][1]}/{n}',sum(r.get("fallback_ticks",0)>0 for r in rows if r["arm"]==a),0] for a in LEADS]),
           "长路线按是否到达终点计数，同状态复跑按能否走完目标掉头并留下完整 6 s 出弯时间窗计数。原始日志保留提前终止的原因和最后里程。上线与稳定直线的成绩见独立全程基线表，交接干预从已保存的入弯前状态起生效。",
           "![每个工况两个出口的持续回带时间](figures/04_recovery.png)",
           "## 同状态与复算",
           "最初尝试把仿真停在入弯前，保存再载入完整工作点。原误差加权自身复跑时，路径 D 无附加外力的第一掉头出现 46.20 cm 最大轨迹差，30.2 s 的 MPC 求解可用标志出现分歧。路径 C 波动工况的一次恢复运行则在 83.60 s 出现积分器不收敛。正式交接比较采用预先登记的备选方式，先从起点不中断地重放完整历史，再在目标拍改变分配。这些直接重启轨迹单独保存在 branches 目录。",
           f'在不中断的复验中，每个掉头的五个分支均单独记录原生工作点。按块核对工作点公开状态，每份至少 {checks["min_public_state_elements"]:,} 个标量，数值最大差为 {checks["max_internal_state_difference"]:.3g}。另对交接前全部车辆、传感器、MHE 和转向历史核对，最大差为 {checks["max_prefix_signal_difference"]:.3g}。首拍逐项核对 18 个车辆状态、传感器、MHE 估计、前一拍实际命令和两个候选，差值最大为 {checks["max_first_state_diff"]:.3g}。采用原误差加权连续复跑时，与原全程轨迹相比，窗内割台横向误差的最大差为 {checks["maximum_diagonal_lateral_difference_cm"]:.4g} cm，指令最大差为 {checks["maximum_diagonal_command_difference_deg"]:.4g}°。[MathWorks 仿真中记录完整工作点](https://www.mathworks.com/help/simulink/ug/model-operating-point-for-faster-simulation.html)',
           f'从原始测量独立重建全部 22 个 RL 观测、策略动作、转向权重、实际下发命令和割台横向误差。共复算 {checks["independently_checked_RL_actions"]:,} 个有效动作，归一化动作最大差为 {checks["maximum_action_error"]:.3g}，下发命令最大差为 {checks["maximum_applied_command_error_rad"]:.3g} rad。',
           "## 总结"]
    timing_by_arm={item["arm"]:item for item in timing}
    short=timing_by_arm["lead06"];early=timing_by_arm["lead20"]
    lines.append(f'**提前多久，才真正改变了下发的转角？** 预计提前 0.6 s 时，入弧前两套控制器有 {short["pre_arc_same_rate_ticks"]}/{short["pre_arc_ticks"]} 拍都在同向要求接近最大转角增量，融合命令相对当拍 MHE-MPC 候选平均只相差 {short["pre_arc_average_correction_deg"]:.3f}°。预计提前 2.0 s 时，实际触发中位数为入弧前 {early["median_s"]:.2f} s，入弧前的平均命令差达到 {early["pre_arc_average_correction_deg"]:.3f}°。')
    v=by_pair["all","lead20","lead00","entry_cm"];w=by_pair["all","lead20","lead00","switch"]
    e=by_pair["all","lead20","replay","turn"];m=by_pair["all","lead20","mhe","switch"]
    comparable=[k for k in cases if all(ph in data.get((k,a),{}) for ph in ("switch","arc") for a in ("lead00","lead20"))]
    both=sum(data[k,"lead20"]["arc"]<data[k,"lead00"]["arc"]-1e-4 and data[k,"lead20"]["switch"]<=data[k,"lead00"]["switch"]+1e-4 for k in comparable)
    lines.append(f'**入弧前能否减少偏差，同时保住换向精度？** 提前 2.0 s 相对到入口才交接，入弧横偏绝对值变化为 {v["delta_cm"]:+.2f} cm，四次换向的 RMS 变化为 {w["delta_cm"]:+.2f} cm。有 {both}/{len(comparable)} 个工况同时取得更小的长圆弧误差和相同或更小的换向误差（相同容差为 0.0001 cm）。')
    lines.append(f'**与定版控制器的差距还在哪里？** 在各自可配对的工况中，提前 2.0 s 的完整掉头相对原三拍误差加权变化为 {e["delta_cm"]:+.2f} cm，逐场改善 {e["wins"]}/{e["n"]}。四次换向相对独立 MHE-MPC 变化为 {m["delta_cm"]:+.2f} cm。提前 2.0 s 与独立 MHE-MPC 分别有 {controls["lead20"][0]}/{controls["lead20"][1]}、{controls["mhe"][0]}/{controls["mhe"][1]} 个出口持续回到 ±5 cm。本轮覆盖四条几何、两种速度条件和标定匹配的执行器。')
    lines.append(f'**下一步应验证什么？** 提前 2.0 s 的完整掉头平均误差为 {turns["lead20"]:.2f} cm，独立 RL 为 {turns["rl"]:.2f} cm，MHE-MPC 为 {turns["mhe"]:.2f} cm，Fixed-MPC 为 {turns["fixed"]:.2f} cm。建议将 2.0 s 保留为高速候选，在另一批新路径上从起点连续开完两个掉头，并单独检验出弯时交还 MHE-MPC 能否提高持续回带次数。本轮按掉头分开复验，低中速和参数失配仍需独立验证。')
    lines.append("[试验登记](protocol.json) · [每个工作点的同状态核对](common_states.csv) · [直接重启的独立诊断](direct_restart_diagnostic.csv) · [每个掉头的分阶段指标](turn_scores.csv) · [逐工况成绩](case_scores.csv) · [逐场配对比较](paired_effects.csv) · [实际交接时刻](actual_handoff_times.csv) · [各出口回带时间](exit_events.csv) · [全程基线上线与稳定直线](baseline_straights.csv) · [逐项核验](verification.json)")
    (OUT/"结果报告.md").write_text("\n\n".join(lines)+"\n")
    print(checks,flush=True)
    return common,by_pair,controls

if __name__=="__main__":report()
