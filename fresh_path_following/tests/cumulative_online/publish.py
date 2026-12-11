"""Write a short Chinese results sheet and link every predeclared rollout."""
from cumulative import OUT, FAMILIES, read

NAMES={"fusion":"融合 RL","rl":"独立 RL","mhe":"MHE-MPC"}
ROUTES={"E1_O":"连续双 Ω","E2_R":"90° 右转","T1_L":"左转","T2_O":"双 Ω ①","T3_S":"S 弯","T4_O":"双 Ω ②"}

def fmt(x,digits=2):
    return "—" if x is None else f"{x:.{digits}f}".replace("-","−")

def report():
    result=read(OUT/"scores/summary.json"); audit=read(OUT/"verification.json")
    p=read(OUT/"protocol.json"); rows=result["runs"]; cells=result["cells"]
    idx={(c["family"],c["checkpoint"],c["scene"]):c for c in cells}
    final=[q for q in rows if q["role"]=="evaluation" and q["checkpoint"]==4]
    trainings=[q for q in rows if q["role"]=="train"]
    body=["# 跨趟作业学习能否提高留出路径的跟踪精度？","",
          "**融合 RL 在留出双 Ω 的全程割台 RMS 从 27.71 降到 26.81 cm，五个种子中有四个更准，五个全部到达。右转从 4.81 到 4.84 cm。** 两条路的平均任务回报均略降。独立 RL 末次在双 Ω 仅 2/5 到达。现有结果支持融合在该双 Ω 上的小幅精度收益，尚未显示作业学习在不同路线上的一致提升或收敛。","",
          "五个探索种子从相同的 PPO15 参数出发。独立 RL 和融合 RL 分别连续学习四趟，在第 0、2、4 趟后各取一份当前策略，到同两条留出路线测整趟回报和割台误差。所有检查点均保留。",
          "","![留出路径上的整趟任务回报](figures/留出路径上的整趟任务回报.png)","",
          "## 学习前后，同一辆车开同一条路","",
          "| 留出路线 | 控制器 | 整趟回报，0 → 4 趟 | 全程 RMS，0 → 4 趟（cm） | 末次到达 | 末次持续回带 / 计划出口 |",
          "|---|---|---:|---:|---:|---:|"]
    for route in p["evaluation"]:
        for k in (*FAMILIES,"mhe"):
            base=idx[k,0,route]
            end=idx[k,0 if k=="mhe" else 4,route]
            score=fmt(base["score_mean"]); rms=fmt(base["rms_mean_cm"])
            if k!="mhe":
                score+=" → "+fmt(end["score_mean"]);rms+=" → "+fmt(end["rms_mean_cm"])
            body.append(f"| {ROUTES[route]} | {NAMES[k]} | {score} | {rms} | {end['complete']}/{end['n']} | {end['retained']}/{end['planned_exits']} |")
    body.extend(["","回报越高越好，RMS 越低越好。五个训练种子共享一次确定性的学习前测量。末次对每种 RL 独立测五次，每条路的 MHE-MPC 确定性基准测一次。失效保留在回报、完成率和回带分母中，全程 RMS 只在完成趟上计算。每个出口观察 6 s，进入 ±5 cm 后须至少维持 1 s 且保持至窗末。","",
        "![割台全程横向 RMS](figures/割台全程横向%20RMS.png)","","## 五个种子是否一致","",
        "| 留出路线 | 控制器 | 学习后整趟回报提高 | 学习后全程 RMS 降低 / 可配对种子 | 末次回报均值 ± 标准差 |",
        "|---|---|---:|---:|---:|"])
    for cid in p["evaluation"]:
        for k in FAMILIES:
            b=idx[k,0,cid];e=idx[k,4,cid]
            group=[x for x in final if (x["family"],x["id"])==(k,cid)]
            pair=[x for x in group if x["whole_cm"] is not None and b["rms_mean_cm"] is not None]
            plus=sum(x["episode_score"]>b["score_mean"]+1e-9 for x in group)
            win=sum(x["whole_cm"]<b["rms_mean_cm"]-1e-9 for x in pair)
            body.append(f"| {ROUTES[cid]} | {NAMES[k]} | {plus}/{len(group)} | {win}/{len(pair)} | {fmt(e['score_mean'])} ± {fmt(e['score_sd'])} |")
    diagnosis=OUT/"scores/fusion_response.json"
    if diagnosis.exists():
        d=read(diagnosis)
        direct=d["same_state_command_abs_deg"]
        wheel=d["actual_wheel_difference_rms_deg_by_seed"]
        terms=d["change_in_score_points"]
        body.extend(["","## 双 Ω 上融合回报为什么走平","",
            "![五份融合策略的逐次转向变化及路段实测误差](figures/融合学了四趟有什么变化.png)","",
            f"已有训练记录包含五份融合策略的 {d['updates']} 次输出层更新。四趟学习后的五次留出运行中，RL 共参与 {d['evaluation_active_ticks']} 拍。逐拍固定相同的观测、上拍命令、MHE-MPC 候选转角和融合权重，把初始策略换成学后的策略，下发转角的绝对改变量中位数为 {direct['median']:.4f}°，95% 不超过 {direct['p95']:.3f}°。沿同一参考路径每隔 0.2 m 对齐实际后轮角，五次闭环运行相对学习前的轮角差 RMS 为 {min(wheel):.2f}° 至 {max(wheel):.2f}°。","",
            f"高速奖励给四次换向 65% 权重，给出弯后 6 s 误差 24%。按原测量记录拆分，四次换向使平均回报变化 {fmt(terms['four_switches'],3)} 分，出弯为 {fmt(terms['exits'],3)} 分，完整掉头为 +{fmt(terms['turns'],3)} 分。算上线与直线后，净变化为 {fmt(sum(terms.values()),3)} 分。完整掉头内的长圆弧跟踪有所改善，第一次出弯后的实际误差则增加了 2.07 cm。[逐更新转向复算](scores/fusion_update_response.csv) · [各路段与得分分项](scores/fusion_response.json)"])
    mid=[q for q in rows if (q["family"],q["role"],q["checkpoint"],q["id"])==("rl","evaluation",2,"E1_O")]
    failed=[q for q in mid if not q["complete"]]
    arrived=[q for q in mid if q["complete"]]
    if failed and arrived:
        z=min(failed,key=lambda q:q["seed"])
        raw=[q["raw_return"] for q in arrived]
        body.extend(["","## 一次提前终止揭示的奖励问题","",
            f"第二趟后的独立 RL 在相同的留出双 Ω 上有 {len(arrived)}/{len(mid)} 个种子到达终点。种子 {z['seed']} 在 {z['logical_end_s']:.1f} s 失去参考，原始累计奖励为 {fmt(z['raw_return'])}，完整跑完的种子为 {fmt(min(raw))} 至 {fmt(max(raw))}。提前退出后，后续的跟踪误差没有机会计入累计成本。按预登记失败规则扣分后，该趟评估得分为 {fmt(z['episode_score'])}。训练器本身只接收观测成本的逐拍变化，失去参考没有单独的终止代价。[这趟的逐拍奖励]({z['run']}/learning.csv) · [终止记录]({z['run']}/result.json)",
            "","原在线实现每 4 s 将窗内未来回报累加一次，到窗末即截断。前次 R1 高速双 Ω 的融合记录中，两次中间长圆弧分别持续 11.91 和 10.84 s。弧尾的偏差无法通过这一次回报递推传回弧首动作。短窗、终止代价和输出层更新幅度各自对结果的影响尚未单独试验。[作业内回报代码](../../tests/joint_mismatch_online/OnlineSteering.m) · [两段长弧的原生轨迹](../joint_mismatch_online_20261207/runs/R1_O_gap/fusion_online/)"])
    body+=["","## 这个分数怎么读","",
        "横轴累计 0.2 s 一拍的实际训练交互，只统计采到下一次观测的步数。细线给出单个种子。粗线按相同训练趟数取均值，横坐标为该组的平均实测步数。色带给出种子间一个样本标准差。两个评估场景各自作图，评估步数不进入横轴。",
        "","本车的逐拍奖励为上拍至本拍的分段跟踪成本下降量。走到终点时，整趟奖励之和等于最终成本的负值。提前结束时，评估另扣 1000 倍该车速的原归一化系数，原始奖励和终止原因也同时保存。MHE-MPC 按同一个测量成本评分。训练沿用原来的逐拍奖励和 4 s 窗口。整趟回报和割台全程 RMS 对不同路段给的权重不同。",
        "","两份在线控制器都按本车新观测更新。每趟可更新的 65 个输出层系数逐趟继承，全程以同一初始 PPO15 为参数变化约束的中心。另起一条路线时重新初始化车辆和 MHE。评估副本在固定的物理条件下关闭探索和更新，每次评估完成后继续原来的训练链。",
        "","参考图同样使用环境交互步数和整趟回报，原图对五个种子取标准差并做了平滑。本试验的每条种子曲线展示三个实测检查点。两个固定场景与五个探索种子只检验这批失配和这段训练预算。[原论文图 10](https://arxiv.org/pdf/2210.06041#page=20)",
        "","## 原生记录与学习核对",""]
    steps=[q["steps_before"] for q in final]
    body.extend([f"原生 MATLAB/Simulink 共 {audit['runs']} 趟，含 {len(trainings)} 趟作业内学习和 {audit['eval']} 趟独立评估或 MHE-MPC 基准。十条链合计 {audit['total_training_transitions']:,} 个训练交互，终点检查点处单条链有 {min(steps):,} 至 {max(steps):,} 步。训练完成 {sum(q['complete'] for q in trainings)}/{len(trainings)} 趟。两条留出路的末次评估完成 {sum(q['complete'] for q in final)}/{len(final)} 趟。",
        "",f"训练的 {audit['updates']} 次更新中有 {audit['changes_used_in_chain']} 次属于可继承的原生记录。每次检查点评估从对应原生输出层开始。逐拍重算奖励、策略更新和最终转向，输出层最大系数差为 {audit['max_head_replay_error']:.2e}，下发命令与执行器输入最大差为 {audit['max_actuator_replay_rad']:.2e} rad。另用中心差分核对 {audit['actor_batches_with_gradient_check']} 趟训练的首次更新、每次全部 65 个偏导，最大绝对差为 {audit['max_gradient_error']:.2e}。",
        "","[逐场成绩与逐趟原始链接](逐场成绩.md) · [各检查点汇总](scores/checkpoints.csv) · [逐更新损失与窗内回报](scores/updates.csv) · [各出口恢复时间](scores/exits.csv) · [全部分段误差](scores/phases.csv) · [原生仿真](runs/) · [预登记](protocol.json) · [复核数值](verification.json) · [训练与复现程序](../../tests/cumulative_online/cumulative.py)",
        "","有完整原生记录时，按顺序运行 `evaluate.py`、`figures.py`、`fusion_response.py` 和 `publish.py` 可复核本报告。训练程序的 `run` 子命令用于生成原生记录。"])
    (OUT/"结果报告.md").write_text("\n".join(body)+"\n")
    detail=["# 跨趟学习逐场成绩","","阶段 0 为共享起点。交互步数仅计训练，训练行显示该趟前后累计值。部分路程的误差保存在逐拍日志。故障、回退、约束超限为逐拍计数。","","[总报告](结果报告.md) · [全部字段](scores/runs.csv) · [原生记录](runs/)"]
    for role,label in [("evaluation","留出路线与 MHE-MPC"),("train","在线训练路线")]:
        group=sorted((q for q in rows if q["role"]==role),key=lambda r:(r["checkpoint"],r["id"],r["family"],r["seed"]))
        detail.extend(["","## "+label,"","| 路线 | 控制器 | 种子 | 训练趟数 | 训练交互步数 | 终止 | 回报 | 全程 RMS（cm） | 回带 / 出口 | 故障 / 回退 / 超限 | 原始数据 |",
            "|---|---|---:|---:|---:|---|---:|---:|---:|---:|---|"])
        for q in group:
            clock=str(q["steps_before"])+(f" → {q['steps_after']}" if role=="train" else "")
            incidents=" / ".join(str(q[x]) if q[x] is not None else "—" for x in ("faults","fallback","angle_rate_violations"))
            end="到达" if q["complete"] else q["reason"]
            detail.append(f"| {q['id']} | {NAMES[q['family']]} | {q['seed'] or '共享'} | {q['checkpoint']} | {clock} | {end} | {fmt(q['episode_score'])} | {fmt(q['whole_cm'])} | {q['retained']}/{q['planned_exits']} | {incidents} | [原生结果]({q['run']}/run.mat) · [逐拍]({q['run']}/) |")
    (OUT/"逐场成绩.md").write_text("\n".join(detail)+"\n")

if __name__=="__main__":report()
