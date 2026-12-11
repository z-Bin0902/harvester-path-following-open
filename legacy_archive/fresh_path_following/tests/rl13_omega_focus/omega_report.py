"""Write the measured double-Omega results, foregrounding Fixed-MPC and MHE-MPC."""
from collections import Counter
from pathlib import Path
from statistics import median
from omega_plan import OUT, SPEEDS, read
from omega_score import table

LEVEL={"k0":"项目标定车辆","aligned":"后轮参数与 MPC 初值匹配","medium":"中等参数失配","severe":"三项参数失配叠加"}
PHASE={"initial":"上线，起步后头 6 s","straight":"稳定直线","omega1":"第一次 Ω 掉头","omega2":"第二次 Ω 掉头",
       "turns":"两次 Ω 掉头合计","switch":"四个曲率换向段","other_turn":"其余掉头段","exit1":"第一次出弯后 6 s","exit2":"第二次出弯后 6 s","exit":"两次出弯后各 6 s"}
ORDER=("fixed","mhe","trained")


def val(r,key):
    return f"{float(r[key]):.2f}" if r.get(key) not in (None,"") else "—"


def report():
    bases=table(OUT/"three_controllers.csv");paired=table(OUT/"paired.csv");totals=table(OUT/"completion.csv")
    keyed={(q["sample"],q["level"],q["speed"],q["phase"]):q for q in bases}
    end={(q["sample"],q["level"],q["speed"],q["arm"]):q for q in totals}
    lock=read(OUT/"lock.json");qa=read(OUT/"audit.json");check=read(OUT/"verification/result.json");done=read(OUT/"done.json")
    p=read(OUT/"effective_protocol.json");best=lock["challenger"];base=lock["checkpoints"][0]
    selections={"initial":"训练前权重","search":"成对策略搜索","ppo":"全网络 PPO"}
    def label(name):
        if name=="initial":return selections[name]
        return selections[name[:-2]]+"第 "+str(int(name[-2:]))+" 轮"
    def count(row):return f"{row['complete']}/{row['total']}"
    def numbers(r):return " | ".join(val(r,a+"_cm") for a in ORDER)
    def rates(r):return " | ".join(f"{r['wins_vs_'+a]}/{r['n']}" for a in ("fixed","mhe"))
    k=keyed["blind","k0","all","turns"];a=keyed["blind","aligned","all","turns"]
    canonical=keyed["canonical","k0","2.0","turns"];fast=keyed["blind","k0","2.0","turns"]
    lines=["# 双 Ω 自主训练与三控制器跟踪对照","","2026 年 11 月 28 日","",
           "## 总结","",
           f"在 12 个未参与选模的标定车辆双 Ω 工况中，Fixed-MPC、MHE-MPC、自主训练 RL 的两次掉头横向 RMS 依次为 {val(k,'fixed_cm')}、{val(k,'mhe_cm')}、{val(k,'trained_cm')} cm，三方共有 {k['n']} 场可比。RL 比 Fixed-MPC 更准 {k['wins_vs_fixed']} 场，比 MHE-MPC 更准 {k['wins_vs_mhe']} 场，同时领先两者 {k['wins_vs_both']} 场。",
           "",
           f"在原工程 2.0 m/s 标准双 Ω 上，三者依次为 {val(canonical,'fixed_cm')}、{val(canonical,'mhe_cm')}、{val(canonical,'trained_cm')} cm。相同速度的留出工况中，三者依次为 {val(fast,'fixed_cm')}、{val(fast,'mhe_cm')}、{val(fast,'trained_cm')} cm，共同样本 {fast['n']}/{fast['total']}。",
           "",
           f"后轮频率与阻尼也调到与两套 MPC 的共同名义初值一致时，Fixed-MPC、MHE-MPC、RL 分别为 {val(a,'fixed_cm')}、{val(a,'mhe_cm')}、{val(a,'trained_cm')} cm，共同样本 {a['n']}/{a['total']}。",
           "",
           "## 什么是本次的双 Ω 与适配","",
           "参考路径来自项目的 compound_omega。三条平行作业行由两次方向相反的 180° 掉头相连。每个 Ω 内又有两段曲率从一侧连续变到另一侧，因此全程共有四段可单独考察的换向。标准路径每行长 60 m、行距 3 m、最小半径 5.8 m、单侧曲率过渡长 3 m。",
           "",
           "| 车辆条件 | 增加载荷 / kg | 轮胎侧偏刚度倍率 | 后轮自然频率 / (rad/s) | 后轮阻尼比 |",
           "|---|---:|---:|---:|---:|"]
    for lev,(payload,tire,wn,zeta) in p["levels"].items():
        lines.append(f"| {LEVEL[lev]} | {payload} | {tire:.2f} | {wn:.3f} | {zeta:.3f} |")
    lines.extend(["","两组空载适配工况的物理车重、横摆惯量、前后轴至质心距离、前后轴名义轮胎侧偏刚度都与 MPC 的初始模型逐项核对一致。项目标定车辆 K0 使用实测标定的后轮响应。单列的转向参数匹配工况还将物理后轮频率与阻尼设为两套 MPC 的共同名义初值。十八状态车辆与 MPC 预测模型的结构仍有差别。MHE-MPC 每场从相同初值开始在线估计。全组使用相同的同步理想传感器，无外加侧向力。",
                  "",
                  "采用工程冻结的 Fixed-MPC 与 MHE-MPC。0.8、1.0、1.25 m/s 使用各自低中速设置，2.0 m/s 使用各自高速设置。在每个三方比较中，路径、速度、载荷、轮胎刚度、后轮参数及初始车辆状态完全配对。",
                  "",
                  "## 标定条件下的跟踪表现","",
                  "下表为三套控制器都跑完相应阶段的真实割台横向 RMS。每场先计算 RMS，再按场等权平均，单位为 cm。分母为该阶段的共同样本数。","",
                  "| 阶段 | 完整可比 | Fixed-MPC | MHE-MPC | 双 Ω 训练 RL | RL 优于 Fixed | RL 优于 MHE |",
                  "|---|---:|---:|---:|---:|---:|---:|"])
    for ph,zh in PHASE.items():
        r=keyed["blind","k0","all",ph];lines.append(f"| {zh} | {r['n']}/{r['total']} | {numbers(r)} | {rates(r)} |")
    lines.extend(["","稳定直线合并上线 6 s、两次掉头和两次出弯后各 6 s 之外的直线段。两次掉头按各自完整几何起止点评分，范围包含内部曲率过零点。四个换向段是两个掉头的子集。各控制器中途停止的场次保留在完成数中，可计入已经走完整的阶段。","",
                  "### 按车速比较两次掉头","",
                  "| 数据 | 车速 / (m/s) | 可比场数 | Fixed-MPC / cm | MHE-MPC / cm | 双 Ω 训练 RL / cm | RL 优于 Fixed | RL 优于 MHE |",
                  "|---|---:|---:|---:|---:|---:|---:|---:|"])
    for sample,tag in (("canonical","原工程标准路径"),("blind","留出双 Ω")):
        for v in SPEEDS:
            r=keyed[sample,"k0",str(v),"turns"];lines.append(f"| {tag} | {v:g} | {r['n']}/{r['total']} | {numbers(r)} | {rates(r)} |")
    lines.extend(["","每个留出速度含三套不同几何与起始姿态，另跑一条标准路径。留出路径每行长 44、52 或 58 m，行距 2.85–3.43 m，最小半径 5.369–5.783 m。最大初始横偏 60 cm、航向误差 10°。同一组工况在各车辆条件下重复，便于核对参数变化的影响。","",
                  "![标定车辆在不同车速下与两套 MPC 的分阶段对比](figures/02_标定车辆分阶段对比.png)","",
                  "### 标准路径 2.0 m/s 的实际轨迹","",
                  "| 阶段 | Fixed-MPC / cm | MHE-MPC / cm | 双 Ω 训练 RL / cm |",
                  "|---|---:|---:|---:|"])
    for ph in ("initial","straight","omega1","omega2","switch","other_turn","exit"):
        r=keyed["canonical","k0","2.0",ph];lines.append(f"| {PHASE[ph]} | {numbers(r)} |")
    for j in range(1,5):
        r=keyed["canonical","k0","2.0",f"switch{j}"];lines.append(f"| 第 {j} 个曲率换向段 | {numbers(r)} |")
    peaks="、".join(val(canonical,arm+"_worst_peak_cm") for arm in ORDER)
    band="、".join(val(canonical,arm+"_within5_pct")+"%" for arm in ORDER)
    lines.extend(["",f"标准高速路径两次掉头范围内的最大绝对横偏，按 Fixed-MPC、MHE-MPC、训练后 RL 的顺序分别为 {peaks} cm。横偏保持在 ±5 cm 内的采样比例分别为 {band}。"])
    detailed=table(OUT/"phase_scores.csv")
    high_rows={r["arm"]:r for r in detailed if r["level"]=="k0" and r["case_id"]=="C1_16"}
    prior,now=high_rows["before"],high_rows["trained"]
    rates_used="、".join(val(high_rows[arm],"switch_at_command_rate_limit_pct")+"%" for arm in ORDER)
    rate_means="、".join(val(high_rows[arm],"switch_mean_abs_command_rate_deg_s") for arm in ORDER)
    lines.extend(["",f"专项训练前后，标准高速双 Ω 的四个换向段从 {val(prior,'switch_cm')} 变为 {val(now,'switch_cm')} cm，其余掉头段从 {val(prior,'other_turn_cm')} 变为 {val(now,'other_turn_cm')} cm。Fixed-MPC、MHE-MPC、新 RL 在换向段的平均指令角速率绝对值为 {rate_means} °/s，用到 16°/s 指令速率上限的控制拍比例依次为 {rates_used}。"])
    switch_share=100*float(now["switch_ticks"])/float(now["turns_ticks"])
    switch_energy=100*float(now["switch_ticks"])*float(now["switch_cm"])**2/(float(now["turns_ticks"])*float(now["turns_cm"])**2)
    lines.extend(["",f"训练后 RL 的四个曲率换向段占掉头采样的 {switch_share:.1f}%，贡献掉头横向误差平方和的 {switch_energy:.1f}%。原奖励将它们与其余弯道采样合并计分。"])
    lines.extend(["","![标准高速双 Ω 的三控制器割台轨迹与两次掉头的横向误差](figures/01_标准高速双Omega轨迹.png)","",
                  "两幅误差子图按割台在参考路径上的位置对齐。灰色条带是曲率换向段。下一图给出同一标准路径第一次掉头时的转向命令和实际后轮角。","",
                  "![三控制器在高速双 Ω 上打舵及后轮响应](figures/04_高速掉头的转向命令与实际轮角.png)","",
                  "## 匹配与失配的同场结果","",
                  "| 条件 | 到终点，Fixed / MHE / RL | 可比双 Ω | Fixed-MPC / cm | MHE-MPC / cm | RL / cm | RL 优于 Fixed | RL 优于 MHE |",
                  "|---|---|---:|---:|---:|---:|---:|---:|"])
    for l in LEVEL:
        r=keyed["blind",l,"all","turns"];finished="、".join(count(end["blind",l,"all",arm]) for arm in ORDER)
        lines.append(f"| {LEVEL[l]} | {finished} | {r['n']}/{r['total']} | {numbers(r)} | {rates(r)} |")
    lines.extend(["","### 后轮参数与两种 MPC 匹配时，各阶段的精度","",
                  "| 阶段 | 完整可比 | Fixed-MPC / cm | MHE-MPC / cm | 双 Ω 训练 RL / cm | RL 优于 Fixed | RL 优于 MHE |",
                  "|---|---:|---:|---:|---:|---:|---:|"])
    for ph in ("initial","straight","omega1","omega2","turns","switch","exit"):
        r=keyed["blind","aligned","all",ph]
        lines.append(f"| {PHASE[ph]} | {r['n']}/{r['total']} | {numbers(r)} | {rates(r)} |")
    lines.extend(["","| 车速 / (m/s) | 两次掉头均可比 | Fixed-MPC / cm | MHE-MPC / cm | 双 Ω 训练 RL / cm |",
                  "|---:|---:|---:|---:|---:|"])
    for v in SPEEDS:
        r=keyed["blind","aligned",str(v),"turns"]
        lines.append(f"| {v:g} | {r['n']}/{r['total']} | {numbers(r)} |")
    lines.extend(["","下图的每对符号来自同一条路径。空心符号为 RL 减 Fixed-MPC，实心符号为 RL 减 MHE-MPC。高于零表示两次掉头合计时 RL 的割台误差较大。","",
                  "![在两种匹配定义下逐条比较 RL 与两种 MPC](figures/07_适配双Omega逐场相对两种MPC.png)"])
    for lev in ("k0","aligned"):
        r=keyed["blind",lev,"all","turns"]
        if r["clean_n"]!=r["n"]:
            lines.extend(["",f"{LEVEL[lev]}有 {r['clean_n']}/{r['total']} 场同时满足三方到达终点、参考有效、无故障、无回退和无转向越限。在这些场次上，Fixed-MPC、MHE-MPC 与双 Ω 训练 RL 分别为 {val(r,'clean_fixed_cm')}、{val(r,'clean_mhe_cm')}、{val(r,'clean_trained_cm')} cm。"])
    per_scene={(r["level"],r["case_id"],r["arm"]):r for r in detailed if r["sample"]=="blind"}
    wins=[]
    for lev in ("k0","aligned"):
        for scene in (q for q in p["test"] if q["level"]==lev):
            g=[per_scene[lev,scene["case_id"],arm] for arm in ORDER]
            if all(r["turns_cm"] for r in g) and all(float(g[2]["turns_cm"])<float(r["turns_cm"]) for r in g[:2]):
                wins.append((lev,scene,g))
    if wins:
        lines.extend(["","### 适配工况中 RL 同时优于两套 MPC 的具体场次","",
                      "| 车辆 | 最小半径 / m | 车速 / (m/s) | Fixed-MPC / cm | MHE-MPC / cm | RL / cm | Fixed / MHE / RL 回退拍数 |",
                      "|---|---:|---:|---:|---:|---:|---|"])
        for lev,c,g in wins:
            fall=" / ".join(r["fallback_count"] or "—" for r in g)
            lines.append(f"| {LEVEL[lev]} | {c['R_m']:g} | {c['speed_mps']:g} | "+" | ".join(val(r,"turns_cm") for r in g)+f" | {fall} |")
    else:
        lines.extend(["","在两组适配工况中，没有一次双 Ω 同时胜过两套 MPC。"])
    lines.extend(["","### 同场掉头误差的中位数","","每条留出路径在每个车速各占一个样本，三方都完成两次掉头后才纳入这一比较。","",
                  "| 适配车辆 | 同场比较数 | Fixed-MPC / cm | MHE-MPC / cm | RL / cm |","|---|---:|---:|---:|---:|"])
    for lev in ("k0","aligned"):
        scene_ids=[c["case_id"] for c in p["test"] if c["level"]==lev]
        groups=[[per_scene[lev,i,a] for a in ORDER] for i in scene_ids]
        groups=[g for g in groups if all(r["turns_cm"] for r in g)]
        vals=[f"{median(float(g[j]['turns_cm']) for g in groups):.2f}" for j in range(len(ORDER))] if groups else ["—"]*3
        lines.append(f"| {LEVEL[lev]} | {len(groups)}/12 | "+" | ".join(vals)+" |")
    merged=table(OUT/"individual.csv")
    if any(keyed["blind",l,"all","turns"]["n"]!=keyed["blind",l,"all","turns"]["total"] for l in LEVEL):
        lines.extend(["","各控制器独立跑完的双 Ω 成绩列于下表，括号为场数。上表采用三方共同完整样本，而下表保留其余已完成的场景。","",
                      "| 条件 | Fixed-MPC / cm | MHE-MPC / cm | RL / cm |","|---|---:|---:|---:|"])
        for l in LEVEL:
            vals=[]
            for arm in ORDER:
                q=next(r for r in merged if (r["sample"],r["level"],r["speed"],r["phase"],r["arm"])==("blind",l,"all","turns",arm))
                vals.append(f"{val(q,'mean_cm')}（{q['n']}）")
            lines.append("| "+LEVEL[l]+" | "+" | ".join(vals)+" |")
    lines.extend(["","![四种车辆条件的两次掉头误差与完成数](figures/03_匹配与失配.png)","",
                  "下图为单独的转向参数匹配实测。选取留出路径 H3V4，车速 2.0 m/s，三套控制器面对相同参考、物理后轮、轮胎与载荷。","",
                  "![后轮频率与阻尼匹配时高速双 Ω 的三控制器跟踪曲线](figures/06_转向参数匹配双Omega轨迹.png)","",
                  "## RL 怎样在双 Ω 上训练","",
                  "从上轮自主训练版的冻结网络起步，所有训练回合都使用完整的双 Ω。策略每 0.2 s 自己输出后轮转向增量，接收原有观测和未来 2.6 s 的十三点曲率。新增模仿训练为 0，训练轨迹和转向指令均来自 RL 自己。",
                  "",
                  f"第一阶段用成对的正负扰动搜索反馈和预瞄增益，将其折回网络权重。第二阶段从开发验证最优权重出发，以近端策略优化（PPO）更新整张网络。实际派发 {lock['search_episodes']} 个策略搜索回合与 {lock['ppo_episodes']} 个 PPO 回合，合计 {lock['search_episodes']+lock['ppo_episodes']} 个。186 个采用项目标定车辆，31 个使用后轮参数匹配车辆，18 个中等失配，13 个三项失配。控制周期、动作上下限、左右镜像结构与原奖励保持一致。每拍指令最多变化 3.2°，指令限幅 ±32°、实际轮角限幅 ±33°，角速率上限 16°/s。",
                  "",
                  "原奖励在两个 Ω 中所有有曲率的采样点及最后一次出弯后 6 s 计算弯段代价，加上其余直线 RMS 的 0.32 倍与起步 RMS 的 0.018 倍，未完成或违反运行条件的回合代价为 1000。最终报告另外将两个完整 Ω、四次换向、两次出弯独立评分。",
                  "",
                  f"其中 217/248 个回合（87.5%）采用两组空载适配条件。训练共覆盖 {qa['distinct_training_geometries']} 组不同的双 Ω 几何，训练与开发、测试在几何参数和场景随机种子上均无重合。留出场景为 3 组新几何、每组 4 档车速。","",
                  f"以四个项目标定开发工况的完成数优先，再按其均值 60% 加最差值 40% 的代价选模。另两个开发工况用于次级判断。最优训练权重来自{label(best['name'])}，标定开发代价由 {base['cost']:.2f} 变为 {best['cost']:.2f}。用于测试的权重在留出场景运行前锁定。","",
                  "| 开发检查点 | 满足运行条件的标定场数 / 4 | 标定代价 | 其他标定外场数 / 2 |",
                  "|---|---:|---:|---:|"])
    for q in lock["checkpoints"]:
        lines.append(f"| {label(q['name'])} | {q['nominal_safe']} | {q['cost']:.2f} | {q['other_safe']} |")
    if lock["selected"]["sha256"]!=best["sha256"]:
        lines.extend(["","按登记的开发集规则，训练前权重排名第一。本报告额外对比了开发集成绩最好的已训练权重，并明确保留两者的冻结记录。"])
    lines.extend(["","| 适配车辆 | 车速 / (m/s) | 两次掉头可配对 | 专项训练前 RL / cm | 专项训练后 RL / cm | 新策略更准的场数 |",
                  "|---|---|---:|---:|---:|---:|"])
    for lev in ("k0","aligned"):
        for speed,vlabel in (("all","四档合计"),("2.0","2.0")):
            q=next(q for q in paired if (q["sample"],q["level"],q["speed"],q["phase"],q["ref"])==("blind",lev,speed,"turns","before"))
            lines.append(f"| {LEVEL[lev]} | {vlabel} | {q['n']}/{q['total']} | {val(q,'ref_cm')} | {val(q,'rl_cm')} | {q['wins']}/{q['n']} |")
    rollout_scenes=[(c,5) for batch in p["search"] for c in batch]+[(c,1) for batch in p["ppo"] for c in batch]
    high_counts=[sum(n for c,n in rollout_scenes if c["level"]==level and c["speed_mps"]==2) for level in ("k0","aligned")]
    lines.extend(["","训练前与训练后的差值包含策略搜索和 PPO 两个阶段的共同作用。",
                  "",f"标定车辆 186 个训练回合中有 {high_counts[0]} 个在 2.0 m/s，后轮参数匹配的 31 个回合中有 {high_counts[1]} 个在 2.0 m/s。各回合的速度与车辆条件并非等比例组合，最终用三个未参与训练的几何在四个固定速度上等权比较。"])
    sf=[read(f) for f in OUT.glob("search/*/*/*/result.json")]
    pf=[read(f) for f in OUT.glob("ppo/*/*/result.json")]
    updates=[read(f) for f in OUT.glob("ppo/*/update.json")]
    assert len(sf)==lock["search_episodes"] and len(pf)==lock["ppo_episodes"]
    nums=[q for q in sf+pf if q.get("native_trajectory") is False]
    devnums=sum(read(f).get("native_trajectory") is False for f in OUT.glob("development/*/*/result.json"))
    lines.extend(["","![仅在开发场景上记录的自主训练曲线](figures/05_自主训练进展.png)","",
                  "## 完成状态与数据核对","",
                  f"正式比较共记录 {done['native_test_records']} 个控制器与场景组合，覆盖 {done['fresh_conditions']} 个新条件和 {done['canonical_conditions']} 个原工程标准条件，每个组合运行两种 MPC、训练前 RL 及锁定的新 RL。训练与选模使用独立数据。",
                  "",
                  "| 控制器 | 到达终点 / 52 | 到达且参考有效、无故障、回退和越限 / 52 | 故障拍数 | 回退拍数 | 指令角度 / 角速率越限拍数 | 实际后轮角度 / 角速率越限采样数 | 无完整日志的数值中止 |",
                  "|---|---:|---:|---:|---:|---|---|---:|"])
    for arm,zh in (("fixed","Fixed-MPC"),("mhe","MHE-MPC"),("trained","双 Ω 训练 RL"),("before","训练前 RL")):
        x=[r for r in totals if r["arm"]==arm and r["speed"]=="all"]
        def total(h):return sum(int(q[h]) for q in x)
        lines.append(f"| {zh} | {total('complete')} | {total('safe')} | {total('fault_count')} | {total('fallback_count')} | "
                     f"{total('command_angle_violations')} / {total('command_rate_violations')} | {total('wheel_angle_violations')} / {total('wheel_rate_violations')} | {total('unknown_diagnostics')} |")
    stops=Counter((q["phase"],q["termination"]) for q in sf+pf if not q["complete"])
    replay=qa["canonical_replay"]
    exact=sum(r["same_grid"] and r["max_ey_difference_m"]==0 and r["max_cmd_difference_rad"]==0 for r in replay)
    lines.extend(["",f"自主训练中有 {len(nums)} 场 Simulink 非线性积分不收敛，开发验证中有 {devnums} 场，最终对照中有 {qa['numerical_stops_without_trajectory']} 场。记录这些中止并保留代价 1000。没有可用逐拍日志的 PPO 批次整批跳过更新，实际执行 {sum(not q['skipped'] for q in updates)}/{len(updates)} 次 PPO 更新。控制器未到达终点与求解器数值停止分别登记。训练中各类中止次数为 "+("、".join(f"{a} / {b} {n} 场" for (a,b),n in sorted(stops.items())) if stops else "0 场")+"。",
                  "",
                  f"首次权重更新前，原生路径生成器拒绝了一组训练几何。按行距可达性检查全部几何，对 {len(p['geometry_revision']['changes'])} 个训练工况按 0.05 m 步长缩短过渡段，全部验证与测试几何沿用原登记。初次拒绝记录、原协议及修订后的全量工况均已保存。",
                  "",
                  f"在有原生记录的配对中逐项核对路径和 18 状态初值。独立重构割台横偏最大差 {qa['max_header_rebuild_m']:.2g} m。从传感器和已知参考路径的预瞄曲率重建输入，并重算 {qa['verified_policy_actions']:,} 个有效 RL 转向动作，最大差 {qa['max_actor_replay_deg']:.2g}°。另从交付的策略文件重载并校验 {check['actions']:,} 个动作，最大归一化动作差 {check['max_action_error']:.2g}。原工程四个速度的两套 MPC 共有 {exact}/{len(replay)} 条记录，在相同采样时刻的割台横偏和转向命令均与归档逐拍一致。",
                  "",
                  "三套控制器统一按原工程的每拍实际时间间隔计算指令角速率，数值容差为 10⁻⁹ rad/s。后轮参数匹配的 H1V4、Fixed-MPC 保留了原始记录和原生统计，复算时修正了测试脚本将该容差用到每拍角度上的单位差异。","",
                  "这些结果来自工程十八状态车辆的仿真，覆盖所列速度、参数、几何与起点。实车数据需单独验证。","",
                  "[完整图集](figures/双Omega三控制器对照.pdf) · [冻结策略](candidate.mat) · [三控制器分阶段成绩](three_controllers.csv) · [逐场成绩](phase_scores.csv) · [完成状态](completion.csv) · [逐对差值](paired.csv) · [原基准回放](canonical_mpc_replay.csv) · [实际训练和测试工况](effective_protocol.json)"])
    return "\n".join(lines)+"\n"


if __name__=="__main__":
    (OUT/"REPORT.md").write_text(report(),encoding="utf-8")
