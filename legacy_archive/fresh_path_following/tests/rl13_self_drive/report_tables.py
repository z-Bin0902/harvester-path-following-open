"""Write the reproducible tables and experiment details for the research report."""
import csv
from pathlib import Path
import numpy as np
from design import OUT, SEEDS, read

PHASES=("initial","straight","arc","exit")
NAMES={"k0":"标定条件","medium":"中等失配","combined":"三项失配叠加","load":"增加载荷",
       "tire":"轮胎刚度降低","steer":"后轮响应变慢"}


def rows(name):
    with (OUT/name).open() as f:return list(csv.DictReader(f))


def tables():
    lock,qa,export=[read(OUT/f) for f in ("lock.json","assessment.json","export_verification.json")]
    candidate=lock["challenger"]
    history=[r for p in sorted((OUT/"development").glob("u*.json")) for r in read(p)]
    base=history[0]
    paired={(r["sample"],r["level"],r["reference"],r["side"],r["phase"]):r for r in rows("paired_phases.csv")}
    totals={(r["sample"],r["level"],r["arm"]):r for r in rows("completion.csv")}
    own={(r["sample"],r["level"],r["arm"],r["phase"]):r for r in rows("own_phases.csv")}
    detail=rows("phase_scores.csv")
    stop={"development_plateau":"选模集上最佳代价连续三个检查间隔改善小于 1%，且已跑完全部 12 场",
          "update_budget":"达到预定更新轮数上限"}[lock["stop"]]
    lines=["# 十三点 RL 自主闭环训练与参数失配验证","","2026 年 11 月 28 日","",
           "## 策略如何学习","",
           f"从十三点 R06 同一份冻结权重开始，三组随机探索独立训练，每组 {lock['updates']} 轮。每次更新用当前策略在原有十八状态 MATLAB/Simulink 车辆上新跑的 8 场闭环轨迹。三组合计 {qa['training_rollouts']} 场、{qa['training_steps']:,} 个有效动作。新增模仿更新为 0，教师动作和历史轨迹均不进入更新。R06 的历史训练含有模仿学习。",
           "",
           "每 0.2 s，策略读取车辆观测和前方 0.2 至 2.6 s 的十三点曲率，输出后轮转向指令的归一化增量。左右镜像共用权重。策略的两层 64 单元隐藏层和输出层均可更新。每拍增量最多 3.2°，指令限幅 ±32°，实际后轮的物理限幅 ±33°，指令与实际轮角速率限制均为 16°/s。",
           "",
           "用近端策略优化（PPO）更新策略。探索噪声只在训练时加入，截断动作对应的概率用于更新。价值函数从当批其他轨迹的回报拟合。每条轨迹保留原 R06 代价，即圆弧及出弯后 6 秒的横向 RMS，加上稳定直线 RMS 的 0.32 倍和上线 RMS 的 0.018 倍。长度按每拍 0.2 s 计，误差单位为厘米。未完成或违反运行条件的回合代价为 1000。跨场取均值的 60% 加最大值的 40%。移到逐拍的奖励之和已逐回合核对。",
           "",
           "训练时变化后轮转向响应、轮胎侧偏刚度、载荷、弯道半径、车速及起始姿态。车辆参数用于仿真，策略只接收原有的传感器与路径观测。采用同步理想传感器，无侧向外力。留出测试采用两套未参与训练或选模的弯道与车速组合，其中一套半径 5.483 m、车速 1.16 m/s，另一套半径 5.707 m、车速 0.94 m/s。每套设置使用三种偏移与航向组合及其左右镜像。最大初始横向偏移 60 cm，车头最多背离路径 10°。",
           "",
           "## 训练进展与选模","",
           f"每 8 轮在相同 12 条选模路径上关闭探索。原 R06 完成 {base['safe']}/12，综合代价 {base['cost']:.2f}。最佳已训练权重来自第 {SEEDS.index(candidate['seed'])+1} 组（种子 {candidate['seed']}）第 {candidate['update']} 轮，完成 {candidate['safe']}/12，代价 {candidate['cost']:.2f}。停止原因为{stop}。选模先检查标定条件跑完且满足约束，再按综合代价排序。新增测试的成绩在锁定权重后才计算。",
           "","| 更新轮数 | 第一组，代价 / 完成数 | 第二组，代价 / 完成数 | 第三组，代价 / 完成数 |",
           "|---:|---:|---:|---:|"]
    for update in sorted({r["update"] for r in history}):
        rec=[r for r in history if r["update"]==update]
        if not update:rec*=3
        lines.append("| "+str(update)+" | "+" | ".join(f"{r['cost']:.2f} / {r['safe']}" for r in rec)+" |")
    lines.extend(["","![三组训练的代价与完成数](figures/01_独立训练.png)","",
                  "## 新路径上的四阶段成绩","",
                  "按割台控制点真值横向误差计算。上线取起步后的头 6 s，圆弧取整个 90°，出弯取接续的 6 s，稳定直线合并剩余的直线段。每条路径先算 RMS，再对工况等权平均。同一格仅纳入两套策略都跑完该阶段的路径。中途停止的路径保留在完成率中，且可计入已跑完的上线阶段。每一物理条件下的 12 场包括 6 对镜像，三种物理条件共用同一批几何与起点。",
                  "",
                  "| 车辆条件 | 完成数，R06 → 新 / 12 | 上线 / cm | 稳定直线 / cm | 圆弧 / cm | 出弯后 6 s / cm |",
                  "|---|---:|---:|---:|---:|---:|"])
    for level in ("k0","medium","combined"):
        count=" → ".join(totals["fresh",level,a]["completed"] for a in ("r06","trained"))
        values=[]
        for phase in PHASES:
            r=paired["fresh",level,"r06","both",phase]
            values.append(f"{float(r['reference_cm']):.2f} → {float(r['tested_cm']):.2f}（{r['n']}）" if r["n"]!="0" else "无共同完整阶段")
        lines.append("| "+NAMES[level]+" | "+count+" | "+" | ".join(values)+" |")
    lines.extend(["","括号为该格配对数。标定条件为空载，后轮二阶响应参数为 2.671 rad/s、阻尼比 0.503。中等失配为增载 1150 kg、原始轮胎刚度倍率 1.02、后轮响应 1.74 rad/s 和 0.81。三项叠加为增载 2300 kg、刚度倍率 0.94、响应 1.50 rad/s 和 0.90。以标定轮胎刚度倍率 1.10 为比较基准。","",
                  "![在未参与选模的同场路径上比较四个阶段](figures/02_新路径四阶段.png)","",
                  "| 新路径车辆条件 | 原先失败、现在跑完 | 原先跑完、现在失败 | 新策略独立完成的圆弧数 | 新策略全部有效圆弧均值 / cm | 单场最差圆弧 RMS / cm |",
                  "|---|---:|---:|---:|---:|---:|"])
    for level in ("k0","medium","combined"):
        p=paired["fresh",level,"r06","both","arc"];q=own["fresh",level,"trained","arc"]
        lines.append(f"| {NAMES[level]} | {p['recovered']} | {p['newly_failed']} | {q['n']} | {float(q['mean_cm']):.2f} | {float(q['max_cm']):.2f} |")
    lines.extend(["","同一批新路径按转弯方向拆开如下，单位为 cm，格中顺序为原 R06 → 自主训练 RL，括号为共同完整的路径数。","",
                  "| 车辆条件 | 左弯圆弧 | 右弯圆弧 | 左弯出弯后 6 s | 右弯出弯后 6 s |","|---|---:|---:|---:|---:|"])
    for level in ("k0","medium","combined"):
        values=[]
        for phase in ("arc","exit"):
            for side in ("L","R"):
                r=paired["fresh",level,"r06",side,phase]
                values.append(f"{float(r['reference_cm']):.2f} → {float(r['tested_cm']):.2f}（{r['n']}）" if int(r["n"]) else "—")
        lines.append("| "+NAMES[level]+" | "+" | ".join(values)+" |")
    lines.extend(["","## 原有 24 条左右弯的同场复测","",
                  "每种车辆条件均用新策略重新跑 24 场，与上次审计过的同场原始记录配对。右弯比较 Fixed-MPC，左弯比较原三点 M-s04。更准场数只按双方都跑完整个圆弧的工况统计。","",
                  "| 车辆条件 | 跑完全程，新 / R06 / Fixed / MHE | 新策略右弯更准数，分母为可比场 | 右弯圆弧均值，Fixed → 新 / cm | 新策略左弯保住 M-s04 精度数 | 左弯圆弧均值，M-s04 → 新 / cm |",
                  "|---|---|---:|---:|---:|---:|"])
    for level in ("k0","tire","load","steer","combined"):
        counts=" / ".join(totals["regression",level,a]["completed"] for a in ("trained","r06","fixed","mhe"))
        right=paired["regression",level,"fixed","R","arc"]
        left=paired["regression",level,"m_s04","L","arc"]
        both=[right,left]
        desc=[f"{float(r['reference_cm']):.2f} → {float(r['tested_cm']):.2f}" if int(r["n"]) else "—" for r in both]
        lines.append(f"| {NAMES[level]} | {counts} | {right['lower']}/{right['n']} | {desc[0]} | {int(left['n'])-int(left['higher'])}/{left['n']} | {desc[1]} |")
    m=paired["regression","steer","mhe","both","arc"]
    h=paired["regression","combined","mhe","both","arc"]
    lines.extend(["",f"MHE-MPC 与新 RL 在后轮响应变慢的两组工况各跑完了 24 场。仅后轮响应变慢时，MHE-MPC 与新 RL 的圆弧均值分别为 {float(m['reference_cm']):.2f} 和 {float(m['tested_cm']):.2f} cm，新 RL 在 {m['lower']}/{m['n']} 场更准。三项失配叠加时均值分别为 {float(h['reference_cm']):.2f} 和 {float(h['tested_cm']):.2f} cm，新 RL 在 {h['lower']}/{h['n']} 场更准。","",
                  "![原有基准的完成率和右弯精度](figures/04_原基准与MPC.png)","",
                  "### 原先提前停止的右弯","",
                  "以下案例在训练前已用于核对 R06 回放。半径 5.4 m，车速 1.15 m/s，起始横偏 −60 cm，航向 −10°，空载，仅改变后轮转向响应。轮角面板的灰色底纹表示各自实际到达的圆弧区间。横向误差为带符号的割台误差。","",
                  "| 策略 | 终止原因 | 停止时间 / s | 最大绝对横偏 / cm | 前 6 s 命令与实际轮角差 RMS / ° |",
                  "|---|---|---:|---:|---:|"])
    corrections={}
    for arm,label in (("r06","原 R06"),("trained","自主训练 RL")):
        r=next(r for r in detail if r["sample"]=="regression" and r["level"]=="steer" and
               r["case_id"]=="R540_V115_large_away_R" and r["arm"]==arm)
        tr=np.genfromtxt(Path(r["source"])/"series.csv",delimiter=",",names=True)
        stop_s=tr["t_s"][-1]
        window=(tr["t_s"]>=10)&(tr["t_s"]<=16+1e-8)
        corrections[arm]=(float(np.rad2deg(tr["delta_cmd_rad"][window].min())),float(100*tr["ey_truth_m"][window].min()))
        term={"REFERENCE_INVALID":"参考投影失效","PATH_END_REACHED":"到达终点"}.get(r["termination"],r["termination"])
        lines.append(f"| {label} | {term} | {float(stop_s):.1f} | {float(r['peak_to_stop_cm']):.2f} | {float(r['initial_cmd_wheel_gap_rms_deg']):.2f} |")
    before,after=corrections["r06"],corrections["trained"]
    lines.extend(["",f"两次使用相同的后轮响应参数。在起步后 10–16 s 的第二次反向纠偏中，原 R06 的指令达到 {before[0]:.2f}°，新策略为 {after[0]:.2f}°。这个时间窗内横偏的最小值分别为 {before[1]:.2f} 和 {after[1]:.2f} cm。前 6 s 的命令与实际轮角仍有偏差，随后两次试验的打舵幅度明显不同。","",
                  "![同一路径的割台轨迹误差、指令和实际后轮角](figures/03_后轮响应变慢右弯.png)","",
                  "## 数据核对与使用范围","",
                  f"审计了 {qa['native_tests']} 条新测原生轨迹，含 72 条新路径上的双策略对照，以及 120 条原基准上的新策略复测。另读取 600 条上次归档记录。按 18 状态车辆真值重新构造割台横偏，与原生评分的最大差值为 {qa['max_header_rebuild_m']:.2g} m。对 {qa['valid_actions']:,} 个有效控制动作从传感器、预瞄和冻结权重独立重算，指令最大差值为 {qa['max_actor_replay_deg']:.2g}°。载荷、轮胎刚度、后轮物理响应和每项角度与速率约束均按原生记录复核。",
                  "",
                  f"另启 MATLAB 载入新策略文件，逐拍比对新策略在全部 36 条新路径的 {export['actions']:,} 个有效动作，最大归一化动作差为 {export['max_normalized_action_error']:.2g}，左右镜像动作对称残差为 {export['max_mirror_action_error']:.2g}。冻结策略保留 R06 原配置。",
                  "",
                  "这些结果覆盖本次仿真的 90° 转弯与列出的参数范围。后轮响应变化是工程压力工况。田间实车、传感器误差、持续外力和其他田头几何需要单独的验证数据。","",
                  "[冻结策略](candidate.mat) · [选定网络权重]("+str(Path(candidate['network']).relative_to(OUT))+") · [四图 PDF](figures/自主闭环训练与失配验证.pdf) · [逐场分阶段数据](phase_scores.csv) · [所有配对](paired_phases.csv) · [完成率](completion.csv) · [含恢复场景的完整阶段](own_phases.csv) · [训练与测试定义](protocol.json)"])
    count={arm:sum(int(totals["fresh",level,arm]["completed"]) for level in ("k0","medium","combined"))
           for arm in ("r06","trained")}
    nominal=paired["fresh","k0","r06","both","arc"]
    severe=paired["fresh","combined","r06","both","arc"]
    slow=paired["regression","steer","r06","both","arc"]
    lines.extend(["","## 总结","",
                  f"新增模仿更新 0 次。三组策略凭自身轨迹完成了 {qa['training_rollouts']} 次闭环试跑。冻结后，在 36 个未参加选模的条件组合上，原 R06 完成 {count['r06']} 场，自主训练策略完成 {count['trained']} 场。",
                  "",
                  f"在新路径的标定车辆上，圆弧 RMS 从 {float(nominal['reference_cm']):.2f} 变为 {float(nominal['tested_cm']):.2f} cm（{nominal['n']} 个共同完整圆弧）。三项失配叠加时从 {float(severe['reference_cm']):.2f} 变为 {float(severe['tested_cm']):.2f} cm（{severe['n']} 个）。",
                  "",
                  f"在原有 24 场基准中，仅放慢实际后轮响应时，共同完整圆弧的 RMS 从 {float(slow['reference_cm']):.2f} 变为 {float(slow['tested_cm']):.2f} cm（{slow['n']} 个），原先失败后恢复 {slow['recovered']} 场，新增失败 {slow['newly_failed']} 场。"])
    return "\n".join(lines)+"\n"


if __name__=="__main__":
    (OUT/"REPORT.md").write_text(tables(),encoding="utf-8")
