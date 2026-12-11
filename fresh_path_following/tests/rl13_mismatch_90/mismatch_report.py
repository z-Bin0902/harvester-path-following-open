"""Build a Chinese study report and machine-readable, all-case diagnostics."""
from collections import Counter
from statistics import mean, median

from mismatch_launch import LEVELS, OUT, read
from mismatch_score import PHASES, tables, write_table

ARMS=("r06","bc13","m_s04","fixed","mhe")
NAME=dict(r06="十三点强化优化 R06",bc13="十三点纯模仿 BC13",m_s04="原 M-s04",fixed="Fixed-MPC",mhe="MHE-MPC")
LEVEL=dict(k0="名义",tire="软胎",load="满载",steer="慢转向",combined="三项叠加")
SPLIT=dict(initial="上线",straight="稳定直线",arc="圆弧",exit="出弯后 6 s")
START=dict(small_toward="30 cm 朝向",large_toward="60 cm 朝向",large_away="60 cm 背离")


def md_table(header, rows):
    def line(values):
        return "| "+" | ".join(map(str,values))+" |"
    return "\n".join([line(header),line(["---"]*len(header)),*(line(r) for r in rows)])


def get_stats():
    return (tables(OUT/"phase_scores.csv"),read(OUT/"summary.json"),
            {(r["level"],r["arm"],r["phase"]):r for r in tables(OUT/"within_controller_changes.csv")},
            {(r["level"],r["side"],r["reference"],r["phase"],r["clean"]):r for r in tables(OUT/"paired_r06_vs_others.csv")})


def coverage_diagnostics(scores):
    groups=[]
    for level in LEVELS:
        for arm in ARMS:
            runs=[r for r in scores if r["level"]==level and r["arm"]==arm]
            for field in ("speed_mps","side","posture","R_m"):
                for value in sorted({r[field] for r in runs}):
                    group=[r for r in runs if r[field]==value]
                    groups.append(dict(level=level,arm=arm,field=field,value=value,n=len(group),
                        completed=sum(r["completed"]=="True" for r in group),
                        operational_pass=sum(r["operational_pass"]=="True" for r in group)))
    write_table(OUT/"completion_by_condition.csv",groups)
    return groups


def number(x,fmt=".2f"):
    return format(float(x),fmt)


def phase_cell(c):
    return f"{number(c['tested_cm'])}（{int(c['n'])}）" if int(c["n"]) else "—（0）"


def compare_cell(c):
    if not int(c["n"]):
        return "—（0）"
    return f"{number(c['change_cm'],'+.2f')}（{c['lower']}/{c['n']}）"


def build():
    scores,summ,own,paired=get_stats()
    totals={(r["level"],r["arm"]):r for r in summ["totals"]}
    groups=coverage_diagnostics(scores)
    sections=[]
    add=sections.append
    add("# 五种冻结控制器在车辆参数失配下的 90° 路径跟踪")
    add("2026-11-28　·　MATLAB / Simulink 闭环仿真　·　24 个配对场景")
    add("## 全程完成率")
    add("每个数字为到达路径终点的场数，分母均为 24。提前停止的轨迹全部保留。")
    add(md_table(["实际车辆",*(NAME[a] for a in ARMS)],
        [[LEVEL[l],*(totals[l,a]["completed"] for a in ARMS)] for l in LEVELS]))
    add("![五种控制器的路径完成率](figures/01_completion.png)")
    add("## 试验条件")
    add("沿用上轮选模以外的 12 对左右镜像 90° 弯。半径为 5.40、5.68 m，车速为 0.90、1.15 m/s。三组起点分别为横偏 30 cm、车头朝向路径 5°，横偏 60 cm、朝向 10°，横偏 60 cm、背离 10°。每个半径、速度与姿态组合各跑一个左弯和一个右弯。所有组均使用相同的无噪声同步传感配置，侧向外力为 0 N。")
    add(md_table(["实际车辆","质量 (kg)","轮胎侧偏刚度相对名义","转向固有频率 (rad/s)","阻尼比"],
        [[LEVEL[l],7800+q[0],f"{q[1]/1.1*100:.2f}%",f"{q[2]:.3f}",f"{q[3]:.3f}"] for l,q in LEVELS.items()]))
    add("软胎同时改变前、后轴侧偏刚度绝对值。满载采用项目的实测满粮载荷 2300 kg，并由模型重新计算质心和横摆惯量。慢转向取项目已有的压力测试参数，施加在实际后轮执行器上，其幅度属于工程假设。两个 MPC 的初始车辆模型都使用 7800 kg，执行器预测初值均为 2.217 rad/s、阻尼比 0.565。MHE-MPC 保留在线估计。三个学习控制器全程使用各自冻结的权重。")
    add("各工况的纵、横向附着系数均为 0.64。表中的软胎只描述轮胎侧偏刚度变化。参数依据见 [P1b 轮胎配置](../../docs/RL_PLANT_MISMATCH_P1B_PROTOCOL.md)、[PM1 载荷配置](../../docs/RL_PLANT_MISMATCH_PM1_PROTOCOL.md) 和 [C1 的 K2 转向参数](../../tests/mpc_confirm_c1/c1_case.m)。")
    add("转向命令上限为 ±32°，实际轮角为 ±33°，两者速率上限均为 16°/s。复用 84 条已核验的名义原轨迹，新跑 36 条名义与 480 条失配轨迹，共计 600 条。另做 2 次独立名义接口复跑。")
    add("## 四阶段割台横向误差")
    add("每场先以 0.2 s 为间隔计算割台控制点的真实横向误差 RMS，再对同一条件的场景等权取平均。上线为 0 至 6 s（不含 6 s），圆弧按真实投影里程取完整 90°，出弯取紧随圆弧的 30 拍，稳定直线包含其余进、出弯直线。单场提前停止时，只计已完整经历的阶段。稳定直线需要走到路径终点。")
    add("“稳定直线”是预先划定的直线路段。失配后在该段持续摆动的误差也计入统计。")
    add("**R06 的绝对误差，单位 cm。括号为实际可评分的场数，最多 24 场。**")
    add(md_table(["实际车辆",*(SPLIT[p] for p in PHASES)],[[LEVEL[l],*(phase_cell(own[l,"r06",p]) for p in PHASES)] for l in LEVELS]))
    add("下图把每个控制器与自身在完全相同起点、速度和弯道下的名义成绩相减。正值表示失配后误差增大，负值表示降低。覆盖不足 24 场时格内注明数量，颜色采用对称对数刻度。")
    add("![每个控制器的四阶段误差变化](figures/02_phase_change_cm.png)")
    co={r["level"]:r for r in tables(OUT/"all_controllers_common_windows.csv") if r["phase"]=="arc"}
    add("**五个控制器均走完整段圆弧的同场比较，单位 cm。**")
    add(md_table(["实际车辆","同场数",*(NAME[a] for a in ARMS)],
        [[LEVEL[l],co[l]["n"],*(number(co[l][a]) if co[l][a] else "—" for a in ARMS)] for l in LEVELS]))
    add("## 右弯挑战、左弯保真及强化优化的增益")
    add("下表为 R06 减去参照控制器的平均差值，单位 cm，负值表示 R06 横向误差较低。括号为 R06 误差更低的场数 / 双方完整经历该阶段的场数。前两列各有 12 个候选场景，后两列各有 24 个。")
    specs=[("R","fixed"),("L","m_s04"),("both","bc13"),("both","mhe")]
    add(md_table(["实际车辆","右圆弧 vs Fixed","左圆弧 vs M-s04","左右圆弧 vs BC13","左右圆弧 vs MHE"],
        [[LEVEL[l],*(compare_cell(paired[l,sd,a,"arc","False"]) for sd,a in specs)] for l in LEVELS]))
    add("![左右圆弧及出弯阶段的配对误差](figures/03_direction_pairs.png)")
    add("每一格只在同一组有完整阶段的工况上比较。控制器提前停止的场次仍体现在首表及逐场终止清单中。另附剔除任一方整场有故障、回退或越限后的敏感性结果。")
    mirrors=[r for r in tables(OUT/"matched_left_right.csv") if r["arm"]=="r06"]
    split=sum(r["left_complete"]!=r["right_complete"] for r in mirrors)
    biggest=max(abs(float(r["arc_right_minus_left_mm"])) for r in mirrors if r["arc_right_minus_left_mm"])
    add(f"直接比较 R06 自身的左右镜像，在 5 种车辆条件的 {len(mirrors)} 对中，{split} 对出现单侧完成。两侧均走完整段圆弧的配对中，左右弧段 RMS 的最大差为 {biggest:.3f} mm。[逐对镜像结果](matched_left_right.csv)")
    add("## 转向响应与提前终止")
    failure=[r for r in scores if r["completed"]!="True"]
    reason=Counter(r["termination"] for r in failure);stage=Counter(r["terminal_phase"] for r in failure)
    add(f"全部轨迹中有 {len(failure)} 场提前终止。终止原因为 "+ "、".join(f"`{k}` {v} 场" for k,v in reason.items())+
        "。按最后一拍所在阶段统计，"+"、".join(f"{SPLIT[k]} {v} 场" for k,v in stage.items())+"。")
    invalid=[abs(float(r["last_ey_cm"]))/100 for r in failure if r["termination"]=="REFERENCE_INVALID"]
    if invalid:
        add(f"参考有效性检查的横偏阈值为 2.00 m。{len(invalid)} 条参考失效轨迹中，{sum(v>=2 for v in invalid)} 条在终止拍的割台绝对横偏已达到该阈值，范围为 {min(invalid):.3f}–{max(invalid):.3f} m。[参考有效性配置](../../src/reference_config.m)")
    add("**R06 走完全程的场数 / 该组场数。** 同一行分别按车速、起步姿态汇总。")
    slices=[("speed_mps","0.9"),("speed_mps","1.15"),("posture","small_toward"),("posture","large_toward"),("posture","large_away")]
    group={(g["level"],g["field"],g["value"]):g for g in groups if g["arm"]=="r06"}
    def rate(l,field,val):
        g=group[l,field,val]
        return f"{g['completed']}/{g['n']}"
    add(md_table(["实际车辆","0.90 m/s","1.15 m/s",*START.values()],[[LEVEL[l],*(rate(l,f,v) for f,v in slices)] for l in LEVELS]))
    c="R540_V115_large_away_R"
    selected={r["level"]:r for r in scores if r["case_id"]==c and r["arm"]=="r06"}
    add("在预先选定的接线核验场景（右转 90°，5.40 m，1.15 m/s，60 cm 背离 10°）中，以下各组共用同一 R06 权重。轮角差为前 6 秒各控制拍处，已施加命令与同时刻实际轮角之差的 RMS。横偏从割台计算，末拍保留正负号。")
    add(md_table(["实际车辆","命令与轮角差 (°)","截至末拍的最大绝对横偏 (cm)","终止时刻 (s)","末拍横偏 (cm)","到达终点"],
        [[LEVEL[l],number(selected[l]["initial_cmd_wheel_gap_rms_deg"]),number(selected[l]["peak_to_stop_cm"]),
          number(selected[l]["stop_time_s"],".1f"),number(selected[l]["last_ey_cm"]),("是" if selected[l]["completed"]=="True" else "否")] for l in LEVELS]))
    add("![五种控制器同场横偏曲线](figures/04_matched_traces.png)")
    add("![R06 转向命令、实际后轮角与横偏](figures/05_steering_response.png)")
    def wheel_gap(l):
        return mean(float(r["initial_cmd_wheel_gap_rms_deg"]) for r in scores if r["level"]==l and r["arm"]=="r06")
    add(f"汇总全部 24 个 R06 起点，前 6 秒命令与实际轮角差的逐场 RMS 均值从名义 {wheel_gap('k0'):.2f}° 增至单独慢转向 {wheel_gap('steer'):.2f}°。该差值同时反映轮角响应和闭环纠偏时发出的命令。")
    add("## MHE-MPC 的在线转向辨识")
    add("两种 MPC 的转向预测模型从相同先验起步。MHE-MPC 还用先前施加的命令和实测轮角在线辨识执行器，有效时供 MPC 预测使用。下表分别对各场的首次有效时刻、末次有效参数取中位数。整车真值来自物理模型，在线发布值对应控制器使用的等效模型。")
    ident=[]
    for l,q in LEVELS.items():
        records=[r for r in scores if r["level"]==l and r["arm"]=="mhe" and r.get("estimated_final_wn")]
        def mid(k):
            return number(median(float(r[k]) for r in records),".3f") if records else "—"
        ident.append([LEVEL[l],f"{len(records)}/24",mid("estimator_first_valid_s"),number(q[2],".3f"),
                      mid("estimated_final_wn"),number(q[3],".3f"),mid("estimated_final_zeta")])
    add(md_table(["实际车辆","曾有有效估计","首次有效时刻 (s)","物理固有频率 (rad/s)","在线固有频率 (rad/s)","物理阻尼比","在线阻尼比"],ident))
    add("本轮比较的是两套完整 MPC 控制器的表现。辨识模块对精度的独立贡献，需要在同一套 MHE-MPC 内开关该模块来量化。")
    add("![MHE-MPC 实际发布的估计值及物理参数](figures/06_mhe_steering_estimate.png)")
    add("## 核验与适用范围")
    allcounts={k:sum(t[k] for t in summ["totals"]) for k in ("fault_count","fallback_count","command_angle_violations","command_rate_violations","physical_angle_violations","physical_rate_violations")}
    fallback=[f"{LEVEL[l]} {NAME[a]} {totals[l,a]['fallback_count']} 拍（{totals[l,a]['fallback_runs']} 场）" for l in LEVELS for a in ARMS if totals[l,a]["fallback_count"]]
    add(f"原生诊断累计报控制器故障 {allcounts['fault_count']} 拍，回退 {allcounts['fallback_count']} 拍。命令角度、命令速率、实际轮角及实际轮角速率的越限数依次为 "+
        "、".join(str(allcounts[k]) for k in ("command_angle_violations","command_rate_violations","physical_angle_violations","physical_rate_violations"))+"。"+
        ("回退分布为 "+"、".join(fallback)+"。" if fallback else ""))
    excursions=[r for r in scores if int(r["command_rate_violations"])>0]
    if excursions:
        tags="、".join(NAME[a] for a in ARMS if any(r["arm"]==a for r in excursions))
        terminal=sum(int(r.get("invalid_terminal_rate_ticks") or 0) for r in excursions)
        peak=max(float(r["max_cmd_rate_deg_s"]) for r in excursions)
        add(f"命令速率越限涉及 {tags}，其中 {terminal} 拍位于参考失效的终止拍。"+
            f"最大离散命令速率为 {peak:.0f}°/s。前一拍命令的绝对值为 {max(abs(float(r['previous_cmd_deg'])) for r in excursions):.0f}°，末拍命令的最大绝对值为 {max(abs(float(r['last_cmd_deg'])) for r in excursions):.0f}°。")
    add(f"逐轨迹核对实际车辆质量、轮胎刚度、物理转向响应与零侧向外力，并核对 MPC 先验一致性和控制器真值隔离。独立重建割台横偏的最大残差为 {summ['max_header_reconstruction_m']:.2g} m。"+
        f"按冻结网络重算 {summ['verified_policy_ticks']:,} 拍有效学习控制命令，最大偏差 {summ['max_actor_replay_deg']:.2g}°。两种 MPC 在名义条件下通过原接口与失配接口逐拍对照，横偏、航向、里程和转向命令的最大差均为零。")
    fits=summ["physical_steering_check"].values()
    add(f"从每条轨迹起步后、首次接近角度或速率限幅前的实际轮角和角速度反推执行器系数。全部 {sum(v['n'] for v in fits)} 条轨迹相对于声明参数的最大差为固有频率 {max(v['max_wn_error'] for v in fits):.4g} rad/s、阻尼比 {max(v['max_zeta_error'] for v in fits):.4g}。")
    add("全部结论限于上述两档车速、两种半径、同步理想观测以及指定幅度的仿真。左右场景按镜像配对。慢转向同时改变固有频率与阻尼比。三项叠加给出组合的实测结果，分离两两交互效应需要补做相应组合。")
    add("## 总结")
    single=max(("tire","load","steer"),key=lambda l:float(own[l,"r06","arc"]["change_cm"]))
    effect=own[single,"r06","arc"]
    add(f"R06 单独软胎完成 {totals['tire','r06']['completed']}/24，单独满载完成 {totals['load','r06']['completed']}/24。"+
        f"三个单项中，{LEVEL[single]}造成的圆弧误差增量最大。在同一批可配对的 {effect['n']} 场上，割台圆弧 RMS 从名义的 {number(effect['reference_cm'])} cm 增至 {number(effect['tested_cm'])} cm。")
    add(f"慢转向和三项叠加时，R06 分别完成 {totals['steer','r06']['completed']}/24、{totals['combined','r06']['completed']}/24，"+
        f"Fixed-MPC 分别完成 {totals['steer','fixed']['completed']}/24、{totals['combined','fixed']['completed']}/24，"+
        f"MHE-MPC 分别完成 {totals['steer','mhe']['completed']}/24、{totals['combined','mhe']['completed']}/24。")
    loaded=paired["load","both","bc13","arc","False"]
    slow_bc=paired["steer","both","bc13","arc","False"]
    add(f"满载时，强化优化版在 {loaded['lower']}/{loaded['n']} 个圆弧上比十三点纯模仿误差更小，均值从 {number(loaded['reference_cm'])} cm 降至 {number(loaded['tested_cm'])} cm。"+
        f"单独慢转向时，两版可配对的 {slow_bc['n']} 场中，强化优化版在 {slow_bc['lower']} 场更小，平均为 {number(slow_bc['tested_cm'])} cm，纯模仿为 {number(slow_bc['reference_cm'])} cm。")
    missed=[r for r in failure if r["arm"]=="r06"]
    if missed and all(r["posture"]=="large_away" and float(r["speed_mps"])==1.15 for r in missed):
        add("R06 的提前停止全部集中在 1.15 m/s、横偏 60 cm 且车头背离路径 10° 的起点，覆盖两个半径和左右两个方向。")
    slow=paired["steer","both","mhe","arc","False"]
    combined=paired["combined","both","bc13","arc","False"]
    add(f"单独慢转向时，R06 与 MHE-MPC 同时跑完整段圆弧的 {slow['n']} 场中，二者的圆弧 RMS 分别为 {number(slow['tested_cm'])} 和 {number(slow['reference_cm'])} cm。"+
        f"三项叠加时，R06 相对十三点纯模仿的同场圆弧 RMS 差值为 {number(combined['change_cm'],'+.2f')} cm，{combined['n']} 场中 {combined['lower']} 场较低。")
    add("## 数据和图件")
    add("[六页矢量图册](figures/mismatch_90_figures.pdf) · [600 条逐场四阶段成绩](phase_scores.csv) · [相对自身名义的逐场变化](scene_changes.csv) · [配对均值与有效数](within_controller_changes.csv) · [五方共同阶段均值](all_controllers_common_windows.csv) · [R06 对各控制器及无回退敏感性](paired_r06_vs_others.csv) · [两两完成率](paired_completions.csv) · [左右目标逐场判定](direction_goals.csv) · [终止清单](incomplete_paths.csv) · [各车速与姿态完成率](completion_by_condition.csv) · [试验定义](protocol.json) · [新增原始轨迹](runs/)")
    (OUT/"REPORT.md").write_text("\n\n".join(sections)+"\n")


if __name__=="__main__":
    build()
