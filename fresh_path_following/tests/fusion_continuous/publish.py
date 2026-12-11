"""Publish the eight paired scorecards and a Chinese report from the verified native series."""
from math import degrees
from pathlib import Path
from statistics import mean, median

from score import ARMS, FUSIONS, LABEL, OUT, PHASES, TIMED, read, rows


def number(value, precision=2):
    return "—" if value is None else f"{float(value):.{precision}f}"


def value(row, field):
    return float(row[field]) if row.get(field) not in ("",None) else None


def average(values):
    return mean(values) if values else None


def pair_metric(data, ids, arm, other, field):
    pairs=[(value(data[i,arm],field),value(data[i,other],field)) for i in ids]
    pairs=[(a,b) for a,b in pairs if a is not None and b is not None]
    delta=[a-b for a,b in pairs]
    return dict(n=len(delta),wins=sum(d<-.0001 for d in delta),delta=average(delta),
                new=average([a for a,b in pairs]),old=average([b for a,b in pairs]))


def changes(turns,ids,arm,other,which=(1,2)):
    pairs=[(turns[i,arm,j],turns[i,other,j]) for i in ids for j in which]
    pairs=[(a,b) for a,b in pairs if a["exit_observed"]==b["exit_observed"]=="True"]
    va=[value(a,"retained_s") for a,b in pairs];vb=[value(b,"retained_s") for a,b in pairs]
    both=[a-b for a,b in zip(va,vb) if a is not None and b is not None]
    return dict(n=len(pairs),new=sum(v is not None for v in va),old=sum(v is not None for v in vb),
                gain=sum(a is not None and b is None for a,b in zip(va,vb)),
                loss=sum(a is None and b is not None for a,b in zip(va,vb)),both=len(both),
                faster=sum(d<-.001 for d in both),median_delta=median(both) if both else None)


def md_table(headers, data):
    def row(values): return "| "+" | ".join(str(x) for x in values)+" |"
    return "\n".join([row(headers),row(["---"]*len(headers)),*(row(v) for v in data)])


def retained_text(r):
    if r["exit_observed"]!="True": return "窗未完整"
    return number(value(r,"retained_s")) if r.get("retained_s") else "未持续"


def execution_record(plan, cases, audit):
    session=Path(read(OUT/"workers/current.json")["folders"][0]).parent.relative_to(OUT)
    data=[]
    for c in plan["scenes"][::2]:
        name=c["id"][0]
        scores=[[r for (i,_),r in cases.items() if i==f"{name}_{condition}"] for condition in ("steady","wave")]
        data.append([name,*(c["geometry"][k] for k in ("radius","length","rowSpacing","transitionLength")),
                     f'{c["ey_m"]:+.2f} m / {c["heading_deg"]:+.0f}°',c["seed"],
                     *(f'{sum(r["complete"]=="True" for r in group)}/7' for group in scores)])
    text=["# 连续双 Ω 闭环运行记录","2026 年 12 月 2 日登记，12 月 3 日完成原生闭环。",
          f'{len(cases)}/56 条运行已返回，{audit["completed"]}/56 条到达终点，取得完整的出弯后 6 s 窗 {audit["observed_6s_exits"]}/112 个。每条记录从本工况起点连续驶过两个掉头。[实际轨迹与三个问题的结论](结果报告.md) · [八个工况逐场成绩](逐场成绩.md) · [所有原始运行](runs)',
          "## 工况与登记",
          md_table(["路径","半径 m","单行长度 m","行距 m","过渡长度 m","初始横偏 / 航偏","种子","无附加纵向力到终点","车速波动到终点"],data),
          "四条几何已与 708 个既有工况、定版 RL 的 155 条几何记录和两轮融合路径核对，另筛查 43 份历史登记文件。两种条件共用起点、种子和测量，一种为零外力，另一种施加双频纵向力，幅值标度为 3000 N。七种控制方式沿用定版权重和转向约束。[试验登记](protocol.json) · [源码与定版权重校验值](implementation.json)",
          "## 交接与原始日志",
          "预计提前时间按长圆弧入口的剩余里程除以实测纵向速度计算。通过长圆弧末端即恢复后台三拍规则，距完整掉头出口还有 9.13–9.77 m。G 路径第一次的两处里程为 76.65 m 和 85.79 m，第二次为 162.44 m 和 171.57 m。出弯 MHE 方案从完整掉头出口起独控 30 拍。逐掉头表分别保存真值过界时间、控制器触发时间和生效拍数。[参考几何里程](planned_boundaries.csv) · [实测里程、交接及回带](turn_scores.csv) · [逐拍调度](../../tests/fusion_continuous/continuous_step.m)",
          "每个工况和方案各有自己的 run.mat 和 result.json。融合目录的 authority.csv 记录两个候选角和实际 RL 权重，trajectory.csv 在同一行给出车辆真实割台 XY、带符号横偏、下发角及实际后轮角。原生 MAT 另含车辆高频响应、MHE 滑窗、到达代价协方差和控制器诊断。[G 波动出弯 MHE 的原生 MAT](runs/G_wave/exit_mhe/run.mat) · [权重与候选](runs/G_wave/exit_mhe/authority.csv) · [逐拍轨迹与响应](runs/G_wave/exit_mhe/trajectory.csv)",
          "## 运行与复核",
          f'12 月 2 日的启动因 MathWorks 要求验证邮箱而结束。12 月 3 日验证完成，6 个原生 MATLAB 进程加载定版 PPO 第 15 轮策略，按原登记运行。每条运行保留 request.json、ack01.json 和 result.json。[首次启动诊断](startup_diagnostic.json) · [本轮 MATLAB 控制台与退出记录]({session.as_posix()})',
          "运行前曾用上一轮 32 份原生 MAT 重算 192 项分段 RMS，最大差 4.97 × 10⁻¹³ cm。本轮对自身数据重新从割台真值复算分段 RMS、峰值和持续回带，并逐拍校验融合命令及执行器响应。[历史数据预检](offline_preflight.json) · [本轮执行器复核](verification.json) · [本轮独立计分复核](release_check.json) · [交接前同状态核对](prefix_checks.csv) · [回退与超限](incidents.csv)",
          "从工程根目录执行 `tests/fusion_continuous/run_all.py`，入口读取登记与校验值，复用已完成的原生记录，再生成 8 组全程图、掉头放大图和逐场成绩。[完整入口](../../tests/fusion_continuous/run_all.py) · [计分](../../tests/fusion_continuous/score.py) · [作图](../../tests/fusion_continuous/figures.py)"]
    (OUT/"运行记录.md").write_text("\n\n".join(text)+"\n")


def report():
    plan=read(OUT/"protocol.json");audit=read(OUT/"verification.json")
    cases={(r["id"],r["arm"]):r for r in rows(OUT/"case_scores.csv")}
    turns={(r["id"],r["arm"],int(r["turn"])):r for r in rows(OUT/"turn_scores.csv")}
    ids=[c["id"] for c in plan["scenes"]]
    primary=plan["scenes"][1]["id"]
    assert primary=="G_wave" and len(cases)==56 and len(turns)==112
    answers=[]
    def speed(i):return "车速波动" if i.endswith("_wave") else "无附加纵向力"
    def image_paths(i):return (f"figures/{i}_01_全程.png",f"figures/{i}_02_交接.png")
    def eligible(field,group=ids):
        return [i for i in group if all(value(cases[i,a],field) is not None for a in ARMS)]
    records=["# 八个工况的逐场成绩",
             "每行链接到该控制器的原始运行。完整掉头按“横向 RMS / 最大绝对偏差”列示，单位 cm。持续回带时间单位 s，从完整掉头出口计时，须在 ±5 cm 内保持至少 1 s 并持续到第 6 秒窗末。"]
    for i in ids:
        full,detail=image_paths(i)
        records += [f"## 路径 {i[0]}　{speed(i)}",
                    f"[全程轨迹]({full}) · [交接轨迹与误差]({detail}) · [本场原始目录](runs/{i})"]
        records.append(md_table(["控制方式","上线 RMS","稳定直线 RMS","四次换向 RMS","长圆弧 RMS",
                                 "完整掉头 RMS","出弯 6 s RMS","到终点","回退拍 / 总拍"],
            [[f'[{LABEL[a]}](runs/{i}/{a}/run.mat)',
              *(number(value(cases[i,a],p+"_rms_cm")) for p in ("initial","straight","switch","middle","turn","exit")),
              "是" if cases[i,a]["complete"]=="True" else cases[i,a]["termination"],
              f'{cases[i,a].get("fallback_ticks","—")}/{cases[i,a].get("samples","—")}'] for a in ARMS]))
        seen=[cases[i,a] for a in ARMS if cases[i,a]["known"]=="True"]
        ticks=sum(int(r["samples"]) for r in seen);dense=sum(int(r["plant_samples"]) for r in seen)
        exceeded=[f'{LABEL[r["arm"]]} {title} {r[k+"_violations"]} 次' for r in seen
                  for k,title in (("cmd_angle","命令角"),("cmd_rate","命令角速度"),("wheel_angle","实际后轮角"),("wheel_rate","实际后轮角速度"))
                  if int(r[k+"_violations"])]
        detail="、".join(exceeded)+"超限" if exceeded else "超限均为 0"
        records.append(f'本场控制故障 {sum(int(r["fault_ticks"]) for r in seen)}/{ticks:,} 拍。命令角与命令角速度各检查 {ticks:,} 拍，实际后轮角与角速度各检查 {dense:,} 个车辆采样点，{detail}。[逐拍回退和超限时间](incidents.csv)')
        turnrows=[]
        for a in ARMS:
            cells=[f'[{LABEL[a]}](runs/{i}/{a}/trajectory.csv)' if cases[i,a]["known"]=="True" else LABEL[a]]
            for j in (1,2):
                r=turns[i,a,j]
                cells+=[" / ".join(number(value(r,"turn_"+k+"_cm")) for k in ("rms","peak")),
                        number(value(r,"arc_rms_cm")),number(value(r,"exit_rms_cm")),retained_text(r)]
            turnrows.append(cells)
        records.append(md_table(["控制方式","第一次掉头 RMS / 最大","第一次长弧","第一次出弯","第一次回带 s",
                                 "第二次掉头 RMS / 最大","第二次长弧","第二次出弯","第二次回带 s"],turnrows))
        records.append("四次换向按行进顺序列出。每格为横向 RMS / 最大绝对偏差（cm）。")
        records.append(md_table(["控制方式","第一次掉头 · 入长弧换向","第一次掉头 · 离长弧换向",
                                 "第二次掉头 · 入长弧换向","第二次掉头 · 离长弧换向"],
            [[LABEL[a],*[" / ".join(number(value(cases[i,a],f"switch{j}_{k}_cm")) for k in ("rms","peak"))
                           for j in (1,2,3,4)]] for a in ARMS]))
    records+=["每个出口的交接时刻、长圆弧末端和完整掉头出口的里程与时刻、峰值位置及窗末横偏见逐掉头表。每个阶段的样本数随成绩保留。[逐场数据](case_scores.csv) · [逐掉头数据](turn_scores.csv) · [逐拍异常](incidents.csv)"]
    (OUT/"逐场成绩.md").write_text("\n\n".join(records)+"\n")

    report=["# 连续双 Ω 作业的融合交接对照","2026 年 12 月 3 日　原生 MATLAB / Simulink 全程闭环",
            f'目标 2.0 m/s，空载，标定参数匹配。七种控制器在四条留出几何的两种纵向力条件下各自从起点驾驶一次。{audit["completed"]}/56 条到达终点，{audit["observed_6s_exits"]}/112 个出口有完整 6 s 观测。']
    full,detail=image_paths(primary)
    report += ["## 实际轨迹与带符号的横向误差",
               f"![G 路径车速波动，三种独立控制器与原三拍融合的割台轨迹和横向误差]({full})",
               f"![G 路径车速波动，两次掉头的交接轨迹、横向误差与出弯后 6 秒放大]({detail})",
               "图示为事前指定的首条几何 G 的波动工况。XY 使用等比例坐标，曲线取车辆真实割台位置。出弯放大图的空心点表示在 ±5 cm 内持续到窗末的最后一次入带。"]
    example=[]
    for j,cn in ((1,"一"),(2,"二")):
        old,new=(turns[primary,a,j] for a in ("entry","early"))
        if not all(value(r,"peak_station_m") is not None for r in (old,new)):
            continue
        loc=[]
        for r in (old,new):
            peak=value(r,"peak_station_m")
            if value(r,"arc_in_station_m")<=peak<value(r,"arc_out_station_m"):
                loc.append(f'进入长圆弧 {peak-value(r,"arc_in_station_m"):.1f} m 处')
            else:
                loc.append(f'全程里程 {peak:.1f} m 处')
        example.append(f'第{cn}次掉头，入口方案在{loc[0]}达到 {value(old,"peak_signed_cm"):+.1f} cm，提前方案在{loc[1]}达到 {value(new,"peak_signed_cm"):+.1f} cm。')
    if example:
        report.append("图中取每次完整掉头的最大绝对横偏，并保留左右方向。"+"".join(example))
    report.append(md_table(["路径与工况","全程轨迹与误差","两次掉头与出弯","原始记录"],
        [[f"{i[0]} · {speed(i)}",f"[PNG]({image_paths(i)[0]}) · [SVG]({image_paths(i)[0][:-3]}svg)",
          f"[PNG]({image_paths(i)[1]}) · [SVG]({image_paths(i)[1][:-3]}svg)",f"[七条原始运行](runs/{i})"] for i in ids]))
    report.append("[八个工况逐场成绩](逐场成绩.md)")
    report.append("## 七种控制方式的分阶段成绩")
    phases=("initial","straight","switch","middle","turn","exit")
    headers=["上线","稳定直线","四次换向","中间长圆弧","完整掉头","出弯 6 s"]
    data=[]
    for a in ARMS:
        rr=[turns[i,a,j] for i in ids for j in (1,2) if turns[i,a,j]["exit_observed"]=="True"]
        data.append([LABEL[a],*(number(average([value(cases[i,a],p+"_rms_cm") for i in eligible(p+"_rms_cm")])) for p in phases),
                     f'{sum(bool(r.get("retained_s")) for r in rr)}/{len(rr)}'])
    report.append(md_table(["控制方式",*headers,"持续回带 / 完整出口"],data))
    report.append("表中为割台横向 RMS（cm）。每场合并两个对应阶段的误差平方和与采样数，再对七臂均有该阶段的工况等权平均。六列共同分母依次为 "+
                  "、".join(f'{len(eligible(p+"_rms_cm"))}/8' for p in phases)+"。四次换向与两段长圆弧均包含在完整掉头内。")
    report.append("## 提前 2 s 在连续驾驶中是否有效")
    data=[]
    for name,group in (("全部",ids),("无附加纵向力",[i for i in ids if i.endswith("steady")]),
                       ("车速波动",[i for i in ids if i.endswith("wave")])):
        for segment,field in (("两段长圆弧","middle"),("两个完整掉头","turn"),("四次换向","switch")):
            q=pair_metric(cases,group,"early","entry",field+"_rms_cm")
            data.append([name,segment,number(q["old"]),number(q["new"]),number(q["delta"]),f'{q["wins"]}/{q["n"]}'])
    for j in (1,2):
        one={(i,a):turns[i,a,j] for i in ids for a in ARMS}
        for phase,field in (("长圆弧","arc"),("完整掉头","turn")):
            q=pair_metric(one,ids,"early","entry",field+"_rms_cm")
            data.append(["全部",f"第{j}次{phase}",number(q["old"]),number(q["new"]),number(q["delta"]),f'{q["wins"]}/{q["n"]}'])
    report.append(md_table(["工况","阶段","到入口才交接 cm","提前 2 s cm","提前方案减入口方案 cm","误差下降场数 / 可配对"],data))
    arc=pair_metric(cases,ids,"early","entry","middle_rms_cm")
    complete_turn=pair_metric(cases,ids,"early","entry","turn_rms_cm")
    by_turn=[pair_metric({(i,a):turns[i,a,j] for i in ids for a in ARMS},ids,"early","entry","arc_rms_cm") for j in (1,2)]
    if arc["n"] and complete_turn["n"] and all(q["n"] for q in by_turn):
        turn_effect="，".join(f'第{cn}次长圆弧平均{"降低" if q["delta"]<0 else "增加"} {abs(q["delta"]):.2f} cm（{q["wins"]}/{q["n"]} 场改善）'
                                for cn,q in zip(("一","二"),by_turn))
        answers.append(f'1. **提前 2 s 的收益集中在第一次掉头。** 对比到入口才交接，两次长圆弧合并 RMS 从 {arc["old"]:.2f} 降至 {arc["new"]:.2f} cm，完整掉头从 {complete_turn["old"]:.2f} 降至 {complete_turn["new"]:.2f} cm，完整掉头改善 {complete_turn["wins"]}/{complete_turn["n"]} 场。{turn_effect}。')
    report.append("## 完整掉头结束后，MHE-MPC 是否帮助持续回带")
    data=[]
    for name,jset in (("两个出口",(1,2)),("第一次",(1,)),("第二次",(2,))):
        q=changes(turns,ids,"exit_mhe","early",jset)
        data.append([name,f'{q["old"]}/{q["n"]}',f'{q["new"]}/{q["n"]}',q["gain"],q["loss"],
                     f'{q["faster"]}/{q["both"]}',number(q["median_delta"])])
    report.append(md_table(["出口","提前＋原规则","提前＋出弯 MHE","新增回带","失去回带","共同回带中更快","共同回带时间差中位数 s"],data))
    report.append("时间差取出弯交 MHE 减去出弯用原规则。只有两臂都持续回带的出口进入时间差统计。完整窗口内未回带的记录保留在次数分母中。")
    recovery=changes(turns,ids,"exit_mhe","early")
    if recovery["n"]:
        change="提高" if recovery["new"]>recovery["old"] else ("降低" if recovery["new"]<recovery["old"] else "持平")
        sign="缩短" if recovery["median_delta"] is not None and recovery["median_delta"]<0 else "延长"
        paired_time=(f'两个方案都回带的 {recovery["both"]} 个出口中，{recovery["faster"]} 个更快，配对时间差中位数相当于{sign} {abs(recovery["median_delta"]):.2f} s。'
                     if recovery["both"] else "")
        answers.append(f'2. **出弯交回 MHE-MPC 后，持续回带次数{change}。** 两种方案都提前 2 s 交接。完整掉头结束后独控 6 s，使持续回到 ±5 cm 的出口从 {recovery["old"]}/{recovery["n"]} 变为 {recovery["new"]}/{recovery["n"]}，新增 {recovery["gain"]} 个，失去 {recovery["loss"]} 个。{paired_time}')
    report.append("## 两次掉头分开统计")
    data=[]
    for a in ARMS:
        for j in (1,2):
            rr=[turns[i,a,j] for i in ids]
            k=[r for r in rr if value(r,"turn_rms_cm") is not None]
            observed=[r for r in rr if r["exit_observed"]=="True"]
            returns=[value(r,"retained_s") for r in observed if r["retained_s"]]
            data.append([LABEL[a],j,f"{len(k)}/8",number(average([value(r,"turn_rms_cm") for r in k])),
                         number(max((value(r,"turn_peak_cm") for r in k),default=None)),f"{len(returns)}/{len(observed)}",
                         number(median(returns) if returns else None)])
    report.append(md_table(["控制方式","掉头","完整掉头","横向 RMS 均值 cm","最大绝对偏差 cm（最差场）","持续回带 / 完整出口","回带时间中位数 s"],data))
    report.append("## 综合两次掉头应保留的融合规则")
    common=[i for i in ids if all(value(cases[i,a],"middle_rms_cm") is not None and
            value(cases[i,a],"turn_rms_cm") is not None and
            all(turns[i,a,j]["exit_observed"]=="True" for j in (1,2)) for a in FUSIONS)]
    if common:
        scores={a:(mean(value(cases[i,a],"middle_rms_cm") for i in common),
                   mean(value(cases[i,a],"turn_rms_cm") for i in common),
                   sum(turns[i,a,j]["retained"]=="True" for i in common for j in (1,2))) for a in FUSIONS}
        best=min(FUSIONS,key=lambda a:scores[a][1])
        most=[a for a in FUSIONS if scores[a][2]==max(v[2] for v in scores.values())]
        report.append(md_table(["融合规则","长圆弧 RMS cm","完整掉头 RMS cm","持续回带 / 出口"],
            [[LABEL[a],number(scores[a][0]),number(scores[a][1]),f'{scores[a][2]}/{2*len(common)}'] for a in FUSIONS]))
        if "exit_mhe" in most and recovery["new"]>recovery["old"]:
            d=scores["exit_mhe"][1]-scores["early"][1]
            answers.append(f'3. **这批高速空载工况支持保留“提前 2 s 给 RL 80%，离开长圆弧恢复三拍，完整掉头后 MHE-MPC 独控 6 s”。** 该规则的完整掉头 RMS 为 {scores["exit_mhe"][1]:.2f} cm，和只提前的 {scores["early"][1]:.2f} cm 相差 {abs(d):.2f} cm，同时多 {recovery["new"]-recovery["old"]} 个出口持续回带。原三拍融合在同一批工况的完整掉头为 {scores["error"][1]:.2f} cm，持续回带 {scores["error"][2]}/{2*len(common)}。')
        else:
            answers.append(f'3. **完整掉头精度支持保留{LABEL[best]}**（{scores[best][1]:.2f} cm），持续回带次数最多的是{"、".join(LABEL[a] for a in most)}（{scores[most[0]][2]}/{2*len(common)}）。')
        report.append(f'四种融合共同完整的工况为 {len(common)}/8。四条留出几何各有两种外力条件，结论适用于本轮 2.0 m/s、空载、车辆参数匹配的范围。')
        losses=[i for i in common if value(cases[i,"exit_mhe"],"turn_rms_cm")>value(cases[i,"error"],"turn_rms_cm")]
        if len(losses)==1:
            i=losses[0]
            report.append(f'相对原三拍，带出弯 MHE 的方案仅在路径 {i[0]} 的{speed(i)}工况中完整掉头 RMS 较高（{value(cases[i,"error"],"turn_rms_cm"):.2f} 增至 {value(cases[i,"exit_mhe"],"turn_rms_cm"):.2f} cm）。[该场交接轨迹]({image_paths(i)[1]})')
        worst=max((turns[i,"exit_mhe",j] for i in common for j in (1,2)),key=lambda r:value(r,"turn_peak_cm"))
        i=worst["id"]
        recovered=(f'该出口在 {number(value(worst,"retained_s"))} s 持续回带。' if worst.get("retained_s") else "该出口在观察窗内未持续回带。")
        report.append(f'带出弯 MHE 的方案仍有较大的弯内横偏。最大值出现在路径 {i[0]} 的{speed(i)}工况第 {worst["turn"]} 次掉头，参考路径里程 {value(worst,"peak_station_m"):.2f} m 处的绝对偏差为 {value(worst,"turn_peak_cm"):.2f} cm。{recovered}[该场轨迹与误差]({image_paths(i)[1]})')
    else:
        report.append("四种融合缺少共同走完两次掉头且留足 6 s 的工况，暂缺综合排序依据。")
    report+=["## 工况、切换位置与计分口径",
            "四条几何及两种速度条件在运行前登记。筛查包含既有 708 个工况、定版 RL 的 155 条几何记录、首轮融合及上轮同状态试验。定版独立 RL 由 load_final_rl_controller() 加载，十三点预瞄，四档车速共用 PPO 第 15 轮权重。沿用定版奖励，本轮训练更新为零。每条路径的两种条件共用起点、种子和理想同步测量，波动条件施加 3000 N 标度的双频纵向力。"]
    report.append(md_table(["路径","半径 m","直行长度 m","行距 m","过渡长度 m","起始横偏 m / 航偏 °","种子"],
        [[c["id"][0],*(c["geometry"][n] for n in ("radius","length","rowSpacing","transitionLength")),
          f'{c["ey_m"]} / {c["heading_deg"]}',c["seed"]] for c in plan["scenes"][::2]]))
    report+=["三种交接方案都在距完整掉头起点 6 m 时先交由 MHE-MPC 转向。按剩余路径长度除以当前实测纵向速度估计入弧时间。入口方案提前量取 0 s，另两种取 2 s。在有效控制拍给 RL 80% 的权重，长圆弧末端起恢复一直在后台更新的三拍规则。只有第三种在完整掉头出口另交 MHE-MPC 独控连续 30 拍。车辆、估计器、控制器和执行器状态在同一次 Simulink 仿真内连续演化到第二个出口。",
             "上线取启动后前 6 s。稳定直线扣除上线、掉头和出弯后的两个 6 s 窗。阶段误差用 5 Hz 真值割台误差计算，最大偏差为绝对值峰值。持续回带以真值里程插值得到完整掉头结束时刻，观察至准确的第 6 秒。对有符号横偏在相邻拍间线性插值，找最后一次进入 ±5 cm 的时刻，并要求余下窗口至少 1 s。逐掉头表另存按上一轮 30 拍规则得到的时间。"]
    ds=[]
    for a in TIMED:
        rr=[turns[i,a,j] for i in ids for j in (1,2)]
        lead=[value(r,"actual_lead_s") for r in rr if value(r,"actual_lead_s") is not None]
        ds.append([LABEL[a],f"{len(lead)}/16",number(median(lead) if lead else None),
                   number(min(lead,default=None)),number(max(lead,default=None)),
                   f'{sum(int(r.get("rl80_ticks") or 0) for r in rr)}/{sum(int(r.get("scheduled_rl_ticks") or 0) for r in rr)}',
                   sum(int(r.get("exit_mhe_command_count") or 0) for r in rr)])
    report.append(md_table(["交接方案","触发 / 计划掉头","实际提前时间中位数 s","最小 s","最大 s","给足 RL 80% / 排定拍","出弯 MHE 专用拍数"],ds))
    report.append("实际提前时间取真值割台越过长圆弧入口的时刻减去调度触发拍的时刻，正数表示先交接。每 0.2 s 根据测量触发一次，参考与求解健康判据决定该拍实际权重。出弯 MHE 的 6 s 从实测里程首个达到完整掉头出口的控制拍起算。")
    report.append("## 执行器、失败与回退")
    data=[]
    for a in ARMS:
        allr=[cases[i,a] for i in ids];known=[r for r in allr if r["known"]=="True"]
        fb=[int(r["fallback_ticks"]) for r in known]; nviol=[sum(int(r[p+"_violations"]) for p in ("cmd_angle","cmd_rate","wheel_angle","wheel_rate")) for r in known]
        data.append([LABEL[a],f'{sum(r["complete"]=="True" for r in allr)}/8',f'{sum(x>0 for x in fb)}/{len(known)}',
                     f'{sum(fb)}/{sum(int(r["samples"]) for r in known)}',sum(int(r["fault_ticks"]) for r in known),
                     f'{sum(x>0 for x in nviol)}/{len(known)}'])
    report.append(md_table(["控制器","到终点","有回退的运行","回退拍 / 控制拍","故障拍","有转向超限的运行"],data))
    report.append('命令约束为 ±32° 和每 0.2 s 最大变化 3.2°，实际后轮角与角速度上限为 ±33°、16°/s。')
    known=[r for r in cases.values() if r["known"]=="True"]
    n_cmd=sum(int(r["samples"]) for r in known);n_plant=sum(int(r["plant_samples"]) for r in known)
    counts=[sum(int(r[k+"_violations"]) for r in known) for k in ("cmd_angle","cmd_rate","wheel_angle","wheel_rate")]
    report.append(f'全程命令角及命令角速度分别超限 {counts[0]}/{n_cmd:,}、{counts[1]}/{n_cmd:,} 个控制拍。实际后轮角及角速度分别超限 {counts[2]}/{n_plant:,}、{counts[3]}/{n_plant:,} 个原生车辆采样点。有原生轨迹的运行共 {len(known)}/56 条，原生判为到终点且全程无故障、回退、超限的共 {sum(r["native_safe"]=="True" for r in known)}/{len(cases)} 条。')
    limits=[r for r in rows(OUT/"incidents.csv") if r["event"]=="cmd_rate"]
    if len(limits)==1:
        event=limits[0]
        report.append(f'唯一的命令角速度超限来自 {LABEL[event["arm"]]}，路径 {event["id"][0]} 的{speed(event["id"])}工况。第 {float(event["time_s"]):.1f} s，角速度绝对值为 {abs(degrees(float(event["value_rad_or_rad_s"]))):.9f}°/s，限值 {degrees(float(event["limit_rad_or_rad_s"])):.0f}°/s。该拍沿用原生超限口径保留。[原始逐拍记录](incidents.csv)')
    if audit["fusion_ticks"]:
        report.append(f'四种融合共核对 {audit["fusion_ticks"]:,} 个控制拍。按实际权重和同拍两个候选复算命令，对 Plant 命令输入线的最大差为 {audit["worst_command_residual_rad"]:.3g} rad。{audit["mixed_ticks"]:,} 拍两支权重均大于零，其中 {audit["distinct_mixed_ticks"]:,} 拍的下发角与两个候选角各自相差均超过 0.001°。再用下发命令推进执行器输入端的死区动态，{audit["actuator_intervals"]:,} 个区间与原生状态的最大差为 {audit["worst_actuator_shaper_residual_rad"]:.3g} rad。原生 MAT 保存完整轮角响应，trajectory.csv 同列给出每拍候选角、实际权重、下发角和实际后轮角。')
    rolling=[r for r in cases.values() if r.get("between_turns_samples")]
    if rolling:
        complete_history=sum(int(r["between_turns_full_history_samples"]) for r in rolling)
        history_ticks=sum(int(r["between_turns_samples"]) for r in rolling)
        windows=sorted({int(r["mhe_window_intervals"]) for r in rolling})
        report.append(f'{len(rolling)} 条融合轨迹从第一个完整掉头出口进入第二个掉头前，共记录 {history_ticks:,} 拍，其中 {complete_history:,} 拍保有完整的 {"、".join(map(str,windows))} 个 MHE 估计区间。同场两方案在第一次交接产生分歧前的原生车辆状态、测量、估计窗口、两个候选角和上一拍命令另有逐拍对照。[首次切换前的配对核对](prefix_checks.csv) · [分段分数与回带时间的独立复算](release_check.json)')
    report+=["[试验登记](protocol.json) · [原始目录](runs) · [逐场成绩](逐场成绩.md) · [56 条全程成绩](case_scores.csv) · [112 个掉头和出口](turn_scores.csv) · [逐场配对](paired_cases.csv) · [逐出口配对](paired_recovery.csv) · [回退及超限明细](incidents.csv) · [执行器复核](verification.json)"]
    report[3:3]=["## 三个问题的结论","\n".join(answers)]
    (OUT/"结果报告.md").write_text("\n\n".join(report)+"\n")
    execution_record(plan,cases,audit)


if __name__=="__main__":
    report()
