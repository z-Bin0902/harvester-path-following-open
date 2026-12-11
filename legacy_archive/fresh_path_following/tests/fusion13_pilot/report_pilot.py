"""Publish the pilot tables and measured comparison figures after independent replay."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
import h5py
import numpy as np

from experiment import ARMS, MODES, OUT, ROOT, read
from score_pilot import LABEL, PHNAME, arc_entries, groups, summarize
from score_final import phase_masks, series
from wheel_diagnostic import analyze as wheel_diagnostic

COL=dict(fixed="#7c6f64",mhe="#00756b",rl="#294e8e",error="#a45d13",half="#855593",preview="#ce4629")
STYLES=dict(fixed=":",mhe="--",rl="-.",error=":",half="--",preview="-")
FIG=OUT/"figures"


def md(head,rows):
    return "\n".join(["| "+" | ".join(head)+" |","| "+" | ".join("---" for _ in head)+" |",
                      *["| "+" | ".join(map(str,row))+" |" for row in rows]])


def configure():
    FIG.mkdir(exist_ok=True)
    f="/System/Library/Fonts/Supplemental/Arial Unicode.ttf"
    font_manager.fontManager.addfont(f)
    plt.rcParams.update({"font.family":[font_manager.FontProperties(fname=f).get_name(),"DejaVu Sans"],
                         "font.size":10,"axes.linewidth":.65,"axes.spines.right":False,"axes.spines.top":False,
                         "axes.unicode_minus":False,"axes.axisbelow":True,"legend.frameon":False,"svg.fonttype":"none"})


def save(fig,file):
    fig.savefig(FIG/(file+".png"),dpi=215,bbox_inches="tight",pad_inches=.13,facecolor="white")
    fig.savefig(FIG/(file+".svg"),bbox_inches="tight",pad_inches=.13,facecolor="white")
    plt.close(fig)


def phase_figure(sets,score):
    fig,axes=plt.subplots(2,2,figsize=(9.8,6.7),layout="constrained")
    for ax,phase,letter in zip(axes.flat,("switch","middle","turn","exit"),"abcd"):
        ids=[i for i in sets["high"] if all((i,a,phase) in score for a in ARMS)]
        lim=max(score[i,a,phase]["cm"] for i in ids for a in ARMS)*1.28+1
        for n,a in enumerate(ARMS):
            values=[score[i,a,phase]["cm"] for i in ids]
            y=len(ARMS)-1-n
            ax.hlines(y,min(values),max(values),color=COL[a],lw=1.15,alpha=.7)
            ax.scatter(values,y+np.linspace(-.10,.10,len(ids)),s=21,facecolor="white",edgecolor=COL[a],lw=.9,zorder=3)
            ax.scatter(np.mean(values),y,s=38,color=COL[a],marker="D",zorder=4)
            ax.text(lim*.975,y,f"{np.mean(values):.2f}",ha="right",va="center",fontsize=9,color=COL[a])
        ax.set(yticks=range(len(ARMS)),yticklabels=[LABEL[a] for a in ARMS[::-1]],xlim=(0,lim),ylim=(-.55,5.55))
        ax.set_title(f"({letter}) {PHNAME[phase]}　{len(ids)} 个共同工况",loc="left",fontsize=11)
        ax.set_xlabel("割台横向 RMS（cm）");ax.grid(axis="x",lw=.45,color="#d3dbdf")
    fig.legend(handles=[Line2D([],[],marker="o",ls="",mfc="white",mec="#616b74",label="单个工况"),
                        Line2D([],[],marker="D",ls="",color="#48525b",label="工况等权均值")],
               loc="outside upper center",ncol=2)
    save(fig,"01_high_speed")


def recovery_figure(ids,exits):
    events=[(i,j) for i in ids for j in (1,2) if all((i,a,j) in exits for a in ARMS)]
    times=np.full((len(ARMS),len(events)),np.nan)
    for row,arm in enumerate(ARMS):
        for col,(key,number) in enumerate(events):
            retained=exits[key,arm,number]["retained"]
            if retained is not None:
                times[row,col]=retained
    fig,ax=plt.subplots(figsize=(9.5,4.05),layout="constrained")
    cmap=plt.get_cmap("Blues").resampled(256).copy()
    cmap.set_bad("#e0e2e5")
    heat=ax.imshow(np.ma.masked_invalid(times),cmap=cmap,vmin=0,vmax=5,aspect="auto")
    def event_label(key,number):
        suffix="速度波动" if key.endswith("wave") else "无附加外力"
        return f"{key[0]} · {suffix}\n出口 {number}"
    labels=[event_label(key,j) for key,j in events]
    ax.set_xticks(range(len(events)),labels,fontsize=9)
    ax.set_yticks(range(len(ARMS)),[LABEL[a] for a in ARMS])
    ax.tick_params(length=0,pad=6)
    for row in range(len(ARMS)):
        for col in range(len(events)):
            value=times[row,col]
            label=f"{value:.1f}" if np.isfinite(value) else "×"
            color="white" if np.isfinite(value) and value>=3.2 else "#283039"
            ax.text(col,row,label,ha="center",va="center",color=color,fontsize=11)
    for col in range(1,len(events)):
        ax.axvline(col-.5,color="white",lw=2.5 if col%2==0 else .65)
    for row in range(1,len(ARMS)):
        ax.axhline(row-.5,color="white",lw=.9)
    for spine in ax.spines.values():spine.set_visible(False)
    bar=fig.colorbar(heat,ax=ax,pad=.012,shrink=.83,aspect=24,ticks=range(6))
    bar.set_label("持续回到 ±5 cm 的时间（s）")
    ax.set_title("2.0 m/s 双 Ω 的八次出弯",loc="left",fontsize=12,pad=8)
    ax.set_xlabel("× 表示 6 s 内未满足持续回带条件",labelpad=9)
    save(fig,"05_recovery")


def example_figure():
    key="A_V20wave"; base=OUT/"runs"/key; tr=series(base/"preview")
    z=np.genfromtxt(base/"preview/authority.csv",delimiter=",",names=True)
    sg=np.loadtxt(base/"preview/segments.csv",delimiter=",",ndmin=2)
    fig,axs=plt.subplots(4,1,sharex=True,figsize=(10.0,8.3),layout="constrained")
    s=tr["s_truth_m"]; t=tr["t_s"]
    with h5py.File(base/"preview/run.mat") as h:
        vals=h["r/logs/truth/values"][()];time=h["r/logs/truth/t"][()].ravel()
        vx=np.interp(t,time,vals[3])
    for ax in axs:
        for idx in (3,5,11,13):
            st,l=sg[idx,:2];ax.axvspan(st,st+l,color="#e6c27f",alpha=.36,zorder=-2,lw=0)
        for idx in (4,12):
            st,l=sg[idx,:2];ax.axvspan(st,st+l,color="#b4c9cb",alpha=.28,zorder=-2,lw=0)
        ax.grid(axis="y",color="#d2d8dc",lw=.45)
    axs[0].plot(s,vx,color="#284d70",lw=1.6,label="实际车速（预瞄加权闭环）")
    axs[0].axhline(2,ls=":",lw=1.25,color="#805829",label="目标车速")
    axs[0].set_ylabel("车速（m/s）")
    for a in ("mhe","rl","preview"):
        if not (base/a/"series.csv").exists():continue
        ser=series(base/a);axs[1].plot(ser["s_truth_m"],100*ser["ey_truth_m"],color=COL[a],ls=STYLES[a],lw=1.35,label=LABEL[a])
    axs[1].set_ylabel("横向误差（cm）")
    for a in ("half","error","preview"):
        if not (base/a/"authority.csv").exists():continue
        zz=np.genfromtxt(base/a/"authority.csv",delimiter=",",names=True);ss=series(base/a)
        axs[2].plot(ss["s_truth_m"],zz["alpha"],color=COL[a],ls=STYLES[a],lw=1.3,label=LABEL[a])
    axs[2].set(ylim=(-.05,.9),ylabel="RL 权重")
    axs[3].plot(s,np.rad2deg(z["rl_rad"]-z["mpc_feasible_rad"]),lw=1.,color="#4169a0",label="RL 候选与 MPC 候选之差")
    axs[3].plot(s,np.rad2deg(z["applied_rad"]-z["mpc_feasible_rad"]),lw=1.6,color=COL["preview"],label="实际下发与 MPC 候选之差")
    axs[3].set_ylabel("转角差（°）");axs[3].set_xlabel("割台沿参考路径的里程（m）")
    for ax,letter in zip(axs,"abcd"):
        ax.text(.008,.94,"("+letter+")",transform=ax.transAxes,va="top",fontsize=9)
        ax.legend(loc="upper center",bbox_to_anchor=(.52,1.17),ncol=3,fontsize=8.7)
    axs[3].set_xlim(0,max(sg[-1,0]+sg[-1,1],s[-1]))
    save(fig,"02_authority_trace")


def wheel_figure(traces):
    fig,axes=plt.subplots(2,2,figsize=(9.7,5.7),sharex="col",layout="constrained")
    for col,p in enumerate("AB"):
        ref=traces[p+"_V20","preview"]
        sg=ref["seg"];start=sg[1,0]-5;end=sg[5,0]+.4
        for row,field in enumerate(("rolling","ey")):
            ax=axes[row,col]
            for suff,name,color,linestyle in [("V20","参数匹配","#087f73","-"),("V20steer","转向响应变慢","#b64a2d","--")]:
                dat=traces.get((p+"_"+suff,"preview"))
                if dat is None:continue
                use=(dat["s"]>=start)&(dat["s"]<=end)
                ax.plot(dat["s"][use],dat[field][use],label=name,color=color,ls=linestyle,lw=1.65)
                if not dat["complete"] and use[-1]:
                    ax.plot(dat["s"][-1],dat[field][-1],marker="x",ms=6,color=color)
            ax.axvspan(sg[3,0],sg[3,0]+sg[3,1],color="#e6c27f",alpha=.35,zorder=-2,lw=0)
            ax.set(xlim=(start,end),ylabel=["轮角预测误差 RMS（°）","割台横向误差（cm）"][row])
            ax.grid(axis="y",color="#d2d8dc",lw=.45)
            ax.set_title("("+("abcd"[row*2+col])+") 路径 "+p,loc="left",fontsize=11)
            if row:ax.set_xlabel("割台沿参考路径的里程（m）")
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc="outside upper center",ncol=2)
    save(fig,"03_steering_response")


def limit_figure():
    folder=OUT/"runs/A_V20wave/preview"
    sg=np.loadtxt(folder/"segments.csv",delimiter=",",ndmin=2);tr=series(folder)
    z=np.genfromtxt(folder/"authority.csv",names=True,delimiter=",")
    s=tr["s_truth_m"];t=tr["t_s"];ey=100*tr["ey_truth_m"]
    mpc=np.rad2deg(z["mpc_feasible_rad"]);rl=np.rad2deg(z["rl_rad"]);applied=np.rad2deg(z["applied_rad"])
    tol=1e-5;bound=((abs(mpc-32)<=tol)&(abs(rl-32)<=tol))|((abs(mpc+32)<=tol)&(abs(rl+32)<=tol))
    window=(s>=sg[3,0]-4)&(s<=sg[5,0]+2);middle=(s>=sg[4,0])&(s<sg[5,0])
    peak=np.flatnonzero(middle)[np.argmax(abs(ey[middle]))]
    with h5py.File(folder/"run.mat") as h:
        wheel=np.rad2deg(np.interp(t,h["r/logs/truth/t"][()].ravel(),h["r/logs/truth/values"][6,:]))
    fig,axs=plt.subplots(3,1,figsize=(8.2,6.25),layout="constrained",sharex=True)
    for ax in axs:
        for k in np.flatnonzero(window&bound):
            if k+1<len(s):ax.axvspan(s[k],s[k+1],color="#edc678",alpha=.43,lw=0,zorder=-2)
        ax.axvline(sg[4,0],color="#727b80",ls=":",lw=.85)
        ax.grid(axis="y",color="#d0d9dd",lw=.45)
    axs[0].plot(s[window],ey[window],color=COL["preview"],lw=1.8)
    axs[0].plot(s[peak],ey[peak],"o",color=COL["preview"],ms=4)
    axs[0].annotate(f"{ey[peak]:.2f} cm",(s[peak],ey[peak]),xytext=(8,7),textcoords="offset points",color="#863421")
    axs[0].set_ylabel("割台横向误差（cm）")
    for y,color,ls,name in [(mpc,COL["mhe"],"--","MHE-MPC 候选"),(rl,COL["rl"],"-.","RL 候选"),
                             (applied,COL["preview"],"-","实际下发"),(wheel,"#313a40",":","实际轮角")]:
        axs[1].plot(s[window],y[window],color=color,ls=ls,lw=1.55,label=name)
    axs[1].legend(loc="upper center",bbox_to_anchor=(.5,1.20),ncol=4,fontsize=9)
    axs[1].axhline(-32,color="#696f70",lw=.65);axs[1].set_ylabel("后轮转角（°）")
    axs[2].plot(s[window],z["alpha"][window],color=COL["preview"],lw=1.9)
    axs[2].set(ylim=(-.04,.88),ylabel="RL 权重",xlabel="割台沿参考路径的里程（m）",
               xlim=(s[window][0],s[window][-1]))
    for j,ax in enumerate(axs):ax.text(.01,.95,"("+"abc"[j]+")",transform=ax.transAxes,va="top",fontsize=9)
    from matplotlib.patches import Patch
    fig.legend(handles=[Patch(facecolor="#edc678",alpha=.5,label="两个候选同时达到同一转角限值"),
                        Line2D([],[],ls=":",color="#727b80",label="第一段长圆弧入口")],
               loc="outside upper center",ncol=2,fontsize=10)
    save(fig,"04_shared_steering_limit")
    return dict(error_cm=ey[peak],mpc=mpc[peak],rl=rl[peak],weight=z["alpha"][peak])


def publish():
    rows,score,exits,common,pairs,completion,recovery=summarize()
    plan=read(OUT/"protocol.json");sets=groups(plan["scenes"]);configure()
    phase_figure(sets,score);example_figure();recovery_figure(sets["high"],exits)
    wheel_rows,wheel_traces=wheel_diagnostic();wheel_figure(wheel_traces)
    event=limit_figure()
    cn={(r["group"],r["phase"]):r for r in common}
    allpair={(p["group"],p["phase"],p["arm"],p["baseline"]):p for p in pairs}
    status={(s["group"],s["arm"]):s for s in completion}
    rec={(r["group"],r["arm"]):r for r in recovery}
    high=[cn["high",p] for p in ("switch","middle","turn","exit")]
    group_titles=dict(low="0.8、1.0、1.25 m/s 匹配双 Ω",high="2.0 m/s 匹配双 Ω",steer="2.0 m/s 转向响应失配的双 Ω",
                      quarter="1.0 m/s 重载、软胎、转向响应变慢的左右 90° 弯")
    parts=["# 定版 MHE-MPC 与 RL 的首轮融合闭环对照",
        "## 本轮回答的问题",
        "两套控制器都从车辆当前的同一组同步传感器读数，以及上一拍真正下发的转角出发。如果把部分转向权交给 RL，能否在高速双 Ω 的长圆弧上降低误差，同时保住 MHE-MPC 在换向和出弯时的精度？Fixed-MPC 作为独立参照。所有实验使用 18 状态 Plant-Known 和 0.2 s 控制周期。",
        "## 闭环试验",
        "新设两条双 Ω 几何 A、B，半径分别为 5.5073 和 5.7631 m。每条路径在 0.8、1.0、1.25、2.0 m/s 各跑一次，另在 2.0 m/s 分别加入 3000 N 幅值的纵向力波动，或单独改变转向响应。匹配时转向固有频率为 2.217 rad/s、阻尼比为 0.565，失配时分别为 1.5 rad/s 和 0.9。每条路径内部沿用相同起点和种子。另有一对镜像 90° 弯，从 60 cm、10° 车头背离路径起步，载荷增加 2300 kg，轮胎刚度为标定值的 85.45%，转向响应同时变慢。14 个开发工况的几何均已与上一轮 708 个工况去重。两条双 Ω 的几何也已与定版 RL 训练、选模和测试清单中的 155 条记录交叉核对。",
        "六种控制方式各自驾驶车辆并生成自己的闭环轨迹。三套独立对照使用 12 月定版入口和四档共享 PPO15 权重。三个融合分支各自重新运行 MHE 与两个转向候选。10 月的误差权重公式此次配用定版控制器，旧实验的轨迹保留其原版本。",
        "## 每一拍的转向如何决定",
        "实际下发的转角等于 (1−α) × MHE-MPC 候选 + α × RL 候选。两个候选使用同一上一拍实际命令。MHE 的执行器辨识也接收该命令。命令上限为 ±32°，每 0.2 s 最大增量为 3.2°，实际后轮角度上限为 ±33°，命令和实际角速率上限均为 16°/s。",
        md(["融合方式","计算方法"],[
            ["误差加权","沿用论文原公式。初值 0.2，上限 0.8，用最近三拍横向和航向误差的加权 RMS 更新下一拍的 RL 权重。"],
            ["固定各半","两分支健康时各占 0.5，用于检验仅混合动作本身的效果。"],
            ["预瞄加权","按实测车速从 1.25 至 2.0 m/s 把速度系数由 0 线性增至 1。对当前位置与未来 13 个曲率取同向最小值与最大绝对值的比率，遇到零曲率或相反方向时取 0。目标权重为两个系数乘以 0.8，每拍最多上升 0.8/13，可立即下降。"]]),
        "上述三种分配均检查同步测量、参考投影、MHE 可用状态、MPC 求解和 RL 动作。在健康条件不足时，RL 权重取零。两个候选共用相对于上一拍下发命令的可行区间，原始 MPC 候选与投影量均有记录。测量或参考失效时按相同速率限制向零回归。这一初版的预瞄规则使用车速与曲率，尚未建立单个候选动作的未来误差预测。",
        "## 2.0 m/s 匹配双 Ω",
        "以下采用割台跟踪点的真实横向均方根误差，单位 cm。每场先对本阶段的全部采样计算 RMS，再对同组工况等权平均。共同样本要求六种控制方式都完整经过该阶段。上线为起步后的前 6 s，稳定直线为其余直行段扣除出弯恢复窗。双 Ω 每场有两个完整掉头，合计含四段曲率换向和两段中间长圆弧。各出口另取 6 s，完整掉头的指标只含转弯部分。",
        md(["阶段","共同工况"]+[LABEL[a] for a in ARMS],
           [[PHNAME[r["phase"]],f'{r["n"]}/4']+[f"{r[a]:.2f}" for a in ARMS] for r in high]),
        "![两条匹配双 Ω 上四次换向、长圆弧、完整掉头和出弯的逐场误差](figures/01_high_speed.png)",
        "持续回带要求每次出弯后的 6 s 内进入 ±5 cm，并从进入时起保持至窗末至少 1 s。下表的统计单位是单个出口，每条双 Ω 有两个出口。",
        md(["控制方式","持续回到 ±5 cm 的出口"],[[LABEL[a],f'{rec["high",a]["retained"]}/{rec["high",a]["common_exits"]}'] for a in ARMS]),
        "![每个高速出口回到误差带并保持到窗末的时间，灰格表示 6 秒内未满足条件](figures/05_recovery.png)",
        "## 实际分配和实际执行",
        "下图采用事先列在第一位的 A 路径和 3000 N 纵向波动。浅黄色标出四次曲率换向段，灰绿色标出中间长圆弧。各控制器的误差和权重按本车投影到参考路径的里程对齐。底图的两个候选与实际命令全部来自预瞄加权闭环的同一拍。",
        "![实际车速、横向误差、RL 权重和两候选的转角差](figures/02_authority_trace.png)",
    ]
    auth=[]
    for a in MODES:
        for phase in ("switch","middle","exit"):
            vals=[score[i,a,phase] for i in sets["high"] if (i,a,phase) in score]
            auth.append([LABEL[a],PHNAME[phase],len(vals),f'{np.mean([v["alpha"] for v in vals]):.3f}',
                         f'{np.mean([v["correction_deg"] for v in vals]):.3f}'])
    same_limit=[]
    for i in sets["high"]:
        v=score.get((i,"preview","middle"))
        if not v:continue
        same_limit.append([i,v["same_angle_bound_ticks"],v["n"],
                           f'{100*v["same_angle_bound_squared_cm2"]/v["squared_error_cm2"]:.1f}%'])
    parts.extend([md(["融合方式","阶段","完整工况","平均 RL 权重","相对 MPC 候选的平均绝对修正（°）"],auth),
                  "当两个分支在同一拍已要求相同的极限转角时，凸组合的结果也等于这个转角。逐拍检查两个候选同时接近 +32° 或同时接近 −32° 的情况，判定容差为 0.00001°。下表最后一列为这些采样的横向误差平方和占该场两个长圆弧误差平方和的比例。这是发生时刻的统计，不能单独说明到达限位之前的误差成因。",
                  md(["高速匹配工况","两个候选同到转角限位的拍数","长圆弧总拍数","对应的误差平方和占比"],same_limit),
                  f'路径 A 的车速波动试验中，第一段长圆弧的最大绝对偏差为 {abs(event["error_cm"]):.2f} cm。该拍两个候选分别为 {event["mpc"]:.2f}° 和 {event["rl"]:.2f}°，RL 权重为 {event["weight"]:.2f}。',
                  "![长圆弧误差峰值附近，同一车辆状态上的两个候选、实际转角与 RL 权重](figures/04_shared_steering_limit.png)",
                  "比较各闭环抵达同一里程时的车辆状态。下表对匹配高速组两次长圆弧的入口和中点分别取绝对误差，再对各圆弧等权平均。只纳入六种控制方式都达到这两个位置的圆弧。",
                  entry_table(arc_entries(sets["high"])),
                  "## 低中速与失配",
                  md(["组别","阶段","共同工况"]+[LABEL[a] for a in ARMS],
                     [[group_titles[g],PHNAME[p],f'{cn.get((g,p),{}).get("n",0)}/{len(sets[g])}']+
                      ([f'{cn[g,p][a]:.2f}' for a in ARMS] if (g,p) in cn else ["—"]*len(ARMS))
                      for g in ("low","steer","quarter") for p in ("initial","straight","turn","exit")]),
                  "## 运行完成和约束",
                  md(["工况组","每种控制方式运行数"]+[LABEL[a] for a in ARMS],
                     [[group_titles[g],len(sets[g])]+[status[g,a]["complete"] for a in ARMS]
                      for g in ("low","high","steer","quarter")]),
                  md(["控制方式","到达终点","完成且无故障、回退或超限","有回退的运行","有超限的运行"],
                     [[LABEL[a],f'{status["all",a]["complete"]}/14',f'{status["all",a]["clean"]}/14',
                       status["all",a]["fallback_runs"],status["all",a]["constraint_runs"]] for a in ARMS])])
    parts.append("表中“回退”按底层 MPC 求解器采用备用转向步骤计数。权重规则主动将 α 取为零的次数单独记录在逐拍日志中。")
    failures=[r for r in rows if not r["complete"]]
    if failures:
        parts.append(md(["工况","控制方式","提前终止原因","最后记录时刻（s）","已行驶的路径比例"],
                        [[r["id"],LABEL[r["arm"]],"参考投影失效" if r["reason"]=="REFERENCE_INVALID" else r["reason"],
                          f'{r["last_time_s"]:.1f}' if "last_time_s" in r else "—",
                          f'{r["coverage_pct"]:.1f}%' if "coverage_pct" in r else "—"] for r in failures]))
    else:
        parts.append("84 条主试验均到达路径终点。")
    parts.extend(["## 转向响应是否出现了可以观测的变化",
                  "另作一次事后诊断。用同一标定转向模型（2.217 rad/s、阻尼比 0.565）根据上拍已下发命令、上拍实测轮角和后向差分轮角速度预测本拍轮角。本拍测量到达后即可计算偏差。该监测量在这批试验中只作分析，融合权重由上文三种公式独立决定。",
                  "表中只比较每条双 Ω 第一次换向内预测轮角与随后实测轮角的 RMS，单位为度。对比组目标车速均为 2.0 m/s，纵向外力为零。四种路径与车辆组合的每种控制方式分别形成自己的命令序列。",
                  md(["路径","转向执行器设定","控制方式","采样数","轮角一步预测 RMS（°）","换向横向 RMS（cm）"],
                     [[r["id"][0],"转向响应变慢" if "steer" in r["id"] else "参数匹配",LABEL[r["arm"]],r["count"],
                       f'{r["first_switch_wheel_rms_deg"]:.3f}',f'{r["first_switch_tracking_cm"]:.2f}']
                      for r in wheel_rows if r["first_switch_complete"]]),
                  "图中上排为最近五个采样的轮角一步预测误差 RMS，下排为同一预瞄加权闭环的割台横向误差。阴影标识第一次换向，叉号标识该轨迹的最后采样。",
                  "![相同双 Ω 几何和目标车速下，轮角预测偏差与横向跟踪误差](figures/03_steering_response.png)",
                  "## 逐场完整转弯",
                  md(["工况"]+[LABEL[a] for a in ARMS],
                     [[c["id"]]+[f'{score[c["id"],a,"turn"]["cm"]:.2f}' if (c["id"],a,"turn") in score else "窗未完整"
                                  for a in ARMS] for c in plan["scenes"]]),
                  "## 总结"])
    turn=cn["high","turn"];switch=cn["high","switch"];arc=cn["high","middle"];low=cn["low","turn"]
    pair=allpair["high","turn","error","mhe"]
    weight=lambda mode,phase:np.mean([score[i,mode,phase]["alpha"] for i in sets["high"]])
    summaries=[
        f'1. **误差加权最值得继续验证。** 高速完整掉头的误差为 {turn["error"]:.2f} cm，四场均优于 MHE-MPC（{turn["mhe"]:.2f} cm），与独立 RL（{turn["rl"]:.2f} cm）接近。误差加权在 {rec["high","error"]["retained"]}/8 个出口持续回到 ±5 cm，独立 RL 为 {rec["high","rl"]["retained"]}/8。四次换向时，误差加权仍有 {switch["error"]:.2f} cm，MHE-MPC 为 {switch["mhe"]:.2f} cm。',
        f'2. **转向权在什么时候交给 RL，值得单独检验。** 误差加权和预瞄加权在长圆弧的平均 RL 权重非常接近（分别为 {weight("error","middle"):.3f} 和 {weight("preview","middle"):.3f}），长圆弧误差分别为 {arc["error"]:.2f} 和 {arc["preview"]:.2f} cm。两者在换向段的平均权重已明显分开（{weight("error","switch"):.3f} 和 {weight("preview","switch"):.3f}）。进入长圆弧后，一旦两套控制器同时要求同一极限转角，改变当前权重无法改变这拍的命令。下一轮可从同一入弯前状态出发，只改变提前交舵的时刻，在新路径上验证其作用。',
        f'3. **低中速需要保留 MHE-MPC 的精度。** 六个匹配双 Ω 的完整掉头中，MHE-MPC 和预瞄加权均为 {low["mhe"]:.2f} cm，固定各半为 {low["half"]:.2f} cm，误差加权为 {low["error"]:.2f} cm。0.8 和 1.0 m/s 时，预瞄规则实际给 RL 的权重为零。这四条轨迹的横向误差和转角命令逐拍与独立 MHE-MPC 相同。',
        '4. **高速转向响应失配是这六种方式的共同失败工况。** 在 A、B 两条路径上改变转向固有频率和阻尼后，各控制方式均在行至约 26% 时失去有效参考投影。标定转向模型的一步轮角预测在第一次换向时已出现较大偏差，其对不同车辆和工况的诊断能力还需要独立验证。'
    ]
    assert pair["wins"]==pair["n"]==4
    parts.extend(summaries)
    parity=read(OUT/"parity.json");audit=read(OUT/"verification.json")
    worst=max(x["differences"]["ey_truth_m"] for x in parity["rows"])
    parts.extend([f'两条既有路径上分别强制 α=0 和 α=1，共四次独立接线复验。与相应定版单控制器原轨迹相比，最大横向差为 {100*worst:.3g} cm。另对主试验中 {audit["verified_actions"]:,} 个融合动作独立重建全部 22 个观测、PPO 动作和实际权重，权重复算最大差为 {audit["max_alpha_error"]:.2g}。阶段归属和误差沿用前一轮全场景评分。该批为两条新双 Ω 几何和一对 90° 镜像路径的开发试验。',
                 '[试验登记](protocol.json) · [端点对照](parity.json) · [逐场分阶段成绩](phase_scores.csv) · [两两配对结果](paired.csv) · [每次出弯恢复](exit_events.csv) · [长圆弧入口与中点状态](middle_entry_states.csv) · [轮角预测诊断](first_switch_wheel_prediction.csv) · [预瞄加权与 MHE 的原轨迹差异](preview_mhe_traces.csv) · [全部运行与原始轨迹指纹](runs.csv) · [独立复算记录](verification.json)'])
    (OUT/"结果报告.md").write_text("\n\n".join(parts)+"\n")
    print("Wrote paired report and figures.",flush=True)


def entry_table(records):
    index={(r["id"],r["turn"],r["arm"],r["mark"]):r for r in records}
    common=[(i,n) for i,n in sorted({(r["id"],r["turn"]) for r in records})
            if all((i,n,a,k) in index for a in ARMS for k in ("entry","middle"))]
    rows=[]
    for arm in ARMS:
        values=[]
        for pos,field in [("entry","lateral_cm"),("entry","heading_deg"),("middle","lateral_cm")]:
            values.append(f'{np.mean([abs(index[i,n,arm,pos][field]) for i,n in common]):.2f}')
        rows.append([LABEL[arm],len(common),*values])
    return md(["控制方式","共同圆弧数","入口横偏（cm）","入口航向偏差（°）","圆弧中点横偏（cm）"],rows)


if __name__=="__main__":
    publish()
