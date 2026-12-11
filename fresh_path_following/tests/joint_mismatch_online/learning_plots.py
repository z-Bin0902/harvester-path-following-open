"""Publication figures for logged PPO objectives, cross-fitted values and measured returns."""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
import numpy as np

BLUE="#245b8c"
ORANGE="#b6512c"
GREEN="#00826a"
INK="#182c3a"
SOFT="#596c77"
GRID="#dfe6e8"
FAMILY={"rl_online":("独立 RL",ORANGE,"--","^"),"fusion_online":("融合 RL",GREEN,"-","o")}
ROUTES={"L":"左转 90°","R":"右转 90°","S":"S 弯","O":"连续双 Ω"}


def setup():
    font_path=Path("/System/Library/Fonts/Supplemental/Arial Unicode.ttf")
    font_manager.fontManager.addfont(font_path)
    plt.rcParams.update({"font.family":font_manager.FontProperties(fname=font_path).get_name(),
        "font.size":11,"axes.unicode_minus":False,"pdf.fonttype":42,"axes.spines.top":False,
        "axes.spines.right":False,"axes.edgecolor":"#8998a0","axes.labelcolor":INK,
        "text.color":INK,"xtick.color":SOFT,"ytick.color":SOFT,"axes.axisbelow":True})


def sheet(title,subtitle):
    fig,axes=plt.subplots(1,3,figsize=(14.3,5.2),gridspec_kw={"width_ratios":[1,1,1.18]})
    fig.subplots_adjust(left=.065,right=.985,top=.755,bottom=.275,wspace=.31)
    fig.text(.065,.951,title,va="top",size=21,weight="bold")
    fig.text(.065,.853,subtitle,va="top",size=11.5,color=SOFT)
    for ax in axes:ax.grid(axis="y",color=GRID,lw=.75)
    return fig,axes


def title(ax,label):
    ax.set_title(label,loc="left",fontsize=12.2,fontweight="bold",pad=12)


def round_axis(ax):
    ax.set_xlabel("PPO 更新轮次")
    ax.set_xlim(.6,20.4);ax.set_xticks([1,5,10,15,20])
    ax.axvline(15,color="#84959e",lw=.9,ls=":",zorder=0)


def round_points(ax,k,y,color,label,marker="o",offset=0.):
    ax.plot(k+offset,y,color=color,ls="",marker=marker,ms=4.5,label=label)
    ax.plot(15+offset,y[14],marker=marker,ms=7.2,mfc="white",mec=color,mew=1.8,ls="",zorder=5)


def legend(ax):
    ax.legend(loc="upper center",bbox_to_anchor=(.5,-.22),frameon=False,ncol=2,fontsize=10,
              columnspacing=1.2,handlelength=2.1,handletextpad=.45)


def window_lines(ax,points,ends,scene,key,period,annotate=False):
    latest=max(ends[scene,arm]["logical_time_s"] for arm in FAMILY)
    for arm,(label,color,style,marker) in FAMILY.items():
        data=[r for r in points if r["scene"]==scene and r["arm"]==arm]
        clock=np.arange(period,latest+1e-8,period)
        values=np.full(len(clock),np.nan)
        for row in data:
            i=round(row["time_s"]/period)-1
            assert abs(clock[i]-row["time_s"])<1e-8
            values[i]=row[key]
        line=style if key=="mean_observed_window_return" else ""
        ax.plot(clock,values,color=color,ls=line,lw=1.6,marker=marker,ms=4.4,
                markeredgewidth=.7,mfc="white" if arm=="rl_online" else color,label=label)
        end=ends[scene,arm]
        if not end["complete"]:
            ax.axvline(end["logical_time_s"],color=color,ls=":",lw=.95,alpha=.8)
            if annotate:
                ax.text(end["logical_time_s"]+1.5,.75,f'{label} 于 {end["logical_time_s"]:.1f} s 终止',
                        transform=ax.get_xaxis_transform(),fontsize=9,color=color,va="top",
                        bbox={"facecolor":"white","edgecolor":"none","pad":1.2,"alpha":.88})
    ax.axhline(0,lw=.8,color="#71828b",zorder=0)
    ax.set_xlim(0,latest+1.5)


def primary(pages,dest,rounds,example,plan,points,ends):
    k=np.array([r["update_round"] for r in rounds])
    def field(name):return np.array([r[name] for r in rounds])
    scene=plan["plot_route"]+"_gap";period=plan["learner"]["window"]*.2
    fig,axes=sheet("损失函数曲线","离线训练共 20 轮，每轮使用 6 条新轨迹。右图取第一轮高速双 Ω 联合失配。")
    a,b,c=axes
    title(a,"离线训练 · 每批策略损失")
    a.vlines(k,field("actor_loss_after"),field("actor_loss_before"),color="#abc4d6",lw=1.4)
    round_points(a,k,field("actor_loss_after"),BLUE,"更新后")
    a.axhline(0,color=SOFT,lw=1,ls="--",label="更新前 ≈ 0")
    a.set_ylabel("PPO 裁剪策略损失");round_axis(a);legend(a)
    title(b,"离线训练 · 价值函数拟合")
    b.set_yscale("log")
    round_points(b,k,field("critic_regularized_fit_loss"),BLUE,"五条轨迹拟合",offset=-.12)
    round_points(b,k,field("critic_holdout_mse"),ORANGE,"批内留一误差","s",.12)
    b.set_ylabel("损失 / 均方误差（对数刻度）")
    b.annotate("第 6 轮有一趟失效",(6,field("critic_holdout_mse")[5]),xytext=(8.1,2.9e4),
               arrowprops=dict(arrowstyle="-",color=SOFT,lw=.8),fontsize=9,color=SOFT)
    round_axis(b);legend(b)
    title(c,"作业内更新 · 策略损失")
    window_lines(c,points,ends,scene,"actor_loss_after",period,annotate=True)
    c.set_ylabel("更新后的策略损失");c.set_xlabel("本趟作业时间（s）");legend(c)
    fig.text(.065,.034,"左图每轮的零线来自当批优势中心化，训练器只保留当批目标提高的更新。离线图的空心点标记第 15 轮。",fontsize=10,color=SOFT)
    fig.savefig(dest/"损失函数曲线.png",dpi=185)
    pages.savefig(fig);plt.close(fig)

    fig,axes=sheet("价值函数曲线与作业内实测回报","离线 PPO 用同批另外五条轨迹估计当前状态的价值。在线策略使用 4 秒窗内实测折扣回报。")
    a,b,c=axes
    title(a,"离线训练 · 起点状态价值")
    a.set_yscale("symlog",linthresh=10,linscale=1.7)
    a.set_yticks([-300,-100,-30,-10,-5,0],["−300","−100","−30","−10","−5","0"])
    a.set_ylim(-370,0.8)
    round_points(a,k,field("critic_start_value"),BLUE,"价值估计",offset=-.12)
    round_points(a,k,field("realized_start_target"),ORANGE,"实测回报","s",.12)
    a.set_ylabel("起点价值（每轮 6 趟均值）");round_axis(a);legend(a)
    title(b,"第 15 轮训练数据 · 一趟双 Ω")
    b.plot(example["t"],example["value"],color=BLUE,lw=1.7,label="价值估计")
    b.plot(example["t"],example["target"],color=ORANGE,ls="--",lw=1.55,label="实测回报")
    b.set_xlim(0,example["t"][-1]);b.set_xlabel("本趟训练时间（s）");b.set_ylabel("状态价值 / 后续回报")
    b.axhline(0,lw=.75,color="#71828b",zorder=0);legend(b)
    title(c,"联合失配作业 · 窗内实测回报")
    window_lines(c,points,ends,scene,"mean_observed_window_return",period,annotate=True)
    c.set_ylabel("有效动作的平均折扣回报");c.set_xlabel("本趟作业时间（s）");legend(c)
    fig.text(.065,.034,"左图在 −10 以下采用对数刻度。中图按该趟剩余路程计算回报。右图在线只更新策略，点值取自每次更新前已观察到的回报。",fontsize=10,color=SOFT)
    fig.savefig(dest/"价值与回报曲线.png",dpi=185)
    pages.savefig(fig);plt.close(fig)


def all_scenes(pages,plan,points,ends,cond):
    scenes=[c for c in plan["scenes"] if c["condition"]==cond]
    fig,axes=plt.subplots(len(scenes),2,figsize=(10.9,13.1))
    fig.subplots_adjust(left=.105,right=.975,top=.89,bottom=.06,hspace=.68,wspace=.22)
    name="联合失配" if cond=="gap" else "匹配基准"
    fig.suptitle(name+"下六条路径的作业内更新",x=.105,y=.985,ha="left",size=19,weight="bold")
    fig.text(.105,.95,"每行叠画独立 RL 与融合 RL 在同一工况的两趟作业。彩色竖点线标记因参考失效而终止的时刻。",size=11,color=SOFT)
    handles=[Line2D([],[],color=col,ls=ls,marker=mk,label=lab,ms=5,lw=1.6) for lab,col,ls,mk in FAMILY.values()]
    fig.legend(handles=handles,loc="upper right",bbox_to_anchor=(.973,.985),frameon=False,ncol=2,fontsize=11)
    fig.text(.105,.92,"PPO 策略损失（更新后）",size=12.5,fontweight="bold")
    fig.text(.59,.92,"4 秒窗内实测折扣回报（有效动作均值）",size=12.5,fontweight="bold")
    for j,scene in enumerate(scenes):
        route=scene["route"];label=f'第{scene["round"]}轮　{ROUTES[route[-1]]}　{scene["speed_mps"]:g} m/s'
        for ax,metric in zip(axes[j],("actor_loss_after","mean_observed_window_return")):
            window_lines(ax,points,ends,scene["id"],metric,plan["learner"]["window"]*.2)
            ax.grid(axis="y",color=GRID,lw=.65);ax.tick_params(labelsize=9)
        axes[j,0].set_title(label,loc="left",fontsize=10.4,color=INK,pad=4)
    for ax in axes[-1]:ax.set_xlabel("本趟作业时间（s）")
    pages.savefig(fig);plt.close(fig)


def assessment(pages, dest, development, episodes):
    fig = plt.figure(figsize=(12.4,6.65))
    grid = fig.add_gridspec(2, 2, width_ratios=(1,1.25), left=.082, right=.972,
                            top=.77, bottom=.18, wspace=.55, hspace=.60)
    policy = fig.add_subplot(grid[0,0])
    tracking = fig.add_subplot(grid[1,0], sharex=policy)
    critic = fig.add_subplot(grid[:,1])
    fig.text(.082,.945,"PPO 的任务回报、跟踪误差与价值预测",va="top",size=21,weight="bold")
    fig.text(.082,.875,"左列使用同一组 36 个选模工况。右图逐趟核对第 6 轮训练中的价值预测与实际结局。",va="top",size=11,color=SOFT)

    steps = sorted({row["update_round"] for row in development})
    cohorts = [[r for r in development if r["update_round"] == step] for step in steps]
    assert all(len(batch) == 36 and all(r["whole_sensor_rms_cm"] is not None for r in batch) for batch in cohorts)
    for ax, key in ((policy,"task_return"), (tracking,"whole_sensor_rms_cm")):
        means = [np.mean([row[key] for row in batch]) for batch in cohorts]
        ax.axhline(means[0], color="#a3afb6", ls="--", lw=1)
        ax.plot(steps, means, color=BLUE, marker="o", ls="", ms=6)
        ax.plot(15, means[steps.index(15)], marker="o", mfc="white", mec=GREEN, mew=2.2, ms=9)
        for x, value in zip(steps, means):
            label = f"{value:.2f}".replace("-", "−")
            ax.annotate(label, (x, value), xytext=(0, 7), textcoords="offset points",
                        ha="center", fontsize=10.5, color=GREEN if x == 15 else INK)
        ax.grid(axis="y", color=GRID, lw=.75)
    title(policy, "分段加权任务回报（越高越好）")
    policy.set(ylabel="归一化回报", ylim=(-12,-5.7), yticks=[-12,-10,-8,-6])
    policy.tick_params(labelbottom=False)
    title(tracking, "全程横向跟踪误差（越低越好）")
    tracking.set(xlabel="已完成的 PPO 更新轮数", ylabel="传感器横偏 RMS（cm）",
                 xlim=(-2,22), ylim=(10.7,15.1), yticks=[11,12,13,14,15], xticks=steps)
    tracking.set_xticklabels(["0","5","10","15（定版）","20"])

    batch = [ep for ep in episodes if ep["update_round"] == 6]
    y = np.arange(len(batch))[::-1]
    actual = np.array([ep["realized_start_target"] for ep in batch])
    estimate = np.array([ep["critic_start_value"] for ep in batch])
    waves = {"B":"无波动外力", "W1":"弱波动", "W2":"强波动"}
    labels = [f'{ep["speed_mps"]:g} m/s · {waves[ep["wave"]]}' for ep in batch]
    title(critic, "第 6 轮的起点价值预测与实测回报")
    critic.hlines(y, np.minimum(estimate,actual), np.maximum(estimate,actual), color="#b9c7cd", lw=2)
    critic.scatter(estimate, y, marker="o", facecolor="white", edgecolor=BLUE, lw=1.7,
                   s=56, zorder=3, label="价值预测")
    critic.scatter(actual, y, marker="D", color=ORANGE, s=36, zorder=3, label="实测回报")
    for i, ep in enumerate(batch):
        if ep["complete"]:
            continue
        labels[i] += "（失效）"
        for val, color in ((estimate[i],BLUE), (actual[i],ORANGE)):
            critic.annotate(f"{val:.2f}".replace("-","−"), (val,y[i]), (0,8),
                            textcoords="offset points", ha="center", color=color, fontsize=10)
    critic.set(yticks=y, yticklabels=labels, ylim=(-.55,len(y)-.19),
               xticks=[-900,-600,-300,0], xlim=(-1010,75), xlabel="起点风险调整回报")
    critic.spines["left"].set_visible(False)
    critic.tick_params(axis="y", length=0, labelsize=10, pad=6)
    critic.grid(axis="x",color=GRID,lw=.75)
    critic.legend(loc="lower right",bbox_to_anchor=(1.0,-.21),frameon=False,ncol=2,fontsize=10)
    fig.text(.082,.035,"左列各点均为 36 趟仿真等权均值，虚线为 PPO 开始前的水平。右图的实测回报包含训练中规定的失败惩罚。",fontsize=10,color=SOFT)
    fig.savefig(dest / "固定工况回报与价值误差.png", dpi=185)
    pages.savefig(fig)
    plt.close(fig)


def render(dest,rounds,example,plan,points,ends,development,episodes):
    setup()
    with PdfPages(dest/"损失与价值曲线.pdf",metadata={"Title":"RL 策略损失、状态价值与作业内回报"}) as pages:
        primary(pages,dest,rounds,example,plan,points,ends)
        for condition in ("gap","nom"):
            all_scenes(pages,plan,points,ends,condition)
        assessment(pages,dest,development,episodes)
