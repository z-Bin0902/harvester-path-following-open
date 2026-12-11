"""Render the phase comparisons, restored-entry contrasts and pre-turn steering history."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.lines import Line2D
import numpy as np

from paired_launch import OUT, read
from baseline_score import csv_rows, series
from figures import style, axes_style, BC, RL, INK

TEAL="#238779"; BROWN="#AB572B";GRAY="#87969B"


def baseline():
    data=csv_rows(OUT/"paired_gains_mm.csv")
    fig,axs=plt.subplots(1,2,figsize=(9.0,4.05))
    fig.subplots_adjust(left=.08,right=.985,top=.79,bottom=.24,wspace=.25)
    for ax,side,cmp,title in zip(axs,("R","L"),("fixed","m_s04"),
                    ("(a) 右弯  ·  R06 对 Fixed-MPC","(b) 左弯  ·  R06 对原 M-s04")):
        axes_style(ax);ax.axhline(0,color=INK,lw=.9)
        labels=[]
        for i,(key,label) in enumerate(zip(("initial","straight","arc","exit"),("上线","稳定直线","纯圆弧","出弯 6 s"))):
            g=[v for v in data if v["side"]==side and v["comparator"]==cmp and v["phase"]==key]
            v=np.array([float(r["gain_mm"]) for r in g])
            labels.append(label+"\n"+f"{sum(v>0)} / 12")
            for speed,mark,col,offset in ((.9,"o",BC,-.12),(1.15,"^",BROWN,.12)):
                obs=[float(r["gain_mm"]) for r in g if float(r["speed_mps"])==speed]
                ax.scatter(i+offset+np.linspace(-.055,.055,len(obs)),obs,c=col,marker=mark,s=27,alpha=.75,lw=.3,edgecolors="white",zorder=3)
            ax.scatter(i,np.mean(v),c=INK,s=52,marker="D",lw=.6,edgecolors="white",zorder=5)
        ax.set(xlim=(-.45,3.45),xticks=range(4),xticklabels=labels);ax.set_title(title,loc="left",pad=9)
        ax.set_ylabel("基线减 R06 的横向 RMS (mm)");ax.set_xlabel("阶段及 R06 改善场数",labelpad=7)
    fig.legend(handles=[Line2D([],[],color=BC,marker="o",ls="",label="0.90 m/s"),Line2D([],[],color=BROWN,marker="^",ls="",label="1.15 m/s"),
                        Line2D([],[],color=INK,marker="D",ls="",label="12 场等权均值")],
               loc="upper center",bbox_to_anchor=(.52,.99),ncol=3,columnspacing=2.1)
    return fig


def cross():
    e=read(OUT/"entry_summary.json")["effects"];front=e["arc0_60"]
    fig,axs=plt.subplots(1,2,figsize=(9.35,4.15),gridspec_kw={"width_ratios":[1,1.52]})
    fig.subplots_adjust(left=.14,right=.98,bottom=.24,top=.80,wspace=.42)
    ax=axs[0]; vals=np.array([[front["bc_state_bc_actor_cm"],front["bc_state_r06_actor_cm"]],
                              [front["r06_state_bc_actor_cm"],front["r06_state_r06_actor_cm"]]])
    cmap=LinearSegmentedColormap.from_list("state_error",["#F3F7F5","#518F84"])
    ax.imshow(vals,aspect="auto",cmap=cmap,vmin=3.,vmax=3.8)
    for i,j in np.ndindex(2,2):
        ax.text(j,i,f"{vals[i,j]:.3f} cm",ha="center",va="center",fontsize=12,color=INK)
    ax.set(xticks=[0,1],xticklabels=["纯模仿","R06"],yticks=[0,1],yticklabels=["纯模仿","R06"],ylabel="入弯状态来源",xlabel="入弯后接手策略")
    ax.set_title("(a) 前 60° 横向 RMS",loc="left",pad=12)
    ax.tick_params(length=0);ax.set_xticks([.5],minor=True);ax.set_yticks([.5],minor=True)
    ax.grid(which="minor",color="white",linewidth=2);ax.tick_params(which="minor",length=0)
    for s in ax.spines.values():s.set_visible(False)
    ax=axs[1];y=np.arange(4)
    for delta,k,color,label in [(-.16,"state_effect_mm",TEAL,"入弯状态"),(.16,"actor_effect_mm",BROWN,"入弯后动作")]:
        xs=[e[p][k] for p in ("arc0_60","arc0_30","arc30_60","arc60_90")]
        ax.barh(y+delta,xs,height=.28,color=color,label=label,zorder=2)
        for xx,yy in zip(xs,y+delta):
            ax.text(xx+(.22 if xx>=0 else -.22),yy,f"{xx:+.2f}",ha="left" if xx>=0 else "right",va="center",fontsize=8)
    ax.set(yticks=y,yticklabels=["前 60°","0–30°","30–60°","60–90°"],xlabel="强化优化引起的 RMS 变化 (mm)",xlim=(-14.5,9))
    ax.invert_yaxis();ax.axvline(0,color=INK,lw=.9);ax.spines[["top","right"]].set_visible(False)
    ax.grid(axis="x",color="#DFE5E6",lw=.7);ax.set_axisbelow(True);ax.set_title("(b) 状态和动作对误差的贡献",loc="left",pad=12)
    fig.legend(*ax.get_legend_handles_labels(),loc="upper center",bbox_to_anchor=(.74,.99),ncol=2)
    return fig


def approach():
    rows=csv_rows(OUT/"approach_ticks.csv");summ=csv_rows(OUT/"approach_tick_summary.csv")
    fig,axs=plt.subplots(1,3,figsize=(10.4,3.95))
    fig.subplots_adjust(left=.075,right=.987,top=.84,bottom=.22,wspace=.35)
    times=np.array([float(r["t_rel_s"]) for r in summ])
    for ax in axs:
        axes_style(ax);ax.set_xlim(-2.65,.05);ax.set_xticks([-2.6,-2,-1.2,-.6,0]);ax.axhline(0,color="#829298",lw=.7)
        ax.set_xlabel("相对入弯首拍的时间 (s)")
    for arm,col,label in (("bc13",BC,"纯模仿"),("r06",RL,"R06")):
        g=[r for r in rows if r["donor"]==arm]
        for k,ls,channel in (("cmd_deg","-","命令"),("wheel_deg","--","实轮")):
            vals=[np.mean([float(r[k]) for r in g if int(r["relative_tick"])==tick]) for tick in range(-13,1)]
            axs[0].plot(times,vals,c=col,ls=ls,lw=1.75,label=label+" · "+channel)
    axs[0].set_title("(a) 转向命令与实际轮角",loc="left");axs[0].set_ylabel("沿目标转向的角度 (°)")
    axs[0].legend(fontsize=7.6,loc="upper left",labelspacing=.15,handlelength=2)
    for ax,curves,title,ylabel in [(axs[1],(("cmd_deg",BC,"命令","-"),("wheel_deg",TEAL,"实轮","--")),
                                    "(b) 两条原轨迹的差值","R06 减纯模仿 (°)"),
            (axs[2],(("matched_bc_obs_deg",BC,"纯模仿观测","-"),("matched_r06_obs_deg",RL,"R06 观测","--")),
             "(c) 相同观测下的转向增量","R06 减纯模仿 (°/拍)")]:
        for key,col,label,ls in curves:
            mean=[float(r[key]) for r in summ];lo=[float(r[key+"_min"]) for r in summ];hi=[float(r[key+"_max"]) for r in summ]
            ax.fill_between(times,lo,hi,color=col,alpha=.11,lw=0)
            ax.plot(times,mean,c=col,ls=ls,lw=1.8,marker="o",ms=2.4,label=label)
        ax.set_title(title,loc="left");ax.set_ylabel(ylabel);ax.legend(loc="lower left",fontsize=8,handlelength=2.1)
    return fig


def example():
    # First right-turn, high-speed case in the fixed protocol order.
    c=next(c for c in read(OUT/"protocol.json")["cases"] if c["side"]=="R" and c["speed_mps"]==1.15)
    fig,axs=plt.subplots(1,2,figsize=(8.9,3.65))
    fig.subplots_adjust(left=.085,right=.98,bottom=.20,top=.72,wspace=.30)
    for donor,col in (("bc13",BC),("r06",TEAL)):
        for actor,ls in (("bc13","-"),("r06","--")):
            data=series(OUT/"branches"/(c["case_id"]+"_"+donor+"_to_"+actor))
            theta=np.rad2deg((data["s_truth_m"]-c["lead_in_m"])/c["R_m"]);keep=theta<90
            for ax,v in zip(axs,(100*data["ey_truth_m"],np.rad2deg(data["delta_rad"]))):
                ax.plot(theta[keep],v[keep],color=col,ls=ls,lw=1.8)
    for ax,ylabel,title in zip(axs,("有符号横向误差 (cm)","实际后轮角 (°)"),("(a) 割台轨迹","(b) 转向执行器")):
        axes_style(ax);ax.set(xlim=(0,90),xticks=[0,15,30,45,60,75,90],xlabel="弧段已转过的角度 (°)",ylabel=ylabel)
        for cutoff in (30,60):ax.axvline(cutoff,color="#A8B7B8",ls=":",lw=.9)
        ax.set_title(title,loc="left")
    fig.suptitle("5.40 m 半径右弯，1.15 m/s，起步横偏 −30 cm、航向偏差 +5°",y=.99,fontsize=11.5)
    legend=[Line2D([],[],color=BC,lw=2.5,label="纯模仿入弯状态"),Line2D([],[],color=TEAL,lw=2.5,label="R06 入弯状态"),
            Line2D([],[],color=INK,lw=1.8,label="纯模仿接手"),Line2D([],[],color=INK,lw=1.8,ls="--",label="R06 接手")]
    fig.legend(handles=legend,loc="upper center",bbox_to_anchor=(.53,.92),ncol=4,columnspacing=1.5,fontsize=9)
    return fig


if __name__=="__main__":
    style()
    folder=OUT/"figures";folder.mkdir(exist_ok=True)
    charts=[("01_paired_baselines",baseline()),("02_entry_crossover",cross()),
            ("03_preview_to_entry",approach()),("04_example_branches",example())]
    with PdfPages(folder/"frozen_baselines_and_entry.pdf",metadata={"Title":"冻结控制器同场基线与入弯交叉复验"}) as pdf:
        for filename,fig in charts:
            fig.savefig(folder/(filename+".png"),dpi=300,facecolor="white")
            pdf.savefig(fig,facecolor="white");plt.close(fig)
