"""Plot native held-out episode scores at the actual accumulated training steps."""
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import MaxNLocator, StrMethodFormatter
import numpy as np

from cumulative import OUT, ROOT, SEEDS, FAMILIES, read
sys.path.insert(0,str(ROOT/"tests/joint_mismatch_online"))
from learning_plots import setup

LABEL = {"fusion":"融合 RL","rl":"独立 RL"}
COLOR = {"fusion":"#11675d","rl":"#ab4a23"}
ROUTE = {"E1_O":"连续双 Ω · 2.0 m/s","E2_R":"右转 90° · 1.25 m/s"}
INK = "#20353b"

def trace(ax, rows, lookup, kind, cid, metric):
    color = COLOR[kind]
    base = next(q for q in rows if q["checkpoint"]==0)
    for seed in SEEDS:
        values = [base]+sorted([q for q in rows if q["seed"]==seed],key=lambda q:q["checkpoint"])
        xs = [q["steps_before"] for q in values]
        ys = [np.nan if q[metric] is None else q[metric] for q in values]
        ax.plot(xs,ys,color=color,lw=.85,alpha=.34,marker=".",ms=3.7,zorder=2)
        if metric=="episode_score":
            failed=[q for q in values if not q["complete"]]
            ax.scatter([q["steps_before"] for q in failed],[q[metric] for q in failed],marker="x",
                       s=21,color="#ac3e3b",linewidths=1.15,zorder=4)
    cells = [lookup[kind,c,cid] for c in (0,2,4)]
    x = np.array([c["steps_mean"] for c in cells])
    field,spread = ("score_mean","score_sd") if metric=="episode_score" else ("rms_mean_cm","rms_sd_cm")
    y = np.array([np.nan if c[field] is None else c[field] for c in cells])
    sd = np.array([c[spread] or 0 for c in cells])
    ax.fill_between(x,y-sd,y+sd,color=color,alpha=.13,linewidth=0,zorder=1)
    ax.plot(x,y,color=color,lw=2.1,marker="o",ms=5,markeredgecolor="white",markeredgewidth=.7,zorder=3)
    ax.yaxis.set_major_locator(MaxNLocator(nbins=5,prune=None))
    ax.yaxis.set_major_formatter(StrMethodFormatter("{x:g}"))
    ax.xaxis.set_major_locator(MaxNLocator(nbins=5,integer=True))
    ax.set_ylim(ax.get_ylim()[0]-.04*np.ptp(ax.get_ylim()),ax.get_ylim()[1]+.04*np.ptp(ax.get_ylim()))
    ax.set_xlim(-.035*x[-1],1.085*max(c["steps_max"] for c in cells))
    ax.grid(axis="y",color="#dce3e2",lw=.75)

def sheet(data, metric, dest):
    physical = metric=="whole_cm"
    fig, axes = plt.subplots(2,2,figsize=(10.1,7.2))
    fig.subplots_adjust(left=.099,right=.976,top=.812,bottom=.16,wspace=.22,hspace=.56)
    title = "割台全程横向 RMS" if physical else "留出路径上的整趟任务回报"
    fig.text(.099,.963,title,fontsize=19,weight="bold",va="top")
    fig.text(.099,.892,"从同一 PPO15 出发，检查点设在第 0、2、4 趟作业后。",fontsize=10.5,color="#4c6267")
    lookup = {(c["family"],c["checkpoint"],c["scene"]):c for c in data["cells"]}
    keys = list(ROUTE)
    for ir,kind in enumerate(FAMILIES):
        for ic,cid in enumerate(keys):
            ax=axes[ir,ic]
            ax.set_title(f"{LABEL[kind]}  /  {ROUTE[cid]}",loc="left",fontsize=12,weight="bold",pad=7,color=COLOR[kind])
            rows=[q for q in data["runs"] if q["role"]=="evaluation" and q["family"]==kind and q["id"]==cid]
            trace(ax,rows,lookup,kind,cid,metric)
            ax.set_ylabel("全程 RMS（cm）" if physical else "整趟回报")
            if ir==1:ax.set_xlabel("累计训练交互步数")
            if physical:
                c=lookup[kind,4,cid]
                ax.text(.98,-.19,f"末次完成 {c['complete']}/{c['n']}",transform=ax.transAxes,ha="right",size=8.5,color="#586a6c")
    handles=[Line2D([],[],color="#3f5053",lw=2,marker="o",label="检查点均值"),
             Line2D([],[],color="#9eaaaa",lw=1,marker=".",label="单个训练种子"),
             Patch(facecolor="#cfd9d7",label="种子间 ±1 标准差")]
    if not physical and any(not q["complete"] for q in data["runs"] if q["role"]=="evaluation"):
        handles.append(Line2D([],[],color="#ac3e3b",marker="x",ls="none",label="提前终止"))
    fig.legend(handles=handles,loc="upper right",bbox_to_anchor=(.983,.983),frameon=False,ncol=2,
               fontsize=8.7,columnspacing=1.05,handlelength=1.6)
    note = "RMS 越低，割台越贴近路径。仅对到达终点的运行计算全程 RMS。" if physical else "回报越高越好。每次评估从同一起点发车，提前终止按预登记规则扣分。"
    fig.text(.099,.062,note,fontsize=9.6,color="#374f54")
    fig.text(.099,.025,"细线使用各自的实测步数，粗线按相同训练趟数取均值。各面板独立纵轴。",fontsize=9,color="#596c70")
    fig.savefig(dest/(title+".png"),dpi=185,facecolor="white")
    if not physical:
        fig.savefig(dest/"episode_scores.pdf",facecolor="white")
    plt.close(fig)

def main():
    setup()
    data=read(OUT/"scores/summary.json")
    dest=OUT/"figures";dest.mkdir(exist_ok=True)
    for metric in ("episode_score","whole_cm"):
        sheet(data,metric,dest)

if __name__=="__main__":main()
