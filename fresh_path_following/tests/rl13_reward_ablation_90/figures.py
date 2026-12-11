"""Generate publication figures from completed paired evaluations."""
import csv

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.colors import LinearSegmentedColormap, Normalize
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import MaxNLocator
import numpy as np

from launch import ARMS, OUT, read
from score import PHASES, series

NAMES = ("上线", "稳定直线", "纯圆弧", "出弯后 6 s")
POSTURES = {"small_toward":"30 cm 朝向", "large_toward":"60 cm 朝向", "large_away":"60 cm 背离"}
BC, RL, INK, GRID = "#326386", "#B74D2E", "#202C31", "#DCE3E5"
ACQUIRE, ARC, EXIT = "#E9EEF4", "#DDECE7", "#F4E9D5"


def style():
    font_manager.fontManager.addfont("/System/Library/Fonts/Supplemental/Arial Unicode.ttf")
    plt.rcParams.update({"font.family":["DejaVu Sans","Arial Unicode MS"],
                         "axes.unicode_minus":False,"font.size":10,"axes.labelsize":10,
                         "xtick.labelsize":9,"ytick.labelsize":9,"axes.titlesize":12,
                         "axes.titleweight":"normal","pdf.fonttype":42,"ps.fonttype":42,
                         "axes.edgecolor":"#8A979D","axes.labelcolor":INK,"xtick.color":INK,
                         "ytick.color":INK,"text.color":INK,"legend.frameon":False,"axes.linewidth":.75})


def axes_style(ax):
    ax.spines[["top","right"]].set_visible(False)
    ax.grid(axis="y",color=GRID,linewidth=.7,zorder=0)
    ax.set_axisbelow(True)
    ax.tick_params(length=3,pad=3)


def stage_figure(pairs, total):
    fig, axes = plt.subplots(1,4,figsize=(9.0,3.65))
    fig.subplots_adjust(left=.075,right=.985,top=.79,bottom=.24,wspace=.33)
    for i,(ax,p,limit) in enumerate(zip(axes,PHASES,(70,6.2,4.55,3.12))):
        key=p+"_rms_cm"
        stat=total[key]
        for row in pairs:
            # Matched offset on both ends preserves visual pairing across all 24 scenarios.
            shift=(int(row["pair_number"])-6.5)*.010+(.035 if row["side"]=="L" else -.035)
            values=[float(row[a+"_"+key]) for a in ARMS]
            x=np.array([0,1])+shift
            ax.plot(x,values,color="#B8C3C7",alpha=.76,lw=.7,zorder=1)
            ax.scatter(x,values,color=[BC,RL],alpha=.65,s=11,lw=0,zorder=2)
        means=[stat[a] for a in ARMS]
        ax.plot([0,1],means,c=INK,lw=2.0,zorder=3)
        ax.scatter([0,1],means,c=[BC,RL],s=67,marker="D",edgecolors="white",linewidths=.8,zorder=4)
        ax.set(xlim=(-.31,1.31),ylim=(0,limit),xticks=[0,1],xticklabels=["纯模仿","强化优化"])
        ax.set_title(f"({chr(97+i)}) {NAMES[i]}",loc="left",pad=10)
        ax.set_xlabel(f"改善 {stat['improved']} / {stat['n']} 场",labelpad=10)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=5,min_n_ticks=3))
        axes_style(ax)
    axes[0].set_ylabel("割台横向误差 RMS (cm)")
    legend=[Line2D([0],[0],color="#A8B6BC",marker="o",lw=.8,ms=4,label="单个工况的配对结果"),
            Line2D([0],[0],color=INK,marker="D",lw=2,ms=6,label="24 个工况的等权均值")]
    fig.legend(handles=legend,loc="upper center",bbox_to_anchor=(.52,1.014),ncol=2,handlelength=2.4,columnspacing=2.2)
    return fig


def condition_figure(pairs):
    fig, axes=plt.subplots(1,2,figsize=(9.35,6.15),sharey=True)
    fig.subplots_adjust(left=.255,right=.985,top=.86,bottom=.18,wspace=.11)
    cmap=LinearSegmentedColormap.from_list("paired_gain",["#AC482C","#F9F9F6","#216D64"])
    norm=Normalize(-1.,1.,clip=True)
    for i,(ax,side) in enumerate(zip(axes,("L","R"))):
        rows=[r for r in pairs if r["side"]==side]
        vals=np.array([[float(r["reduction_"+p+"_rms_cm"]) for p in PHASES] for r in rows])
        m=ax.imshow(vals,cmap=cmap,norm=norm,aspect="auto",interpolation="nearest")
        for y in range(len(rows)):
            for x,v in enumerate(vals[y]):
                label=f"{v:+.3f}" if abs(v)<.01 else f"{v:+.2f}"
                ax.text(x,y,label,ha="center",va="center",color="white" if abs(v)>.67 else INK,fontsize=9)
        ax.set(xticks=range(4),xticklabels=("上线","稳定直线","圆弧","出弯 6 s"),yticks=range(len(rows)))
        ax.set_yticklabels([f"{float(r['R_m']):.2f} / {float(r['speed_mps']):.2f}    {POSTURES[r['posture']]}" for r in rows])
        ax.tick_params(axis="x",top=True,labeltop=True,bottom=False,labelbottom=False,pad=5,length=0)
        ax.tick_params(axis="y",length=0,pad=7)
        for y in (2.5,5.5,8.5):
            ax.axhline(y,color="#516369",lw=.9)
        ax.set_xticks(np.arange(.5,3.5,1),minor=True)
        ax.set_yticks(np.arange(.5,11.5,1),minor=True)
        ax.grid(which="minor",color="white",linewidth=.8)
        ax.tick_params(which="minor",bottom=False,top=False,left=False)
        for spine in ax.spines.values(): spine.set_visible(False)
        ax.set_title(("(a) 左转 90°","(b) 右转 90°")[i],pad=12)
    fig.text(.24,.891,"半径 (m) / 车速 (m/s)    起步姿态",ha="right",fontsize=9)
    bar=fig.colorbar(m,cax=fig.add_axes([.30,.089,.55,.020]),orientation="horizontal",extend="max",
                     ticks=[-1,-.5,0,.5,1])
    bar.outline.set_visible(False)
    bar.set_label("横向 RMS 降低量 (cm)      正值表示强化优化后误差减小",labelpad=5)
    return fig


def example_figure():
    fig,axes=plt.subplots(2,2,figsize=(9.0,5.85),sharey="row")
    fig.subplots_adjust(left=.10,right=.985,top=.80,bottom=.11,hspace=.43,wspace=.14)
    fig.suptitle("右转 90°，半径 5.40 m，初始横偏 −60 cm，航向偏差 −10°",y=.99,fontsize=12)
    for j,speed in enumerate((90,115)):
        curves=[]
        for arm in ARMS:
            d=series(OUT/"runs"/f"R540_V{speed}_large_away_R_{arm}")
            t=d["t_s"]; curve=np.flatnonzero(np.abs(d["kappa_per_m"])>0)
            curves.append((t,d["ey_truth_m"]*100,t[curve[0]],t[curve[-1]]))
        assert curves[0][2:]==curves[1][2:]
        enter,last=curves[0][2:]
        top,bottom=axes[:,j]
        top.axvspan(0,6,color=ACQUIRE,zorder=0)
        # End half a sampling interval after the last curved tick, between the two classes.
        boundary=last+.1
        bottom.axvspan(enter-.1,boundary,color=ARC,zorder=0)
        bottom.axvspan(boundary,boundary+6,color=EXIT,zorder=0)
        for index,(t,e,_,_) in enumerate(curves):
            kwargs=dict(color=(BC,RL)[index],linestyle=("-","--")[index],lw=1.85,zorder=3)
            for ax in (top,bottom): ax.plot(t,e,**kwargs)
        for ax in (top,bottom):
            ax.axhline(0,c="#7B878A",lw=.7,zorder=2)
            axes_style(ax)
            ax.set_xlabel("起步后时间 (s)",labelpad=3)
        top.set_xlim(0,enter);top.set_ylim(-85,21)
        bottom.set_xlim(enter-2,last+6.15);bottom.set_ylim(-8,8)
        top.set_title(f"({chr(97+j)})  {speed/100:.2f} m/s  ·  起步至入弯",loc="left",pad=6)
        bottom.set_title(f"({chr(99+j)})  {speed/100:.2f} m/s  ·  圆弧与出弯",loc="left",pad=6)
    for ax in axes[:,0]:
        ax.set_ylabel("有符号横向误差 (cm)")
    fig.legend(handles=[Line2D([0],[0],color=BC,lw=2,label="纯模仿"),
                        Line2D([0],[0],color=RL,lw=2,ls="--",label="强化优化"),
                        Patch(facecolor=ACQUIRE,label="上线 6 s"),Patch(facecolor=ARC,label="圆弧"),Patch(facecolor=EXIT,label="出弯后 6 s")],
               ncol=5,loc="upper center",bbox_to_anchor=(.535,.942),columnspacing=1.5,handlelength=2.2)
    return fig


def main():
    style()
    overall=read(OUT/"summary.json")
    assert overall["audit"]["completed"]==48
    with (OUT/"paired_changes.csv").open() as f:
        pairs=list(csv.DictReader(f))
    folder=OUT/"figures";folder.mkdir(exist_ok=True)
    charts=[("01_phase_pairs",stage_figure(pairs,overall["all"])),
            ("02_mirrored_cases",condition_figure(pairs)),("03_tracking_example",example_figure())]
    with PdfPages(folder/"frozen_13_point_comparison.pdf",metadata={"Title":"十三点纯模仿与强化优化的冻结权重配对复验"}) as pdf:
        for name,fig in charts:
            fig.savefig(folder/(name+".png"),dpi=300,facecolor="white")
            pdf.savefig(fig,facecolor="white")
            plt.close(fig)


if __name__=="__main__":
    main()
