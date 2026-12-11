"""Publication-sized figures from native test data and the frozen checkpoint history."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager, ticker
from matplotlib.backends.backend_pdf import PdfPages
import numpy as np

from design import OUT, SEEDS, read

PHASES = ("initial","straight","arc","exit")
PHASE_ZH = ("上线（起步 0–6 s）","稳定直线","90° 圆弧","出弯后 6 s")
LEVEL_ZH = {"k0":"标定条件","medium":"中等失配","tire":"轮胎刚度降低","load":"增加载荷",
            "steer":"后轮响应变慢","combined":"三项失配叠加"}
OLD,NEW = "#a55325","#125a87"
PALETTE = ("#17689a","#996222","#61833d")


def rows(name):
    with (OUT/name).open() as f:
        return list(csv.DictReader(f))


def style():
    font=Path("/System/Library/Fonts/Supplemental/Arial Unicode.ttf")
    assert font.exists()
    font_manager.fontManager.addfont(str(font))
    plt.rcParams.update({"font.family":[font_manager.FontProperties(fname=str(font)).get_name(),"DejaVu Sans"],
                         "font.size":10,"axes.labelsize":10,"axes.titlesize":11,"axes.spines.top":False,
                         "axes.spines.right":False,"axes.unicode_minus":False,"pdf.fonttype":42,"savefig.facecolor":"white"})


def learning():
    history=[v for path in sorted((OUT/"development").glob("u*.json")) for v in read(path)]
    base=next(v for v in history if not v["update"])
    chosen=read(OUT/"lock.json")["challenger"]
    fig,ax=plt.subplots(1,2,figsize=(9.1,3.75))
    for (i,seed),color in zip(enumerate(SEEDS,1),PALETTE):
        track=[base]+[v for v in history if v["seed"]==seed]
        for panel,field in zip(ax,("cost","safe")):
            panel.plot([v["update"] for v in track],[v[field] for v in track],marker="o",ms=4.2,lw=1.5,
                       color=color,label=f"独立训练 {i}")
    for panel,field in zip(ax,("cost","safe")):
        panel.scatter(chosen["update"],chosen[field],s=110,marker="*",c="#1f2428",zorder=6,label="选定权重")
        panel.set_xlabel("每组已更新的轮数")
        panel.set_xticks(sorted({v["update"] for v in history}))
        panel.grid(axis="y",alpha=.22)
    ax[0].set_ylabel("原有验证代价（越低越好）")
    ax[0].set_yscale("log")
    ax[0].set_yticks([20,50,100,200,500])
    ax[0].yaxis.set_major_formatter(ticker.ScalarFormatter())
    ax[1].set_ylabel("完整且满足约束的路径数 / 12")
    ax[1].set_ylim(max(0,min(v["safe"] for v in history)-1),12.7)
    ax[1].yaxis.set_major_locator(ticker.MaxNLocator(integer=True,nbins=6))
    fig.legend(*ax[0].get_legend_handles_labels(),loc="upper center",bbox_to_anchor=(.5,.995),ncol=4,frameon=False)
    fig.subplots_adjust(top=.82,bottom=.18,left=.095,right=.985,wspace=.30)
    return fig


def blind_phases():
    data={(r["level"],r["phase"]):r for r in rows("paired_phases.csv") if r["sample"]=="fresh" and
          r["side"]=="both" and r["reference"]=="r06"}
    levels=("k0","medium","combined")
    fig,axs=plt.subplots(2,2,figsize=(9.1,6.0))
    for ax,phase,title in zip(axs.flat,PHASES,PHASE_ZH):
        x=np.arange(3)
        for off,field,color,mark,label in ((-.14,"reference_cm",OLD,"o","原 R06"),(.14,"tested_cm",NEW,"s","自主训练 RL")):
            y=[float(data[l,phase][field]) if data[l,phase].get(field) else np.nan for l in levels]
            ax.scatter(x+off,y,c=color,marker=mark,s=38,zorder=4,label=label)
        for i,level in enumerate(levels):
            r=data[level,phase]
            if r.get("reference_cm"):
                ax.plot([i-.14,i+.14],[float(r["reference_cm"]),float(r["tested_cm"])],color="#adb6bc",lw=1.3)
        ax.set_xticks(x,[f"{LEVEL_ZH[l]}\n(n={data[l,phase]['n']})" for l in levels])
        highest=max(float(data[l,phase][f]) for l in levels for f in ("reference_cm","tested_cm") if data[l,phase][f])
        ax.set_xlim(-.5,2.5);ax.set_ylim(0,highest*1.12)
        ax.set_ylabel("横向 RMS / cm");ax.set_title(title,loc="left")
        ax.grid(axis="y",alpha=.25)
    fig.legend(*axs[0,0].get_legend_handles_labels(),loc="upper center",ncol=2,frameon=False)
    fig.subplots_adjust(top=.85,bottom=.10,left=.095,right=.98,hspace=.67,wspace=.28)
    return fig


def case_trace():
    wanted="R540_V115_large_away_R"
    runs={r["arm"]:r for r in rows("phase_scores.csv") if r["sample"]=="regression" and r["level"]=="steer" and
          r["case_id"]==wanted and r["arm"] in ("r06","trained")}
    fig,axes=plt.subplots(3,1,figsize=(9.0,6.1),sharex=True)
    for arm,color,ls,label,sub in (("r06",OLD,"--","原 R06",1),("trained",NEW,"-","自主训练 RL",2)):
        row=runs[arm];folder=Path(row["source"])
        s=np.genfromtxt(folder/"series.csv",delimiter=",",names=True)
        truth=np.genfromtxt(folder/"truth.csv",delimiter=",",names=True)
        t=s["t_s"];y=s["ey_truth_m"]*100
        axes[0].plot(t,y,ls,c=color,lw=1.6,label=label)
        axes[0].plot(t[-1],y[-1],"o",color=color,ms=4)
        if row["completed"]=="False":
            axes[0].annotate(f"{t[-1]:g} s 提前停止",(t[-1],y[-1]),xytext=(7,7 if y[-1]<0 else -14),
                             textcoords="offset points",color=color,fontsize=9)
        ax=axes[sub]
        measured=truth["t_s"]<=t[-1]+1e-8
        ax.step(t,np.rad2deg(s["delta_cmd_rad"]),where="post",color="#343b40",lw=1.1,ls="--",label="转向命令")
        ax.plot(truth["t_s"][measured],np.rad2deg(truth["delta_rad"][measured]),color=color,lw=1.6,label="实际后轮角")
        ax.set_ylabel(label+"\n轮角 / °")
        ax.set_ylim(-38,38);ax.set_yticks([-30,0,30])
        ax.legend(frameon=False,ncol=2,loc="upper right",fontsize=9)
        curve=np.flatnonzero(abs(s["kappa_per_m"])>1e-8)
        if len(curve):ax.axvspan(t[curve[0]],t[curve[-1]],color="#96a8b4",alpha=.15,lw=0)
    axes[0].set_ylabel("横向误差 / cm");axes[0].legend(loc="upper left",frameon=False,ncol=2)
    axes[-1].set_xlabel("时间 / s")
    for ax in axes:ax.axhline(0,color="#697882",lw=.6,zorder=0);ax.grid(axis="y",alpha=.20);ax.set_xlim(left=0)
    fig.subplots_adjust(top=.975,bottom=.105,left=.115,right=.975,hspace=.2)
    return fig


def regression():
    comp={(r["arm"],r["level"]):r for r in rows("completion.csv") if r["sample"]=="regression"}
    paired={(r["level"],r["reference"]):r for r in rows("paired_phases.csv") if r["sample"]=="regression" and
            r["side"]=="R" and r["phase"]=="arc" and r["reference"]=="fixed"}
    levels=("k0","tire","load","steer","combined")
    fig,axes=plt.subplots(1,2,figsize=(9.7,3.9))
    m=axes[0];y=np.arange(len(levels))
    for offset,arm,label,color,marker in ((-.24,"r06","原 R06",OLD,"o"),(-.08,"trained","自主训练 RL",NEW,"s"),
                                         (.08,"fixed","Fixed-MPC","#585f67","^"),(.24,"mhe","MHE-MPC","#65865a","D")):
        m.scatter([int(comp[arm,l]["completed"]) for l in levels],y+offset,marker=marker,color=color,label=label,s=28)
    m.set_yticks(y,[LEVEL_ZH[l] for l in levels]);m.invert_yaxis()
    m.set_xlim(min(int(comp[a,l]["completed"]) for l in levels for a in ("r06","trained","fixed","mhe"))-1,24.8)
    m.xaxis.set_major_locator(ticker.MaxNLocator(integer=True,nbins=6));m.set_xlabel("跑完全程的路径数 / 24")
    m.legend(loc="lower left",bbox_to_anchor=(-.12,1.035),ncol=2,fontsize=8.5,frameon=False,columnspacing=1.)
    m=axes[1]
    for i,l in enumerate(levels):
        r=paired[l,"fixed"]
        if r["reference_cm"]:
            a,b=map(float,(r["reference_cm"],r["tested_cm"]))
            m.plot([a,b],[i,i],color="#b6c0c4",lw=1.2)
            m.scatter(a,i,c="#585f67",marker="^",s=38,label="Fixed-MPC" if i==0 else None)
            m.scatter(b,i,c=NEW,marker="s",s=35,label="自主训练 RL" if i==0 else None)
    m.set_yticks(y,[f"{LEVEL_ZH[l]} (n={paired[l,'fixed']['n']})" for l in levels]);m.invert_yaxis()
    m.set_xlabel("右弯圆弧横向 RMS / cm");m.set_xlim(left=0)
    m.legend(loc="lower left",bbox_to_anchor=(-.12,1.04),ncol=2,frameon=False,fontsize=9)
    for ax in axes:ax.grid(axis="x",alpha=.25);ax.set_axisbelow(True)
    fig.subplots_adjust(top=.80,bottom=.17,left=.13,right=.98,wspace=.68)
    return fig


if __name__=="__main__":
    style()
    folder=OUT/"figures";folder.mkdir(exist_ok=True)
    with PdfPages(folder/"自主闭环训练与失配验证.pdf") as pdf:
        for name,draw in (("01_独立训练",learning),("02_新路径四阶段",blind_phases),
                          ("03_后轮响应变慢右弯",case_trace),("04_原基准与MPC",regression)):
            f=draw();f.savefig(folder/(name+".png"),dpi=260);pdf.savefig(f);plt.close(f)
