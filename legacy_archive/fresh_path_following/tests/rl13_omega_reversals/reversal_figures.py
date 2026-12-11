"""Publication figures drawn from frozen-run traces and the independent audit."""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np

from reversal_plan import OUT, SPEEDS, read
from omega_score import numeric_log, series, table
from selfdrive_figures import style

ARMS=("before","trained","fixed","mhe")
LABEL={"before":"训练前 RL","trained":"换向训练 RL","fixed":"Fixed-MPC","mhe":"MHE-MPC"}
COLOR={"before":"#85649c","trained":"#00698b","fixed":"#43494c","mhe":"#b4552c"}
LINE={"before":":","trained":"-","fixed":"--","mhe":"-."}
MARK={"before":"D","trained":"o","fixed":"^","mhe":"s"}


def legend(fig,reference=False):
    hs=[Line2D([],[],c=COLOR[a],ls=LINE[a],lw=1.7,label=LABEL[a]) for a in ARMS]
    if reference:hs.insert(0,Line2D([],[],c="#939a9c",ls=(0,(.8,1.7)),lw=2.4,label="参考路径"))
    fig.legend(handles=hs,ncol=len(hs),loc="upper center",frameon=False,fontsize=9.3)


def group():
    return {(r["speed"],r["phase"]):r for r in table(OUT/"four_controllers.csv")}


def value(row,key):
    return float(row[key]) if row.get(key) not in (None,"") else np.nan


def draw_line(ax,x,y,arm):
    ax.plot(x,y,color=COLOR[arm],ls=LINE[arm],marker=MARK[arm],lw=1.6,ms=5,
            mfc="white" if arm=="before" else COLOR[arm])


def main_figure():
    g=group();s=table(OUT/"phase_scores.csv")
    high={(q["case_id"],q["arm"]):q for q in s if q["speed"]=="2.0"}
    ids=sorted({k for k,a in high});x=np.arange(len(ids))
    fig,axes=plt.subplots(1,2,figsize=(9.5,4.15))
    for arm in ARMS:
        draw_line(axes[0],range(1,5),[value(g["2.0",f"switch{i}"],arm+"_cm") for i in range(1,5)],arm)
        draw_line(axes[1],x,[value(high[i,arm],"switch_cm") for i in ids],arm)
    axes[0].set_xticks(range(1,5),["第 1 段","第 2 段","第 3 段","第 4 段"])
    axes[0].set_xlabel("沿行驶方向的换向顺序")
    axes[0].set_title("2.0 m/s，六条新路径的分段均值",loc="left")
    axes[1].set_xticks(x,[f"{float(high[i,'before']['radius_m']):.3f}" for i in ids],rotation=24)
    axes[1].set_xlabel("各条新路径的最小半径 / m")
    axes[1].set_title("每条路径，四段换向合计",loc="left")
    for ax in axes:
        ax.set_ylabel("割台横向 RMS / cm");ax.set_ylim(bottom=0);ax.grid(axis="y",alpha=.18)
    legend(fig);fig.subplots_adjust(top=.81,bottom=.23,left=.084,right=.98,wspace=.29)
    return fig


def example():
    cfg=read(OUT/"protocol.json");name=cfg["comparison"]["example_high"];data={};path=seg=None
    c=next(q for q in cfg["test"] if q["case_id"]==name)
    for arm in ARMS:
        f=OUT/"test"/"aligned"/name/arm
        result=read(f/"result.json")
        if result.get("native_trajectory") is False:continue
        tr=series(f);t=tr["t_s"]
        truth=np.genfromtxt(f/"truth.csv",delimiter=",",names=True);tt=truth["t_s"]
        yaw=np.interp(t,tt,np.unwrap(truth["psi_rad"]));lever=4.-np.interp(t,tt,truth["lr_m"])
        x=np.interp(t,tt,truth["x_m"])+lever*np.cos(yaw)
        y=np.interp(t,tt,truth["y_m"])+lever*np.sin(yaw)
        data[arm]=(tr,x,y,np.rad2deg(np.interp(t,tt,truth["delta_rad"])),result["complete"])
        if path is None:
            seg=np.loadtxt(f/"segments.csv",delimiter=",",ndmin=2)
            prefix="/r/path/samples/"
            raw=numeric_log(f/"run.mat",[prefix+k for k in ("s","X","Y")])
            path={k:raw[prefix+k].ravel() for k in ("s","X","Y")}
    assert path is not None
    return c,seg,path,data


def traces():
    c,seg,path,data=example()
    fig=plt.figure(figsize=(9.35,7.45))
    layout=fig.add_gridspec(3,2,height_ratios=(.78,1.,1.),hspace=.65,wspace=.27)
    geo=fig.add_subplot(layout[0,:])
    geo.plot(path["X"],path["Y"],c="#959da1",ls=(0,(.8,1.7)),lw=2.65)
    geo.set_aspect("equal",adjustable="box");geo.set_xlabel("纵向位置 X / m",labelpad=0);geo.set_ylabel("横向位置 Y / m")
    geo.set_title(f"2.0 m/s，最小半径 {c['R_m']:.3f} m",loc="left",fontsize=9)
    geo.grid(alpha=.14)
    axes=[fig.add_subplot(layout[1+j//2,j%2]) for j in range(4)]
    limit=0.
    for arm in ARMS:
        if arm not in data:continue
        tr,x,y,_,complete=data[arm];station=tr["s_truth_m"]
        geo.plot(x,y,c=COLOR[arm],ls=LINE[arm],lw=1.25)
        if not complete:geo.plot(x[-1],y[-1],"x",c=COLOR[arm])
        for ax,k in zip(axes,(3,5,11,13)):
            start,length=seg[k,:2];center=start+length/2
            inside=abs(station-center)<=length/2+2.1
            if not inside.any():continue
            ey=100*tr["ey_truth_m"][inside];limit=max(limit,float(np.max(abs(ey))))
            ax.plot(station[inside]-center,ey,c=COLOR[arm],ls=LINE[arm],lw=1.5)
    for j,(ax,k) in enumerate(zip(axes,(3,5,11,13)),1):
        half=seg[k,1]/2
        ax.axvspan(-half,half,color="#e7edef",zorder=0,lw=0)
        ax.axvline(0,c="#7d8b90",lw=.65,ls=":");ax.axhline(0,c="#8d999d",lw=.58)
        ax.set_xlim(-half-2.1,half+2.1);ax.set_ylim(-1.07*max(limit,1.),1.07*max(limit,1.))
        ax.set_ylabel("割台横向误差 / cm");ax.set_xlabel("相对曲率过零点的弧长 / m")
        ax.set_title(f"第 {j} 次换向",loc="left");ax.grid(axis="y",alpha=.15)
    legend(fig,True);fig.subplots_adjust(left=.09,right=.98,bottom=.08,top=.91)
    return fig


def retention():
    g=group();fig,axs=plt.subplots(2,2,figsize=(9.1,6.15))
    for ax,(phase,title) in zip(axs.flat,(("switch","四段换向"),("turns","两个完整 Ω 掉头"),("straight","稳定直线"),("exit","两次出弯后各 6 s"))):
        for arm in ARMS:
            draw_line(ax,SPEEDS[:3],[value(g[str(v),phase],arm+"_cm") for v in SPEEDS[:3]],arm)
        ax.set_title(title,loc="left");ax.set_xticks(SPEEDS[:3],["0.8","1.0","1.25"]);ax.set_xlabel("车速 / (m/s)")
        ax.set_ylabel("割台横向 RMS / cm");ax.set_ylim(bottom=0);ax.grid(axis="y",alpha=.2)
    legend(fig);fig.subplots_adjust(left=.094,right=.978,bottom=.103,top=.87,wspace=.26,hspace=.61)
    return fig


def steering():
    c,seg,_,data=example();fig,axes=plt.subplots(2,2,figsize=(9.5,5.5),sharex=True,sharey=True)
    for ax,arm in zip(axes.flat,ARMS):
        ax.set_title(LABEL[arm],loc="left")
        if arm not in data:
            ax.text(.5,.5,"数值中止，无轨迹",transform=ax.transAxes,ha="center");continue
        tr,_,_,wheel,_=data[arm];s=tr["s_truth_m"]
        for k in (3,5,11,13):
            ax.axvspan(seg[k,0],seg[k,0]+seg[k,1],color="#e2eaed",zorder=0,lw=0)
        ax.step(s,np.rad2deg(tr["delta_cmd_rad"]),where="post",c="#444951",ls="--",lw=1.2)
        ax.plot(s,wheel,c=COLOR[arm],lw=1.55)
        ax.axhline(0,lw=.55,c="#7e888d");ax.grid(axis="y",alpha=.14)
        ax.set_ylabel("后轮转角 / °");ax.set_xlabel("沿参考路径的弧长 / m")
        ax.set_xlim(seg[1,0]-2,seg[16,0]+2)
    handles=[Line2D([],[],c="#444951",ls="--",label="转向命令"),
             Line2D([],[],c="#365763",label="实际轮角"),
             Patch(facecolor="#e2eaed",label="参考曲率换向段")]
    fig.legend(handles=handles,loc="upper center",ncol=3,frameon=False,
               title=f"2.0 m/s，最小半径 {c['R_m']:.3f} m")
    fig.subplots_adjust(left=.08,right=.98,bottom=.115,top=.86,hspace=.59,wspace=.22)
    return fig


def learning():
    lock=read(OUT/"lock.json");checks=lock["checkpoints"];chosen=lock["test_trained"]["name"]
    names=[r["name"] for r in checks];x=np.arange(len(checks))
    fig,axes=plt.subplots(1,2,figsize=(9.55,4.3))
    point={"before":("#454f52","D"),"search":("#9470aa","^"),"ppo":("#006c8f","o"),"blend":("#a77c3d","s")}
    for i,r in enumerate(checks):
        kind=next(k for k in point if r["name"].startswith(k));color,marker=point[kind]
        high=r["means"]["2.0"]["switch"]
        regression=100*max(k["relative"] for k in r["guard"] if k["speed"]<2.)
        axes[0].scatter(i,high,s=32,c=color,marker=marker);axes[1].scatter(regression,high,s=32,c=color,marker=marker)
        if r["name"]==chosen:
            for ax,at in zip(axes,(i,regression)):
                ax.scatter(at,high,s=155,marker="*",facecolor="#efb544",edgecolor="#494132",lw=.7,zorder=4)
    few=[0,3,7,10,12,len(x)-1]
    def short(name):
        if name=="before":return "训练前"
        if name.startswith("search"):return f"搜索 {int(name[6:])}"
        if name.startswith("ppo"):return f"PPO {int(name[3:])}"
        return f"插值 {int(name[5:])}%"
    axes[0].set_xticks(few,[short(names[i]) for i in few],rotation=24,ha="right")
    axes[0].set_xlabel("开发集评估顺序");axes[0].set_title("高速四段换向",loc="left")
    axes[1].axvline(0,c="#858c8d",lw=.8,ls="--");axes[1].set_xlabel("低中速六项指标中最大的相对增幅 / %")
    axes[1].set_title("高速精度与低中速保持情况",loc="left")
    for ax in axes:ax.set_ylabel("高速换向 RMS / cm");ax.grid(axis="y",alpha=.18)
    labels={"before":"训练前","search":"策略搜索","ppo":"PPO","blend":"权重插值"}
    handles=[Line2D([],[],marker=m,c=c,ls="",label=labels[k],markersize=5) for k,(c,m) in point.items()]
    handles.append(Line2D([],[],marker="*",c="#b5822b",ls="",label="送测权重",markersize=9))
    fig.legend(handles=handles,loc="upper center",ncol=5,frameon=False,fontsize=9)
    fig.subplots_adjust(left=.083,right=.98,bottom=.21,top=.81,wspace=.28)
    return fig


FIGURES=(("01_高速四次换向",main_figure),("02_新路径四段误差曲线",traces),
         ("03_低中速精度",retention),("04_高速转向命令与后轮响应",steering),("05_自主训练和选模",learning))


if __name__=="__main__":
    style();folder=OUT/"figures";folder.mkdir(exist_ok=True)
    with PdfPages(folder/"双Omega四段换向.pdf") as pdf:
        for name,draw in FIGURES:
            fig=draw();fig.savefig(folder/(name+".png"),dpi=300);pdf.savefig(fig);plt.close(fig)
