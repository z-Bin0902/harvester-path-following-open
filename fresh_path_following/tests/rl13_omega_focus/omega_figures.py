"""Figures for the three-controller tracking comparison, using audited native trajectories."""
from pathlib import Path
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
import numpy as np

from omega_plan import OUT, SPEEDS, read
from selfdrive_figures import style

ARMS=("fixed","mhe","trained")
LABEL={"fixed":"Fixed-MPC","mhe":"MHE-MPC","trained":"双 Ω 训练 RL"}
COLOR={"fixed":"#444950","mhe":"#b05c2e","trained":"#006c90"}
MARK={"fixed":"^","mhe":"s","trained":"o"}
DASH={"fixed":"--","mhe":"-.","trained":"-"}
CONDITIONS={"k0":"项目标定","aligned":"转向参数匹配","medium":"中等失配","severe":"三项失配叠加"}


def rows(name):
    with (OUT/name).open() as f:return list(csv.DictReader(f))


def curves(case_id="C1_16",level="k0"):
    data={};seg=None
    for arm in ARMS:
        folder=OUT/"test"/level/case_id/arm
        if not (folder/"series.csv").exists():
            assert read(folder/"result.json").get("native_trajectory") is False
            continue
        s=np.genfromtxt(folder/"series.csv",delimiter=",",names=True)
        seg=np.loadtxt(folder/"segments.csv",delimiter=",")
        truth=np.genfromtxt(folder/"truth.csv",delimiter=",",names=True)
        t=s["t_s"];tt=truth["t_s"];psi=np.interp(t,tt,np.unwrap(truth["psi_rad"]))
        lever=4.-np.interp(t,tt,truth["lr_m"])
        x=np.interp(t,tt,truth["x_m"])+lever*np.cos(psi);y=np.interp(t,tt,truth["y_m"])+lever*np.sin(psi)
        data[arm]=(s,x,y,np.interp(t,tt,np.rad2deg(truth["delta_rad"])))
    assert data and seg is not None
    return data,seg


def line_handles(reference=False):
    items=[Line2D([],[],c=COLOR[a],ls=DASH[a],lw=1.7,label=LABEL[a]) for a in ARMS]
    if reference:items.insert(0,Line2D([],[],c="#949da2",ls=":",lw=2.,label="参考路径"))
    return items


def geometry(level="k0",name="C1_16"):
    data,seg=curves(name,level);fig=plt.figure(figsize=(9.3,5.65))
    gs=fig.add_gridspec(2,2,height_ratios=(.77,1.),hspace=.53,wspace=.28)
    top=fig.add_subplot(gs[0,:]);first=fig.add_subplot(gs[1,0]);second=fig.add_subplot(gs[1,1],sharey=first)
    ref=max((d[0] for d in data.values()),key=lambda r:r["s_truth_m"].max())
    top.plot(ref["ref_x_m"],ref["ref_y_m"],color="#899398",ls=":",lw=2.75)
    for arm in ARMS:
        if arm not in data:continue
        s,x,y,_=data[arm]
        top.plot(x,y,color=COLOR[arm],ls=DASH[arm],lw=1.15)
        for ax,j,h in ((first,1,8),(second,9,16)):
            lo,hi=seg[j,0],seg[h,0];station=s["s_truth_m"];inside=(station>=lo-2.5)&(station<=hi+4.)
            ax.plot(station[inside]-lo,100*s["ey_truth_m"][inside],c=COLOR[arm],ls=DASH[arm],lw=1.6)
    top.set_aspect("equal",adjustable="box");top.set_xlabel("纵向位置 X / m",labelpad=0);top.set_ylabel("横向位置 Y / m")
    top.set_yticks([-5,0,5,10]);top.grid(alpha=.16)
    missing=[LABEL[a] for a in ARMS if a not in data]
    title=CONDITIONS[level]+"，2.0 m/s"
    if missing:title+="，"+"、".join(missing)+" 数值中止"
    top.set_title(title,fontsize=9,loc="left",pad=2)
    for ax,j,indices,title in ((first,1,(3,5),"第一次 Ω 掉头"),(second,9,(11,13),"第二次 Ω 掉头")):
        for k in indices:ax.axvspan(seg[k,0]-seg[j,0],seg[k,0]+seg[k,1]-seg[j,0],color="#e6ecef",zorder=0,lw=0)
        ax.axhline(0,lw=.65,color="#878e93");ax.grid(axis="y",alpha=.18)
        ax.set_title(title,loc="left");ax.set_xlabel("相对本次掉头入口的弧长 / m")
    first.set_ylabel("割台横向误差 / cm")
    fig.legend(handles=line_handles(True),loc="upper center",ncol=4,frameon=False,bbox_to_anchor=(.51,.993))
    fig.subplots_adjust(top=.87,bottom=.13,left=.087,right=.98)
    return fig


def speed_panels():
    base=rows("three_controllers.csv")
    data={(float(r["speed"]),r["phase"]):r for r in base if r["sample"]=="blind" and r["level"]=="k0" and r["speed"]!="all"}
    fig,axs=plt.subplots(2,2,figsize=(9.25,6.1))
    phases=(("initial","上线，起步后 0–6 s"),("straight","稳定直线"),("turns","两次 Ω 掉头"),("switch","四个曲率换向段"))
    for ax,(p,title) in zip(axs.flat,phases):
        for arm in ARMS:
            values=[float(data[v,p][arm+"_cm"]) if data[v,p][arm+"_cm"] else np.nan for v in SPEEDS]
            ax.plot(SPEEDS,values,marker=MARK[arm],ls=DASH[arm],c=COLOR[arm],lw=1.6,ms=5)
        ax.set_xticks(SPEEDS,[f"{v:g}" for v in SPEEDS]);ax.set_ylim(bottom=0)
        ax.set_xlabel("车速 / (m/s)");ax.set_ylabel("横向 RMS / cm")
        ax.set_title(title,loc="left");ax.grid(axis="y",alpha=.2)
    fig.legend(handles=line_handles(),loc="upper center",ncol=3,frameon=False)
    fig.subplots_adjust(left=.09,right=.975,top=.86,bottom=.10,wspace=.27,hspace=.57)
    return fig


def vehicles():
    tests={(r["level"],r["phase"]):r for r in rows("three_controllers.csv") if r["sample"]=="blind" and r["speed"]=="all"}
    completed={(r["level"],r["arm"]):r for r in rows("completion.csv") if r["sample"]=="blind" and r["speed"]=="all"}
    fig,axes=plt.subplots(1,2,figsize=(9.4,3.8));y=np.arange(4);levels=list(CONDITIONS)
    for i,arm in enumerate(ARMS):
        ofs=(i-1)*.20
        vals=[float(tests[l,"turns"][arm+"_cm"]) if tests[l,"turns"][arm+"_cm"] else np.nan for l in levels]
        axes[0].scatter(vals,y+ofs,s=38,c=COLOR[arm],marker=MARK[arm],zorder=3)
        axes[1].scatter([int(completed[l,arm]["complete"]) for l in levels],y+ofs,c=COLOR[arm],marker=MARK[arm],s=38,zorder=3,label=LABEL[arm])
    axes[0].set_yticks(y,[f"{CONDITIONS[l]} (n={tests[l,'turns']['n']})" for l in levels]);axes[0].set_xlim(left=0)
    axes[0].set_xlabel("两次掉头的横向 RMS / cm")
    axes[1].set_yticks(y,[CONDITIONS[l] for l in levels]);axes[1].set_xlabel("完整走完的路径数 / 12")
    axes[1].set_xlim(-.2,12.8);axes[1].set_xticks([0,3,6,9,12])
    for a in axes:a.invert_yaxis();a.grid(axis="x",alpha=.2)
    fig.legend(*axes[1].get_legend_handles_labels(),loc="upper center",ncol=3,frameon=False)
    fig.subplots_adjust(top=.82,bottom=.18,left=.18,right=.978,wspace=.57)
    return fig


def matched_differences():
    runs={(r["level"],r["case_id"],r["arm"]):r for r in rows("phase_scores.csv") if r["sample"]=="blind"}
    fig,axes=plt.subplots(1,2,figsize=(9.4,4.05),sharey=True)
    colors=("#387899","#986043","#50744f")
    shapes=("o","s","^")
    for ax,level in zip(axes,("k0","aligned")):
        for i,(radius,color,shape) in enumerate(zip((5.369,5.624,5.783),colors,shapes),1):
            for j,speed in enumerate(SPEEDS,1):
                name=f"H{i}V{j}"
                vals=[runs[level,name,a]["turns_cm"] for a in ARMS]
                if not all(vals):continue
                fixed,mhe,rl=map(float,vals)
                offset=(i-2)*.047
                ax.plot([j-.16+offset,j+.16+offset],[rl-fixed,rl-mhe],color=color,alpha=.6,lw=.7)
                ax.scatter(j-.16+offset,rl-fixed,marker=shape,edgecolor=color,facecolor="white",s=28,zorder=3)
                ax.scatter(j+.16+offset,rl-mhe,marker=shape,edgecolor=color,facecolor=color,s=28,zorder=3)
        ax.axhline(0,ls="--",lw=.8,c="#687275")
        ax.set_xticks(range(1,5),[f"{v:g}" for v in SPEEDS]);ax.set_xlim(.56,4.44)
        ax.set_title(CONDITIONS[level],loc="left");ax.set_xlabel("车速 / (m/s)");ax.grid(axis="y",alpha=.18)
    axes[0].set_ylabel("RL 横向 RMS 减去 MPC 横向 RMS / cm")
    handles=[Line2D([],[],marker=m,c=c,ls="",markersize=5,label=f"半径 {r:g} m")
             for m,c,r in zip(shapes,colors,(5.369,5.624,5.783))]
    handles.extend([Line2D([],[],marker="o",c="#444950",mfc=fill,ls="",markersize=5,label=name)
                    for name,fill in (("减 Fixed-MPC","white"),("减 MHE-MPC","#444950"))])
    fig.legend(handles=handles,ncol=5,loc="upper center",frameon=False,fontsize=8.4)
    fig.subplots_adjust(left=.085,right=.985,top=.80,bottom=.16,wspace=.18)
    return fig


def steering():
    data,seg=curves();fig,axes=plt.subplots(3,1,figsize=(8.9,5.8),sharex=True,sharey=True)
    lo,hi=seg[1,0],seg[8,0]
    for ax,arm in zip(axes,ARMS):
        if arm not in data:
            ax.set_title(LABEL[arm]+" 数值中止，无轮角日志",loc="left");continue
        s,_,_,wheel=data[arm];station=s["s_truth_m"];m=(station>=lo-3)&(station<=hi+6)
        ax.step(station[m]-lo,np.rad2deg(s["delta_cmd_rad"][m]),where="post",c="#555b60",ls="--",lw=1.2,label="转向命令")
        ax.plot(station[m]-lo,wheel[m],c=COLOR[arm],lw=1.7,label="实际后轮角")
        for k in (3,5):ax.axvspan(seg[k,0]-lo,seg[k,0]+seg[k,1]-lo,color="#e6ecef",lw=0,zorder=0)
        ax.axhline(0,lw=.5,color="#77838b");ax.grid(axis="y",alpha=.2);ax.set_ylabel("后轮角 / °")
        ax.set_title(LABEL[arm],loc="left")
    axes[-1].set_xlabel("相对第一次 Ω 掉头入口的弧长 / m")
    command=Line2D([],[],color="#555b60",lw=1.3,ls="--",label="转向命令")
    actual=Line2D([],[],color="#284b59",lw=1.7,label="实际后轮角")
    fig.legend(handles=(command,actual),ncol=2,loc="upper center",frameon=False,fontsize=9)
    fig.subplots_adjust(top=.87,bottom=.11,left=.09,right=.98,hspace=.40)
    return fig


def training():
    lock=read(OUT/"lock.json");records=lock["checkpoints"];x=np.arange(len(records))
    names=[r["name"].replace("initial","起点").replace("search","搜索 ").replace("ppo","PPO ") for r in records]
    fig,axes=plt.subplots(1,2,figsize=(9.4,3.8))
    for ax,field,title in ((axes[0],"cost","标定验证代价（越低越好）"),(axes[1],"nominal_safe","标定验证完成且满足约束的场数 / 4")):
        vals=[r[field] for r in records];ax.plot(x,vals,c=COLOR["trained"],marker="o",lw=1.5,ms=4)
        j=next(i for i,q in enumerate(records) if q["name"]==lock["challenger"]["name"])
        ax.scatter(j,vals[j],marker="*",s=124,c="#b05c2e",zorder=4,label="选定训练权重")
        ax.set_xticks(x,names,rotation=48,ha="right",fontsize=8);ax.set_ylabel(title);ax.grid(axis="y",alpha=.2)
    axes[1].set_ylim(-.15,4.45);axes[1].set_yticks(range(5))
    fig.legend(*axes[0].get_legend_handles_labels(),loc="upper center",frameon=False)
    fig.subplots_adjust(top=.8,bottom=.27,left=.09,right=.98,wspace=.35)
    return fig


if __name__=="__main__":
    style();dest=OUT/"figures";dest.mkdir(exist_ok=True)
    with PdfPages(dest/"双Omega三控制器对照.pdf") as pdf:
        for name,make in (("01_标准高速双Omega轨迹",geometry),("02_标定车辆分阶段对比",speed_panels),
                          ("03_匹配与失配",vehicles),("04_高速掉头的转向命令与实际轮角",steering),("05_自主训练进展",training),
                          ("06_转向参数匹配双Omega轨迹",lambda:geometry("aligned","H3V4")),
                          ("07_适配双Omega逐场相对两种MPC",matched_differences)):
            fig=make();fig.savefig(dest/(name+".png"),dpi=270);pdf.savefig(fig);plt.close(fig)
