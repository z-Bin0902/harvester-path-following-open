"""Measured same-state intervention figures, exported at print resolution and in vector form."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.colors import Normalize
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np

from score_handoff import OUT,LEADS,ARMS,CN,PN,series

FIG=OUT/"figures"
X=np.array([0,.6,1.2,2.])
STEADY="#00695f";WAVE="#ae4c2f";ERROR="#2f4456"
COL=dict(replay=ERROR,lead00="#b66430",lead06="#8e739f",lead12="#387c9c",lead20="#00776b")

def configure():
    FIG.mkdir(exist_ok=True)
    font="/System/Library/Fonts/Supplemental/Arial Unicode.ttf"
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({"font.family":font_manager.FontProperties(fname=font).get_name(),"font.size":10,
                         "axes.spines.right":False,"axes.spines.top":False,"axes.linewidth":.7,
                         "axes.unicode_minus":False,"legend.frameon":False,"axes.axisbelow":True,
                         "svg.fonttype":"path"})

def save(fig,name):
    for ext in ("png","svg"):
        fig.savefig(FIG/(name+"."+ext),dpi=205,bbox_inches="tight",pad_inches=.14,facecolor="white")
    plt.close(fig)

def overview(cases,data):
    fig,axes=plt.subplots(2,2,figsize=(9.3,6.9),layout="constrained")
    for ax,phase,letter in zip(axes.flat,("switch","arc","turn","exit"),"abcd"):
        for flag,color,marker in (("steady",STEADY,"o"),("wave",WAVE,"s")):
            keep=[k for k in cases if k.endswith(flag) and all(phase in data.get((k,a),{}) for a in ("replay",)+LEADS)]
            if not keep:continue
            vals=np.array([[data[k,a][phase] for a in LEADS] for k in keep])
            ax.plot(X,vals.mean(axis=0),color=color,marker=marker,lw=1.9,ms=5)
            ax.axhline(np.mean([data[k,"replay"][phase] for k in keep]),color=color,ls="--",lw=1.15)
        ax.set_title(f"({letter}) {PN[phase]}",loc="left",fontsize=12)
        ax.set(xlabel="预计提前交接时间（s）",ylabel="割台横向 RMS（cm）",xticks=X,xlim=(-.07,2.07))
        ax.grid(axis="y",lw=.55,color="#d8dddf")
    handles=[Line2D([],[],color=STEADY,marker="o",label="无附加外力"),Line2D([],[],color=WAVE,marker="s",label="车速波动"),
             Line2D([],[],color=ERROR,ls="--",label="同工况三拍误差加权基准")]
    fig.legend(handles=handles,loc="outside upper center",ncol=3)
    save(fig,"01_handoff_timing")

def differences(cases,data,idx):
    fig,axes=plt.subplots(3,2,figsize=(9.0,10.5),layout="constrained")
    cmap=plt.get_cmap("BrBG_r").copy();cmap.set_bad("#e8eaed")
    short=[k[0]+" · "+("波动" if k.endswith("wave") else "无外力") for k in cases]
    panels=[(PN[phase],phase,None) for phase in ("switch","arc","turn","exit")]
    panels.extend((("第一次掉头的长圆弧","arc",1),("第二次掉头的长圆弧","arc",2)))
    matrices=[]
    for title,ph,turn in panels:
        vals=np.full((len(cases),3),np.nan)
        for i,k in enumerate(cases):
            for j,a in enumerate(LEADS[1:]):
                if turn is None:
                    base=data.get((k,"lead00"),{}).get(ph)
                    advanced=data.get((k,a),{}).get(ph)
                else:
                    base=idx.get((k,"lead00",turn),{}).get(ph+"_cm")
                    advanced=idx.get((k,a,turn),{}).get(ph+"_cm")
                if base is not None and advanced is not None:
                    vals[i,j]=advanced-base
        matrices.append(vals)
    def color_range(values):
        finite=abs(values[np.isfinite(values)])
        return max(finite.max(initial=0.),.1)
    arc_scale=color_range(np.stack([m for (_,p,_),m in zip(panels,matrices) if p=="arc"]))
    for ax,(title,ph,turn),vals,letter in zip(axes.flat,panels,matrices,"abcdef"):
        limit=arc_scale if ph=="arc" else color_range(vals)
        ax.imshow(vals,cmap=cmap,norm=Normalize(-limit,limit),aspect="auto")
        ax.set(xticks=range(3),xticklabels=["0.6 s","1.2 s","2.0 s"],yticks=range(len(cases)),yticklabels=short)
        ax.tick_params(length=0,pad=4,labelsize=9)
        for i,line in enumerate(vals):
            for j,v in enumerate(line):
                label=("0.00" if abs(v)<.005 else f"{v:+.2f}") if np.isfinite(v) else "—"
                ax.text(j,i,label,ha="center",va="center",fontsize=9,color="white" if np.isfinite(v) and abs(v)>.63*limit else "#20272b")
        for i in range(1,len(cases)):ax.axhline(i-.5,color="white",lw=1.2 if i%2==0 else .5)
        ax.set_title(f"({letter}) {title}",loc="left",fontsize=11)
        for spine in ax.spines.values():spine.set_visible(False)
    fig.suptitle("相对到达圆弧入口才交接的误差变化（cm）　负值表示改善",fontsize=13)
    save(fig,"02_paired_paths")

def trajectory():
    key="C_wave";group=OUT/"continuous"/key/"turn1"
    if not (group/"lead20/series.csv").exists():return
    sgs=np.loadtxt(OUT/"runs"/key/"mhe/segments.csv",delimiter=",")
    origin=sgs[4,0]
    fig,axes=plt.subplots(4,1,figsize=(9.8,8.7),sharex=True,layout="constrained")
    for ax in axes:
        for idx,co in ((3,"#e9d69d"),(4,"#d4e7e2"),(5,"#e9d69d")):
            ax.axvspan(sgs[idx,0]-origin,sgs[idx,0]+sgs[idx,1]-origin,color=co,alpha=.57,lw=0)
        ax.axvline(0,color="#79888b",lw=.65,ls=":")
        ax.grid(axis="y",color="#d5dbdf",lw=.5)
    for a in ("replay","lead00","lead20"):
        d=group/a;tr=series(d);z=series(d,"authority");x=tr["s_truth_m"]-origin
        style={"replay":":","lead00":"--","lead20":"-"}[a]
        axes[0].plot(x,100*tr["ey_truth_m"],color=COL[a],ls=style,lw=1.65,label=CN[a] if a!="replay" else "三拍误差加权")
        axes[1].step(x,z["alpha"],where="post",color=COL[a],ls=style,lw=1.6)
        axes[2].plot(x,np.rad2deg(tr["delta_cmd_rad"]),color=COL[a],ls=style,lw=1.6)
        axes[3].plot(x,np.rad2deg(tr["wheel_rad"]),color=COL[a],ls=style,lw=1.6)
    handles,labels=axes[0].get_legend_handles_labels()
    fig.legend(handles+[Patch(facecolor="#e9d69d"),Patch(facecolor="#d4e7e2")],labels+["曲率换向","中间长圆弧"],
               loc="outside upper center",ncol=5,fontsize=9.5)
    axes[0].set_ylabel("割台横向误差（cm）");axes[0].axhline(0,color="#71787d",lw=.55)
    axes[1].set(ylabel="实际 RL 转向权重",ylim=(-.05,.85))
    axes[2].set_ylabel("下发后轮转角（°）")
    axes[3].set(ylabel="实际后轮转角（°）",xlabel="距第一段长圆弧入口的路径里程（m）",
                xlim=(sgs[1,0]-origin-3,sgs[8,0]-origin+12))
    for ax,l in zip(axes,"abcd"):ax.text(.008,.94,"("+l+")",transform=ax.transAxes,va="top")
    save(fig,"03_turn_trace")

def recovery(cases,idx):
    events=[(k,j) for k in cases for j in (1,2)]
    times=np.full((len(ARMS),len(events)),np.nan);text=np.full(times.shape,"—",dtype="<U12")
    for row,a in enumerate(ARMS):
        for col,(k,j) in enumerate(events):
            v=idx.get((k,a,j),{})
            if not v.get("exit_n"):continue
            if v.get("retained_s") is None:text[row,col]="×";continue
            times[row,col]=v["retained_s"];text[row,col]=f'{v["retained_s"]:.1f}'
    cm=plt.get_cmap("Blues").copy();cm.set_bad("#e2e5e7")
    fig,ax=plt.subplots(figsize=(12.2,4.7),layout="constrained")
    im=ax.imshow(times,cmap=cm,vmin=0,vmax=5,aspect="auto")
    fmt=lambda k,j:f'{k[0]}{"波" if k.endswith("wave") else "稳"}\n{j}'
    ax.set_xticks(range(len(events)),[fmt(k,j) for k,j in events]);ax.set_yticks(range(len(ARMS)),[CN[a] for a in ARMS])
    ax.tick_params(length=0,pad=5)
    for i in range(len(ARMS)):
        for j in range(len(events)):
            ax.text(j,i,text[i,j],ha="center",va="center",fontsize=8.5,color="white" if times[i,j]>=3.3 else "#26323a")
    for j in range(1,len(events)):ax.axvline(j-.5,color="white",lw=2 if j%2==0 else .5)
    for i in range(1,len(ARMS)):ax.axhline(i-.5,color="white",lw=1.7 if i==4 else .6)
    for sp in ax.spines.values():sp.set_visible(False)
    bar=fig.colorbar(im,ax=ax,shrink=.8,pad=.013);bar.set_label("持续回带时间（s）")
    ax.set_title("每次出弯后持续回到 ±5 cm 的时间",loc="left",fontsize=12)
    ax.set_xlabel("稳 = 无附加外力，波 = 车速波动，1、2 = 两次出口，× = 6 s 内未持续回带，— = 窗口不完整")
    save(fig,"04_recovery")
