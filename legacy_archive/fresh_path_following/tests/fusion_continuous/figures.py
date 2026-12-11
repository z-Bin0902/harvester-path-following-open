"""Plot the measured header paths, signed errors and the two independent outlet windows."""
import h5py
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
import numpy as np

from score import ARMS, FUSIONS, OUT, crossed, lasting_return, read

FIGURES=OUT/"figures"
BASE=ARMS[:4]
STYLES={
    "reference":("参考路径","#363c41",(0,(2,2)),1.2,9),
    "fixed":("Fixed-MPC","#bc5a18",(0,(6,2)),1.8,5),
    "mhe":("MHE-MPC","#245493",(0,(4,2,1,2)),1.8,4),
    "rl":("独立 RL","#138170","-",2.0,2),
    "error":("MHE-MPC＋RL｜最近三拍误差加权","#a0306d",(0,(8,2,2,2)),1.9,6),
    "entry":("长弧入口给 RL 80%，离弧恢复三拍","#bf5a18",(0,(5,2)),1.7,4),
    "early":("入弧前 2 s 给 RL 80%，离弧恢复三拍","#00856a","-",2.7,2),
    "exit_mhe":("入弧前 2 s 给 RL 80%，离弧恢复三拍，完整掉头后 MHE-MPC 独控 6 s","#354baf",(0,(2,2)),1.8,7),
}
INK="#263238";GRID="#dde4e5";BAND="#c4ded2";ARC="#f8ecd6"
BOUNDARIES=(("arc_in","^"),("arc_out","o"),("turn_out","s"))


def setup():
    path="/System/Library/Fonts/Supplemental/Arial Unicode.ttf"
    font_manager.fontManager.addfont(path)
    plt.rcParams.update({"font.family":font_manager.FontProperties(fname=path).get_name(),
        "font.size":10.5,"axes.unicode_minus":False,"axes.spines.top":False,"axes.spines.right":False,
        "axes.edgecolor":"#889395","axes.labelcolor":INK,"xtick.color":INK,"ytick.color":INK,
        "svg.fonttype":"path","axes.axisbelow":True,"figure.facecolor":"white"})


def draw(ax,key,x,y):
    _,color,ls,width,order=STYLES[key]
    ax.plot(x,y,color=color,ls=ls,lw=width,zorder=order,solid_capstyle="round")


def key_handle(key,present=True):
    txt,color,ls,width,_=STYLES[key]
    return Line2D([],[],color=color,ls=ls,lw=width+0.3,label=txt+("" if present else "（无有效记录）"))


def frame(ax,xy=False):
    ax.grid(True,axis="both" if xy else "y",color=GRID,lw=.6)
    if xy:
        ax.set_aspect("equal",adjustable="box")
        ax.set_xlabel("X（m）");ax.set_ylabel("Y（m）")
    else:
        ax.axhspan(-5,5,facecolor=BAND,alpha=.66,lw=0,zorder=0)
        ax.axhline(0,color="#798787",lw=.65,zorder=1)


def title(ax,txt):
    ax.set_title(txt,loc="left",fontsize=11.7,pad=8,color=INK)


def header(fig,main,sub):
    fig.text(.052,.968,main,fontsize=18,color=INK,ha="left",va="top")
    fig.text(.052,.917,sub,fontsize=11,color="#485a61",ha="left",va="top")


def save(fig,dest,scene,kind):
    for ext in ("png","svg"):
        fig.savefig(dest/f"{scene}_{kind}.{ext}",dpi=185,facecolor="white",bbox_inches="tight",pad_inches=.12)
    plt.close(fig)


def sliced(data, start, end):
    t=data["t_s"]; start=max(t[0],start);end=min(t[-1],end)
    if start>end:
        return {k:np.empty(0) for k in data.dtype.names}
    times=np.r_[start,t[(t>start+1e-9)&(t<end-1e-9)],end]
    return {k:np.interp(times,t,data[k]) for k in ("t_s","s_truth_m","header_x_m","header_y_m","ey_cm")}


def full_figure(key,label,route,sg,traces,dest):
    fig=plt.figure(figsize=(11.3,7.2))
    header(fig,"连续双 Ω 的割台实际轨迹",label+"　·　起点到终点，同一比例尺")
    fig.legend(handles=[key_handle(k,k=="reference" or k in traces) for k in ("reference",*BASE)],
               loc="upper left",bbox_to_anchor=(.048,.878),frameon=False,ncol=5,
               handlelength=2.9,columnspacing=1.45,fontsize=10.7)
    gs=fig.add_gridspec(2,1,left=.09,right=.97,top=.775,bottom=.085,height_ratios=(1.0,1.05),hspace=.43)
    ax=fig.add_subplot(gs[0]);frame(ax,True)
    for k in BASE:
        if k in traces:
            a=traces[k];draw(ax,k,a["header_x_m"],a["header_y_m"])
    draw(ax,"reference",route["X"],route["Y"])
    for s in (sg[1,0]*.48,(sg[8,0]+sg[9,0])*.5,(sg[16,0]+route["s"][-1])*.5):
        x,y=(np.interp([s-.75,s+.75],route["s"],route[v]) for v in ("X","Y"))
        ax.annotate("",xy=(x[1],y[1]),xytext=(x[0],y[0]),zorder=10,
                    arrowprops=dict(arrowstyle="-|>",color=INK,mutation_scale=11,lw=1.1))
    existing=next((traces[k] for k in BASE if k in traces),None)
    if existing is not None:
        x,y=existing["header_x_m"][0],existing["header_y_m"][0]
        ax.plot(x,y,"o",ms=4,color=INK,zorder=11)
        ax.annotate("起点",(x,y),xytext=(4,-16),textcoords="offset points",fontsize=9)
    x,y=route["X"][-1],route["Y"][-1]
    ax.plot(x,y,"s",ms=4,color=INK,zorder=11)
    ax.annotate("终点",(x,y),xytext=(-6,6),ha="right",textcoords="offset points",fontsize=9)
    ax.margins(x=.045,y=.23)
    title(ax,"割台轨迹")
    er=fig.add_subplot(gs[1]);frame(er)
    for k in BASE:
        if k in traces:
            a=traces[k];draw(er,k,a["s_truth_m"],a["ey_cm"])
    for j,cn in enumerate(("一","二")):
        lo,hi=sg[8*j+np.array([1,8]),0]
        er.axvspan(lo,hi,color=ARC,lw=0,zorder=-3)
        er.text((lo+hi)/2,.96,f"第{cn}次掉头",ha="center",va="top",fontsize=9,
                transform=er.get_xaxis_transform(),color="#785a27")
    er.set_xlim(0,route["s"][-1]);er.margins(y=.23)
    er.set_ylabel("割台横向误差（cm）");er.set_xlabel("沿参考路径的累计里程（m）")
    title(er,"全程横向误差　·　行进方向左侧为正，绿色为 ±5 cm")
    save(fig,dest,key,"01_全程")


def turn_figure(key,label,route,sg,traces,dest):
    fig=plt.figure(figsize=(15.5,8.8))
    subtitle=label+"　·　两次掉头来自同一趟连续作业"
    if "early" in traces and "exit_mhe" in traces:
        segments=[a[a["s_truth_m"]<sg[8,0]] for a in (traces["early"],traces["exit_mhe"])]
        x,y=segments
        if len(x) and len(x)==len(y) and all(np.allclose(x[k],y[k],rtol=0,atol=1e-9)
                                            for k in ("t_s","header_x_m","header_y_m")):
            subtitle+="　·　两种提前方案在第一次完整掉头出口前重合"
    header(fig,"两次掉头的交接轨迹与横向误差",subtitle)
    order=("reference","error","entry","early","exit_mhe")
    handles=[key_handle(k,k=="reference" or k in traces) for k in order]
    fig.legend(handles=handles,loc="upper left",bbox_to_anchor=(.047,.885),ncol=3,
               frameon=False,fontsize=10.4,handlelength=3,columnspacing=2.0,labelspacing=.65)
    gs=fig.add_gridspec(2,3,left=.065,right=.982,top=.735,bottom=.103,
                       width_ratios=(.96,1.29,.83),hspace=.49,wspace=.32)
    axes=[]
    for j,cn in enumerate(("一","二")):
        xy,err,zoom=[fig.add_subplot(gs[j,i]) for i in range(3)]
        frame(xy,True);frame(err);frame(zoom)
        turn,arc,leave,end=sg[8*j+np.array([1,4,5,8]),0]
        start_s=turn-6;end_s=end
        for k in FUSIONS:
            if k not in traces:
                continue
            a=traces[k];t=a["t_s"];s=a["s_truth_m"]
            start=crossed(t,s,start_s)
            if start is None:continue
            out=crossed(t,s,end);stop=t[-1] if out is None else min(t[-1],out+6.)
            b=sliced(a,start,stop)
            end_s=max(end_s,b["s_truth_m"][-1])
            draw(xy,k,b["header_x_m"],b["header_y_m"])
            draw(err,k,b["s_truth_m"]-turn,b["ey_cm"])
            if k!="error":
                hits=np.flatnonzero((t>=start)&(t<=stop)&(a["allocation_code"]==2)&
                                    np.isclose(a["rl_weight"],.8,atol=1e-9,rtol=0))
                if len(hits):
                    idx=hits[0]
                    err.plot(s[idx]-turn,a["ey_cm"][idx],marker="|",ms=10,mew=1.8,
                             color=STYLES[k][1],zorder=10)
            if out is None: continue
            post=sliced(a,out,out+6);draw(zoom,k,post["t_s"]-out,post["ey_cm"])
            returned=lasting_return(t,a["ey_cm"],out)["retained_s"]
            if returned is not None:
                zoom.plot(returned,np.interp(out+returned,t,a["ey_cm"]),marker="o",mfc="white",
                          mec=STYLES[k][1],mew=1.5,ms=5,zorder=12)
        m=(route["s"]>=start_s)&(route["s"]<=end_s)
        draw(xy,"reference",route["X"][m],route["Y"][m])
        for (_,symbol),s0 in zip(BOUNDARIES,(arc,leave,end)):
            x,y=(np.interp(s0,route["s"],route[k]) for k in ("X","Y"))
            xy.plot(x,y,marker=symbol,ms=5,mfc="white",mec=INK,mew=1.1,zorder=11)
        err.axvspan(arc-turn,leave-turn,color=ARC,lw=0,zorder=-3)
        err.axvline(end-turn,color="#687574",lw=.95,ls=":",zorder=0)
        err.text((arc+leave)*.5-turn,.96,"长圆弧",ha="center",va="top",transform=err.get_xaxis_transform(),
                 fontsize=9,color="#785a27")
        err.text(end-turn+.4,.96,"出弯",ha="left",va="top",transform=err.get_xaxis_transform(),fontsize=9,color=INK)
        err.set_xlim(start_s-turn,end_s-turn+.2);err.set_xlabel("距本次掉头起点的里程（m）")
        err.set_ylabel("横向误差（cm）");err.margins(y=.23)
        zoom.set_ylim(-15,15);zoom.set_yticks((-15,-5,0,5,15));zoom.set_xlim(0,6.05)
        zoom.set_xlabel("完整掉头结束后（s）");zoom.set_ylabel("横向误差（cm）")
        xy.margins(x=.08,y=.14)
        title(xy,f"第{cn}次掉头　割台轨迹")
        title(err,"同一路段的有符号误差");title(zoom,"出弯后 6 s　±15 cm 放大")
        axes.append(err)
    low=min(ax.get_ylim()[0] for ax in axes);high=max(ax.get_ylim()[1] for ax in axes)
    for ax in axes:ax.set_ylim(low,high)
    fig.text(.066,.027,"轨迹图　△ 长圆弧入口　○ 长圆弧末端　□ 完整掉头结束"
             "　　　误差图　左偏为正，绿色为 ±5 cm。中图彩色短竖线为首次给足 RL 80%，右图空心点为持续回带。",
             fontsize=10,color="#42535a")
    save(fig,dest,key,"02_交接")


def main():
    setup();FIGURES.mkdir(exist_ok=True)
    for c in read(OUT/"protocol.json")["scenes"]:
        key=c["id"];folder=OUT/"runs"/key
        sg=np.loadtxt(folder/"mhe/segments.csv",delimiter=",")
        with h5py.File(folder/"mhe/run.mat") as f:
            group=f["d/path/samples"];route={k:group[k][()].ravel() for k in ("s","X","Y")}
        traces={k:np.genfromtxt(folder/k/"trajectory.csv",delimiter=",",names=True,ndmin=1)
                for k in ARMS if (folder/k/"trajectory.csv").exists()}
        label=f"路径 {key[0]}　·　"+("车速波动" if c["force_n"] else "无附加纵向力")+"　·　目标 2.0 m/s"
        full_figure(key,label,route,sg,traces,FIGURES)
        turn_figure(key,label,route,sg,traces,FIGURES)


if __name__=="__main__":
    main()
