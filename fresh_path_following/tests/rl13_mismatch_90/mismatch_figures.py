"""Publication plots for the five frozen controllers under physical mismatch."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.colors import LinearSegmentedColormap, SymLogNorm
from matplotlib.lines import Line2D
from matplotlib.ticker import FuncFormatter, NullFormatter
import numpy as np

from mismatch_launch import LEVELS, OUT, folder, read
from mismatch_score import PHASES, numeric_log, series, tables
from figures import style, axes_style, INK

FIG=OUT/"figures"
ARMS=("r06","bc13","m_s04","fixed","mhe")
NAMES={"r06":"十三点 R06","bc13":"十三点纯模仿","m_s04":"原 M-s04","fixed":"Fixed-MPC","mhe":"MHE-MPC"}
LEVEL={"k0":"名义","tire":"软胎","load":"满载","steer":"慢转向","combined":"三项叠加"}
PHASE={"initial":"上线 0–6 s","straight":"稳定直线","arc":"90° 圆弧","exit":"出弯后 6 s"}
COLOR={"r06":"#BA492B","bc13":"#527DA6","m_s04":"#836696","fixed":"#333F47","mhe":"#187C72"}
LINES={"r06":"-","bc13":"--","m_s04":"-.","fixed":(0,(2.5,1.5)),"mhe":"-"}


def label_grid(ax, xs, ys):
    ax.set_xticks(range(len(xs)),xs)
    ax.set_yticks(range(len(ys)),ys)
    ax.tick_params(axis="both",length=0,pad=7)
    ax.xaxis.tick_top()
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_xticks(np.arange(.5,len(xs)-.5),minor=True)
    ax.set_yticks(np.arange(.5,len(ys)-.5),minor=True)
    ax.grid(which="minor",color="white",linewidth=1.5)
    ax.tick_params(which="minor",length=0)


def completion(rows):
    fig,ax=plt.subplots(figsize=(8.1,4.50))
    fig.subplots_adjust(left=.13,right=.98,top=.86,bottom=.14)
    groups={(l,a):[r for r in rows if r["level"]==l and r["arm"]==a and r["completed"]=="True"]
            for a in ARMS for l in LEVELS}
    data=np.array([[len(groups[l,a]) for a in ARMS] for l in LEVELS])
    cmap=LinearSegmentedColormap.from_list("completion",["#F4E1D7","#E9ECE4","#327B72"])
    ax.imshow(data,cmap=cmap,vmin=0,vmax=24,aspect="auto",interpolation="nearest")
    label_grid(ax,[NAMES[a] for a in ARMS],[LEVEL[l] for l in LEVELS])
    for i,l in enumerate(LEVELS):
        for j,a in enumerate(ARMS):
            group=groups[l,a]
            left=sum(r["side"]=="L" for r in group)
            ink="white" if len(group)>=21 else INK
            ax.text(j,i-.10,f"{len(group)} / 24",ha="center",va="center",fontsize=12,color=ink,weight="bold")
            ax.text(j,i+.21,f"左 {left}  ·  右 {len(group)-left}",ha="center",va="center",fontsize=8,color=ink)
    fig.text(.55,.054,"到达路径终点的场数。每格 24 场，左、右 90° 弯各 12 场。",ha="center",fontsize=10)
    return fig


def phase_changes(own):
    fig,axes=plt.subplots(2,2,figsize=(11,7.4))
    fig.subplots_adjust(left=.08,right=.995,top=.91,bottom=.17,wspace=.25,hspace=.54)
    idx={(r["level"],r["arm"],r["phase"]):r for r in own}
    levels=list(LEVELS)[1:]
    scale=max(10,max(abs(float(r["change_cm"])) for r in own if r.get("change_cm") and r["phase"] in PHASES))
    norm=SymLogNorm(linthresh=1,linscale=.75,vmin=-scale,vmax=scale)
    cmap=LinearSegmentedColormap.from_list("error_change",["#24677A","#A8CFD0","#F9F8F3","#EDB697","#933D2B"])
    labs=["R06","纯模仿","M-s04","Fixed-MPC","MHE-MPC"]
    for letter,ax,p in zip("abcd",axes.ravel(),PHASES):
        v=np.array([[float(idx[l,a,p].get("change_cm") or "nan") for a in ARMS] for l in levels])
        im=ax.imshow(np.ma.masked_invalid(v),norm=norm,cmap=cmap,aspect="auto",interpolation="nearest")
        label_grid(ax,labs,[LEVEL[l] for l in levels])
        ax.set_title(f"({letter})  {PHASE[p]}",loc="left",pad=30)
        for i,l in enumerate(levels):
            for j,a in enumerate(ARMS):
                cell=idx[l,a,p]; n=int(cell["n"]); value=v[i,j]
                ink="white" if n and (norm(value)>.84 or norm(value)<.15) else INK
                text=(f"{value:+.3f}" if abs(value)<.01 else f"{value:+.2f}") if n else "—"
                if n<24:
                    text+=f"\n(n={n})"
                ax.text(j,i,text,ha="center",va="center",color=ink,fontsize=9,linespacing=1.1)
    axbar=fig.add_axes([.32,.087,.39,.018])
    ticks=[k for k in (-100,-30,-10,-3,-1,0,1,3,10,30,100) if abs(k)<=scale]
    bar=fig.colorbar(im,cax=axbar,orientation="horizontal",ticks=ticks)
    bar.ax.set_xticklabels([str(k) for k in ticks]);bar.outline.set_visible(False)
    fig.text(.52,.035,"与同一控制器在同一名义场景的 RMS 差值 (cm)，正值表示误差增大。未标 n 的单元为 24 场。",ha="center",fontsize=10)
    return fig


def side_comparison(paired):
    fig,axes=plt.subplots(2,2,figsize=(10.1,6.7))
    fig.subplots_adjust(left=.09,right=.985,top=.90,bottom=.12,hspace=.62,wspace=.28)
    idx={(r["level"],r["side"],r["reference"],r["phase"]):r for r in paired if r["clean"]=="False"}
    for i,p in enumerate(("arc","exit")):
        for j,(side,b) in enumerate((("R","fixed"),("L","m_s04"))):
            ax=axes[i,j]; cells=[idx[l,side,b,p] for l in LEVELS]; x=np.arange(len(cells))
            ys=[np.array([float(c.get(key) or "nan") for c in cells]) for key in ("tested_cm","reference_cm")]
            for k,(y0,y1) in enumerate(zip(*ys)):
                ax.plot([k-.11,k+.11],[y0,y1],color="#A5B2B6",lw=1.2,zorder=2)
            for dx,y,arm,marker in ((-.11,ys[0],"r06","D"),(.11,ys[1],b,"o")):
                ax.scatter(x+dx,y,s=43,c=COLOR[arm],marker=marker,edgecolor="white",lw=.7,label=NAMES[arm],zorder=3)
            ax.set_xticks(x,[f"{LEVEL[l]}\n{c['n']}/12" for l,c in zip(LEVELS,cells)])
            ax.set_yscale("log");ax.set_xlim(-.45,len(cells)-.55)
            low=np.nanmin(ys)*.68;high=np.nanmax(ys)*1.55
            ax.set_yticks([v for v in (.2,.5,1,2,5,10,20,50,100,200) if low<=v<=high])
            ax.set_ylim(low,high);ax.yaxis.set_major_formatter(FuncFormatter(lambda y,pos:f"{y:g}"))
            ax.yaxis.set_minor_formatter(NullFormatter());ax.set_ylabel("割台横向 RMS (cm)")
            direction="右弯" if side=="R" else "左弯"
            ax.set_title(f"({'abcd'[2*i+j]})  {direction} · {PHASE[p]}",loc="left",pad=8)
            ax.legend(loc="upper left",ncol=2,fontsize=8,handlelength=1.2,columnspacing=1.1)
            axes_style(ax)
    fig.text(.53,.028,"纵轴为对数刻度。横轴下的分数为两控制器均完整通过该阶段的场数 / 同方向全部场数。",ha="center",fontsize=10)
    return fig


def arm_handles():
    return [Line2D([0],[0],color=COLOR[a],ls=LINES[a],lw=1.8,label=NAMES[a]) for a in ARMS]


def trace_figure(case, rows):
    fig,axes=plt.subplots(2,2,figsize=(10.4,6.6),sharex=True)
    fig.subplots_adjust(left=.08,right=.98,top=.86,bottom=.12,wspace=.25,hspace=.40)
    ini=case["start_s_m"];entry=case["lead_in_m"];leave=entry+case["R_m"]*np.pi/2
    native=series(folder(case,"r06","k0"))
    full={(r["level"],r["arm"]):r["completed"]=="True" for r in rows if r["case_id"]==case["case_id"]}
    for ax,level,letter in zip(axes.ravel(),list(LEVELS)[1:],"abcd"):
        ax.axvspan(entry,leave,facecolor="#E6EEE7",zorder=0)
        ax.axhline(0,color="#9AA6A6",lw=.6)
        ax.plot(native["s_truth_m"],100*native["ey_truth_m"],color="#898F91",ls=":",lw=1.5,zorder=2)
        for a in reversed(ARMS):
            data=series(folder(case,a,level))
            x=data["s_truth_m"]; y=100*data["ey_truth_m"]
            ax.plot(x,y,color=COLOR[a],ls=LINES[a],lw=1.4,alpha=.97,zorder=3)
            if not full[level,a]:
                ax.scatter(x[-1],y[-1],color=COLOR[a],marker="x",s=42,linewidths=1.5,zorder=5)
        ax.set(xlim=(ini-.8,leave+case["lead_out_m"]+.3),ylabel="横向误差 (cm)")
        if letter in "cd":ax.set_xlabel("参考路径里程 (m)")
        ax.set_title(f"({letter})  {LEVEL[level]}",loc="left",pad=6)
        axes_style(ax)
    legend=arm_handles()+[Line2D([0],[0],color="#898F91",ls=":",lw=1.7,label="名义 R06")]
    fig.legend(handles=legend,loc="upper center",ncol=6,bbox_to_anchor=(.53,.991),columnspacing=1.25,fontsize=9)
    fig.text(.53,.027,"右弯，半径 5.40 m，车速 1.15 m/s，初偏 60 cm、车头背离 10°。阴影为圆弧，× 为提前终止。",ha="center",fontsize=9.5)
    return fig


def wheel_figure(case):
    fig,axes=plt.subplots(2,2,figsize=(10.0,6.2),sharex="col",sharey="row")
    fig.subplots_adjust(left=.09,right=.975,top=.86,bottom=.12,wspace=.15,hspace=.27)
    for j,l in enumerate(("k0","steer")):
        f=folder(case,"r06",l); tr=series(f); e=100*tr["ey_truth_m"]
        tw=np.genfromtxt(f/"truth.csv",names=True,delimiter=",")
        t=tr["t_s"];valid=tw["t_s"]<=t[-1]+1e-8;turn=abs(tr["kappa_per_m"])>1e-9
        for ax in axes[:,j]:
            if turn.any():
                ax.axvspan(t[turn][0],t[turn][-1],facecolor="#E6EEE7",zorder=0)
            axes_style(ax)
        axes[0,j].plot(t,e,color=COLOR["r06"],lw=1.7)
        axes[0,j].axhline(0,color="#89999D",lw=.6)
        axes[1,j].step(t,np.rad2deg(tr["delta_cmd_rad"]),where="post",color="#576A8D",ls="--",lw=1.45)
        axes[1,j].plot(tw["t_s"][valid],np.rad2deg(tw["delta_rad"][valid]),color="#B25B35",lw=1.7)
        axes[1,j].set_xlabel("时间 (s)")
        axes[0,j].set_title(f"({'ab'[j]})  {LEVEL[l]}",loc="left",pad=8)
        if read(f/"result.json").get("path_completed") is False:
            axes[0,j].scatter(t[-1],e[-1],marker="x",s=48,linewidths=1.7,color=COLOR["r06"],zorder=4)
    axes[0,0].set_ylabel("割台横向误差 (cm)")
    axes[1,0].set_ylabel("后轮转角 (°)")
    right_lim=max(1,series(folder(case,"r06","k0"))["t_s"][-1])+1
    for ax in axes[1]:
        ax.set_xlim(-.5,right_lim)
    fig.legend(handles=[Line2D([0],[0],ls="--",color="#576A8D",lw=1.6,label="转向命令"),
                        Line2D([0],[0],color="#B25B35",lw=1.8,label="实际后轮角")],
               loc="upper center",bbox_to_anchor=(.53,.988),ncol=2)
    fig.text(.54,.028,"同一 R06 策略、同一右弯起点。阴影为已行驶的圆弧段，两列时间与纵轴刻度相同。",ha="center",fontsize=9.5)
    return fig


def identification_figure(case):
    fig,axes=plt.subplots(2,1,figsize=(8.2,5.6),sharex=True)
    fig.subplots_adjust(left=.13,right=.95,top=.88,bottom=.15,hspace=.28)
    time_key="/r/logs/mhe/actuator/t";value_key="/r/logs/mhe/actuator/values"
    colors={"k0":"#3C627B","steer":"#BA492B","combined":"#207B71"}
    styles={"k0":"-","steer":"-","combined":"--"}
    for index,(ax,row,unit) in enumerate(zip(axes,(2,3),("固有频率 (rad/s)","阻尼比"))):
        for l in colors:
            f=folder(case,"mhe",l)
            ds=numeric_log(f/"run.mat",[time_key,value_key]); t=ds[time_key].ravel(); est=ds[value_key]
            keep=t<=series(f)["t_s"][-1]+1e-8
            ax.step(t[keep],est[row,keep],where="post",label=LEVEL[l],color=colors[l],ls=styles[l],lw=1.55)
        for l in ("k0","steer"):
            true_value=LEVELS[l][row]
            ax.axhline(true_value,color=colors[l],ls=":",lw=1.05,alpha=.8)
            ax.annotate(f"{true_value:g}",xy=(1,true_value),xycoords=("axes fraction","data"),xytext=(3,0),textcoords="offset points",
                        ha="left",va="center",color=colors[l],fontsize=8)
        ax.set_ylabel(unit);axes_style(ax)
        ax.set_title(f"({'ab'[index]})  在线有效参数",loc="left",pad=6)
    handles,labels=axes[0].get_legend_handles_labels()
    fig.legend(handles,labels,loc="upper center",bbox_to_anchor=(.52,.998),ncol=3)
    axes[1].set_xlabel("时间 (s)")
    fig.text(.52,.035,"同一 1.15 m/s 右弯。点线为车辆真值，阶梯线为控制器中的参数，首次有效辨识前取共同先验。",ha="center",fontsize=9)
    return fig


def generate():
    style();FIG.mkdir(exist_ok=True)
    rows=tables(OUT/"phase_scores.csv")
    own=tables(OUT/"within_controller_changes.csv");paired=tables(OUT/"paired_r06_vs_others.csv")
    case=next(c for c in read(OUT/"protocol.json")["cases"] if c["case_id"]=="R540_V115_large_away_R")
    plots=[("01_completion",completion(rows)),("02_phase_change_cm",phase_changes(own)),
           ("03_direction_pairs",side_comparison(paired)),("04_matched_traces",trace_figure(case,rows)),
           ("05_steering_response",wheel_figure(case)),("06_mhe_steering_estimate",identification_figure(case))]
    with PdfPages(FIG/"mismatch_90_figures.pdf",metadata={"Title":"五种控制器在参数失配下的 90° 路径跟踪"}) as pdf:
        for name,fig in plots:
            fig.savefig(FIG/(name+".png"),dpi=300,facecolor="white")
            pdf.savefig(fig,facecolor="white")
            plt.close(fig)


if __name__=="__main__":
    generate()
