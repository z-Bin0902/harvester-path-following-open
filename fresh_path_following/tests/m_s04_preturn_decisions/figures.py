"""Render the preturn audit from the actual frozen-policy traces and new rollouts."""
import argparse
import csv
from pathlib import Path
import runpy

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np


ROOT = Path(__file__).resolve().parents[2]
STUDY = ROOT/"results/m_s04_preturn_decisions"
OUT = STUDY/"figures"
SOURCE = ROOT/"results/headland_90_20261127/runs"
ORIGINAL = runpy.run_path(str(ROOT/"tests/symmetry_followup_20261127/replay_actor.py"))
RUST = "#BA4B2D"
BLUE = "#1F577A"
GREEN = "#0A796B"
PURPLE = "#80498D"
GRAY = "#5F707A"
GRID = "#DBE2E5"
INK = "#23313C"
KEYS = ("ey","epsi","vx","vy","yaw_rate","wheel","curvature","prev_cmd","wheel_rate","near","mid","far")
LABELS = ("Lateral error","Heading error","Forward speed","Lateral speed","Yaw rate","Rear-wheel angle",
          "Current curvature","Previous command","Rear-wheel rate","0.4 s preview","1.2 s preview","2.6 s preview")
UNITS = ("cm","°","m/s","m/s","°/s","°","m⁻¹","°","°/s","m⁻¹","m⁻¹","m⁻¹")
SCALE = np.array([200,90,2,1,180/np.pi,32,1/5.2,32,16,1/5.2,1/5.2,1/5.2])
BLUE_KEY = Line2D([],[],color=BLUE,lw=1.8,ls=(0,(4,2)),label="Left turn, reflected into right-turn coordinates")
RED_KEY = Line2D([],[],color=RUST,lw=1.4,marker="o",ms=3,mfc="white",label="Original right turn")


def read(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def arr(rows, key):
    return np.array([float(row[key]) for row in rows])


def style(ax, grid="y"):
    ax.spines[["top","right"]].set_visible(False)
    ax.spines[["left","bottom"]].set_color("#7E8A91")
    ax.tick_params(length=2.8, width=.6, color="#7E8A91")
    ax.set_axisbelow(True)
    ax.grid(axis=grid, color=GRID, lw=.55)


def save(fig, stem):
    OUT.mkdir(exist_ok=True, parents=True)
    for ext in ("pdf","png"):
        fig.savefig(OUT/f"{stem}.{ext}",dpi=330,facecolor="white")
    plt.close(fig)


def original_traces():
    data = []
    for side in ("L","R"):
        t,z=ORIGINAL["load"](SOURCE/f"away_{side}_RL")
        w=(t>=15.-1e-8)&(t<=20.+1e-8)
        assert w.sum()==26
        data.append((t[w],z[w]))
    assert np.array_equal(data[0][0],data[1][0])
    return data[0][0], data[0][1], data[1][1]


def signals(ax,t,l,r, *, step=False):
    draw="steps-post" if step else "default"
    ax.plot(t,r,color=RUST,lw=1.3,marker="o",markersize=2.6,markerfacecolor="white",mew=.65,
            drawstyle=draw,clip_on=False)
    ax.plot(t,l,color=BLUE,lw=1.7,ls=(0,(4,2)),drawstyle=draw,clip_on=False)


def obs_figure():
    time,left,right = original_traces()
    l=left[:,:12]*ORIGINAL["SIGN"]*SCALE
    r=right[:,:12]*SCALE
    assert np.allclose(l[:,9:],r[:,9:],atol=1e-8)
    fig,axes=plt.subplots(4,3,sharex=True,figsize=(9.05,8.15))
    fig.subplots_adjust(left=.084,right=.973,bottom=.095,top=.912,hspace=.77,wspace=.42)
    fig.legend(handles=[BLUE_KEY,RED_KEY],loc="upper center",bbox_to_anchor=(.5,.995),
               ncol=2,columnspacing=2,frameon=False)
    for i,ax in enumerate(axes.flat):
        signals(ax,time,l[:,i],r[:,i],step=(i in (6,7,9,10,11)))
        ax.set_title(f"({chr(97+i)})  {LABELS[i]}",loc="left")
        ax.set_ylabel(UNITS[i],labelpad=1)
        if i in (6,9,10,11):
            ax.set_ylim(-.197,.026)
            ax.set_yticks([-.16,-.08,0])
        else:
            ax.yaxis.set_major_locator(MaxNLocator(4))
            ax.ticklabel_format(style="plain",axis="y",useOffset=False)
        ax.set_xlim(14.95,20.10);ax.set_xticks(range(15,21))
        style(ax)
    for ax in axes[-1]:
        ax.set_xlabel("Time from start (s)")
    fig.text(.083,.021,"Markers follow the original 0.2 s control clock. The point at 20.0 s is the first in-arc sample.",color=GRAY,fontsize=8)
    save(fig,"paired_observations")


def decision_figure():
    time,left,right=original_traces()
    table=[r for r in read(STUDY/"attribution/ticks.csv") if 15-1e-8<=float(r["t_s"])<=20+1e-8]
    assert np.allclose(arr(table,"t_s"),time)
    fig,axes=plt.subplots(3,1,sharex=True,figsize=(7.8,6.35))
    fig.subplots_adjust(left=.115,right=.97,top=.90,bottom=.109,hspace=.62)
    fig.legend(handles=[BLUE_KEY,RED_KEY],loc="upper center",bbox_to_anchor=(.5,.99),frameon=False,ncol=2)
    signals(axes[0],time,-left[:,12]*3.2,right[:,12]*3.2,step=True)
    signals(axes[1],time,-np.rad2deg(left[:,13]),np.rad2deg(right[:,13]),step=True)
    ax=axes[2]
    for name,c,ls,label in (("delta_gap_deg",INK,"-","Total increment gap"),
              ("policy_defect_deg",PURPLE,(0,(4,2)),"Policy asymmetry"),
              ("feedback_deg",GREEN,(0,(1.5,1.2)),"Feedback-state difference")):
        ax.plot(time,arr(table,name),lw=1.55,ls=ls,color=c,label=label)
    ax.legend(ncol=3,loc="upper left",bbox_to_anchor=(.2,1.28),borderaxespad=0,
              fontsize=7.5,frameon=False,handlelength=1.8,columnspacing=.9)
    for i,(ax,title,unit) in enumerate(zip(axes,("Requested steering increment","Applied steering command","Increment gap"),("° per sample","°","° per sample"))):
        ax.set_title(f"({chr(97+i)})  {title}",loc="left")
        ax.set_ylabel(unit);ax.axhline(0,lw=.68,color="#95A0A6");style(ax)
        for s in (17.4,18.8,19.6):
            ax.axvline(s,color="#8B979E",ls=(0,(2,3)),lw=.7,zorder=0)
        ax.yaxis.set_major_locator(MaxNLocator(4))
    axes[0].set_ylim(top=max(np.max(-left[:,12]*3.2),np.max(right[:,12]*3.2))*1.39)
    for s,lab in ((17.4,"2.6 s"),(18.8,"1.2 s"),(19.6,"0.4 s")):
        axes[0].text(s-.025,.97,lab,va="top",ha="right",transform=axes[0].get_xaxis_transform(),color=GRAY,fontsize=7.8)
    ax.set_xlim(14.96,20.05);ax.set_xticks(np.arange(15,21));ax.set_xlabel("Time from start (s)")
    fig.text(.115,.024,"Vertical guides mark the first nonzero far, middle and near curvature previews.",color=GRAY,fontsize=8)
    save(fig,"preturn_decisions")


def attribution_figure():
    rows=[r for r in read(STUDY/"attribution/ticks.csv") if 15-1e-8<=float(r["t_s"])<20-1e-8]
    assert len(rows)==25
    m=np.vstack([arr(rows,"neutral_defect_deg"),*[arr(rows,"sh_defect_"+k) for k in KEYS]])
    f=np.vstack([np.zeros(len(rows)),*[arr(rows,"sh_feedback_"+k) for k in KEYS]])
    total=m+f
    assert np.max(abs(total.sum(0)-arr(rows,"delta_gap_deg")))<3e-4
    labels=["Neutral-input offset",*LABELS]
    fig,(ax,b)=plt.subplots(1,2,figsize=(10.4,5.60),sharey=True,gridspec_kw={"width_ratios":[1.55,1]})
    fig.subplots_adjust(left=.168,right=.978,top=.875,bottom=.255,wspace=.13)
    lim=np.max(abs(total))
    h=ax.imshow(total,aspect="auto",interpolation="nearest",cmap="PuOr_r",vmin=-lim,vmax=lim,extent=[14.9,19.9,len(labels)-.5,-.5])
    ax.set_yticks(np.arange(len(labels)),labels);ax.set_xticks(np.arange(15,20));ax.set_xlabel("Time from start (s)")
    ax.set_title("(a)  Signed contribution at every control sample",loc="left")
    ax.tick_params(length=0,axis="y")
    for y in np.arange(.5,len(labels)-.5):
        ax.axhline(y,lw=.48,color="white",alpha=.8)
    bar=fig.add_axes([.168,.104,.28,.018]);cb=fig.colorbar(h,cax=bar,orientation="horizontal");cb.outline.set_visible(False)
    cb.set_label("Steering increment (° per sample)",fontsize=8);cb.ax.tick_params(labelsize=7.7)
    y=np.arange(len(labels))
    use=arr(rows,"t_s") >= 17.4-1e-8
    assert use.sum()==13
    for z,shift,c,lab in ((m,-.17,PURPLE,"Policy asymmetry"),(f,.17,GREEN,"Feedback-state difference")):
        b.barh(y+shift,z[:,use].sum(1),height=.27,color=c,label=lab)
    b.plot(total[:,use].sum(1),y,color=INK,ls="none",marker="D",ms=3.4,mfc="white",mew=1,label="Net")
    b.set_xlabel("Contribution summed over 13 samples (°)")
    b.set_title("(b)  From first far preview to 19.8 s",loc="left")
    b.axvline(0,lw=.7,color=GRAY);b.tick_params(axis="y",length=0)
    style(b,grid="x")
    b.spines["left"].set_visible(False)
    b.legend(loc="lower left",bbox_to_anchor=(0,-.32),ncol=1,frameon=False,fontsize=8)
    fig.text(.168,.02,"Shapley contributions use a straight, neutral-steer reference at 1 m/s. Positive values add to the right-turn steering excess.",fontsize=8,color=GRAY)
    save(fig,"action_attribution")


CASES = {"original":"Original right policy",
         "start_to_entry":"Start to 19.8 s", "pre5":"15.0–19.8 s", "preview":"17.4–19.8 s",
         "from20":"From 20.0 s", "from_preview":"From 17.4 s", "from15":"From 15.0 s", "always":"From start",
         "preview_response":"Preview response only*", "other_response":"Other response only*"}
TRACE = {"original":(RUST,"-"),"pre5":(BLUE,(0,(4,1.8))),"from20":(PURPLE,(0,(4,1.8,1.2,1.8))),"always":(GREEN,"-")}


def closed_figure():
    p=STUDY/"closed_loop"
    cases=list(CASES)
    scores=read(p/"scores.csv")+read(p/"input_group_scores.csv")
    data={r["case"]:r for r in scores if int(float(r["grid_ms"]))==10}
    assert all(c in data for c in cases)
    fig,(a,b)=plt.subplots(1,2,figsize=(10.4,5.2),gridspec_kw={"width_ratios":[1.2,1.03]})
    fig.subplots_adjust(left=.086,right=.944,top=.86,bottom=.236,wspace=.67)
    for i,c in enumerate(cases):
        raw=read(p/"runs"/("grid10_"+c)/"series.csv")
        t=arr(raw,"t_s");ey=-100*arr(raw,"ey_truth_m")
        arc=abs(arr(raw,"kappa_per_m"))>1e-9
        last_arc=t[arc][-1]
        rec=(last_arc+1e-8<t)&(t<=last_arc+6+1e-8)
        for field,mask in (("arc_rms_cm",arc),("exit_rms_cm",rec),("bend_rms_cm",arc|rec)):
            assert abs(np.sqrt(np.mean(ey[mask]**2))-float(data[c][field]))<1e-6
        if c in TRACE:
            color,pat=TRACE[c]
            show=(t>=15-1e-6)&(t<=34.8+1e-6)
            a.plot(t[show],ey[show],color=color,ls=pat,lw=1.65,label=CASES[c])
        row=data[c]
        color=TRACE.get(c,(INK,"-"))[0]
        for j,(phase,marker) in enumerate((("arc_rms_cm","o"),("exit_rms_cm","s"),("bend_rms_cm","D"))):
            b.plot(float(row[phase]),i+(j-1)*.195,marker=marker,c=color,
                   markersize=4.6,markeredgewidth=.95,mfc=color if j==2 else "white",ls="none")
        b.text(1.015,i,f'{float(row["bend_rms_cm"]):.2f}',transform=b.get_yaxis_transform(),
               ha="left",va="center",color=color,fontsize=8)
    a.axhline(0,lw=.65,color="#7E8A91")
    a.axvspan(20,29,color="#D6E2E3",alpha=.40,zorder=-1)
    a.text(26.5,.975,"90° arc",transform=a.get_xaxis_transform(),ha="center",va="top",fontsize=7.7,color=GRAY)
    a.set_xlabel("Time from start (s)");a.set_ylabel("Inward lateral error (cm)")
    a.set_xlim(14.9,34.9);a.set_title("(a)  Closed-loop right-turn trajectories",loc="left")
    b.set_ylim(len(cases)-.44,-.5);b.set_yticks(range(len(cases)),list(CASES.values()));b.tick_params(axis="y",length=0)
    b.set_title("(b)  RMS by intervention",loc="left");b.set_xlabel("Lateral RMS (cm)")
    b.legend(handles=[Line2D([],[],ls="none",color=INK,marker=mk,mfc="white" if j<2 else INK,ms=4.5,label=l)
                       for j,(l,mk) in enumerate((("Arc","o"),("Exit (6 s)","s"),("Combined","D")))],
             loc="upper left",bbox_to_anchor=(-.025,1.19),fontsize=7.7,frameon=False,ncol=3,handlelength=1,columnspacing=1.1)
    a.legend(loc="upper left",bbox_to_anchor=(-.015,-.17),ncol=2,columnspacing=1.05,handlelength=2,fontsize=8,frameon=False)
    b.text(1.01,1.015,"RMS¹",transform=b.transAxes,color=GRAY,fontsize=7.7)
    b.axhline(7.52,color=GRID,lw=.8)
    b.set_xlim(0,10.6)
    b.set_xticks(range(0,11,2))
    style(a);style(b,grid="x")
    fig.text(.086,.030,"¹ Combined arc and 6 s exit RMS (cm).   * Only the indicated response component changes, from 15.0 to 19.8 s. All policies use live measurements.",
             color=GRAY,fontsize=8)
    save(fig,"closed_loop_recovery")


def input_response_figure():
    p=STUDY/"closed_loop"
    ss=read(p/"input_group_scores.csv")+read(p/"top_input_scores.csv")
    data={(r["case"],int(float(r["grid_ms"]))):r for r in ss}
    score=read(p/"scores.csv")
    base={r["case"]:float(r["bend_rms_cm"]) for r in score if float(r["grid_ms"])==10 and r["case"] in ("original","source_L")}
    periods=read(STUDY/"attribution/periods.csv")
    features=["prev_cmd","far"]
    weights={r["feature"]:float(r["signed_sum_deg"]) for r in periods if r["feature"] in features and r["window"]=="preview_17p4_19p8" and r["component"]=="total"}
    fig,(a,b)=plt.subplots(1,2,figsize=(9.75,3.95),gridspec_kw={"width_ratios":[.73,1.4]})
    fig.subplots_adjust(left=.165,right=.963,top=.805,bottom=.28,wspace=.8)
    ypos=np.array([0,1])
    colors=[BLUE,PURPLE]
    for i,(k,c) in enumerate(zip(features,colors)):
        a.barh(i,weights[k], height=.27,color=c)
        a.text(weights[k]+.11,i,f"+{weights[k]:.2f}", va="center",fontsize=8.3,color=c)
    a.set_yticks(ypos,["Previous command","2.6 s preview"])
    a.set_ylim(1.65,-.65);a.set_xlim(0,5.35);a.set_xticks(range(0,6))
    a.set_xlabel("Net increment contribution (°)")
    a.set_title("(a)  Frozen-policy attribution",loc="left")
    entries=(("previous_command_response","Previous-command response",BLUE),("far_response","2.6 s preview response",PURPLE),("preview_response","All three previews",GREEN),("other_response","Complementary response",GRAY))
    for i,(case,disname,c) in enumerate(entries):
        primary=float(data[case,10]["bend_rms_cm"]); refined=float(data[case,5]["bend_rms_cm"])
        for step,expected in [(10,primary),(5,refined)]:
            raw=read(p/"runs"/f"grid{step:02d}_{case}"/"series.csv")
            t=arr(raw,"t_s");ey=100*arr(raw,"ey_truth_m");k=abs(arr(raw,"kappa_per_m"))>1e-8;end=t[k][-1]
            window=k|((t>end+1e-8)&(t<=end+6+1e-8))
            assert abs(float(np.sqrt(np.mean(ey[window]**2)))-expected)<1e-6
        b.plot(primary,i,marker="o",ms=7,ls="none",mfc=c,mec=c,alpha=.90)
        b.text(primary+.34,i,f"{primary:.2f}", color=c,va="center",ha="left",fontsize=8.4)
    b.set_yticks(np.arange(4),[v[1] for v in entries])
    b.set_ylim(3.55,-.95);b.set_xlim(0,14.3);b.set_xticks(range(0,15,2))
    for k,c,lab in [("source_L",GREEN,"Original left"),("original",RUST,"Original right")]:
        b.axvline(base[k],ls=(0,(3,2)),lw=1,color=c)
        b.text(base[k],-.64,f"{lab}\n{base[k]:.2f} cm",ha="center",va="bottom",color=c,fontsize=7.7)
    b.set_xlabel("Closed-loop lateral RMS (cm)")
    b.set_title("(b)  Live response substitutions",loc="left")
    for ax in (a,b):
        style(ax,grid="x");ax.tick_params(axis="y",length=0)
    fig.text(.098,.105,"Attribution sums the 13 original samples with nonzero preview (17.4–19.8 s). Responses were switched on the live state from 15.0 to 19.8 s.",fontsize=8,color=GRAY)
    fig.text(.098,.045,"The right panel combines the arc and 6 s after exit. Labels use the 10 ms integration grid; halving the step preserves the ordering.",fontsize=8,color=GRAY)
    save(fig,"input_response_recovery")


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("figures",nargs="*",default=["observations","decisions","attribution","closed","inputs"])
    opt=p.parse_args()
    plt.rcParams.update({"font.family":"DejaVu Sans","font.size":9.0,"axes.titlesize":10,"axes.titleweight":"semibold","axes.titlepad":9,
        "axes.labelcolor":INK,"axes.edgecolor":INK,"text.color":INK,"xtick.color":INK,"ytick.color":INK,"xtick.labelsize":8.2,
        "ytick.labelsize":8.2,"axes.linewidth":.65,"pdf.fonttype":42,"savefig.transparent":False})
    for name in opt.figures:
        {"observations":obs_figure,"decisions":decision_figure,"attribution":attribution_figure,"closed":closed_figure,"inputs":input_response_figure}[name]()
