"""Journal figures using independently reconstructed 5 Hz data from the turn replay."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
STUDY = ROOT / "results/m_s04_turn_replay"
DATA = STUDY / "analysis"
OUT = STUDY / "figures"
LABELS = {
    "source_left": "Original M-s04 · left",
    "mirror_right": "Mirrored replay · right",
    "native_right": "Autonomous M-s04 · right",
}
BLUE = "#1E5077"
GREEN = "#007B66"
ORANGE = "#AF492A"
COLORS = dict(zip(LABELS, (BLUE, GREEN, ORANGE)))
GRID = "#D9E0E2"
TEXT = "#20313A"


def load(name):
    with (DATA / name).open(newline="") as handle:
        return list(csv.DictReader(handle))


def select(rows, case, grid=10):
    selected = [row for row in rows if row["case"] == case and float(row["grid_ms"]) == grid]
    assert selected, case
    return selected


def column(rows, name):
    return np.asarray([float(row[name]) for row in rows])


def style(ax):
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["bottom", "left"]].set_color("#74838A")
    ax.tick_params(color="#74838A", length=2.5, width=.65)
    ax.set_axisbelow(True)


def key(fig, *, entry=False):
    handles = [
        Line2D([], [], color=BLUE, lw=2, label=LABELS["source_left"]),
        Line2D([], [], ls="none", color=GREEN, marker="D", mfc="white", ms=4.5,
               label=LABELS["mirror_right"] + (" · at entry" if entry else "")),
        Line2D([], [], color=ORANGE, dashes=(4.5, 2.2), lw=1.7,
               label=LABELS["native_right"]),
    ]
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(.5, .995),
               frameon=False, ncol=3, columnspacing=2, handlelength=2, handletextpad=.55)


def trace(ax, x, y, case, *, step=False, entry=False):
    if case == "mirror_right":
        ax.plot(x, y, ls="none", marker="D", ms=4.1, mew=1.15, mfc="white",
                color=GREEN, markevery=1 if entry else 4, zorder=5, clip_on=False)
        return
    ax.plot(x, y, color=COLORS[case], lw=1.8 if case=="source_left" else 1.45,
            linestyle="-" if case=="source_left" else (0, (4.2, 2.1)),
            drawstyle="steps-post" if step else "default", zorder=3)


def save(fig, stem):
    OUT.mkdir(exist_ok=True, parents=True)
    for suffix in ("pdf", "png"):
        fig.savefig(OUT / f"{stem}.{suffix}", dpi=330, facecolor="white")
    plt.close(fig)


def turn_figure(ticks, scores):
    fig, (ax, bar) = plt.subplots(1,2, figsize=(9.1,3.55),
                                  gridspec_kw=dict(width_ratios=[1.33,1]))
    fig.subplots_adjust(left=.075, right=.974, top=.80, bottom=.203, wspace=.46)
    key(fig)
    tables = {case: select(ticks, "edge_right" if case=="mirror_right" else case) for case in LABELS}
    source = tables["source_left"]
    t = column(source, "from_entry_s")
    k = np.abs(column(source, "kappa_per_m")) > 1e-8
    first_exit = t[(t > t[k][-1])][0]
    ax.axvspan(0, first_exit, color="#EFF3F5")
    ax.axvline(first_exit, lw=.75, color="#71818A", linestyle=(0,(3,2)))
    ax.axhline(0, color="#74838A", lw=.65)
    ax.grid(axis="y", color=GRID, lw=.55)
    for case, rows in tables.items():
        time = column(rows, "from_entry_s")
        in_window = (time >= -1e-8) & (time < first_exit + 6 - 1e-8)
        assert in_window.sum() > 60, case
        sign = 1 if case=="source_left" else -1
        trace(ax, time[in_window], sign*column(rows, "ey_cm")[in_window], case)
    ax.set_title("(a)  Header-centre tracking error", loc="left")
    ax.set_xlim(-.17,first_exit+5.85)
    ax.set_xlabel("Time from first in-arc control sample (s)")
    ax.set_ylabel("Signed lateral error (cm)")
    ax.set_xticks(np.arange(0, first_exit+6, 2))
    ax.margins(y=.16)
    ax.text(first_exit/2, .96, "90° arc", ha="center", va="top",
            transform=ax.get_xaxis_transform(), color="#586871", fontsize=8)
    ax.text(first_exit+3, .96, "After exit", ha="center", va="top",
            transform=ax.get_xaxis_transform(), color="#586871", fontsize=8)
    style(ax)

    bar.set_title("(b)  RMS by phase", loc="left")
    bar.set_yticks(range(3), ["Arc","After exit\n(6 s)","Combined"])
    bar.tick_params(axis="y", length=0)
    bar.set_xlabel("Lateral RMS (cm)")
    bar.grid(axis="x", color=GRID, lw=.55)
    vals = {}
    for i,case in enumerate(LABELS):
        row, = select(scores, "edge_right" if case=="mirror_right" else case)
        vals[case] = np.array([float(row[k]) for k in ("arc_rms_cm","exit_rms_cm","bend_rms_cm")])
        yy = np.arange(3)+(i-1)*.23
        bar.barh(yy, vals[case], .16, color=COLORS[case], edgecolor="none")
        for y,value in zip(yy,vals[case]):
            bar.annotate(f"{value:.2f}", (value,y), xytext=(3,0), textcoords="offset points",
                         ha="left", va="center", fontsize=7.6, color=TEXT)
    bar.set_xlim(0,max(v.max() for v in vals.values())*1.22)
    bar.set_ylim(2.53,-.50)
    bar.xaxis.set_major_locator(MaxNLocator(nbins=5, integer=True))
    style(bar)
    fig.text(.075,.035,"Right-turn signs are reflected. The replay starts one control sample before the arc; positive error points inward.",
             color="#50616A",fontsize=7.7)
    save(fig, "turn_replay")


def approach_figure(ticks):
    fig, axes = plt.subplots(2,2,figsize=(8.2,5.45), sharex=True)
    fig.subplots_adjust(left=.10, right=.96, top=.843, bottom=.16, wspace=.30, hspace=.49)
    key(fig, entry=True)
    panels = [
        ("cmd_deg", "(a)  Commanded rear-wheel angle", "Angle (°)"),
        ("wheel_deg", "(b)  Actual rear-wheel angle", "Angle (°)"),
        ("body_heading_deg", "(c)  Vehicle heading", "Heading (°)"),
        ("yaw_rate_deg_s", "(d)  Yaw rate", "Yaw rate (°/s)"),
    ]
    for ax, (field, title, unit) in zip(axes.flat, panels):
        for case in LABELS:
            table = select(ticks,case)
            t = column(table,"from_entry_s")
            window = np.isclose(t,0,atol=1e-8) if case=="mirror_right" else (t>=-5-1e-8)&(t<=1e-8)
            assert window.sum() == (1 if case=="mirror_right" else 26), (case, window.sum())
            sign = 1 if case=="source_left" else -1
            trace(ax,t[window],sign*column(table,field)[window],case,step=field=="cmd_deg",entry=True)
        ax.axvline(0,color="#71818A",lw=.75,ls=(0,(3,2)))
        ax.axhline(0,color="#74838A",lw=.65)
        ax.grid(axis="y",color=GRID,lw=.55)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=5))
        ax.set_title(title,loc="left")
        ax.set_ylabel(unit)
        ax.set_xlim(-5.05,.14)
        ax.margins(y=.16)
        style(ax)
    for ax in axes[-1]:
        ax.set_xlabel("Time relative to first in-arc sample (s)")
        ax.set_xticks(range(-5,1))
    fig.text(.10,.043,
             "Right-turn signs are reflected. Diamonds mark the mirrored state or command at the first in-arc control sample (20.0 s).",
             color="#50616A", fontsize=7.7)
    save(fig, "approach_states")



def branch_figure(ticks, scores):
    branches = (
        ("mirror_right", "Mirrored left state + mirrored left commands", GREEN, "-"),
        ("switch_right", "Original right state + mirrored left commands", "#764197", (0,(3,1.8))),
        ("native_restart_right", "Original right state + original right commands", ORANGE, (0,(5,2,1.2,2))),
    )
    fig, (ax,bar) = plt.subplots(1,2,figsize=(9.15,4.35), gridspec_kw=dict(width_ratios=(1.36,.9)))
    fig.subplots_adjust(left=.078,right=.96,bottom=.28,top=.79,wspace=.34)
    for i,(case,label,color,linestyle) in enumerate(branches):
        table = select(ticks,case,5)
        t = column(table,"t_s")-20.
        score, = select(scores,case,5)
        window = np.array([r["phase"] in ("arc","exit") for r in table])
        assert window.sum() == int(score["bend_ticks"])
        ax.plot(t[window], -column(table,"ey_cm")[window], color=color,lw=1.75,ls=linestyle,label=label)
        rms = float(score["bend_rms_cm"])
        bar.barh(i,rms,height=.47,color=color)
        bar.annotate(f"{rms:.3f}",(rms,i),ha="left",va="center",xytext=(3,0),textcoords="offset points",fontsize=8.4)
    ax.axhline(0,color="#74838A",lw=.65)
    ax.set_xlim(-.15,14.9)
    ax.set_xlabel("Time from 20.0 s restart (s)")
    ax.set_ylabel("Signed lateral error (cm)")
    ax.set_title("(a)  Right-turn trajectories",loc="left")
    ax.grid(axis="y",color=GRID,lw=.55)
    bar.set_yticks([0,1,2],["Mirrored state\nMirrored input","Original state\nMirrored input","Original state\nOriginal input"])
    bar.tick_params(axis="y",length=0)
    bar.set_ylim(2.63,-.64)
    bar.set_xlim(0, max(float(select(scores,case,5)[0]["bend_rms_cm"]) for case,*_ in branches)*1.27)
    bar.xaxis.set_major_locator(MaxNLocator(nbins=5,integer=True))
    bar.set_xlabel("Arc and 6 s recovery RMS (cm)")
    bar.set_title("(b)  Combined tracking error",loc="left")
    bar.grid(axis="x",color=GRID,lw=.55)
    for a in (ax,bar):
        style(a)
    fig.legend(*ax.get_legend_handles_labels(),loc="lower left",bbox_to_anchor=(.073,.025),ncol=1,frameon=False,fontsize=8.3,
               columnspacing=1.7,handlelength=2.8)
    fig.text(.075,.92,"State and steering-command substitution at the first in-arc sample",fontweight="semibold",fontsize=11)
    fig.text(.075,.873,"Right-turn signs are reflected; all three replays use the same 5 ms maximum integration step.",color="#50616A",fontsize=8)
    save(fig,"state_command_branches")


if __name__ == "__main__":
    plt.rcParams.update({"font.family":"DejaVu Sans", "font.size":8.6,
        "axes.titlesize":9.9, "axes.titleweight":"semibold", "axes.titlepad":9,
        "axes.labelcolor":TEXT, "axes.edgecolor":TEXT, "text.color":TEXT,
        "xtick.color":TEXT, "ytick.color":TEXT, "xtick.labelsize":8.2, "ytick.labelsize":8.2,
        "pdf.fonttype":42, "axes.linewidth":.65, "savefig.transparent":False})
    ticks = load("ticks.csv")
    scores = load("phase_scores.csv")
    turn_figure(ticks, scores)
    approach_figure(ticks)
    branch_figure(ticks, scores)
