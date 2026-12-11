"""Draw the scored two-by-two frozen-policy crossover at each 90-degree exit."""
import csv
from pathlib import Path

import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np


STUDY = Path(__file__).resolve().parents[2] / "results/exit_cross_90"
ANALYSIS = STUDY / "analysis"
DEST = STUDY / "figures"
GEOMETRIES = {"tight": "半径 5.30 m · 1.25 m/s", "wide": "半径 5.70 m · 0.85 m/s"}
START = {"toward": "车头朝向路径起步", "away": "车头背离路径起步"}
TURNS = {"L": "左转", "R": "右转"}
ARMS = ("matched3", "dense13")
COMBOS = [(source, receiver) for source in ARMS for receiver in ARMS]
ARM_NAME = {"matched3": "3 点", "dense13": "13 点"}
STATE_COLOR = {"matched3": "#0072B2", "dense13": "#B64116"}
POLICY_STYLE = {"matched3": (0, (4, 2.1)), "dense13": "-"}
SIGNALS = [
    ("ey_cm", "横向误差（cm）"),
    ("command_deg", "转向命令（°）"),
    ("actual_deg", "实际轮角（°）"),
]


def setup_fonts():
    path = "/System/Library/Fonts/STHeiti Light.ttc"
    font_manager.fontManager.addfont(path)
    mpl.rcParams.update({
        "font.family": font_manager.FontProperties(fname=path).get_name(),
        "font.size": 9,
        "pdf.fonttype": 42,
        "ps.fonttype": 42,
        "axes.unicode_minus": False,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.linewidth": .65,
        "axes.edgecolor": "#6A7579",
        "axes.labelcolor": "#283336",
        "text.color": "#202A2E",
        "xtick.color": "#354247",
        "ytick.color": "#354247",
        "xtick.major.width": .6,
        "ytick.major.width": .6,
        "xtick.direction": "out",
        "ytick.direction": "out",
    })


def read(name):
    with (ANALYSIS / name).open(encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def keyed_trajectories(rows):
    traces = {}
    for r in rows:
        key = tuple(r[name] for name in ("geometry","attitude","side","state_source","receiver"))
        traces.setdefault(key, []).append([float(r[k]) for k in ("time_s", *(key for key, _ in SIGNALS))])
    assert len(traces) == 32
    for key, val in traces.items():
        obs = np.array(sorted(val))
        assert obs.shape == (31,4), (key, obs.shape)
        assert np.allclose(obs[:,0], np.arange(31)*.2, atol=1e-8, rtol=0) and np.isfinite(obs).all()
        traces[key] = obs
    return traces


def render_case(traces, geometry, attitude):
    fig, axes = plt.subplots(3, 2, figsize=(8.45, 6.85), sharex=True, sharey="row")
    fig.subplots_adjust(left=.11, bottom=.111, right=.986, top=.79, hspace=.17, wspace=.14)
    fig.text(.11, .956, GEOMETRIES[geometry] + "　" + START[attitude], fontsize=13.5)
    handles = [Line2D([], [], color=STATE_COLOR[s], ls=POLICY_STYLE[r], lw=1.8,
                      label=f"{ARM_NAME[s]}状态／{ARM_NAME[r]}接手") for s,r in COMBOS]
    fig.legend(handles=handles, loc="upper left", bbox_to_anchor=(.098,.927), ncol=4, frameon=False,
               columnspacing=1.10, handlelength=2.55, handletextpad=.55, fontsize=8.8)
    for column, (side, label) in enumerate(TURNS.items()):
        for i, (_, axis_label) in enumerate(SIGNALS):
            ax = axes[i,column]
            ax.grid(axis="both", lw=.45, color="#DAE1E4")
            ax.set_axisbelow(True)
            ax.axhline(0, color="#8A979D", lw=.6, zorder=1)
            # Solid lines first so a superimposed dashed line remains visible.
            for source, receiver in sorted(COMBOS, key=lambda pair: pair[1] == "matched3"):
                z = traces[geometry,attitude,side,source,receiver]
                kwargs = dict(color=STATE_COLOR[source], ls=POLICY_STYLE[receiver], lw=1.35, zorder=3)
                if i == 1:
                    ax.step(z[:,0], z[:,i+1], where="post", **kwargs)
                else:
                    ax.plot(z[:,0], z[:,i+1], **kwargs)
            ax.set_xlim(0, 6)
            ax.set_xticks(np.arange(7))
            ax.yaxis.set_major_locator(MaxNLocator(5, min_n_ticks=3))
            if i==0:
                ax.set_title(label + " 90°", fontsize=10.5, pad=6)
            if not column:
                ax.set_ylabel(axis_label, labelpad=4)
            if i==2:
                ax.set_xlabel("出弯后时间（s）", labelpad=4)
    fig.text(.11, .025, "0 s 为出弯后首个直线控制拍。评分取 0 至 5.8 s 的 30 拍，6.0 s 端点用于显示。", fontsize=8)
    return fig


def render_effects(rows):
    index = {(r["geometry"],r["attitude"],r["side"]):r for r in rows}
    cases = [(g,a,s) for g in GEOMETRIES for a in START for s in TURNS]
    assert set(index)==set(cases)
    ann = []
    for geo,att,side in cases:
        rec = index[geo,att,side]
        v = [float(rec[k]) for k in ("state_effect_cm","policy_effect_cm","diagonal_gap_cm","interaction_cm")]
        assert abs(v[0]+v[1]-v[2]) < 1e-6, (rec,v)
        ann.append(v)
    data = np.array(ann)
    fig,axes = plt.subplots(1,2,figsize=(8.45,5.3),width_ratios=(1.32,.85),sharey=True)
    fig.subplots_adjust(left=.235, right=.982, bottom=.175, top=.78, wspace=.20)
    fig.text(.045,.95,"出弯后 6 秒横向 RMS 的差异来源",fontsize=13.5)
    y = np.arange(8)[::-1]
    colors = ["#0072B2","#B64116","#202A2E"]
    markers = ["o","s","D"]
    names = ["出口状态效应","接手策略效应","两条原轨迹之差"]
    offsets = [.21,0,-.21]
    handles = []
    for i in range(3):
        axes[0].scatter(data[:,i], y+offsets[i], s=24, marker=markers[i], lw=1,
                        facecolors=colors[i] if i < 2 else "white", edgecolors=colors[i], zorder=3)
        handles.append(Line2D([], [], ls="none", marker=markers[i], color=colors[i], ms=5.2,
                        mfc=colors[i] if i < 2 else "white", label=names[i]))
    axes[1].scatter(data[:,3],y,marker="o",s=22,facecolors="#585188",edgecolors="#585188",zorder=3)
    axes[0].set_title("（a）平均效应与原轨迹差",loc="left",fontsize=10)
    axes[1].set_title("（b）状态与策略的交互效应",loc="left",fontsize=10)
    labels = [f"{'紧弯' if g=='tight' else '缓弯'} · {'朝向' if a=='toward' else '背离'} · {TURNS[s]}" for g,a,s in cases]
    axes[0].set_yticks(y,labels)
    for ax in axes:
        ax.axvline(0,color="#66747B",lw=.9)
        ax.axhline(3.5,color="#BEC8CD",lw=.65)
        ax.grid(axis="x",color="#DCE3E5",lw=.55)
        ax.set_axisbelow(True)
        ax.set_ylim(-.6,7.6)
        ax.spines["left"].set_visible(False)
        ax.tick_params(axis="y",length=0,pad=5)
        ax.xaxis.set_major_locator(MaxNLocator(6,min_n_ticks=3))
        ax.set_xlabel("横向 RMS 差（cm）")
    fig.legend(handles=handles,loc="upper left",bbox_to_anchor=(.037,.917),ncol=3,frameon=False,
               columnspacing=1.7,handletextpad=.3,fontsize=9)
    fig.text(.045,.034,"（a）从 3 点换为 13 点，正值表示误差增大。 （b）比较两种出口状态下更换接手策略的效果之差。",fontsize=8)
    return fig


def output(fig, stem, book):
    fig.savefig(DEST / f"{stem}.png", dpi=320, facecolor="white")
    fig.savefig(DEST / f"{stem}.pdf", facecolor="white")
    book.savefig(fig, facecolor="white")
    plt.close(fig)


def main():
    setup_fonts()
    traces = keyed_trajectories(read("traces.csv"))
    effects = read("effects.csv")
    DEST.mkdir(parents=True, exist_ok=True)
    with PdfPages(DEST / "exit_crossover_figures.pdf") as book:
        output(render_effects(effects), "effects", book)
        for geo in GEOMETRIES:
            for att in START:
                output(render_case(traces, geo, att), f"exit_{geo}_{att}", book)


if __name__ == "__main__":
    main()
