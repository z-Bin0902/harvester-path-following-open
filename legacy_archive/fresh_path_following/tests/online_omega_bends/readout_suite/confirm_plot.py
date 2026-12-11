"""Plot the preselected M-wave example for the direct first-bend update contrast."""
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from figures import CONTROL, REF, INK, PLOTS, OUT, csvrows, get_trace, read, save, setup

LEARNED = "#67529d"


def plot_readout():
    setup()
    protocol = read(OUT / "readout_protocol.json")
    scene = next(route["id"] for route in protocol["routes"] if route["force_n"])
    seed = protocol["seeds"][0]
    geometry = np.genfromtxt(OUT / "geometry" / f"{scene}.csv", delimiter=",", names=True)
    directory = OUT / "runs" / "readout" / scene / f"s{seed}"
    paths = {group: get_trace(directory / group) for group in ("P0", "P1")}
    rows = {(row["group"], int(row["turn"])): row for row in csvrows(OUT / "scores/readout_turns.csv")
            if row["case"] == scene and int(row["seed"]) == seed}
    fig, axes = plt.subplots(2, 3, figsize=(14, 7.8), gridspec_kw={"width_ratios": [.85, 1.25, 1.]})
    fig.subplots_adjust(left=.056, right=.988, bottom=.09, top=.82, hspace=.52, wspace=.30)
    fig.suptitle("新路径上的弯间更新　第一弯学习，第二弯按策略均值驾驶",
                 x=.054, y=.985, ha="left", fontsize=16, weight="bold")
    legend = [Line2D([], [], color=REF, ls=":", lw=2, label="参考路径"),
              Line2D([], [], color=CONTROL, lw=3, label="PPO15，第一弯不更新"),
              Line2D([], [], color=LEARNED, lw=1.7, ls="--", label="PPO15，第一弯后用整弯回报更新一次")]
    fig.legend(handles=legend, loc="upper left", bbox_to_anchor=(.049,.936), ncol=3, frameon=False)
    fig.text(.06, .859, f"{scene}　探索种子 {seed}　　淡黄为长圆弧，淡绿为出弯观察窗，水平带为 ±5 cm。",
             color=INK, fontsize=10)
    for bend in (1, 2):
        xy, err, diff = axes[bend - 1]
        baseline = rows["P0", bend]
        entrance, arc_in, arc_out, exit_s = [float(baseline[key + "_m"])
                                                for key in ("turn_in", "arc_in", "arc_out", "turn_out")]
        end_stations = {}
        view = {}
        for group, trace in paths.items():
            score = rows[group, bend]
            elapsed = float(score["turn_out_s"]) + 6
            end_stations[group] = np.interp(elapsed, trace["t_s"], trace["station_m"])
            active = ((trace["t_s"] >= float(score["turn_in_s"]) - 1) & (trace["t_s"] <= elapsed))
            view[group] = trace[active]
        use = (geometry["s_m"] >= entrance-2) & (geometry["s_m"] <= max(end_stations.values()))
        xy.plot(geometry["x_m"][use], geometry["y_m"][use], color=REF, ls=":", lw=2.15, zorder=4)
        for group, color, ls, width in (("P0", CONTROL, "-", 3.0), ("P1", LEARNED, "--", 1.65)):
            v = view[group]
            xy.plot(v["x_m"], v["y_m"], ls, color=color, lw=width)
            err.plot(v["station_m"]-entrance, v["ey_cm"], ls, color=color, lw=width)
        for point, mark in ((arc_in, "^"), (arc_out, "o"), (exit_s, "s")):
            xy.plot(np.interp(point, geometry["s_m"], geometry["x_m"]),
                    np.interp(point, geometry["s_m"], geometry["y_m"]), marker=mark,
                    ls="", ms=4.5, mfc="white", mec=INK, zorder=5)
        xy.set_aspect("equal", adjustable="box")
        xy.set(xlabel="X（m）", ylabel="Y（m）")
        xy.set_title(f"第 {bend} 弯　割台实际位置", loc="left", fontsize=11)
        xy.grid(alpha=.18)
        for axis in (err, diff):
            axis.axvspan(arc_in-entrance, arc_out-entrance, color="#f5dfae", alpha=.54, zorder=-3)
            axis.axvspan(exit_s-entrance, end_stations["P0"]-entrance, color="#e0ede7", alpha=.64, zorder=-3)
            axis.axhline(0, color="#879090", lw=.8)
            axis.set_xlabel("距本弯入口的参考里程（m）")
            axis.grid(axis="y", alpha=.18)
        err.axhspan(-5, 5, color="#a0c9b3", alpha=.44, zorder=-2)
        err.set(title="有符号横向误差", ylabel="横偏（cm）")
        shared = np.linspace(max(v["station_m"][0] for v in view.values()),
                             min(v["station_m"][-1] for v in view.values()), 480)
        gains = [np.interp(shared, view[g]["station_m"], view[g]["ey_cm"]) for g in ("P0", "P1")]
        delta = np.abs(gains[1]) - np.abs(gains[0])
        diff.plot(shared-entrance, delta, color=LEARNED, lw=1.75)
        diff.set(title="同一里程上，更新改变了多少", ylabel="绝对横偏之差（cm，负值更准）")
        if np.max(np.abs(delta)) < .01:
            diff.set_ylim(-1, 1)
        diff.margins(y=.19)
    save(fig, PLOTS / "新路径_两次掉头.png")


if __name__ == "__main__":
    plot_readout()
