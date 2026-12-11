"""Plot native header tracks and signed cross-track errors for the paired double-omega trials."""
import json

import h5py
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
import numpy as np

from score_handoff import OUT, channel, series

DEST = OUT / "路径与跟踪误差"
FULL_ROUTE_ARMS = ("fixed", "mhe", "rl", "error")
TIMING = ("replay", "lead00", "lead20")
STYLE = {
    "ref": ("参考路径", "#222831", (0, (2, 2))),
    "fixed": ("Fixed-MPC", "#c05c19", (0, (7, 2))),
    "mhe": ("MHE-MPC", "#2361a1", (0, (4, 2, 1, 2))),
    "rl": ("独立 RL", "#00836b", "-"),
    "error": ("MHE-MPC + RL 融合", "#9e246a", "-"),
    "replay": ("三拍误差加权", "#9e246a", (0, (4, 2, 1, 2))),
    "lead00": ("到长圆弧入口交接", "#c05c19", (0, (7, 2))),
    "lead20": ("提前 2 秒交接", "#00836b", "-"),
}
ORDER = dict(ref=6, error=5, fixed=4, mhe=3, rl=2, replay=3, lead00=4, lead20=2)


def load_record(folder):
    data = series(folder)
    with h5py.File(folder / "run.mat") as model:
        raw = channel(model, "truth", data["t_s"])
        offset = model["r/refCfg/controlPointX"][()].item() - raw[:, 39]
        x = raw[:, 0] + offset * np.cos(raw[:, 2])
        y = raw[:, 1] + offset * np.sin(raw[:, 2])
    if "header_x_m" in data.dtype.names:
        np.testing.assert_allclose(x, data["header_x_m"], rtol=0, atol=1e-9)
        np.testing.assert_allclose(y, data["header_y_m"], rtol=0, atol=1e-9)
    psi = data["ref_psi_rad"]
    err = -(x - data["ref_x_m"]) * np.sin(psi) + (y - data["ref_y_m"]) * np.cos(psi)
    np.testing.assert_allclose(err, data["ey_truth_m"], rtol=0, atol=1e-9)
    return {"t": data["t_s"], "s": data["s_truth_m"], "x": x, "y": y, "e": 100 * err}


def path_and_segments(folder):
    with h5py.File(folder / "run.mat") as model:
        samples = model["r/path/samples"]
        route = {k: samples[v][()].ravel() for k, v in (("s", "s"), ("x", "X"), ("y", "Y"))}
    return route, np.loadtxt(folder / "segments.csv", delimiter=",")[:, 0]


def draw(ax, key, x, y):
    name, color, ls = STYLE[key]
    width = {"error": 2.15, "ref": 1.15}.get(key, 1.6)
    ax.plot(x, y, label=name, color=color, ls=ls, lw=width,
            zorder=ORDER[key], solid_capstyle="round")


def plot_geometry(ax, route, records, lower=-np.inf, upper=np.inf):
    for key, values in [("ref", route), *records.items()]:
        keep = (values["s"] >= lower) & (values["s"] <= upper)
        draw(ax, key, values["x"][keep], values["y"][keep])
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("X（m）")
    ax.set_ylabel("Y（m）")
    ax.margins(x=.035, y=.09)
    ax.grid(color="#e4e8ea", linewidth=.55)


def legend(fig, arms):
    handles = [Line2D([], [], color=STYLE[k][1], ls=STYLE[k][2], lw=2, label=STYLE[k][0])
               for k in ("ref", *arms)]
    fig.legend(handles=handles, loc="outside upper center", ncol=len(handles), frameon=False,
               handlelength=3, columnspacing=1.8)


def shade(ax, low, high, label, color):
    ax.axvspan(low, high, color=color, lw=0, zorder=-2)
    ax.text((low + high) / 2, .97, label, ha="center", va="top", fontsize=9,
            color="#3f5057", transform=ax.get_xaxis_transform())


def errors(ax, records):
    ax.axhline(0, color="#40484d", lw=.75, zorder=1)
    ax.axhspan(-5, 5, color="#becdc7", alpha=.32, lw=0, zorder=0)
    for key, row in records.items():
        draw(ax, key, row["s"], row["e"])
    ax.margins(y=.15)
    ax.set_ylabel("割台横向误差（cm）")
    ax.set_xlabel("沿参考路径行驶的里程（m）")
    ax.grid(axis="y", color="#d9dfe2", lw=.55)


def section(ax, text):
    ax.set_title(text, loc="left", fontsize=12, pad=7, fontweight="medium")


def save(fig, name):
    for extension in ("png", "svg"):
        fig.savefig(DEST / (name + "." + extension), dpi=210, bbox_inches="tight",
                    pad_inches=.12, facecolor="white")
    plt.close(fig)


def full_figure(scene, label, route, starts):
    base = OUT / "runs" / scene
    runs = {name: load_record(base / name) for name in FULL_ROUTE_ARMS}
    fig = plt.figure(figsize=(10.4, 8.1), layout="constrained")
    gs = fig.add_gridspec(3, 2, height_ratios=(.92, 1.12, 1.03))
    top = fig.add_subplot(gs[0, :])
    plot_geometry(top, route, runs)
    section(top, "(a) 四种控制器的双 Ω 全程轨迹  ·  " + label)
    start = runs["mhe"]
    top.annotate("起点", xy=(start["x"][0], start["y"][0]), xytext=(0, -10),
                 textcoords="offset points", ha="center", va="top", fontsize=9)
    top.plot(start["x"][0], start["y"][0], marker="o", ms=3, color="#323a40", zorder=7)
    top.annotate("终点", xy=(route["x"][-1], route["y"][-1]), xytext=(0, 5),
                 textcoords="offset points", ha="center", va="bottom", fontsize=9)
    top.plot(route["x"][-1], route["y"][-1], marker="s", ms=3, color="#323a40", zorder=7)
    for station in (starts[1] * .52, (starts[8] + starts[9]) / 2, (starts[16] + route["s"][-1]) / 2):
        a, b = (np.interp([station - 1.0, station + 1.0], route["s"], route[k]) for k in ("x", "y"))
        top.annotate("", xy=(a[1], b[1]), xytext=(a[0], b[0]),
                     arrowprops=dict(arrowstyle="-|>", color="#343e43", lw=1.0, mutation_scale=10), zorder=6)
    for j, title in enumerate(("(b) 第一次掉头  ·  局部放大", "(c) 第二次掉头  ·  局部放大")):
        ax = fig.add_subplot(gs[1, j])
        plot_geometry(ax, route, runs, starts[8*j+1]-2.5, starts[8*j+8]+2.5)
        section(ax, title)
    ax = fig.add_subplot(gs[2, :])
    errors(ax, runs)
    for j, txt in enumerate(("第一次掉头", "第二次掉头")):
        shade(ax, starts[8*j+1], starts[8*j+8], txt, "#f4eee1")
    ax.set_xlim(0, np.ceil(route["s"][-1]) + 1)
    section(ax, "(d) 全程横向误差")
    legend(fig, FULL_ROUTE_ARMS)
    save(fig, scene + "_全程")


def fusion_figure(scene, label, route, starts):
    fig = plt.figure(figsize=(10.4, 6.25), layout="constrained")
    gs = fig.add_gridspec(2, 2, width_ratios=(.78, 1.32))
    y_axes = []
    for j, num in enumerate(("一", "二")):
        turn = OUT / "continuous" / scene / f"turn{j+1}"
        runs = {name: load_record(turn / name) for name in TIMING}
        lo = starts[8*j+1]
        end = starts[8*j+8]
        # Preserve each branch's actual sampling and its own 30-tick post-exit record.
        for key, row in runs.items():
            first = np.flatnonzero(row["s"] >= end)[0]
            assert len(row["s"][first:first+30]) == 30
            runs[key] = {field: value[:first+30] for field, value in row.items()}
        left = fig.add_subplot(gs[j, 0])
        plot_geometry(left, route, runs, lo-2.5, end+2.5)
        section(left, f"({'ac'[j]}) MHE-MPC + RL 第{num}次掉头")
        right = fig.add_subplot(gs[j, 1])
        errors(right, runs)
        first = min(row["s"].min() for row in runs.values())
        last = max(row["s"].max() for row in runs.values())
        right.set_xlim(first, last)
        shade(right, starts[8*j+4], starts[8*j+5], "中间长圆弧", "#f4eee1")
        right.axvline(end, color="#5b6267", lw=.9, ls=":")
        right.text(end+.4, .97, "出弯", va="top", fontsize=9, transform=right.get_xaxis_transform())
        section(right, f"({'bd'[j]}) 第{num}次掉头横向误差  ·  {label}" if j == 0 else f"(d) 第{num}次掉头横向误差")
        y_axes.append(right)
    limits = [ax.get_ylim() for ax in y_axes]
    for ax in y_axes:
        ax.set_ylim(min(lo for lo, _ in limits), max(hi for _, hi in limits))
    legend(fig, TIMING)
    save(fig, scene + "_融合")


def main():
    DEST.mkdir(exist_ok=True)
    font = "/System/Library/Fonts/Supplemental/Arial Unicode.ttf"
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({"font.family": font_manager.FontProperties(fname=font).get_name(),
                         "font.size": 10.5, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.unicode_minus": False, "axes.axisbelow": True, "svg.fonttype": "path"})
    scenes = json.loads((OUT / "protocol.json").read_text())["scenes"]
    for scene in scenes:
        key = scene["id"]
        route, starts = path_and_segments(OUT / "runs" / key / "mhe")
        label = f'{key[0]} 路径，' + ("车速波动" if scene["force_n"] else "无附加外力") + "，目标 2.0 m/s"
        full_figure(key, label, route, starts)
        fusion_figure(key, label, route, starts)


if __name__ == "__main__":
    main()
