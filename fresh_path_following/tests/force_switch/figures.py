"""Render the matched lateral-force comparison. All distances in the plots are cm."""
import argparse
import csv
import json
import string
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import MaxNLocator


DEFAULT_ROOT = Path(__file__).resolve().parents[2] / "results" / "force_switch_20261127"
ARMS = {"RL": ("M-s04", "#2166a0", "o"), "FG": ("Fixed-MPC", "#bd591c", "s"),
        "MHE": ("MHE-MPC", "#137963", "D")}
PHASES = {"initial": "Acquisition", "straight": "Steady", "bend": "Turning"}
SCENES = {2: "Left turn, 120°", 6: "Right turn, 60°"}
FORCES = [1000, -1000]
OFFSETS = [-0.23, 0, 0.23]
INK = "#232831"
GRID = "#d7dbe0"


def read_rows(path):
    with path.open(newline="", encoding="utf-8-sig") as source:
        return list(csv.DictReader(source))


def key(row):
    return int(row["scene"]), int(row["force_n"]), row["pulse_phase"], row["arm"]


def checked(rows):
    indexed = {key(r): r for r in rows}
    expected = {(s, f, ph, arm) for s in SCENES for f in FORCES for ph in PHASES for arm in ARMS}
    if set(indexed) != expected or len(rows) != len(expected):
        raise ValueError("The pulse table must contain one audited result for each of the 36 force pulses")
    if any(r["valid_pair"].lower() != "true" for r in rows):
        raise ValueError("An observation failed pairing; disclose it before plotting the complete comparison")
    return indexed


def export(fig, root, stem):
    for ext in ["pdf", "png"]:
        fig.savefig(root / f"{stem}.{ext}", dpi=360, bbox_inches="tight", pad_inches=0.035)
    plt.close(fig)


def axis_style(ax):
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["left", "bottom"]].set_color("#727880")
    ax.tick_params(length=2.4, width=0.55, pad=2.6)
    ax.set_axisbelow(True)


def controller_legend(lines=False):
    return [Line2D([], [], marker=None if lines else mrk, markersize=4, linewidth=1.3 if lines else 0,
                   color=col, label=name) for name, col, mrk in ARMS.values()]


def column_title(ax, text, letter):
    ax.set_title(f"({letter})  {text}", loc="left", fontsize=8.7, pad=5, weight="semibold")


def x_groups(ax, show_labels=True):
    ax.set_xlim(-0.52, 5.52)
    ax.set_xticks(range(6), ["L", "R"] * 3)
    ax.tick_params(axis="x", which="both", length=0, labelbottom=show_labels)
    for sep in (1.5, 3.5):
        ax.axvline(sep, lw=0.55, color="#c2c8d0", zorder=0)
    if show_labels:
        for x, label in zip((0.5, 2.5, 4.5), PHASES.values()):
            ax.text(x, -0.20, label, transform=ax.get_xaxis_transform(), ha="center", va="top", size=7.1)
    ax.grid(axis="y", lw=0.48, color=GRID)
    axis_style(ax)


def full_marker(ax, x, y, arm):
    _, col, mrk = ARMS[arm]
    ax.plot(x, y, marker=mrk, ls="none", ms=3.65, mec="white", mew=0.35, color=col, zorder=4)


def paired_marker(ax, x, forced, base, arm):
    _, col, mrk = ARMS[arm]
    ax.plot([x - .042, x + .042], [base, forced], color=col, linewidth=.58, alpha=.68, zorder=2)
    ax.plot(x - .042, base, marker=mrk, ls="none", ms=3.6, color=col, mfc="white", mew=.67, zorder=3)
    full_marker(ax, x + .042, forced, arm)


def overlay_keys():
    return [Line2D([], [], marker="o", ms=4, color=INK, ls="none", label="Force on"),
            Line2D([], [], marker="o", ms=4, color=INK, ls="none", mfc="white", label="Zero force")]


def peak_figure(table, root):
    fig, axes = plt.subplots(2, 2, figsize=(7.15, 4.05), sharey="row")
    fig.subplots_adjust(top=.83, bottom=.14, left=.09, right=.995, wspace=.16, hspace=.32)
    metrics = [("absolute_peak_cm", "Peak |lateral error| (cm)"),
               ("incremental_peak_cm", "Peak |force-on − zero| (cm)")]
    for j, (field, label) in enumerate(metrics):
        for c, f in enumerate(FORCES):
            ax = axes[j, c]
            column_title(ax, f"Body-axis lateral force  {f:+d} N", string.ascii_lowercase[2*j+c])
            for k, phase in enumerate(PHASES):
                for h, scene in enumerate(SCENES):
                    for arm, dx in zip(ARMS, OFFSETS):
                        row = table[scene, f, phase, arm]
                        x = 2*k + h + dx
                        if j == 0:
                            paired_marker(ax, x, float(row[field]), float(row["baseline_peak_cm"]), arm)
                        else:
                            full_marker(ax, x, float(row[field]), arm)
            ax.yaxis.set_major_locator(MaxNLocator(nbins=5))
            ax.set_ylim(bottom=0)
            x_groups(ax, j == 1)
            if c == 0:
                ax.set_ylabel(label)
    fig.legend(handles=controller_legend()+overlay_keys(), loc="upper center", bbox_to_anchor=(.52,.999),
               ncol=5, columnspacing=1.2, handletextpad=.4)
    fig.text(.54, -.025, "Pulse phase and path  (L: left 120°; R: right 60°)", ha="center")
    export(fig, root, "fig01_peak_deviation")


def recovery_figure(table, root, window):
    fig, axes = plt.subplots(2, 2, figsize=(7.15, 4.05), sharey="row")
    fig.subplots_adjust(top=.83, bottom=.14, left=.09, right=.995, wspace=.16, hspace=.32)
    censored = False
    later_exit = False
    definitions = [("recovery_s", "First 1-s hold (s)"),
                   ("recovery_held_to_window_end_s", "In band to end of window (s)")]
    for j, (field, label) in enumerate(definitions):
        for c, f in enumerate(FORCES):
            ax = axes[j, c]
            column_title(ax, f"Body-axis lateral force  {f:+d} N", string.ascii_lowercase[2*j+c])
            for k, phase in enumerate(PHASES):
                for h, scene in enumerate(SCENES):
                    for arm, dx in zip(ARMS, OFFSETS):
                        row = table[scene, f, phase, arm]
                        x = 2*k + h + dx
                        times = [row[field], row[f"baseline_{field}"]]
                        y = [float(t) if t.strip() else np.nan for t in times]
                        if all(np.isfinite(y)):
                            paired_marker(ax, x, *y, arm)
                        else:
                            censored = True
                            _, color, marker = ARMS[arm]
                            for n, (offset, value) in enumerate(zip((.042, -.042), y)):
                                observed = np.isfinite(value)
                                ax.plot(x + offset, value if observed else window, ls="none",
                                        marker=marker if observed else "^", ms=4.5, mew=.7,
                                        mec=color, mfc=color if n == 0 else "white", zorder=3)
                        if j == 0 and row["reexited_after_first_confirmed_1s"].lower() == "true":
                            later_exit = True
                            ax.annotate("*", (x+.042, y[0]), xytext=(0, 2.4), textcoords="offset points",
                                        ha="center", va="bottom", color=INK, fontsize=8.5)
            x_groups(ax, j == 1)
            ax.set_ylim(bottom=-.35)
            ax.yaxis.set_major_locator(MaxNLocator(nbins=5, integer=True))
            if not c:
                ax.set_ylabel(label)
    keys = controller_legend()+overlay_keys()
    if later_exit:
        keys.append(Line2D([], [], marker="*", ms=5, color=INK, ls="none", label="Later exit (force on)"))
    if censored:
        keys.append(Line2D([], [], marker="^", ms=3.8, color=INK, ls="none", label=f"Unconfirmed by {window:g} s"))
    fig.legend(handles=keys, loc="upper center", bbox_to_anchor=(.52,.999), ncol=len(keys),
               columnspacing=.9, handletextpad=.35)
    fig.text(.54, -.025, "Time from force removal; band ±5 cm   |   L: left 120°; R: right 60°", ha="center")
    export(fig, root, "fig02_recovery_time")


def read_series(root, ident):
    rows = read_rows(root / "runs" / ident / "series.csv")
    return np.array([(float(r["t_s"]), 100*float(r["ey_truth_m"])) for r in rows]).T


def response_figure(table, root, protocol):
    baselines = {(r["scene"], r["arm"]): read_series(root, r["id"])
                 for r in protocol["cases"] if not r["force_n"]}
    row_order = [(s, f) for s in SCENES for f in FORCES]
    fig, axes = plt.subplots(4, 3, figsize=(7.15, 6.65), sharex=True, sharey="col")
    fig.subplots_adjust(left=.107, right=.995, top=.897, bottom=.105, hspace=.35, wspace=.29)
    extrema = {phase: [0., 0.] for phase in PHASES}
    for i, (scene, force) in enumerate(row_order):
        for c, phase in enumerate(PHASES):
            ax = axes[i, c]
            ax.axhspan(-5, 5, color="#e6f1ed", zorder=0)
            for arm, (_, col, _) in ARMS.items():
                row = table[scene, force, phase, arm]
                onset = float(row["onset_s"])
                removal = float(row["removal_s"]) - onset
                if arm == "RL":
                    ax.axvspan(0, removal, color="#ece4d2", alpha=.75, zorder=0)
                forced = read_series(root, row["id"])
                for (t, e), style in [(forced, "solid"), (baselines[scene, arm], (0, (2.6, 1.9)))]:
                    t = t - onset
                    keep = (t >= -1.01) & (t <= removal + protocol["recovery_window_s"] + .01)
                    extrema[phase][0] = min(extrema[phase][0], min(e[keep]))
                    extrema[phase][1] = max(extrema[phase][1], max(e[keep]))
                    ax.plot(t[keep], e[keep], color=col, ls=style, lw=1.05 if style == "solid" else .72)
            ax.axhline(0, color="#697a77", lw=.45, zorder=1)
            ax.set_xlim(-1, removal + protocol["recovery_window_s"])
            ax.set_xticks([0, 2, 4, 6, 8, 10])
            ax.yaxis.set_major_locator(MaxNLocator(nbins=4))
            axis_style(ax)
            if i == 0:
                column_title(ax, PHASES[phase], string.ascii_lowercase[c])
            if c == 0:
                ax.set_ylabel(f"{'Left' if scene == 2 else 'Right'} {force/1000:+g} kN", size=8)
    for c, phase in enumerate(PHASES):
        lo, hi = extrema[phase]
        margin = max(.035, .085 * (hi-lo))
        axes[0,c].set_ylim(lo-margin, hi+margin)
    fig.supylabel("Lateral error (cm)", x=.003, size=8.4)
    fig.supxlabel("Time relative to force onset (s)", y=.038, size=8.4)
    fig.legend(handles=controller_legend(lines=True), loc="upper center", bbox_to_anchor=(.54,1),
               ncol=3, columnspacing=2.)
    cond = [Line2D([], [], color=INK, lw=1, label="Force on"),
            Line2D([], [], color=INK, lw=.9, ls="--", label="Zero force"),
            Patch(facecolor="#e6f1ed", label="±5 cm"),
            Patch(facecolor="#ece4d2", label="Body-axis force applied")]
    fig.legend(handles=cond, loc="upper center", bbox_to_anchor=(.54,.969), ncol=4, columnspacing=1.4)
    export(fig, root, "fig03_time_history")


def rms_figure(rows, root):
    data = {(key(r), r["phase"]): float(r["delta_rms_cm"]) for r in rows if int(r["force_n"])}
    base = {(int(r["scene"]), r["phase"], r["arm"]): float(r["rms_cm"])
            for r in rows if not int(r["force_n"])}
    if len(data) != 108:
        raise ValueError("Expected three scored phases for all 36 pulses")
    fig, axes = plt.subplots(2, 2, figsize=(7.15, 5.45))
    fig.subplots_adjust(top=.95, bottom=.135, left=.12, right=.995, wspace=.4, hspace=.32)
    vmax = max(abs(v) for v in data.values()) or .01
    cmap = plt.get_cmap("RdBu_r")
    for j, scene in enumerate(SCENES):
        for c, f in enumerate(FORCES):
            ax = axes[j, c]
            a = np.array([[data[(scene, f, pulse, arm), scored] for pulse in PHASES]
                          for scored in PHASES for arm in ARMS])
            im = ax.imshow(np.column_stack((np.full(9, np.nan), a)), aspect="auto", cmap=cmap,
                           vmin=-vmax, vmax=vmax, interpolation="nearest")
            ax.axvspan(-.5,.5, color="#e9ebee", zorder=1)
            for y, (phase, arm) in enumerate((ph, ctrl) for ph in PHASES for ctrl in ARMS):
                ax.text(0, y, f"{base[scene, phase, arm]:.2f}", ha="center", va="center", fontsize=7)
            for y, x in np.ndindex(a.shape):
                v = a[y, x]
                ax.text(x+1, y, "0.00" if abs(v)<.005 else f"{v:+.2f}", ha="center", va="center",
                        fontsize=7, color="white" if abs(v)>.62*vmax else INK)
            for sep in [2.5, 5.5]:
                ax.axhline(sep, color="#757e88", lw=.6)
            ax.set_yticks(range(9), [name for _ in PHASES for name, _, _ in ARMS.values()], fontsize=6.4)
            for k, ph in enumerate(PHASES.values()):
                ax.text(-.265, 3*k+1, ph, rotation=90, va="center", ha="center", fontsize=6.4,
                        transform=ax.get_yaxis_transform())
            ax.set_xticks(range(4), ["0 N RMS", *PHASES.values()] if j == 1 else [""]*4, fontsize=6.7)
            ax.tick_params(length=0)
            for sp in ax.spines.values():
                sp.set_visible(False)
            column_title(ax, f"{SCENES[scene]}   /   {f:+d} N", string.ascii_lowercase[2*j+c])
    cb = fig.colorbar(im, cax=fig.add_axes([.32,.044,.43,.019]), orientation="horizontal")
    cb.ax.tick_params(length=2.2, labelsize=6.6)
    cb.set_label("Change in phase RMS relative to zero force (cm)", size=7.5)
    fig.text(.55, .085, "Grey: zero-force RMS (cm)     |     Colour: change by phase of force application", ha="center", size=7.3)
    export(fig, root, "fig04_phase_rms")


def delayed_right_turn(rows, root, protocol):
    """Show the part of the right-hand path beyond the event's eight-second follow-up."""
    scene = 6
    cases = {(r["arm"], r["force_n"]): r for r in protocol["cases"]
             if r["scene"] == scene and r["phase"] in ("off", "straight")}
    turn_rms = {(r["arm"], int(r["force_n"])): float(r["rms_cm"])
                for r in rows if int(r["scene"]) == scene and r["phase"] == "bend"
                and r["pulse_phase"] in ("off", "straight") and r["valid_pair"].lower() == "true"}
    if len(turn_rms) != 9:
        raise ValueError("Missing right-turn RMS for the straight-road pulse")
    styles = {0: ("Zero force", "#414752", (0,(4,2)), 1.0),
              1000: ("+1000 N", "#ba6227", (0,(2.8,1.3)), 1.2),
              -1000: ("−1000 N", "#205b93", "solid", 1.45)}
    zone_force, zone_bend, band = "#f1e5c7", "#e9e7f2", "#e0efea"
    fig = plt.figure(figsize=(7.15,4.95))
    gs = fig.add_gridspec(3,2, width_ratios=(4.1,1.15), left=.092, right=.98, top=.84,
                          bottom=.17, hspace=.46, wspace=.19)
    left = []
    for i, (arm, (name, _, _)) in enumerate(ARMS.items()):
        ax = fig.add_subplot(gs[i,0], sharex=left[0] if left else None, sharey=left[0] if left else None)
        left.append(ax)
        bx = fig.add_subplot(gs[i,1])
        entry, exit_ = [], []
        ax.axhspan(-5,5,color=band, zorder=0)
        onset = cases[arm,1000]["onset_s"]
        ax.axvspan(onset,onset+protocol["duration_s"],facecolor=zone_force,alpha=.86,zorder=.2)
        for j, (force, (_, color, style, width)) in enumerate(styles.items()):
            row = cases[arm, force]
            trace = read_rows(root/"runs"/row["id"]/"series.csv")
            t = np.array([float(q["t_s"]) for q in trace])
            e = np.array([100*float(q["ey_truth_m"]) for q in trace])
            curve = np.array([abs(float(q["kappa_per_m"])) > 1.e-9 for q in trace])
            entry.append(t[curve][0])
            exit_.append(t[curve][-1])
            visible = (t>=6)&(t<=36)
            ax.plot(t[visible],e[visible], ls=style, lw=width, color=color, zorder=3-j*.08)
            score = turn_rms[arm, force]
            bx.barh(j,score,height=.53,color=color,alpha=.9)
            bx.text(score+.20,j,f"{score:.2f}",va="center",ha="left",size=8,
                    weight="semibold" if i == 0 and force == -1000 else "normal")
            if i == 0 and force == -1000:
                which = np.argmin(np.where(visible, e, np.inf))
                ax.annotate(f"{e[which]:.2f} cm", (t[which],e[which]), xytext=(t[which]+3,e[which]+1.7),
                            fontsize=7.2, color=color, va="center",
                            arrowprops=dict(arrowstyle="-",lw=.6,color=color,shrinkA=1,shrinkB=2))
        ax.axvspan(min(entry),max(exit_),facecolor=zone_bend,alpha=.70,zorder=.15)
        ax.axhline(0,color="#6c7777",lw=.4,zorder=1)
        ax.set_xlim(6,36)
        ax.set_ylim(-20.5,8.5)
        ax.set_yticks([-20,-10,0,5])
        ax.set_xticks([6,8,10,15,20,25,30,35])
        ax.tick_params(axis="x",labelbottom=i==2)
        axis_style(ax)
        column_title(ax,name,string.ascii_lowercase[i])
        bx.set_yticks([])
        bx.set_ylim(2.55,-.55)
        bx.set_xlim(0,12.25)
        bx.set_xticks([0,5,10])
        bx.tick_params(axis="x",labelbottom=i == 2)
        bx.grid(axis="x",color=GRID,linewidth=.48)
        axis_style(bx)
        if i == 0:
            bx.set_title("Turning-phase RMS (cm)",loc="left",fontsize=8.1,weight="semibold",pad=5)
    fig.supylabel("Lateral error (cm)",x=.004,y=.50,size=8.3)
    left[-1].set_xlabel("Time from run start (s)")
    tags = [Line2D([],[],label=name,ls=style,color=color,lw=width)
            for name,color,style,width in styles.values()]
    fig.text(.092,.985,"Right-turn path, 1.0 m/s",ha="left",va="top",fontsize=9.4,weight="semibold")
    fig.legend(handles=tags+[Patch(facecolor=zone_force,label="Force applied"),
                       Patch(facecolor=zone_bend,label="Nonzero curvature"),Patch(facecolor=band,label="±5 cm")],
               loc="upper left",bbox_to_anchor=(.083,.938),ncol=6,fontsize=7.0,
               columnspacing=1.08,handlelength=1.8,handletextpad=.4)
    fig.text(.092,.042,"Turning-phase RMS includes the curved segment and the following 6 s.",fontsize=7.2)
    fig.text(.092,.014,"Curvature shading spans the observed entry and exit times across the three runs in each panel.",fontsize=7.2)
    export(fig, root, "fig05_delayed_right_turn")


def main(root):
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 7.7, "axes.labelsize": 7.7,
                         "axes.linewidth": .55, "xtick.labelsize": 7, "ytick.labelsize": 7,
                         "text.color": INK, "axes.labelcolor": INK, "xtick.color": INK, "ytick.color": INK,
                         "pdf.fonttype": 42, "savefig.facecolor": "white", "legend.frameon": False})
    protocol = json.loads((root/"protocol.json").read_text())
    pulses = checked(read_rows(root/"pulse_metrics.csv"))
    peak_figure(pulses, root)
    recovery_figure(pulses, root, protocol["recovery_window_s"])
    response_figure(pulses, root, protocol)
    phases = read_rows(root/"phase_metrics.csv")
    rms_figure(phases, root)
    delayed_right_turn(phases,root,protocol)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("results", nargs="?", type=Path, default=DEFAULT_ROOT)
    main(parser.parse_args().results)
