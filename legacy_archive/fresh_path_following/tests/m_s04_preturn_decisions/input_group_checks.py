"""Reconstruct the feature-specific interventions from each branch's own observations."""
import argparse
import csv
import json
from pathlib import Path
import runpy

import numpy as np


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "results/m_s04_preturn_decisions/closed_loop"
ACT = runpy.run_path(str(ROOT / "tests/symmetry_followup_20261127/replay_actor.py"))
SCORE = runpy.run_path(str(ROOT / "tests/headland_90/score.py"))


def inspect(folder, net, baseline):
    c = json.loads((folder / "declaration.json").read_text())
    summary = json.loads((folder / "summary.json").read_text())
    assert summary["path_completed"] and summary["operational_pass"]
    assert all(summary[k] == 0 for k in ("fault_count","fallback_count","command_angle_violations",
                                        "command_rate_violations","physical_angle_violations","physical_rate_violations"))
    t, trace = ACT["load"](folder)
    x = trace[:, :12]
    mode = c["mode"]
    feature_indices = {"far_response":[11], "previous_command_response":[7],
                       "preview_response":[9,10,11], "other_response":[9,10,11]}
    x0 = x.copy()
    x0[:,feature_indices[mode]] = 0.
    f = ACT["action"](net, x)
    f0 = ACT["action"](net, x0)
    g = -ACT["action"](net, x * ACT["SIGN"])
    g0 = -ACT["action"](net, x0 * ACT["SIGN"])
    online = g0 + f - f0 if mode == "other_response" else f0 + g - g0
    ticks = np.rint(t / .2).astype(int)
    active = (ticks >= c["first_tick"]) & (ticks < c["end_tick"])
    assert active.sum() == 25
    command = np.where(active, np.clip(online, -1, 1), f)
    measured = trace[:, 12]
    increment_error = max(abs(3.2*(command-measured)))
    cmd_error = max(abs(np.clip(32*x[:,7]+3.2*command,-32,32)-np.rad2deg(trace[:,13])))
    assert max(increment_error, cmd_error) < 1e-5
    assert np.array_equal(ticks[:75], np.arange(75))
    assert np.array_equal(x[:75], baseline[:75, :12])
    rows = list(csv.DictReader((folder/"series.csv").open()))
    k = np.array([float(row["kappa_per_m"]) for row in rows])
    ey_cm = 100*np.array([float(row["ey_truth_m"]) for row in rows])
    st = np.array([float(row["s_truth_m"]) for row in rows])
    truth, tt, _, _, _ = SCORE["read_signals"](folder)
    raw = np.stack([np.interp(t, tt.ravel(), truth[i]) for i in (0,1,2,39)])
    header_x = raw[0] + (summary["control_point_x_m"]-raw[3])*np.cos(raw[2])
    header_y = raw[1] + (summary["control_point_x_m"]-raw[3])*np.sin(raw[2])
    rx,ry,phi,curv = SCORE["quarter_circle"](st,-1)
    truth_err=max(abs(ey_cm - 100*(-(header_x-rx)*np.sin(phi)+(header_y-ry)*np.cos(phi))))
    assert truth_err<1e-8 and max(abs(curv-k))<1e-9
    arc = abs(k)>1e-9
    exit_ticks = (t>t[arc][-1]+1e-8) & (t<=t[arc][-1]+6+1e-8)
    bend = arc | exit_ticks
    init = t<6-1e-8
    phase = {"initial":init, "straight":~(bend|init), "arc":arc, "exit":exit_ticks,"bend":bend}
    report = dict(case=mode,grid_ms=int(round(1000*c["step"])),first_active_s=t[active][0],
                  last_active_s=t[active][-1],active_ticks=int(active.sum()),active_clip_ticks=int((abs(online[active])>1).sum()),
                  request_replay_error_deg=increment_error,command_replay_error_deg=cmd_error,
                  independent_geometry_error_cm=truth_err,bend_peak_cm=max(abs(ey_cm[bend])),
                  entry_cmd_deg=np.rad2deg(trace[np.flatnonzero(arc)[0],13]),
                  last_approach_cmd_deg=np.rad2deg(trace[ticks==99,13][0]),
                  operational_pass=summary["operational_pass"])
    for name, mask in phase.items():
        report[name+"_rms_cm"] = np.sqrt(np.mean(ey_cm[mask]**2))
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--top-inputs", action="store_true")
    args = parser.parse_args()
    modes = ("far_response", "previous_command_response") if args.top_inputs else ("preview_response", "other_response")
    net = ACT["frozen_network"]()
    output = []
    for grid in (10, 5):
        base = OUT/"runs"/f"grid{grid:02d}_original"
        _, baseline = ACT["load"](base)
        for name in modes:
            out = inspect(OUT/"runs"/f"grid{grid:02d}_{name}", net, baseline)
            output.append(out)
    filename = "top_input_scores.csv" if args.top_inputs else "input_group_scores.csv"
    with (OUT/filename).open("w",newline="") as data:
        writer=csv.DictWriter(data,list(output[0]))
        writer.writeheader()
        writer.writerows(output)
    print(json.dumps(output,indent=1))


if __name__ == "__main__":
    main()
