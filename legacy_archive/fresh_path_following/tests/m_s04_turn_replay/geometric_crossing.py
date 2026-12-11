"""Verify where the header actually crossed the straight-to-arc boundary."""
import csv
import hashlib
import json
from pathlib import Path
import runpy

import numpy as np


ROOT = Path(__file__).resolve().parents[2]
STUDY = ROOT / "results/m_s04_turn_replay"
ORIGINAL = ROOT / "results/headland_90_20261127/runs"
READ_MAT = runpy.run_path(str(ROOT / "tests/force_switch/analyze.py"))["read_mat_matrices"]
STATE_ORDER = [0, 1, 2, 3, 4, 5, 8, 9, 10, 11, 12, 13, 14, 15, 6, 7, 33, 34]
STATE_NAMES = ["X_m", "Y_m", "psi_rad", "vx_m_s", "vy_m_s", "r_rad_s",
               "omega_FL_rad_s", "omega_FR_rad_s", "omega_RL_rad_s", "omega_RR_rad_s",
               "alpha_FL_rad", "alpha_FR_rad", "alpha_RL_rad", "alpha_RR_rad",
               "delta_rad", "delta_rate_rad_s", "steering_play_rad", "speed_integral"]
SWAP = [0, 1, 2, 3, 4, 5, 7, 6, 9, 8, 11, 10, 13, 12, 14, 15, 16, 17]
SIGN = np.array([1,-1,-1,1,-1,-1,1,1,1,1,-1,-1,-1,-1,-1,-1,-1,1])


def read_truth(case):
    if case in ("source_L", "native_R"):
        path = ORIGINAL / ("away_L_RL" if case == "source_L" else "away_R_RL")
        data = READ_MAT(path / "run.mat", ["/r/logs/truth/t", "/r/logs/truth/values"])
        return np.asarray(data["/r/logs/truth/t"]).ravel(), np.asarray(data["/r/logs/truth/values"]).T
    path = STUDY / "runs" / case / "truth.csv"
    data = np.genfromtxt(path, delimiter=",", names=True)
    return data["t_s"], np.column_stack([data[f"truth_{i:02d}"] for i in range(1, 44)])


def entry_state(time, truth, control_point):
    lever = control_point - truth[:, 39]
    header_x = truth[:, 0] + lever * np.cos(truth[:, 2])
    boundaries = np.flatnonzero((header_x[:-1] < 20) & (header_x[1:] >= 20))
    assert len(boundaries) == 1
    start = boundaries[0]
    span = time[start + 1] - time[start]
    assert 0 < span <= 0.010001
    weight = (20 - header_x[start]) / (header_x[start + 1] - header_x[start])
    crossing_time = time[start] + weight * span
    state = truth[start] + weight * (truth[start+1] - truth[start])
    return crossing_time, span, state[STATE_ORDER], state[1] + (control_point-state[39])*np.sin(state[2])


def write_rows(name, rows):
    with (STUDY / "analysis" / name).open("w", newline="") as out:
        writer = csv.DictWriter(out, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    files = json.loads((STUDY / "inputs.json").read_text())
    for path, original_sha in files.items():
        assert hashlib.sha256((ROOT/path).read_bytes()).hexdigest() == original_sha, path
    header_location = json.loads((ORIGINAL / "away_L_RL/summary.json").read_text())["control_point_x_m"]
    cases = ("source_L", "native_R", "grid10_edge_L", "grid10_edge_R", "grid05_edge_L", "grid05_edge_R")
    states = {}
    records = []
    for case in cases:
        t, truth = read_truth(case)
        when, span, state, ey = entry_state(t, truth, header_location)
        states[case] = state
        records.append(dict(case=case, boundary_time_s=when, interpolation_interval_s=span,
                            time_until_first_arc_tick_s=20-when, header_y_cm=100*ey,
                            wheel_angle_deg=np.rad2deg(state[14]), body_heading_deg=np.rad2deg(state[2]),
                            yaw_rate_deg_s=np.rad2deg(state[5])))
    comparison = []
    for label in ("grid10_edge", "grid05_edge"):
        lt, rt = states[label+"_L"], states[label+"_R"]
        for field, ref, actual, expected in zip(STATE_NAMES, lt, rt, lt[SWAP]*SIGN):
            comparison.append(dict(case=label, state=field, left=ref, right=actual,
                                   right_expected=expected, residual=actual-expected))
    write_rows("geometric_entry.csv", records)
    write_rows("geometric_entry_mirror.csv", comparison)
    print(json.dumps(records, indent=1))


if __name__ == "__main__":
    main()
