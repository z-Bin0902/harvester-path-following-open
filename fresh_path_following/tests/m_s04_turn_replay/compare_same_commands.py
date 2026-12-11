"""Trace how the two 5-ms right turns respond to the identical recorded input."""
import csv
from math import degrees
from pathlib import Path


STUDY = Path(__file__).resolve().parents[2] / "results/m_s04_turn_replay"


def read(case):
    with (STUDY / "runs" / case / "series.csv").open() as data:
        return [{key: float(value) for key, value in row.items()} for row in csv.DictReader(data)]


def main():
    mirror = read("grid05_R")
    original_state = read("grid05_switch_R")
    assert len(mirror) == len(original_state)
    rows = []
    for m, o in zip(mirror, original_state):
        assert m["t_s"] == o["t_s"] and m["delta_cmd_rad"] == o["delta_cmd_rad"]
        row = {"t_s": m["t_s"], "command_both_deg": degrees(m["delta_cmd_rad"])}
        for source_unit, target, scale in (("delta_rad","wheel_deg",degrees(1)),
                                           ("r_rad_s","yaw_rate_deg_s",degrees(1)),
                                           ("psi_rad","body_heading_deg",degrees(1)),
                                           ("ey_truth_m","lateral_cm",100)):
            row["mirrored_state_" + target] = m[source_unit] * scale
            row["native_state_" + target] = o[source_unit] * scale
            row["native_minus_mirrored_" + target] = (o[source_unit]-m[source_unit]) * scale
        rows.append(row)
    with (STUDY / "analysis" / "same_commands_time_history.csv").open("w", newline="") as data:
        writer = csv.DictWriter(data, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
