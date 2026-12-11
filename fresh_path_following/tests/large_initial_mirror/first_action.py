"""Check the first steering request before the mirrored vehicles have moved."""
import csv
from math import degrees
from pathlib import Path
import runpy

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/large_initial_mirror_20261127'
ACTOR = runpy.run_path(str(ROOT / 'tests/symmetry_followup_20261127/replay_actor.py'))


def first_command(folder):
    with (folder / 'series.csv').open() as stream:
        row = next(csv.DictReader(stream))
    assert float(row['t_s']) == 0 and float(row['kappa_per_m']) == 0
    return degrees(float(row['delta_cmd_rad']))


def main():
    rows = []
    network = ACTOR['frozen_network']()
    for level in ('toward', 'away'):
        for arm in ('RL', 'FG', 'MHE'):
            paths = [OUT / 'runs' / f'{level}_{side}_{arm}' for side in ('L', 'R')]
            left, right = map(first_command, paths)
            row = dict(level=level, arm=arm, t_s=0, left_command_deg=left,
                       right_command_deg=right, command_sum_deg=left + right,
                       actor_input_mirror_error='', actor_replay_error_deg='')
            if arm == 'RL':
                inputs = np.stack([ACTOR['load'](p)[1][0, :12] for p in paths])
                # Steering, last command, current curvature and all preview curvatures are zero.
                assert np.all(inputs[:, 5:12] == 0)
                defect = float(np.max(np.abs(inputs[0] - inputs[1] * ACTOR['SIGN'])))
                replay_error = float(np.max(np.abs(3.2 * ACTOR['action'](network, inputs) - [left, right])))
                assert defect == 0 and replay_error < 2e-5
                row.update(actor_input_mirror_error=defect, actor_replay_error_deg=replay_error)
            rows.append(row)
    with (OUT / 'first_action.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()
