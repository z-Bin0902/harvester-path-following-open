"""Compare a left and a right quarter turn with the *same signed* starting pose."""
import csv
import math
from pathlib import Path

from launch import OUT


def read(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def main():
    scores = read(OUT / 'phase_scores.csv')
    table = {(s['level'], s['direction'], s['arm']): s for s in scores}
    results = []
    for left_group, right_group in [('opposite_small','small'), ('small','opposite_small')]:
        for arm in ('RL','FG','MHE'):
            left, right = table[left_group,'L',arm], table[right_group,'R',arm]
            left_id, right_id = f'{left_group}_L_{arm}', f'{right_group}_R_{arm}'
            a, b = (read(OUT / 'runs' / run / 'series.csv') for run in (left_id, right_id))
            for key in ('ey_truth_m', 'epsi_truth_rad', 's_truth_m'):
                assert float(a[0][key]) == float(b[0][key])
            assert abs(float(a[-1]['ref_psi_rad']) - math.pi/2) < 1e-9
            assert abs(float(b[-1]['ref_psi_rad']) + math.pi/2) < 1e-9
            results.append(dict(arm=arm, initial_ey_cm=round(100 * float(a[0]['ey_truth_m'])),
                initial_heading_deg=round(math.degrees(float(a[0]['epsi_truth_rad']))),
                left_run=left_id, right_run=right_id,
                **{f'{side}_{phase}_rms_cm':row[f'{phase}_rms_cm'] for side,row in [('L',left),('R',right)]
                   for phase in ('initial','straight','bend')}))
    with (OUT / 'same_start.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)


if __name__ == '__main__':
    main()
