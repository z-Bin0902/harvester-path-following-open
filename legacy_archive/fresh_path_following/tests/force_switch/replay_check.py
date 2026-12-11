"""Audit the zero-force harness against frozen C1 records on every scored tick."""
import csv
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/force_switch_20261127'

def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))

def run():
    output = []
    for scene in ('s02','s06'):
        for arm in ('RL','FG','MHE'):
            if arm == 'RL':
                historical = ROOT/'results/rl_bc_coverage_r4_20261112/roll_M_s04'/('c1_'+scene)
            else:
                prefix = {'FG':'fg','MHE':'mpg'}[arm]
                historical = ROOT/'results/mpc_confirm_c1_20261028/matrix'/f'{prefix}_k0_{scene}'
            folder = OUT/'runs'/f'{scene}_off_0_{arm}'
            before, current = [rows(f/'series.csv') for f in [historical,folder]]
            assert len(before)==len(current) and all(a['t_s']==b['t_s'] for a,b in zip(before,current))
            row = dict(scene=scene,arm=arm,samples=len(current),historical=str(historical.relative_to(ROOT)))
            for field,label,scale in [('ey_truth_m','max_abs_difference_ey_cm',100),
                                      ('epsi_truth_rad','max_abs_difference_heading_deg',180/math.pi),
                                      ('delta_cmd_rad','max_abs_difference_command_deg',180/math.pi)]:
                row[label]=max(abs(float(a[field])-float(b[field]))*scale for a,b in zip(before,current))
            output.append(row)
    with (OUT/'nominal_replay.csv').open('w') as out:
        writer=csv.DictWriter(out,fieldnames=list(output[0]))
        writer.writeheader()
        writer.writerows(output)

if __name__=='__main__':
    run()
