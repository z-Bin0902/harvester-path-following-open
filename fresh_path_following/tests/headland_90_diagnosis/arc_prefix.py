"""Use archived trajectories only to locate the first input changed by the arc endpoint."""
from pathlib import Path
import runpy

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
RESULTS = ROOT/'results'
NEW = RESULTS/'headland_90_20261127/runs'
OUT = RESULTS/'headland_90_diagnosis_20261127'
ACT = runpy.run_path(str(ROOT/'tests/symmetry_followup_20261127/replay_actor.py'))
LIB = runpy.run_path(str(ROOT/'tests/force_switch/analyze.py'))


def main():
    old60 = RESULTS/'large_initial_mirror_20261127/runs'
    force = RESULTS/'force_switch_20261127/runs'
    cases = [('small_L_RL',60,RESULTS/'symmetry_followup_20261127/runs/L60_RL_0'),
             ('small_R_RL',60,force/'s06_off_0_RL'),
             ('opposite_small_L_RL',120,force/'s02_off_0_RL'),
             ('opposite_large_L_RL',120,RESULTS/'rl_initial_error_sweep_20261125/runs/E1_s02_RL')]
    for level in ('away','toward'):
        for side in ('L','R'):
            name=f'{level}_{side}_RL'
            cases.append((name,60,old60/name))
    rows = []
    for name,angle,previous in cases:
        current = NEW/name
        t,z = ACT['load'](current)
        old_t,old_z = ACT['load'](previous)
        n = min(len(t),len(old_t))
        assert np.array_equal(t[:n],old_t[:n])
        t,z,old_z=t[:n],z[:n],old_z[:n]
        tr,old_tr = (LIB['table'](p/'series.csv') for p in (current,previous))
        assert np.isclose(abs(np.rad2deg(old_tr[-1]['ref_psi_rad'])),angle)
        assert np.isclose(abs(np.rad2deg(tr[-1]['ref_psi_rad'])),90)
        ey = np.array([r['ey_truth_m'] for r in tr[:n]])
        old_ey = np.array([r['ey_truth_m'] for r in old_tr[:n]])
        hit = np.where(np.any(np.abs(z[:,9:12]-old_z[:,9:12])>1.e-7,axis=1))[0][0]
        assert abs(z[hit,11]-old_z[hit,11])>1.e-7
        err = abs(ey[:hit]-old_ey[:hit])*100
        cmd = np.rad2deg(abs(z[:hit,13]-old_z[:hit,13]))
        assert np.max(err)<1.e-8 and np.max(cmd)<1.e-8
        rows.append(dict(new_case=name,historical_arc_deg=angle,old_source=str(previous.relative_to(ROOT)),
                         first_different_preview_s=t[hit],common_prefix_end_s=t[hit-1],
                         max_prefix_ey_difference_cm=max(err),max_prefix_command_difference_deg=max(cmd),
                         max_other_inputs_difference_at_switch=np.max(abs(z[hit,:11]-old_z[hit,:11]))))
    LIB['write'](OUT/'arc_endpoint_check.csv',rows)


if __name__=='__main__':
    main()
