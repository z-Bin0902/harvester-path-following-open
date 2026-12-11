"""Audit the reflected training pairs and recover header motion from the 90-degree logs."""
import hashlib
import json
from pathlib import Path
import runpy

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / 'results/headland_90_20261127'
OUT = ROOT / 'results/headland_90_diagnosis_20261127'
REPLAY = runpy.run_path(str(ROOT / 'tests/symmetry_followup_20261127/replay_actor.py'))
API = runpy.run_path(str(ROOT / 'tests/force_switch/analyze.py'))
WRITE = API['write']
LEVELS = ('small', 'toward', 'away', 'opposite_small', 'opposite_large')


def teacher_check():
    dataset = ROOT/'results/rl_bc_coverage_r4_20261112/data/teacher_data_M.mat'
    digest = hashlib.sha256(dataset.read_bytes()).hexdigest()
    assert digest == '68a0de12c8a7e7a9c1355ca0144a8232186359a48b87b0a653debb0b4a50f895'
    keys = ['/expertTrain/obs','/expertTrain/scene','/expertTrain/action','/cfg/scale/ey_m','/cfg/scale/epsi_rad']
    mat = REPLAY['READ'](dataset, keys)
    obs, scene, target, ey_scale, heading_scale = [np.array(mat[k]) for k in keys]
    scene = scene.ravel()
    original = (scene < 1000) & ~np.isin(scene,[6,7])
    reflected = scene >= 1000
    assert original.sum() == reflected.sum() == 14794
    assert np.array_equal(scene[original]+1000,scene[reflected])
    assert np.array_equal(obs[original]*REPLAY['SIGN'],obs[reflected])
    assert np.array_equal(target[original],-target[reflected])
    actor = REPLAY['frozen_network']()
    request = 3.2 * REPLAY['action'](actor,obs)
    defect = np.abs(request[original]+request[reflected])
    ey = obs[:,0]*ey_scale.item()
    heading = np.degrees(obs[:,1]*heading_scale.item())
    straight = (obs[:,[6,9,10,11]] == 0).all(axis=1)
    outward = ey*heading>0
    stats = dict(dataset_sha256=digest, total=len(obs), mirrored_pairs=int(original.sum()),
                 strictly_reflected_labels=True, excluded_for_holdout=int(np.isin(scene,[6,7]).sum()),
                 actor_pair_abs_sum_deg=dict(mean=float(defect.mean()),p50=float(np.median(defect)),
                     p95=float(np.quantile(defect,.95)),max=float(defect.max())),
                 data_abs_offset_max_m=float(max(abs(ey))), straight_samples=int(straight.sum()),
                 straight_abs_ey_at_least_15cm_abs_heading_gt_1deg=int((straight & (np.abs(ey)>=.15) & (np.abs(heading)>1)).sum()),
                 straight_outward_abs_ey_at_least_15cm_abs_heading_gt_1deg=int((straight & (np.abs(ey)>=.15) & (np.abs(heading)>1) & outward).sum()),
                 straight_abs_ey_at_least_60cm=int((straight & (np.abs(ey)>=.60-1e-7)).sum()))
    (OUT/'training_pair_audit.json').write_text(json.dumps(stats,indent=2)+'\n')


def header_motion(folder,side,t0,t1):
    """Integrate the velocity normal to the path for the chosen interval."""
    keys = ['/r/logs/truth/t','/r/logs/truth/values']
    raw = REPLAY['READ'](folder/'run.mat',keys)
    t = np.asarray(raw[keys[0]]).ravel()
    data = np.asarray(raw[keys[1]])
    summary = json.loads((folder/'summary.json').read_bytes())
    segment = np.unique(np.r_[t0,t[(t>t0)&(t<t1)],t1])
    def pick(i):
        return np.interp(segment,t,data[i])
    cx,cy,psi,vx,vy,r=[pick(i) for i in range(6)]
    lever = summary['control_point_x_m'] - pick(39)
    assert np.ptp(lever) < 1e-10
    x = cx + lever*np.cos(psi)
    y = cy + lever*np.sin(psi)
    sign = 1 if side=='L' else -1
    ref = sign*np.clip(np.arctan2(x-20,5.8-sign*y),0,np.pi/2)
    angle = psi-ref
    return [float(100*np.trapezoid(v,segment)) for v in
            (vx*np.sin(angle),vy*np.cos(angle),lever*r*np.cos(angle))]


def examine():
    rows, phases = [], []
    for level in LEVELS:
        pair = {}
        for side in ('L','R'):
            folder = DATA/'runs'/f'{level}_{side}_RL'
            t,z = REPLAY['load'](folder)
            ticks = API['table'](folder/'series.csv')
            ey = np.array([r['ey_truth_m']*100 for r in ticks])
            curve = np.array([abs(r['kappa_per_m'])>1e-9 for r in ticks])
            entry = t[np.flatnonzero(curve)[0]]
            bend = curve | ((t>t[curve][-1]) & (t<=t[curve][-1]+6))
            pair[side] = (folder,t,ey,curve,entry,bend,z)
        left,right = pair['L'],pair['R']
        n=min(len(left[1]),len(right[1]))
        t = left[1][:n]
        assert np.array_equal(t,right[1][:n])
        l,r=left[2][:n],right[2][:n]
        curve = left[3][:n] & right[3][:n]
        peak = np.flatnonzero(curve)[np.argmax(abs((l+r)[curve]))]
        switches = [np.flatnonzero(abs(rec[-1][:n,11])>0)[0] for rec in (left,right)]
        assert switches[0] == switches[1]
        start = switches[0]
        for side,rec in pair.items():
            folder,_,ey,_,_,_,_ = rec
            components = header_motion(folder,side,t[start],t[peak])
            delta = ey[peak]-ey[start]
            rows.append(dict(level=level,direction=side,preview_s=t[start],peak_mirror_s=t[peak],
                         ey_at_preview_cm=ey[start],ey_at_peak_cm=ey[peak],ey_change_cm=delta,
                         heading_term_cm=components[0],lateral_velocity_term_cm=components[1],
                         yaw_rate_at_header_term_cm=components[2],integration_error_cm=sum(components)-delta))
            assert abs(sum(components)-delta) < .015
        for name,mask in [('initial',t<6),('both_on_arc',curve),('common_bend',left[5][:n] & right[5][:n])]:
            a=(l[mask]-r[mask])/2
            b=(l[mask]+r[mask])/2
            mse_difference=np.mean(l[mask]**2-r[mask]**2)
            assert np.isclose(4*np.mean(a*b),mse_difference)
            phases.append(dict(level=level,phase=name,common_ticks=int(mask.sum()),left_rms_cm=np.sqrt(np.mean(l[mask]**2)),
                         right_rms_cm=np.sqrt(np.mean(r[mask]**2)),left_minus_right_mean_square_cm2=mse_difference,
                         peak_mirror_s=t[peak],left_at_arc_mirror_peak_cm=l[peak],right_at_arc_mirror_peak_cm=r[peak]))
    WRITE(OUT/'header_motion.csv',rows)
    WRITE(OUT/'signed_errors.csv',phases)


if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    teacher_check()
    examine()
