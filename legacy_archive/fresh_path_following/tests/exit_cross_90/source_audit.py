"""Freeze the 16 donor trajectories and locate the first exit decision without using crossover results."""
import csv
import hashlib
import json
from pathlib import Path
import runpy

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/exit_cross_90'
PRIOR = ROOT / 'results/dense_preview_90/confirmation'
read_mat = runpy.run_path(str(ROOT / 'tests/force_switch/analyze.py'))['read_mat_matrices']
forward = runpy.run_path(str(ROOT / 'tests/symmetry_followup_20261127/replay_actor.py'))['action']

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    OUT.mkdir(parents=True, exist_ok=True)
    with (PRIOR / 'phase_scores.csv').open() as f:
        source = [r for r in csv.DictReader(f) if r['arm'] in ('matched3','dense13')]
    locks = {'matched3':ROOT/'results/symmetric_rl_90/training', 'dense13':ROOT/'results/dense_preview_90/training'}
    policies = {}
    networks = {}
    for name,p in locks.items():
        lock = json.loads((p/'candidate_lock.json').read_text())
        policies[name]=sha(p/'candidate.mat')
        assert policies[name]==lock['candidate_sha256']
        network_path = p/'candidate_network.json'
        assert sha(network_path)==lock['network_sha256']
        networks[name]={k:np.asarray(v,dtype=np.float32) for k,v in json.loads(network_path.read_text()).items()}
    inventory = []
    for r in source:
        d = ROOT/r['source']
        with (d / 'series.csv').open() as f:
            series = list(csv.DictReader(f))
        arr = lambda key: np.array([float(v[key]) for v in series])
        t, s, ey, curv = map(arr,['t_s','s_truth_m','ey_truth_m','kappa_per_m'])
        j = np.flatnonzero(abs(curv)>1e-9)[-1]+1
        assert j>=1 and j+30<len(t) and np.all(abs(curv[j:j+31])<1e-12)
        decl = json.loads((d/'declaration.json').read_text())
        case = decl['confirmation_case']
        geometric_exit = case['lead_in_m']+np.pi*case['R_m']/2
        assert s[j-1]<geometric_exit<=s[j]
        t_exit = np.interp(geometric_exit,s[j-1:j+1],t[j-1:j+1])
        window = slice(j,j+30)
        score = np.sqrt(np.mean((ey[window]*100)**2))
        assert abs(score - float(r['exit_rms_cm']))<1e-9
        assert sha(d/'run.mat')==r['run_sha256'] and policies[r['arm']]==case['policy_sha']
        k = '/r/logs/policy_trace/'
        fields = read_mat(d/'run.mat',[k+'t',k+'values','/r/logs/truth/t','/r/logs/truth/values'])
        native_t = np.asarray(fields[k+'t']).ravel()
        obs = np.asarray(fields[k+'values']).T
        keep = np.searchsorted(native_t,t[j:j+31]-1e-8)
        assert max(abs(native_t[keep]-t[j:j+31]))<1e-8
        plant_t=np.asarray(fields['/r/logs/truth/t']).ravel()
        i=np.flatnonzero(abs(plant_t-t[j])<1e-9)[-1]
        plant=np.asarray(fields['/r/logs/truth/values'])[:,i]
        future = obs[keep,9:-2]
        assert future.shape[1] == (3 if r['arm']=='matched3' else 13)
        predicted = {}
        # Both the current and all future reference curvatures are zero on this exit straight.
        assert not np.any(future) and not np.any(obs[keep,6])
        for receiver,net in networks.items():
            nx=net['w1'].shape[1]
            x=np.zeros((len(keep),nx))
            x[:,:9]=obs[keep,:9]
            mirror=-np.ones(nx);mirror[2]=1.
            step=(forward(net,x)-forward(net,x*mirror))*.5
            predicted[receiver]=np.clip(x[:,7]*32+3.2*step,-32,32)
        recorded=np.rad2deg(obs[keep,-1])
        assert max(abs(predicted[r['arm']]-recorded))<2e-5
        inventory.append(dict(geometry=r['geometry'],attitude=r['attitude'],side=r['side'],state_source=r['arm'],
                   source=r['source'],run_sha256=r['run_sha256'],policy_sha256=policies[r['arm']],
                   approximate_geometric_crossing_s=t_exit,exit_tick_s=t[j],distance_past_exit_m=s[j]-geometric_exit,
                   tick_offset_from_crossing_s=t[j]-t_exit,source_exit_window_rms_cm=score,
                   exit_header_error_cm=100*ey[j],exit_heading_error_deg=np.rad2deg(arr('epsi_truth_rad')[j]),
                   exit_yaw_rate_deg_s=np.rad2deg(plant[5]),exit_measured_wheel_deg=np.rad2deg(plant[6]),
                   exit_wheel_rate_deg_s=np.rad2deg(plant[7]),incoming_command_deg=obs[keep[0],7]*32,
                   source_peak_abs_future_curvature_normalized=np.max(abs(future)),
                   source_peak_abs_current_curvature_normalized=np.max(abs(obs[keep,6])),
                   first_donor_command_deg=recorded[0],
                   first_matched3_command_on_donor_deg=predicted['matched3'][0],
                   first_dense13_command_on_donor_deg=predicted['dense13'][0],
                   max_same_state_difference_in_command_deg=max(abs(predicted['dense13']-predicted['matched3']))))
    assert len(inventory)==16
    with (OUT/'donor_manifest.csv').open('w',newline='') as f:
        writer = csv.DictWriter(f, list(inventory[0]))
        writer.writeheader()
        writer.writerows(inventory)
    print('Frozen donors:', len(inventory), 'max distance past exit (m):',
          max(r['distance_past_exit_m'] for r in inventory),
          'max future curvature:',max(r['source_peak_abs_future_curvature_normalized'] for r in inventory))

if __name__ == '__main__':
    main()
