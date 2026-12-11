"""Verify symmetry of the actual augmented teacher labels and of the fitted actor on the same pairs."""
import hashlib
import json

import numpy as np

from actor_replay import ROOT, OUT, REPLAY, SIGN, export


def main():
    dataset = ROOT / 'results/rl_bc_coverage_r4_20261112/data/teacher_data_M.mat'
    assert hashlib.sha256(dataset.read_bytes()).hexdigest() == '68a0de12c8a7e7a9c1355ca0144a8232186359a48b87b0a653debb0b4a50f895'
    report = json.loads((dataset.parent/'data.json').read_bytes())
    source = '/expertTrain/'
    keys = [source+k for k in ('obs','action','scene')] + ['/cfg/scale/ey_m','/cfg/scale/epsi_rad']
    mats = REPLAY['READ'](dataset,keys)
    x = np.asarray(mats[keys[0]])
    target = np.ravel(mats[keys[1]])
    scene = np.ravel(mats[keys[2]])
    scale_ey = mats[keys[3]][0][0]
    scale_heading = np.rad2deg(mats[keys[4]][0][0])
    n = int(report['d_train_samples'])
    keep = ~np.isin(scene[:n],[6,7])
    assert sum(keep)==report['m_mirrored_samples'] and len(x)==report['m_train_samples']
    assert np.array_equal(scene[:n][keep]+1000, scene[n:])
    assert np.array_equal(x[:n][keep]*SIGN,x[n:]) and np.array_equal(-target[:n][keep],target[n:])
    inc = 3.2 * REPLAY['action'](REPLAY['frozen_network'](),x)
    defects = inc[:n][keep]+inc[n:]
    straight = np.all(abs(x[:,[6,9,10,11]])<1e-9,axis=1)
    ey_cm = x[:,0]*100*scale_ey
    heading = x[:,1]*scale_heading
    prediction_error = np.sqrt(np.mean((inc-3.2*target)**2))
    fitted = json.loads((dataset.parents[1]/'bc_M_s04/bc.json').read_bytes())
    assert abs(prediction_error/3.2-fitted['train_increment_rmse'])<1e-6
    OUT.mkdir(exist_ok=True,parents=True)
    export('actor_training_audit',[dict(samples=len(x),original=n,known_mirror_pairs=sum(keep),
           maximum_mirror_teacher_delta_deg=np.max(abs(target[:n][keep]+target[n:]))*3.2,
           fit_increment_rmse_deg=prediction_error,mean_abs_mirror_sum_deg=np.mean(abs(defects)),
           p95_abs_mirror_sum_deg=np.percentile(abs(defects),95),max_abs_mirror_sum_deg=np.max(abs(defects)),
           all_max_abs_obs_ey_cm=max(abs(ey_cm)),straight_samples=straight.sum(),
           straight_max_abs_obs_ey_cm=max(abs(ey_cm[straight])),straight_max_abs_heading_deg=max(abs(heading[straight])),
           straight_abs_ey_ge_60cm=np.sum(abs(ey_cm[straight])>=60),all_abs_ey_ge_60cm=np.sum(abs(ey_cm)>=60))])


if __name__=='__main__':
    main()
