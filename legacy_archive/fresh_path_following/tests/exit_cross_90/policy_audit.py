"""Independently replay both frozen actors on the logged states of each crossover branch."""
import csv
import json
from pathlib import Path

import numpy as np

from source_audit import OUT, ROOT, forward, read_mat, sha

def audit():
    policies = {'matched3': ROOT / 'results/symmetric_rl_90/training',
                'dense13': ROOT / 'results/dense_preview_90/training'}
    nets = {}
    for arm,p in policies.items():
        lock = json.loads((p/'candidate_lock.json').read_text())
        assert sha(p/'candidate_network.json')==lock['network_sha256']
        nets[arm] = {k:np.asarray(v, dtype=np.float32) for k,v in json.loads((p/'candidate_network.json').read_text()).items()}
    with (OUT/'donor_manifest.csv').open() as f:
        donors = list(csv.DictReader(f))
    rows = []
    for donor in donors:
        base = Path(donor['source']).name
        for receiver,net in nets.items():
            folder = OUT/'runs'/f'{base}_to_{receiver}'
            keys = ['/r/logs/policy_trace/values', '/r/logs/policy_trace/t']
            mat = read_mat(folder/'run.mat', keys)
            z=np.asarray(mat[keys[0]]).T
            t=np.asarray(mat[keys[1]]).ravel()
            assert z.shape==(31,net['w1'].shape[1]+2) and np.allclose(np.diff(t),.2,rtol=0,atol=1e-8)
            x=z[:,:-2]
            assert np.max(abs(x[:,[6,*range(9,x.shape[1])]]))<1e-12
            outputs={}
            for arm,other in nets.items():
                # Public path and all preview locations are on the final straight.
                y=np.zeros((len(t),other['w1'].shape[1]))
                y[:,:9]=x[:,:9]
                sign=-np.ones(y.shape[1]);sign[2]=1
                increments=.5*(forward(other,y)-forward(other,y*sign))
                outputs[arm]=np.clip(y[:,7]*32+3.2*increments,-32,32)
            cmd=np.rad2deg(z[:,-1])
            residual=max(abs(outputs[receiver]-cmd))
            entry=abs(cmd[0]-float(donor['first_'+receiver+'_command_on_donor_deg']))
            assert residual<2e-5 and entry<2e-5, (folder.name,residual,entry)
            assert max(abs(cmd[:-1]-x[1:,7]*32))<1e-7
            assert abs(x[0,7]*32-float(donor['incoming_command_deg']))<1e-7
            diff=outputs['dense13']-outputs['matched3']
            rows.append(dict(branch=folder.name,
                             checked_decisions=len(t),all_post_exit_reference_curvatures_zero=True,
                             archived_first_command_reconstruction_error_deg=entry,
                             actor_replay_max_error_deg=residual,
                             first_action_contrast_deg=diff[0],
                             same_state_action_contrast_rms_deg=np.sqrt(np.mean(diff[:-1]**2)),
                             same_state_action_contrast_max_deg=max(abs(diff))))
    assert len(rows)==32
    with (OUT/'analysis/receiver_audit.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print('Decisions checked',sum(r['checked_decisions'] for r in rows),'max command replay error',
          max(r['actor_replay_max_error_deg'] for r in rows),'max fixed-state command contrast',
          max(r['same_state_action_contrast_max_deg'] for r in rows))

if __name__=='__main__':
    audit()
