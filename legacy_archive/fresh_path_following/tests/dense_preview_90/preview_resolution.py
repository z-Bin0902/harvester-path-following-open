"""How often do 13 preview samples distinguish transition positions with identical sparse samples?"""
import csv
import json
from pathlib import Path
import runpy

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/dense_preview_90'
actor = runpy.run_path(str(ROOT / 'tests/symmetry_followup_20261127/replay_actor.py'))

def main():
    folds = []
    for tag in ['evaluation','confirmation']:
        folders = sorted((OUT / tag / 'runs').glob('*'))
        folds.extend((tag, folder) for folder in folders if not folder.name.endswith('5ms')
                     and (folder.name.endswith('_dense') or folder.name.endswith('_dense13')))
    assert len(folds) == 22
    net = {k:np.asarray(v,dtype=np.float32) for k,v in json.loads((OUT/'training/candidate_network.json').read_text()).items()}
    sign = -np.ones(22,dtype=np.float32)
    sign[2]=1.
    def commands(x):
        normalized=(actor['action'](net,x)-actor['action'](net,x*sign))/2
        return np.clip(x[:,7]*32+3.2*normalized,-32,32)
    details=[]
    for suite,folder in folds:
        with (folder/'series.csv').open() as f:
            n=sum(1 for _ in csv.DictReader(f))
        key='/r/logs/policy_trace/values'
        z=np.asarray(actor['READ'](folder/'run.mat',[key])[key]).T[:n]
        assert z.shape==(n,24) and np.max(abs(commands(z[:,:22])-np.rad2deg(z[:,23])))<2e-5
        x=z[:,:22]
        transition=np.ptp(x[:,[6,*range(9,22)]],axis=1)>1e-7
        distinct_sparse, group=np.unique(x[:,[6,10,14,21]],axis=0,return_inverse=True)
        full=np.unique(x[:,[6,*range(9,22)]],axis=0)
        # Only swap intermediate values observed elsewhere in this same trajectory
        # with identical current and three anchor curvatures. Keep all vehicle channels fixed.
        delta=np.zeros(n)
        ambiguous=np.zeros(n,dtype=bool)
        for g in range(len(distinct_sparse)):
            mask=group==g
            candidates=np.unique(x[mask,9:22],axis=0)
            if len(candidates)==1:
                continue
            ambiguous[mask]=True
            v=x[mask].copy()
            y0=commands(v)
            for alt in candidates:
                v[:,9:22]=alt
                delta[mask]=np.maximum(delta[mask],abs(commands(v)-y0))
        details.append(dict(suite=suite,id=folder.name,ticks=n,transition_ticks=int(transition.sum()),
                       ticks_with_multiple_dense_profiles=int(ambiguous.sum()),
                       distinct_sparse_profiles=len(distinct_sparse),distinct_dense_profiles=len(full),
                       same_state_single_command_largest_delta_deg=float(delta.max())))
    with (OUT/'preview_resolution.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,list(details[0]))
        w.writeheader()
        w.writerows(details)
    print(json.dumps(dict(ticks=sum(r['ticks'] for r in details),
        transition_ticks=sum(r['transition_ticks'] for r in details),
        ambiguous_ticks=sum(r['ticks_with_multiple_dense_profiles'] for r in details),
        max_command_delta_deg=max(r['same_state_single_command_largest_delta_deg'] for r in details))))

if __name__ == '__main__':
    main()
