"""Measure reflection projection on the original MPG checkpoint-selection set."""
import csv
from pathlib import Path
import runpy

import numpy as np

base=Path(__file__).resolve().parent
r=runpy.run_path(str(base/'replay_actor.py'))
out=r['OUT']
net=r['frozen_network']()
file=r['RESULTS']/'rl_bc_coverage_r4_20261112/data/teacher_data_M.mat'
m=r['READ'](file,['/expertHoldout/obs','/expertHoldout/action','/expertHoldout/scene'])
x=np.array(m['/expertHoldout/obs']);y=np.ravel(m['/expertHoldout/action']);s=np.ravel(m['/expertHoldout/scene'])
raw=r['action'](net,x);mir=r['action'](net,x*r['SIGN'])
projection=.5*(raw-mir)
rows=[]
for n,mask in [('all',s==s)]+[(int(n),s==n) for n in np.unique(s)]:
    errors=[3.2*(a[mask]-y[mask]) for a in [raw,projection]]
    rows.append(dict(scene=n,ticks=int(mask.sum()),frozen_RMSE_deg=np.sqrt(np.mean(errors[0]**2)),
                     projected_RMSE_deg=np.sqrt(np.mean(errors[1]**2)),
                     mean_abs_frozen_mirror_sum_deg=3.2*np.mean(np.abs(raw[mask]+mir[mask]))))
with (out/'candidate_mhe_demo_audit.csv').open('w') as stream:
    w=csv.DictWriter(stream,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
