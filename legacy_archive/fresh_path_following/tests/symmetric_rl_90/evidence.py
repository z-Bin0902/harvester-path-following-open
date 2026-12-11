"""Verify training coverage, causal teacher labels, and separation of the evaluation geometries."""
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
STUDY = ROOT/'results/symmetric_rl_90'
TEACH = STUDY/'teacher'
TRAIN = STUDY/'training'
ACTION_STEP = math.radians(3.2)


def load(path):
    return json.loads(path.read_bytes())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def audit():
    dataset = TEACH/'new_labels.npz'
    archive = np.load(dataset,allow_pickle=False)
    x, y = archive['X'], archive['y']
    source, groups, ticks = (archive[k] for k in ('source','group','t'))
    assert x.shape == (len(y),12) and np.isfinite(x).all() and np.isfinite(y).all()
    assert np.max(abs(y)) <= 1
    teacher_cases = load(TEACH/'labels_manifest.json')['cases']
    train_plan = load(TRAIN/'protocol.json')
    benchmark = load(STUDY/'evaluation/protocol.json')['cases']
    evaluation_geometries = {(c['radius_m'],c['speed_mps'],c['lead_in'],c['lead_out']) for c in benchmark}
    other_geometries = {(c['radius'],1.,c['lead_in'],c['lead_out']) for c in teacher_cases}
    other_geometries.update((c['radius'],c['speed'],c['lead'],c['tail']) for c in train_plan['train']+train_plan['development'])
    assert other_geometries.isdisjoint(evaluation_geometries)
    per_run = []
    for case in teacher_cases:
        kind = 'teacher' if case['behavior']=='teacher' else 'correction'
        folder = TEACH/'runs'/case['id']
        rows = np.genfromtxt(folder/'ticks.csv',delimiter=',',names=True)
        good = rows['valid']>.5
        selected = groups==case['id']
        assert good.sum()==selected.sum() and np.all(source[selected]==kind)
        assert np.array_equal(rows['t_s'][good],ticks[selected])
        assert np.allclose(x[selected],np.column_stack([rows[f'x{i}'] for i in range(1,13)])[good],atol=1.1e-7)
        assert np.isclose(rows['ey_m'][0],case['ey'],atol=1e-7)
        assert np.isclose(90*rows['x2'][0],case['epsi'],atol=1e-5)
        assert rows['prev_u'][0]==0 and np.max(abs(rows['prev_u'][1:]-rows['applied_u'][:-1]))<1e-8
        label = (rows['proposal_u']-rows['prev_u'])/ACTION_STEP
        assert np.max(abs(label[good]-y[selected]))<4e-6
        assert not np.any((rows['fallback'][good]>.5) | (rows['exitflag'][good]<=0))
        disagreement = np.abs(np.rad2deg(rows['proposal_u']-rows['applied_u']))
        if kind=='teacher':
            assert disagreement[good].max()<1e-5
        last_curve = -math.inf
        stages = []
        for t,k in zip(rows['t_s'],rows['x7']):
            if abs(k)>1e-9:
                last_curve=t
            stages.append('bend' if t<=last_curve+6 else 'initial' if t<6 else 'straight')
        phases = np.array(stages)
        off_path = abs(rows['ey_m'])>.05
        per_run.append(dict(id=case['id'],source=kind,driver=case['behavior'],side=case['side'],
                initial_ey_cm=100*case['ey'],initial_heading_deg=case['epsi'],ticks=len(rows),
                usable=int(good.sum()),excluded=int((~good).sum()),
                initial_ticks=int((good & (phases=='initial')).sum()),steady_ticks=int((good & (phases=='straight')).sum()),
                bend_ticks=int((good & (phases=='bend')).sum()),over_5cm=int((good & off_path).sum()),
                over_5cm_after_acquisition=int((good & off_path & (phases!='initial')).sum()),
                over_5cm_in_bend=int((good & off_path & (phases=='bend')).sum()),
                max_abs_ey_cm=100*max(abs(rows['ey_m'])),
                mean_abs_expert_minus_driver_deg=float(np.mean(disagreement[good])),
                max_abs_expert_minus_driver_deg=float(disagreement[good].max())))
    assert sum(r['usable'] for r in per_run)==len(y)
    with (TEACH/'coverage_by_run.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(per_run[0]))
        w.writeheader(); w.writerows(per_run)
    groups_summary={}
    for kind in ('teacher','correction'):
        r=[c for c in per_run if c['source']==kind]
        groups_summary[kind]={'trajectories':len(r), **{k:sum(c[k] for c in r) for k in (
                             'usable','excluded','initial_ticks','steady_ticks','bend_ticks','over_5cm',
                             'over_5cm_after_acquisition','over_5cm_in_bend')},
                             'max_abs_ey_cm':max(c['max_abs_ey_cm'] for c in r),
                             'max_abs_teacher_minus_driver_deg':max(c['max_abs_expert_minus_driver_deg'] for c in r)}
    totals=dict(npz_sha256=digest(dataset),groups=groups_summary,
                geom_intersection_empty=True, training_geometry_count=len(other_geometries),
                evaluation_geometries=sorted(evaluation_geometries), bins='Absolute lateral error > 5 cm, with accepted teacher solution.')
    (TEACH/'coverage_audit.json').write_text(json.dumps(totals,indent=2)+'\n')
    print(json.dumps(groups_summary))


if __name__=='__main__':
    audit()
