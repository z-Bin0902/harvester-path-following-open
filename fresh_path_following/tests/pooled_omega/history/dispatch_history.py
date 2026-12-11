"""Test whether each registered sensor-history tap actually helps the selected policy."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from train_pool import CODE, OUT, batch, fleet, group, hashfile, immutable, job, measure, read, write
from verify_pool import audit_ticks, csv_table

def register():
    p=read(OUT/'protocol.json')
    spec=dict(parent=hashfile(OUT/'protocol.json'),route_ids=[p['test'][0]['id'],p['test'][2]['id']],
              seeds=p['seeds'],origins=p['origins'],masks=dict(no04=[1],no08=[2],no20=[3],no_history=[1,2,3]),
              design='Before any final holdout scores or policy selection: on the first listed held-out double and four-Omega path, replay each validation-selected actor in independent, fully deterministic native closed loop. Disable the trained input weights connected to just one lag group, or all nine historical channels. Preserve every other weight and every actuator constraint. Compare each run to the existing unmasked selected deterministic branch on the exact same scene and seed. This diagnoses dependence at deployment; it is not a retraining comparison or evidence of the optimal lag.')
    if not (OUT/'history_protocol.json').exists():
        assert not (OUT/'selected.json').exists() and not (OUT/'runs/blind').exists()
    immutable(OUT/'history_protocol.json',spec)
    immutable(OUT/'history_implementation.json',{str(f.relative_to(CODE)):hashfile(f) for f in [Path(__file__).resolve(),Path(__file__).with_name('pool_history_audit.m')]})
    return p,spec

def run(p,h):
    sel=read(OUT/'selected.json')
    routes=[c for c in p['test'] if c['id'] in h['route_ids']]
    def panel(s,worker):
        scores=[]
        for mask in h['masks']:
            family=s['origin'];seed=s['seed']
            parent=OUT/f'history_checkpoints/{family}/{seed}/{mask}.mat'
            jobs=[job(p,family,seed,f'history/{mask}/{family}/{seed}/{c["id"]}',c,parent,'eval',0) for c in routes]
            for j in jobs:j['history_hash']=hashfile(OUT/'history_protocol.json')
            batch(jobs,[worker])
            for j in jobs:
                folder=Path(j['directory'])
                audit_ticks(folder,np.deg2rad(32),p['learner']['gamma'])
                m=measure(folder);scores.append(dict(mask=mask,origin=family,seed=seed,**m))
        return scores
    raw=[]
    with ThreadPoolExecutor(max_workers=6) as pool:
        fs=[pool.submit(panel,s,w) for s,w in zip(sel,fleet.workers(OUT))]
        for f in fs:raw.extend(f.result())
    for s in sel:
        for c in routes:
            f=OUT/f'runs/blind/selected/{s["origin"]}/{s["seed"]}/{c["id"]}'
            raw.append(dict(mask='full',origin=s['origin'],seed=s['seed'],**measure(f)))
    out=OUT/'scores';out.mkdir(exist_ok=True)
    csv_table(out/'history_cases.csv',[{k:r[k] for k in r if k!='turns'} for r in raw])
    summary=[]
    for origin in p['origins']:
        ref={(v['seed'],v['case']):v for v in raw if v['origin']==origin and v['mask']=='full'}
        for mask in ['full',*h['masks']]:
            q=[v for v in raw if v['origin']==origin and v['mask']==mask]
            delta=[r['rms']-ref[r['seed'],r['case']]['rms'] for r in q if r['complete'] and ref[r['seed'],r['case']]['complete']]
            summary.append(dict(origin=origin,mask=mask,**group(q),paired_rms_n=len(delta),
                                paired_rms_delta=float(np.mean(delta)) if delta else None))
    csv_table(out/'history_summary.csv',summary)
    write(OUT/'history_done.json',dict(additional_native_runs=len(raw)-len(sel)*len(routes),
          additional_completions=sum(r['complete'] for r in raw if r['mask']!='full'),reference_runs=len(sel)*len(routes),summary=summary))
    fleet.halt(OUT)
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('action',choices=['register','run'])
    a=parser.parse_args();p,h=register()
    if a.action=='run':run(p,h)
