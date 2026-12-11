"""Estimate paired uncertainty by resampling whole path geometries with their three wave conditions."""
from collections import defaultdict
import numpy as np
from shared_plan import OUT,SPEEDS,SW
from shared_figures import table
from omega_score import write_table

def main():
    paths=table('per_path');result=[]
    rng=np.random.default_rng(30122678)
    shapes=sorted({r['case_id'].split('v')[0] for r in paths})
    assert len(shapes)==8
    draws=rng.integers(0,len(shapes),size=(10000,len(shapes)))
    for v in SPEEDS:
        for ph in (*SW,'switch','initial','straight','middle','turns','exit1','exit2','exit','turns_exit'):
            rows=[r for r in paths if r['speed']==v and r['phase']==ph]
            for ref in ('before','fixed','mhe'):
                groups=defaultdict(list)
                for r in rows:
                    if r['trained_cm'] is not None and r[ref+'_cm'] is not None:
                        groups[r['case_id'].split('v')[0]].append(r['trained_cm']-r[ref+'_cm'])
                counts=np.array([len(groups[g]) for g in shapes]);sums=np.array([sum(groups[g]) for g in shapes])
                denom=counts[draws].sum(axis=1);valid=denom>0
                dif=sums[draws].sum(axis=1)[valid]/denom[valid]
                if not len(dif):continue
                low,high=np.quantile(dif,[.025,.975])
                result.append(dict(speed=v,phase=ph,reference=ref,paired_conditions=int(counts.sum()),different_geometries=int((counts>0).sum()),
                      geometries_improved=int(np.sum((counts>0)&(sums<0))),delta_cm=float(sums.sum()/counts.sum()),
                      percentile_025_cm=float(low),percentile_975_cm=float(high),draws=int(valid.sum())))
    write_table(OUT/'paired_path_uncertainty.csv',result)

if __name__=='__main__':main()
