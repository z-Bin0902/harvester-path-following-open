"""Check whether the attribution changes when the 6-second boundary moves by one decision."""
import csv
from itertools import product
from pathlib import Path
from statistics import mean

import numpy as np

OUT=Path(__file__).resolve().parents[2]/'results/exit_cross_90'
ARMS=('matched3','dense13')

def main():
    by_case={}
    windows={'original_0_to_5p8':(0,30),'postdecision_0p2_to_6':(1,31),
             'early_0_to_1p8':(0,10),'middle_2_to_3p8':(10,20),'late_4_to_5p8':(20,30)}
    for g,p,s in product(('tight','wide'),('toward','away'),('L','R')):
        by_case[g,p,s]={}
        for donor,receiver in product(ARMS,repeat=2):
            path=OUT/'runs'/f'{g}_{p}_{s}_{donor}_to_{receiver}'/'series.csv'
            with path.open() as f:
                rows=list(csv.DictReader(f))
            t=np.array([float(r['t_rel_s']) for r in rows])
            assert np.allclose(t,np.arange(31)/5,rtol=0,atol=1e-8)
            by_case[g,p,s][donor,receiver]=np.array([100*float(r['ey_truth_m']) for r in rows])
    results=[]
    for name,(i,j) in windows.items():
        for geometry in ('tight','wide','all'):
            cells=[]
            for (g,p,s),traces in by_case.items():
                if geometry not in (g,'all'):continue
                cells.append({a:float(np.sqrt(np.mean(x[i:j]**2))) for a,x in traces.items()})
            scores=np.array([mean(v[a] for v in cells) for a in product(ARMS,repeat=2)])
            a,b,c,d=scores
            state=.5*(c-a+d-b)
            feedback=.5*(b-a+d-c)
            assert abs((d-a)-(state+feedback))<1e-12
            results.append(dict(window=name,geometry=geometry,scenes=len(cells),
                                three_to_three_cm=a,three_to_thirteen_cm=b,thirteen_to_three_cm=c,thirteen_to_thirteen_cm=d,
                                state_effect_cm=state,receiver_effect_cm=feedback,interaction_cm=(d-c)-(b-a),
                                dense_both_minus_three_both_cm=d-a))
    with (OUT/'analysis/window_sensitivity.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,list(results[0]));writer.writeheader();writer.writerows(results)
    for v in results:
        if v['window']=='original_0_to_5p8' or v['geometry']=='all':
            print(v['window'],v['geometry'],*[round(v[k],5) for k in ('state_effect_cm','receiver_effect_cm','interaction_cm')])

if __name__=='__main__':
    main()
