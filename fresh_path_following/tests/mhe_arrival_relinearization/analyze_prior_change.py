"""Attribute saved prior/cost changes without additional model or MHE calls."""
from pathlib import Path
import json
import sys
import time
import numpy as np

root = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'tests/mhe_parameter_residual_ablation'))
from read_mat_v5 import loadmat
out = root/'results/mhe_arrival_relinearization_20261022'
old = root/'results/mhe_parameter_residual_ablation_20261022'
priors = np.asarray(loadmat(old/'common_priors.mat')['priors'],dtype=object).reshape(-1)
results = []
max_decomposition_error = 0.0
for n in range(1,13):
    q = loadmat(out/f'synthetic_relinearized_{n:02d}.mat'); s=q['s'];r=q['r']
    windows=np.asarray(q['windows'],dtype=object).reshape(-1)
    oldp=np.asarray(priors[n-1],dtype=object).reshape(-1)
    t=np.asarray(s['t']).reshape(-1);mask=np.flatnonzero(t>=15)
    shifts=[];covchanges=[];statecost=[];parametercost=[];truthcost=[];actualcost=[]
    for j in mask:
        win=windows[j];p=win['prior'];b=oldp[j]
        m=np.asarray(p['mean']).reshape(-1);bm=np.asarray(b['mean']).reshape(-1)
        P=np.asarray(p['covariance']);BP=np.asarray(b['covariance'])
        a=int(np.asarray(win['a']).item())-1
        x=np.asarray(s['Y'])[:,a];rho=np.asarray(s['referenceRho'])[:,j]
        dx=x-m[:4];S=P[4:8,4:8]-P[4:8,:4]@np.linalg.solve(P[:4,:4],P[:4,4:8])
        cm=m[4:8]+P[4:8,:4]@np.linalg.solve(P[:4,:4],dx)
        dr=rho-cm
        sc=float(dx@np.linalg.solve(P[:4,:4],dx));pc=float(dr@np.linalg.solve(S,dr))
        arrival=float(r['truth_cost_parts'][0,j]);max_decomposition_error=max(max_decomposition_error,abs(sc+pc-arrival))
        assert abs(sc+pc-arrival)<=1e-10
        shifts.append(m[4:8]-bm[4:8]);covchanges.append(float(np.linalg.norm(P-BP)/np.linalg.norm(BP)))
        statecost.append(sc);parametercost.append(pc);truthcost.append(float(np.sum(r['truth_cost_parts'][:,j])))
        actualcost.append(float(np.asarray(r['cost']).reshape(-1)[j]))
    shifts=np.asarray(shifts)
    results.append({'sequence':n,'speed_mps':float(np.asarray(s['speed']).item()),
        'prior_rho_change_rmse_last5s':float(np.sqrt(np.mean(shifts**2))),
        'prior_rho_change_max_last5s':float(np.max(np.abs(shifts))),
        'prior_covariance_relative_frobenius_change_mean_last5s':float(np.mean(covchanges)),
        'truth_state_marginal_cost_mean_last5s':float(np.mean(statecost)),
        'truth_parameter_conditional_cost_mean_last5s':float(np.mean(parametercost)),
        'truth_parameter_fraction_of_arrival_mean_cost':float(np.sum(parametercost)/max(np.sum(statecost)+np.sum(parametercost),1e-300)),
        'truth_total_cost_mean_last5s':float(np.mean(truthcost)),
        'actual_total_cost_mean_last5s':float(np.mean(actualcost)),
        'truth_to_actual_mean_cost_ratio':None if max(actualcost)==0 else float(np.mean(truthcost)/np.mean(actualcost)),
        'truth_candidate_worse_windows_last5s':int(np.sum(np.array(truthcost)>np.array(actualcost)+1e-12)),
        'truth_measurement_max_abs_last5s':float(np.max(np.asarray(r['truth_measurement_error']).reshape(-1)[mask])),
        'truth_measurement_cost_mean_last5s':float(np.mean(r['truth_cost_parts'][1,mask]))})
result={'analysis_kind':'Saved Gaussian marginal/conditional decomposition and baseline comparison only',
    'new_optimization_calls':0,'new_model_rollouts':0,'maximum_decomposition_error':max_decomposition_error,
    'cases':results,'completed_unix':time.time()}
(out/'prior_change_attribution.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
print(json.dumps({**result,'cases':[x for x in results if x['sequence'] in (1,5,9)]},ensure_ascii=False,indent=2))
