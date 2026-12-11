"""Independent saved-array audit. No optimizer or prediction/model calls."""
from pathlib import Path
import csv
import hashlib
import json
import math
import sys
import time
import numpy as np

root = Path(__file__).resolve().parents[2]
out = root / 'results/mhe_full_history_diagnosis_20261022'
base = root / 'results/mhe_input_prior_repair_20261021'
sys.path.insert(0, str(root / 'tests/mhe_parameter_residual_ablation'))
from read_mat_v5 import loadmat

failures = []
max_error = 0.0

def scalar(v): return float(np.asarray(v).reshape(-1)[0])
def vector(v): return np.asarray(v).reshape(-1)
def check(value, message):
    if not bool(value): failures.append(message)
def compare(value, expected, message):
    global max_error
    if expected is None:
        check(not math.isfinite(float(value)), message)
        return
    delta = abs(float(value)-float(expected))
    max_error = max(max_error, delta)
    check(delta <= 2e-11*max(1, abs(float(value)), abs(float(expected))), message)
def digest(p):
    h = hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda: f.read(1024*1024), b''): h.update(block)
    return h.hexdigest()
def jsonwrite(name, value):
    (out/name).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n')

start = json.loads((out/'started.json').read_text())['start_unix']
report = json.loads((out/'execution_report.json').read_text())
rows = json.loads((out/'summary.json').read_text())
if isinstance(rows, dict): rows = [rows]
with (out/'calls.csv').open(newline='') as f: ledger = list(csv.reader(f))
count = report['optimization_calls']
check(0 < count <= 1077, 'Optimization limit')
check(0 <= report['prediction_calls'] <= 216, 'Prediction limit')
check(report['elapsed_seconds'] < 7200, 'Computation deadline')
check([int(x[0]) for x in ledger] == list(range(1,count+1)), 'Reservation continuity')
check(all(start <= float(x[1]) < start+7200 for x in ledger), 'Reservation timing')
check(len(list((out/'calls').glob('call_*.mat'))) == count, 'Unique call file count')
check(json.loads((out/'process_exit.json').read_text())['exit_code'] == 0, 'MATLAB process')
for key in ('new_vehicle_trajectories','training_updates','critic_updates','production_updates','automatic_retries'):
    check(report[key] == 0, key)
seen = []
prediction_count = 0
nonpositive = []
first_order_not_met = []
maximum_violation = 0.0
pair_details = []
for row in rows:
    n = row['sequence']; mode = row['mode']
    if row['reused']:
        p = base/f'synthetic_combined_{n:02d}.mat'
        if mode == 'rolling_relinearized':
            p = root/'results/mhe_arrival_relinearization_20261022'/f'synthetic_relinearized_{n:02d}.mat'
        obj = loadmat(p); s = obj['s']; r = obj['result'] if mode=='rolling_baseline' else obj['r']
        mask = np.arange(75,101); rho = np.asarray(r['rho']); truth = np.asarray(s['referenceRho'])
        e = rho[:,mask]-truth[:,mask]
        rmse = np.sqrt(np.mean(e**2,axis=1))
        compare(np.sqrt(np.mean(e**2)),row['rho_rmse'],f'{mode}/{n}/rho')
        for k in range(4):compare(rmse[k],row['parameter_rmse'][k],f'{mode}/{n}/rho{k}')
        scale=vector(s['cfg']['measurementStd']).reshape(1,1,4)
        pred=np.sqrt(np.mean((r['common_prediction_errors']/scale)**2,axis=(0,2)))
        compare(pred[0],row['nominal_prediction_rmse'],f'{mode}/{n}/nominal')
        compare(pred[1],row['prediction_rmse'],f'{mode}/{n}/forecast')
        continue
    obj=loadmat(out/f'group_{mode}_{n:02d}.mat');r=obj['r'];s=obj['s'];cfg=s['cfg']
    idx=vector(r['completed_indices']).astype(int)-1
    requested=vector(r['requested_indices']).astype(int)-1
    t=vector(s['t']);mask=idx[t[idx]>=15]
    e=r['rho'][:,mask]-s['referenceRho'][:,mask]
    rmse=np.sqrt(np.mean(e**2,axis=1))
    compare(np.sqrt(np.mean(e**2)),row['rho_rmse'],f'{mode}/{n}/rho')
    for k in range(4):compare(rmse[k],row['parameter_rmse'][k],f'{mode}/{n}/rho{k}')
    complete=bool(np.array_equal(idx,requested));negative=bool(not np.any(s['U'][0,:]));warm=mode=='rolling_warm'
    stable=bool(warm or (complete and np.all(r['start_difference'][:,mask]<=.002)))
    numerical=bool(complete and np.all(vector(r['exitflag'])[idx]>0) and np.all(vector(r['violation'])[idx]<=1e-6))
    parameter=bool(not negative and complete and len(mask)==26 and np.all(rmse<=.02))
    pe=np.asarray(r['prediction_errors']);prediction=False
    if pe.size:
        check(pe.shape==(4,18),f'{mode}/{n}/forecast shape')
        prediction_count+=18
        scale=vector(cfg['measurementStd']).reshape(4,1)
        pred=float(np.sqrt(np.mean((pe/scale)**2)))
        nominal=loadmat(base/f'synthetic_combined_{n:02d}.mat')['result']['common_prediction_errors'][:,0,:].T
        nom=float(np.sqrt(np.mean((nominal/scale)**2)))
        compare(pred,row['prediction_rmse'],f'{mode}/{n}/forecast')
        compare(nom,row['nominal_prediction_rmse'],f'{mode}/{n}/nominal')
        prediction=bool(not negative and not warm and complete and pred<nom)
    truth_better=int(np.sum(vector(r['truth_better'])[idx]))
    eligible=parameter and prediction and numerical and stable and (mode!='basic' or truth_better==0)
    if warm and complete:eligible=parameter and numerical
    for key,value in {'complete':complete,'negative_control':negative,'stable_last5s':stable,'numerical_pass':numerical,
                      'parameter_pass':parameter,'prediction_pass':prediction,'performance_pass':parameter and prediction,
                      'attribution_eligible':eligible,'truth_better_times':truth_better}.items():
        check(value==row[key],f'{mode}/{n}/{key}')
    selected=np.asarray(r['selected'],dtype=object).reshape(-1)
    for j in idx:
        candidates=[]
        for k in range(1 if warm else 2):
            cid=int(r['call_ids'][k,j]);seen.append(cid)
            call=loadmat(out/'calls'/f'call_{cid:04d}.mat');sol=call['sol'];z=vector(sol['z']);seed=vector(call['seed'])
            check(int(scalar(call['n']))==n and int(scalar(call['j']))==j+1 and int(scalar(call['k']))==k+1,f'{cid}/call key')
            check(ledger[cid-1][2]==f'{mode}/{n:02d}/t={t[j]:.1f}/start={k+1}',f'{cid}/ledger')
            violation=scalar(sol['violation']);maximum_violation=max(maximum_violation,violation)
            check(bool(scalar(sol['usable'])) and violation<=1e-6,f'{cid}/usable')
            check(np.all(np.isfinite(z)),f'{cid}/finite')
            if not warm:
                check(np.array_equal(seed[:4],s['Y'][:,0]),f'{cid}/state seed')
                check(np.array_equal(seed[4:8],-.2*k*np.ones(4)),f'{cid}/rho seed')
                check(np.all(seed[8:]==0),f'{cid}/process seed')
                check(np.all(vector(call['pr']['mean'])==0),f'{cid}/original prior')
            if mode in ('basic','prior_only'):check(np.max(np.abs(z[8:]))<=1e-6,f'{cid}/fixed w')
            if mode in ('basic','process_only'):compare(scalar(sol['costParts'][0]),0,f'{cid}/removed prior')
            if scalar(sol['exitflag'])<=0:
                nonpositive.append({'call':cid,'mode':mode,'speed':row['speed_mps'],'time':float(t[j]),'start':k+1,
                                    'exitflag':scalar(sol['exitflag']),'iterations':scalar(sol['iterations']),
                                    'function_count':scalar(sol['functionCount']),'cost':scalar(sol['cost']),
                                    'optimality':scalar(sol['optimality'])})
            if not bool(scalar(sol['firstOrderToleranceMet'])):first_order_not_met.append(cid)
            candidates.append(sol)
        good=[i for i,c in enumerate(candidates) if bool(scalar(c['converged']))]
        pool=good if good else list(range(len(candidates)))
        choice=min(pool,key=lambda i:scalar(candidates[i]['cost']))
        chosen=candidates[choice]
        check(int(vector(r['selected_start'])[j])==choice+1,f'{mode}/{n}/{j}/truth-free selection')
        check(np.array_equal(chosen['z'],selected[j]['z']),f'{mode}/{n}/{j}/saved selected')
        check(np.array_equal(vector(chosen['rho']),r['rho'][:,j]),f'{mode}/{n}/{j}/rho consistency')
        truthcost=float(np.sum(r['truth_cost_parts'][:,j]));actual=scalar(chosen['cost'])
        better=actual>truthcost+scalar(cfg['optimalityTolerance'])*max(1,abs(truthcost))
        check(better==bool(vector(r['truth_better'])[j]),f'{mode}/{n}/{j}/feasible candidate comparison')
        check(vector(r['truth_violation'])[j]<=1e-6,f'{mode}/{n}/{j}/truth feasible')
        if not warm:
            delta=np.abs(vector(candidates[0]['rho'])-vector(candidates[1]['rho']))
            check(np.max(np.abs(delta-r['start_difference'][:,j]))<=1e-14,f'{mode}/{n}/{j}/two-start difference')
            pair_details.append({'mode':mode,'sequence':n,'time':float(t[j]),'rho_difference':delta.tolist(),
                                 'costs':[scalar(c['cost']) for c in candidates],
                                 'exits':[scalar(c['exitflag']) for c in candidates],
                                 'truth_cost':truthcost,'selected_truth_gap':actual-truthcost})
check(sorted(seen)==list(range(1,count+1)), 'All calls belong to exactly one reported group')
check(prediction_count==report['prediction_calls'],'Prediction accounting')
checks={}
for name in ('protected_before.json','old_evidence_before.json','frozen_source.json'):
    entries=json.loads((out/name).read_text())
    changed=[x['path'] for x in entries if digest(root.parent/x['path'])!=x['sha256']]
    check(not changed,name);checks[name]={'files':len(entries),'changed':changed}
elapsed=time.time()-start
check(elapsed<7200,'Audit deadline')
audit={'passed':not failures,'failures':failures,'optimization_calls':count,'prediction_calls':prediction_count,
       'summary_rows':len(rows),'maximum_metric_error':max_error,'maximum_violation':maximum_violation,
       'nonpositive_calls':nonpositive,'first_order_tolerance_not_met_calls':first_order_not_met,
       'manifest_checks':checks,'elapsed_seconds':elapsed,'completed_unix':time.time(),
       'new_vehicle_trajectories':0,'training_updates':0,'critic_updates':0}
jsonwrite('audit.json',audit);jsonwrite('two_start_diagnostics.json',pair_details)
print(json.dumps(audit,ensure_ascii=False,indent=2,allow_nan=False))
sys.exit(0 if not failures else 1)
