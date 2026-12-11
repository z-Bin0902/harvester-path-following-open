"""Read-only numeric/evidence audit; never calls MATLAB or a model function."""
from pathlib import Path
import csv
import hashlib
import json
import math
import sys
import time
from collections import Counter

import numpy as np
from read_mat_v5 import loadmat

root = Path(__file__).resolve().parents[2]
out = root / 'results/mhe_parameter_residual_ablation_20261022'
done = out / 'authorized_completion'
base = root / 'results/mhe_input_prior_repair_20261021'
failures = []
maximum_metric_difference = 0.0

def check(condition, message):
    if not bool(condition):
        failures.append(message)

def table(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))

def scalar(x):
    return float(np.asarray(x).reshape(-1)[0])

def compare(actual, recorded, name):
    global maximum_metric_difference
    actual, recorded = float(actual), float(recorded)
    if math.isnan(actual) and math.isnan(recorded):
        return
    delta = abs(actual-recorded)
    maximum_metric_difference = max(maximum_metric_difference, delta)
    check(delta <= 2e-12*max(1.0,abs(actual),abs(recorded)), name)

def manifest(path):
    items = json.loads(path.read_text())
    changed = []
    for item in items:
        p = root.parent/item['path']
        if not p.is_file() or hashlib.sha256(p.read_bytes()).hexdigest() != item['sha256']:
            changed.append(item['path'])
    check(not changed, 'manifest mismatch: '+str(path))
    return {'files':len(items), 'changed':changed}

summary=table(done/'summary.csv'); components=table(done/'components.csv')
check(len(summary)==48,'summary row count'); check(len(components)==192,'component row count')
rows={(r['mode'],int(r['sequence'])):r for r in summary}
detail={(r['mode'],int(r['sequence']),int(r['component'])):r for r in components}
modes=('baseline','no_process','no_parameter_prior','neither')
check(set(rows)=={(m,n) for m in modes for n in range(1,13)},'summary unique keys')
check(set(detail)=={(m,n,k) for m in modes for n in range(1,13) for k in range(1,5)},'component unique keys')
check(sum(int(r['new_calls']) for r in summary)==3600,'completed experiment calls are 3600')

checks={}
for label,path in [('protected',out/'protected_before.json'),('baseline',out/'baseline_before.json'),
                   ('original_sources',out/'frozen_source.json'),('completion_sources',done/'frozen_source.json')]:
    checks[label]=manifest(path)

raw=[]
for p in (out/'calls.csv',done/'calls.csv'):
    with p.open(newline='') as f:
        raw.extend(list(csv.reader(f)))
check(len(raw)==3629,'cumulative call count')
check([int(r[0]) for r in raw]==list(range(1,3630)),'cumulative call sequence')
tags={int(r[0]):r[2] for r in raw}
counts=Counter('/'.join(r[2].split('/')[:2]) for r in raw)
for m in modes[1:]:
    for n in range(1,13):
        check(counts[f'{m}/{n:02d}']==(129 if (m,n)==('no_process',5) else 100),f'calls {m}/{n}')
original_start=json.loads((out/'started.json').read_text())['start_unix']
resumed_start=json.loads((done/'started.json').read_text())['start_unix']
check(original_start==resumed_start,'start time retained')
check(all(original_start<=float(r[1])<original_start+5400 for r in raw),'all call reservations within original window')
report=json.loads((done/'execution_report.json').read_text())
check(report['optimization_calls']==3629 and report['completed_new_cases']==36,'execution counts')
check(report['elapsed_seconds']<=5400,'completed inside original window')
check(json.loads((done/'process_exit.json').read_text())['exit_code']==0,'successful completion process')
for k in ('new_vehicle_trajectories','training_updates','critic_updates'):
    check(report[k]==0,'execution restriction '+k)

gates={m:[] for m in modes}
fixed_w_max=0.0; new_window_count=0; unusable=0; max_violation=0.0
all_estimates={}
for mode in modes:
    for n in range(1,13):
        if mode=='baseline':
            path=base/f'synthetic_combined_{n:02d}.mat'
        else:
            folder=out if mode=='no_process' and n<=4 else done
            path=folder/f'synthetic_{mode}_{n:02d}.mat'
        obj=loadmat(path); s=obj['s']; r=obj['result'] if mode=='baseline' else obj['r']
        idx=np.asarray(s['indices'],dtype=int).reshape(-1)-1
        t=np.asarray(s['t']).reshape(-1); mask=idx[t[idx]>=15]
        rho=np.asarray(r['rho']); ref=np.asarray(s['referenceRho']); Y=np.asarray(s['Y'])
        state=np.asarray(r['state']); er=rho[:,mask]-ref[:,mask]
        prmse=np.sqrt(np.mean(er**2,axis=1)); pred=np.asarray(r['common_prediction_errors'])
        measurement_std=np.asarray(s['cfg']['measurementStd']).reshape(1,1,4)
        scaled=np.sqrt(np.mean((pred/measurement_std)**2,axis=(0,2)))
        channels=np.sqrt(np.mean(pred**2,axis=0))
        drifting=bool(np.any(np.abs(ref[:,-1]-ref[:,0])>1e-12))
        nonzero=bool(np.any(np.abs(np.asarray(s['U'])[0,:])>0))
        gate=bool(np.all(prmse<=.02) and scaled[1]<scaled[0] and not drifting and nonzero)
        row=rows[mode,n]
        exact={'drifting':drifting,'nonzero_input':nonzero,'new_calls':0 if mode=='baseline' else 100,
               'parameters_passed':int(np.sum(prmse<=.02)),'constant_gate_pass':gate}
        for key,value in exact.items():
            check(int(row[key])==int(value),f'{mode}/{n} exact {key}')
        values={'rho_rmse':np.sqrt(np.mean(er**2)), 'rho_max':np.max(np.abs(er)),
                'state_rmse':np.sqrt(np.mean((state[:,mask]-Y[:,mask])**2)),
                'nominal_prediction_rmse':scaled[0], 'mhe_prediction_rmse':scaled[1],
                'usable_fraction':np.mean(np.asarray(r['usable']).reshape(-1)[idx]),
                'nonpositive_exit_count':np.sum(np.asarray(r['exitflag']).reshape(-1)[idx]<=0),
                'mean_arrival_cost':np.mean(r['cost_parts'][0,mask]),
                'mean_measurement_cost':np.mean(r['cost_parts'][1,mask]),
                'mean_process_cost':np.mean(r['cost_parts'][2,mask]),
                'max_solve_ms':np.max(np.asarray(r['solve_ms']).reshape(-1)[idx])}
        for key,value in values.items(): compare(value,row[key],f'{mode}/{n} {key}')
        if mode!='baseline':
            more={'data_min_singular_median':np.median(r['data_singular'][3,mask]),
                  'truth_arrival_cost_mean':np.mean(r['truth_cost_parts'][0,mask]),
                  'optimality_max':np.max(np.asarray(r['optimality']).reshape(-1)[idx]),
                  'truth_candidate_better_fraction':np.mean(np.sum(r['truth_cost_parts'][:,mask],axis=0)<np.asarray(r['cost']).reshape(-1)[mask]-1e-12)}
            for key,value in more.items(): compare(value,row[key],f'{mode}/{n} {key}')
        for k in range(4):
            comp=detail[mode,n,k+1]
            val={'rho_rmse':prmse[k], 'rho_bias':np.mean(er[k]),'rho_final':rho[k,-1],
                 'truth_final':ref[k,-1], 'nominal_prediction_rmse':channels[0,k],
                 'mhe_prediction_rmse':channels[1,k]}
            for key,value in val.items(): compare(value,comp[key],f'{mode}/{n}/{k+1} {key}')
        if not drifting and nonzero:
            gates[mode].append({'sequence':n,'speed_mps':scalar(s['speed']),'pass':gate,
                                'parameter_rmse':prmse.tolist(),'nominal_prediction':float(scaled[0]),'prediction':float(scaled[1])})
        all_estimates[mode,n]=rho
        if mode!='baseline':
            windows=np.asarray(obj['windows'],dtype=object).reshape(-1)
            check(len(windows)==101,f'{mode}/{n} window count')
            for j in idx:
                win=windows[j]; sol=win['sol']; new_window_count+=1
                check(int(scalar(win['j']))==j+1,f'{mode}/{n}/{j} window index')
                check(np.array_equal(np.asarray(sol['rho']).reshape(-1),rho[:,j]),f'{mode}/{n}/{j} committed rho')
                check(np.array_equal(np.asarray(sol['x']).reshape(-1),state[:,j]),f'{mode}/{n}/{j} committed state')
                violation=scalar(sol['violation']); max_violation=max(max_violation,violation)
                usable=bool(scalar(sol['usable'])); unusable+=not usable
                check(usable and violation<=scalar(s['cfg']['runtime']['constraintTolerance']),f'{mode}/{n}/{j} feasibility')
                if mode in ('no_process','neither'):
                    fixed_w_max=max(fixed_w_max,float(np.max(np.abs(sol['w']))))
                    check(np.max(np.abs(sol['w']))<=scalar(s['cfg']['runtime']['constraintTolerance']),f'{mode}/{n}/{j} fixed w')

call_files=list((done/'calls').glob('call_*.mat'))
call_ids=sorted(int(p.stem.split('_')[1]) for p in call_files)
check(call_ids==list(range(430,3630)),'all unique completion call files')
for p in call_files:
    cid=int(p.stem.split('_')[1]); mode,nstr,tstr=tags[cid].split('/'); n=int(nstr)
    q=loadmat(p); j=int(scalar(q['j']))-1
    check(int(scalar(q['n']))==n and abs(j*.2-float(tstr[2:]))<1e-10,f'call file key {cid}')
    check(np.array_equal(np.asarray(q['sol']['rho']).reshape(-1),all_estimates[mode,n][:,j]),f'call file rho {cid}')

check(new_window_count==3600 and unusable==0,'3600 usable retained windows')
gate_count=sum(x['pass'] for x in gates['neither'])
check(gate_count==report['neither_constant_pass_count'],'independent final stop gate count')
check(report['performance_passed']==(gate_count==3) and report['vehicle_extension_stopped'],'stop gate applied')
old_summary=table(base/'comparison_summary.csv')
old_rows={int(r['sequence']):r for r in old_summary if r['variant']=='combined' and r['kind']=='synthetic'}
for n in range(1,13):
    for new,old in [('rho_rmse','rho_reference_rmse'),('rho_max','rho_reference_max'),
                    ('state_rmse','state_rmse'),('nominal_prediction_rmse','common_nominal_scaled_rmse'),
                    ('mhe_prediction_rmse','common_mhe_scaled_rmse')]:
        compare(rows['baseline',n][new],old_rows[n][old],f'baseline frozen CSV {n} {new}')

audit={'passed':not failures,'audit_kind':'Read-only saved-array statistics and SHA256 audit; no model/MATLAB/optimization calls',
       'failures':failures,'summary_rows':len(summary),'component_rows':len(components),
       'new_complete_windows':new_window_count,'cumulative_optimization_calls':len(raw),
       'incomplete_attempt_calls':29,'completion_unique_call_files':len(call_files),
       'baseline_cases_reused':12,'maximum_metric_absolute_difference':maximum_metric_difference,
       'maximum_fixed_w_absolute_value':fixed_w_max,'maximum_constraint_violation':max_violation,
       'unusable_completed_windows':unusable,'original_start_unix':original_start,
       'elapsed_execution_seconds':report['elapsed_seconds'],'gate_results':gates,'manifest_checks':checks,
       'new_vehicle_trajectories_reported':report['new_vehicle_trajectories'],
       'training_updates_reported':report['training_updates'],'critic_updates_reported':report['critic_updates'],
       'execution_trace_only_declared_synthetic_modes':set(modes[1:])=={r[2].split('/')[0] for r in raw},
       'completed_utc_unix':time.time()}
(out/'audit.json').write_text(json.dumps(audit,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
print(json.dumps(audit,ensure_ascii=False,indent=2,allow_nan=False))
sys.exit(0 if not failures else 1)
