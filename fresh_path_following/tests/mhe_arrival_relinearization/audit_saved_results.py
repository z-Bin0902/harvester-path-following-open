"""Independent saved-array audit. No MATLAB, optimization, or model calls."""
from pathlib import Path
import csv
import hashlib
import json
import math
import sys
import time
import numpy as np

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / 'tests/mhe_parameter_residual_ablation'))
from read_mat_v5 import loadmat
out = root / 'results/mhe_arrival_relinearization_20261022'
base = root / 'results/mhe_input_prior_repair_20261021'
assert (out / 'execution_report.json').exists(), 'No completed run to audit.'
failures = []
max_metric_error = 0.0
max_affine_mean_error = 0.0
max_affine_covariance_error = 0.0

def check(value, message):
    if not bool(value): failures.append(message)

def scalar(value):
    return float(np.asarray(value).reshape(-1)[0])

def vector(value):
    return np.asarray(value).reshape(-1)

def table(path):
    with path.open(newline='') as f: return list(csv.DictReader(f))

def compare(actual, expected, label):
    global max_metric_error
    a, b = float(actual), float(expected)
    if math.isnan(a) and math.isnan(b): return
    delta = abs(a-b)
    max_metric_error = max(max_metric_error, delta)
    check(delta <= 2e-12*max(1, abs(a), abs(b)), label)

def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for data in iter(lambda: f.read(1024*1024), b''): h.update(data)
    return h.hexdigest()

checks = {}
for name in ('protected_before.json', 'old_evidence_before.json', 'frozen_source.json'):
    items = json.loads((out / name).read_text())
    changed = [a['path'] for a in items if digest(root.parent / a['path']) != a['sha256']]
    check(not changed, name)
    checks[name] = {'files': len(items), 'changed': changed}

rows_list = table(out / 'summary.csv'); details_list = table(out / 'components.csv')
rows = {(r['mode'], int(r['sequence'])): r for r in rows_list}
details = {(r['mode'], int(r['sequence']), int(r['component'])): r for r in details_list}
check(len(rows_list) == len(rows) == 24, '24 unique summary rows')
check(len(details_list) == len(details) == 96, '96 unique component rows')
with (out / 'calls.csv').open(newline='') as f: ledger = list(csv.reader(f))
check([int(r[0]) for r in ledger] == list(range(1,1201)), '1200 continuous reservations')
callfiles = sorted((out / 'calls').glob('call_*.mat'))
check(len(callfiles) == 1200, '1200 saved independent call records')
report = json.loads((out / 'execution_report.json').read_text())
start = json.loads((out / 'started.json').read_text())['start_unix']
check(report['optimization_calls'] == 1200 and report['completed_new_cases'] == 12, 'execution counts')
check(report['elapsed_seconds'] < 3600, 'execution deadline')
check(all(start <= float(r[1]) < start+3600 for r in ledger), 'reservation deadline')
check(json.loads((out / 'process_exit.json').read_text())['exit_code'] == 0, 'process exited successfully')
for key in ('new_vehicle_trajectories', 'training_updates', 'critic_updates'):
    check(report[key] == 0, key)

gates = {'baseline': [], 'relinearized': []}; diagnostics = []
max_violation = 0.0; max_early_rho_delta = 0.0; nonpositive = []
baseline_rho = {}; retained = 0
for mode in ('baseline', 'relinearized'):
    for n in range(1,13):
        path = base/f'synthetic_combined_{n:02d}.mat' if mode == 'baseline' else out/f'synthetic_relinearized_{n:02d}.mat'
        obj = loadmat(path); s = obj['s']; r = obj['result'] if mode == 'baseline' else obj['r']
        cfg = s['cfg']; t = vector(s['t']); idx = vector(s['indices']).astype(int)-1
        mask = idx[t[idx] >= 15]; check(len(mask) == 26, f'{mode}/{n} final 26 samples')
        rho = np.asarray(r['rho']); truth = np.asarray(s['referenceRho']); Y = np.asarray(s['Y'])
        err = rho[:, mask]-truth[:, mask]; prmse = np.sqrt(np.mean(err**2, axis=1))
        predictions = np.asarray(r['common_prediction_errors']); scale = vector(cfg['measurementStd']).reshape(1,1,4)
        scaled = np.sqrt(np.mean((predictions/scale)**2, axis=(0,2))); channels = np.sqrt(np.mean(predictions**2, axis=0))
        drift = bool(np.any(np.abs(truth[:,-1]-truth[:,0]) > 1e-12)); nonzero = bool(np.any(np.abs(s['U'][0,:]) > 0))
        gate = bool(not drift and nonzero and np.all(prmse <= .02) and scaled[1] < scaled[0])
        row = rows[mode,n]
        for key, value in {'drifting': drift, 'nonzero_input': nonzero, 'constant_gate_pass': gate,
                           'parameters_passed': sum(prmse <= .02), 'new_calls': 0 if mode == 'baseline' else 100}.items():
            check(int(row[key]) == int(value), f'{mode}/{n}/{key}')
        values = {'rho_rmse': np.sqrt(np.mean(err**2)), 'rho_max': np.max(np.abs(err)),
                  'state_rmse': np.sqrt(np.mean((r['state'][:,mask]-Y[:,mask])**2)),
                  'nominal_prediction_rmse': scaled[0], 'mhe_prediction_rmse': scaled[1],
                  'usable_fraction': np.mean(vector(r['usable'])[idx]),
                  'nonpositive_exit_count': np.sum(vector(r['exitflag'])[idx] <= 0),
                  'mean_arrival_cost': np.mean(r['cost_parts'][0,mask]),
                  'mean_measurement_cost': np.mean(r['cost_parts'][1,mask]),
                  'mean_process_cost': np.mean(r['cost_parts'][2,mask]),
                  'max_solve_ms': np.max(vector(r['solve_ms'])[idx])}
        if mode == 'relinearized':
            values.update({'data_min_singular_median': np.median(r['data_singular'][3,mask]),
                           'truth_arrival_cost_mean': np.mean(r['truth_cost_parts'][0,mask]),
                           'optimality_max': np.max(vector(r['optimality'])[idx]),
                           'truth_candidate_better_fraction': np.mean(np.sum(r['truth_cost_parts'][:,mask],axis=0) < vector(r['cost'])[mask]-1e-12)})
        for key,value in values.items(): compare(value, row[key], f'{mode}/{n}/{key}')
        for k in range(4):
            comp = details[mode,n,k+1]
            for key,value in {'rho_rmse': prmse[k], 'rho_bias': np.mean(err[k]), 'rho_final': rho[k,-1],
                              'truth_final': truth[k,-1], 'nominal_prediction_rmse': channels[0,k],
                              'mhe_prediction_rmse': channels[1,k]}.items():
                compare(value, comp[key], f'{mode}/{n}/{k}/{key}')
        if not drift and nonzero:
            gates[mode].append({'sequence': n, 'speed_mps': scalar(s['speed']), 'passed': gate,
                                'parameter_rmse': prmse.tolist(), 'nominal_prediction': float(scaled[0]),
                                'prediction': float(scaled[1])})
        if mode == 'baseline':
            baseline_rho[n] = rho
            continue
        early = np.max(np.abs(rho[:,1:11]-baseline_rho[n][:,1:11]))
        max_early_rho_delta = max(max_early_rho_delta, float(early))
        check(early <= 2e-5, f'{n} unchanged first ten windows')
        wins = np.asarray(obj['windows'], dtype=object).reshape(-1)
        check(len(wins) == 101, f'{n} windows count')
        conditional_stds = []; conditional_truth_offsets = []; truth_worse = 0; projected = 0
        for j in idx:
            win = wins[j]; sol = win['sol']; pr = win['prior']; a = int(scalar(win['a']))-1
            retained += 1; cid = (n-1)*100+j
            check(int(scalar(win['j'])) == j+1 and a == max(0,j-10), f'{n}/{j} time alignment')
            check(np.array_equal(vector(sol['rho']), rho[:,j]), f'{n}/{j} saved rho')
            check(np.array_equal(vector(sol['x']), np.asarray(r['state'])[:,j]), f'{n}/{j} saved state')
            violation = scalar(sol['violation']); max_violation = max(max_violation, violation)
            check(bool(scalar(sol['usable'])) and violation <= scalar(cfg['runtime']['constraintTolerance']), f'{n}/{j} usable')
            check(int(scalar(pr['measurementsAbsorbed'])) == a, f'{n}/{j} absorbed measurements')
            np.linalg.cholesky(pr['covariance'])
            if scalar(sol['exitflag']) <= 0:
                nonpositive.append({'sequence': n, 'time': float(t[j]), 'exitflag': scalar(sol['exitflag']),
                                    'iterations': scalar(sol['iterations']), 'function_count': scalar(sol['functionCount'])})
            call = loadmat(out/'calls'/f'call_{cid:04d}.mat')
            check(int(scalar(call['callId'])) == cid and int(scalar(call['n'])) == n and int(scalar(call['j'])) == j+1, f'{cid} call key')
            check(np.array_equal(call['sol']['z'], sol['z']), f'{cid} unique call contents')
            check(ledger[cid-1][2] == f'relinearized/{n:02d}/t={t[j]:.1f}', f'{cid} ledger key')
            if a > 0:
                prev = wins[j-1]; d = win['arrival']; anchor = d['anchor']
                check(np.array_equal(vector(anchor['x']), prev['sol']['X'][:,0]), f'{n}/{j} anchor state')
                check(np.array_equal(anchor['rho'], prev['sol']['rho']), f'{n}/{j} anchor parameter')
                check(np.array_equal(vector(anchor['w']), prev['sol']['w'][:,0]), f'{n}/{j} anchor process')
                check(scalar(d['measurement_factors_absorbed']) == 1 and scalar(d['retained_measurements_absorbed']) == 0, f'{n}/{j} factor counts')
                mu = vector(d['posterior_mean']); pp = np.asarray(d['posterior_covariance'])
                zbar = np.concatenate([vector(anchor['x']), vector(anchor['rho']), vector(anchor['w'])])
                J = np.asarray(d['J']); F = np.asarray(d['F']); G = np.asarray(d['G'])
                mn = np.r_[vector(d['fbar'])+J@np.r_[mu-zbar[:8], -zbar[8:]], mu[4:8]]
                pn = F@pp@F.T+G@np.diag(vector(cfg['processStd'])**2)@G.T
                dm = np.max(np.abs(mn-vector(pr['mean']))); dp = np.max(np.abs(pn-pr['covariance']))
                max_affine_mean_error = max(max_affine_mean_error, float(dm)); max_affine_covariance_error = max(max_affine_covariance_error, float(dp))
                check(dm <= 1e-10 and dp <= 1e-10, f'{n}/{j} affine update')
                projected += int(scalar(d['box_projection_active']))
            if j in mask:
                P = np.asarray(pr['covariance']); m = vector(pr['mean'])
                conditional = m[4:8]+P[4:8,:4]@np.linalg.solve(P[:4,:4],Y[:,a]-m[:4])
                schur = P[4:8,4:8]-P[4:8,:4]@np.linalg.solve(P[:4,:4],P[:4,4:8])
                conditional_stds.append(np.sqrt(np.diag(schur)).tolist())
                conditional_truth_offsets.append((conditional-truth[:,j]).tolist())
                truth_worse += int(np.sum(r['truth_cost_parts'][:,j]) > vector(r['cost'])[j]+1e-12)
        diagnostics.append({'sequence': n, 'speed_mps': scalar(s['speed']), 'drifting': drift, 'nonzero_input': nonzero,
                            'projected_updates': projected, 'prior_parameter_rmse_last5s': np.sqrt(np.mean(np.asarray(r['prior_parameter_error'])[:,mask]**2,axis=1)).tolist(),
                            'conditional_prior_parameter_std_median_last5s': np.median(conditional_stds,axis=0).tolist(),
                            'conditional_prior_parameter_bias_rmse_last5s': np.sqrt(np.mean(np.asarray(conditional_truth_offsets)**2,axis=0)).tolist(),
                            'truth_candidate_worse_windows_last5s': truth_worse,
                            'process_rms_last5s': np.sqrt(np.mean(np.asarray(r['w'])[:,mask]**2,axis=1)).tolist(),
                            'zero_input_max_abs_rho': None if nonzero else float(np.max(np.abs(rho[:,idx]))),
                            'data_min_singular_median': float(np.median(r['data_singular'][3,mask])),
                            'process_regularized_min_singular_median': float(np.median(r['process_regularized_singular'][3,mask]))})

oldrows = {(r['mode'],int(r['sequence'])):r for r in table(root/'results/mhe_parameter_residual_ablation_20261022/authorized_completion/summary.csv')}
for n in range(1,13):
    for key in ('rho_rmse','rho_max','state_rmse','nominal_prediction_rmse','mhe_prediction_rmse'):
        compare(rows['baseline',n][key],oldrows['baseline',n][key],f'{n} reused CSV {key}')
pass_count = sum(g['passed'] for g in gates['relinearized'])
check(pass_count == report['constant_pass_count'] and report['performance_passed'] == (pass_count == 3), 'independent performance verdict')
check(retained == 1200 and report['vehicle_extension_stopped'] is True, 'completed windows and stop gate')
audit = {'passed': not failures, 'failures': failures, 'audit_kind': 'Saved-array statistics, affine algebra and file hashes; no model or optimizer calls',
         'summary_rows': len(rows_list), 'component_rows': len(details_list), 'new_windows': retained,
         'optimization_reservations': len(ledger), 'unique_call_files': len(callfiles),
         'maximum_metric_error': max_metric_error, 'maximum_affine_mean_error': max_affine_mean_error,
         'maximum_affine_covariance_error': max_affine_covariance_error, 'maximum_constraint_violation': max_violation,
         'maximum_initial_ten_window_rho_change': max_early_rho_delta, 'nonpositive_exits': nonpositive,
         'gate_results': gates, 'manifest_checks': checks, 'elapsed_execution_seconds': report['elapsed_seconds'],
         'audit_elapsed_from_numerical_start_seconds': time.time()-start, 'completed_unix': time.time()}
(out/'audit.json').write_text(json.dumps(audit,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
(out/'prior_diagnostics.json').write_text(json.dumps(diagnostics,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
print(json.dumps(audit,ensure_ascii=False,indent=2,allow_nan=False))
sys.exit(0 if not failures else 1)
