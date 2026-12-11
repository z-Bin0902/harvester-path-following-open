"""Independent saved-array audit; no MATLAB, model fitting or optimization."""
from pathlib import Path
import csv
import hashlib
import json
import sys
import time

import numpy as np

sys.dont_write_bytecode = True
root = Path(__file__).resolve().parents[2]
workspace = root.parent
out = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else root / 'results/mhe_parameter_prior_removal_20261023'
assert out.is_relative_to(root / 'results/mhe_parameter_prior_removal_20261023')
sys.path.insert(0, str(root / 'tests/mhe_parameter_residual_ablation'))
from read_mat_v5 import loadmat as read_stored_mat

def loadmat(path):
    # MAT optimizes integer-valued doubles using integer storage tags. The
    # generic reader preserves those tags; promote before arithmetic so that
    # negating a stored uint8 process bound cannot wrap from 2 to 254.
    def promote(value):
        if isinstance(value, dict):
            return {name: promote(item) for name, item in value.items()}
        if isinstance(value, np.ndarray) and value.dtype == object:
            result = np.empty(value.shape, dtype=object)
            for index in np.ndindex(value.shape):
                result[index] = promote(value[index])
            return result
        if isinstance(value, np.ndarray) and value.dtype.kind in 'iu':
            return value.astype(np.float64)
        return value
    return promote(read_stored_mat(path))

def scalar(value):
    return float(np.asarray(value).reshape(-1)[0])

def maximum(value):
    return float(np.max(np.abs(value))) if np.size(value) else 0.0

def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()

def write(name, value):
    (out / name).write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')

def main():
    start = time.time()
    report = json.loads((out / 'report.json').read_text())
    assert report['passed'] and report['preflight_passed']
    assert report['optimization_calls'] == report['optimization_returns'] == 36
    assert report['saved_windows_evaluated'] == 1200
    tests = json.loads((out / 'unit_test_summary.json').read_text())
    assert len(tests) == 11 and all(t['passed'] and not t['incomplete'] for t in tests)
    rows = list(csv.DictReader((out / 'calls.csv').open()))
    assert len(rows) == 36 and [int(r['call']) for r in rows] == list(range(1, 37))
    maxima = dict(parameter=0.0, state=0.0, cost_relative=0.0, violation=0.0,
                  independent_cost_relative=0.0, gradient_assembly=0.0,
                  same_point_residual=0.0, same_point_jacobian=0.0,
                  old_saved_cost_relative=0.0)
    records = []
    expected = [(n, t) for n in range(1, 13) for t in (0.2, 2.2, 20.0)]
    for number, (sequence, stamp) in enumerate(expected, 1):
        q = loadmat(out / 'calls' / f'call_{number:02d}.mat')
        e, sol = q['evidence'], q['sol']
        old = e['oldSolution']
        assert int(scalar(q['callNumber'])) == number
        assert int(scalar(e['sequence'])) == sequence and abs(scalar(e['time_seconds']) - stamp) < 1e-10
        z, X, cfg = sol['z'], sol['X'], e['candidateCfg']
        assert np.all(np.isfinite(z)) and np.all(np.isfinite(X)) and np.isfinite(scalar(sol['cost']))
        rho_error = maximum(sol['rho'] - old['rho'])
        state_error = maximum(X - old['X'])
        cost_error = abs(scalar(sol['cost']) - scalar(old['cost'])) / max(1.0, abs(scalar(old['cost'])))
        N = X.shape[1] - 1
        state_lower, state_upper = cfg['stateLower'], cfg['stateUpper']
        lower = np.vstack((state_lower, cfg['runtime']['parameterLower'], np.tile(-cfg['processBound'], (N, 1))))
        upper = np.vstack((state_upper, cfg['runtime']['parameterUpper'], np.tile(cfg['processBound'], (N, 1))))
        constraints = np.concatenate(((X - state_upper).reshape(-1, order='F'),
                                      (state_lower - X).reshape(-1, order='F')))
        violation = max(0.0, float(np.max(lower - z)), float(np.max(z - upper)), float(np.max(constraints)))
        assert rho_error <= 2e-5 and state_error <= 2e-5 and cost_error <= 1e-4 and violation <= 1e-6
        assert abs(violation - scalar(sol['violation'])) <= 1e-12
        assert maximum(constraints - sol['c'].reshape(-1)) <= 1e-12
        prior = e['originalPrior']
        dx = z[:4] - prior['mean'][:4]
        arrival = scalar(dx.T @ np.linalg.solve(prior['covariance'][:4, :4], dx))
        measurement = X - e['originalY']
        measurement[1, :] = np.arctan2(np.sin(measurement[1, :]), np.cos(measurement[1, :]))
        measured_cost = float(np.sum((measurement / cfg['measurementStd']) ** 2))
        process = z[8:] / np.tile(cfg['processStd'], (N, 1))
        process_cost = float(np.sum(process ** 2))
        independent_parts = np.array([arrival, measured_cost, process_cost])
        independent_error = maximum(independent_parts - sol['costParts'].reshape(-1)) / max(1.0, scalar(sol['cost']))
        assert independent_error <= 1e-10
        gradient_error = maximum(sol['gradient'] - 2 * sol['jacobian'].T @ sol['residual'])
        assert gradient_error <= 2e-5
        assert maximum(sol['residual'][4:8]) == 0 and maximum(sol['jacobian'][4:8, :]) == 0
        assert maximum(sol['jacobian'][:8, 4:]) == 0
        ce, oe = e['candidateEvaluationAtOld'], e['oldEvaluationAtOld']
        padded_r = np.vstack((oe['residual'][:4], np.zeros((4, 1)), oe['residual'][4:]))
        padded_j = np.vstack((oe['jacobian'][:4], np.zeros((4, oe['jacobian'].shape[1])), oe['jacobian'][4:]))
        residual_error, jacobian_error = maximum(ce['residual'] - padded_r), maximum(ce['jacobian'] - padded_j)
        assert residual_error <= 1e-12 and jacobian_error <= 1e-12
        updates = dict(parameter=rho_error, state=state_error, cost_relative=cost_error, violation=violation,
            independent_cost_relative=independent_error, gradient_assembly=gradient_error,
            same_point_residual=residual_error, same_point_jacobian=jacobian_error)
        for name, value in updates.items():
            maxima[name] = max(maxima[name], value)
        row = rows[number - 1]
        assert int(row['sequence']) == sequence and row['passed'] == '1'
        records.append({'call': number, 'sequence': sequence, 'time_seconds': stamp,
            'exitflag': scalar(sol['exitflag']), 'optimality': scalar(sol['optimality']),
            'iterations': scalar(sol['iterations']), 'function_count': scalar(sol['functionCount']),
            'rho_error': rho_error, 'state_error': state_error, 'cost_relative_error': cost_error,
            'violation': violation})
    # Independently recompute the prior/measurement/process split in all old windows.
    source = root / 'results/mhe_parameter_residual_ablation_20261022/authorized_completion'
    old_count = 0
    for n in range(1, 13):
        q = loadmat(source / f'synthetic_no_parameter_prior_{n:02d}.mat')
        s = q['s']
        for j_mat in s['indices'].reshape(-1):
            j = int(j_mat) - 1
            w = q['windows'].reshape(-1, order='F')[j]
            sol, prior = w['sol'], w['prior']
            a = int(scalar(w['a'])) - 1
            dx = sol['z'][:4] - prior['mean'][:4]
            ra = scalar(dx.T @ np.linalg.solve(prior['covariance'][:4, :4], dx))
            r = sol['X'] - s['Y'][:, a:j+1]
            r[1, :] = np.arctan2(np.sin(r[1, :]), np.cos(r[1, :]))
            rm = float(np.sum((r / s['cfg']['measurementStd']) ** 2))
            rw = float(np.sum((sol['w'] / s['cfg']['processStd']) ** 2))
            err = abs(ra + rm + rw - scalar(sol['cost'])) / max(1.0, abs(scalar(sol['cost'])))
            assert err <= 1e-10
            maxima['old_saved_cost_relative'] = max(maxima['old_saved_cost_relative'], err)
            old_count += 1
    assert old_count == 1200
    manifest_checks = {}
    for name in ('protected_before.json', 'old_evidence_before.json', 'frozen_source.json'):
        manifest = json.loads((out / name).read_text())
        changed = [r['path'] for r in manifest if digest(workspace / r['path']) != r['sha256']]
        analysis_repairs = []
        repair_path = out / 'post_run_audit_repair.json'
        if name == 'frozen_source.json' and repair_path.is_file():
            repair = json.loads(repair_path.read_text())
            self_path = str(Path(__file__).resolve().relative_to(workspace))
            assert changed == [self_path], 'Only the explicitly recorded post-run analysis repair is permitted.'
            frozen = next(r for r in manifest if r['path'] == self_path)
            assert digest(out / 'source_tested' / Path(self_path).name) == frozen['sha256'] == repair['before_sha256']
            assert digest(Path(__file__)) == repair['after_sha256']
            analysis_repairs = changed.copy()
            changed = []
        assert not changed, changed
        manifest_checks[name] = {'files': len(manifest), 'changed_during_numerical_run': changed,
                                 'post_run_analysis_repairs': analysis_repairs}
    elapsed = time.time() - json.loads((out / 'launch.json').read_text())['start_unix']
    assert elapsed < 1800
    audit = {'passed': True, 'optimization_calls': 36, 'saved_windows_independently_checked': old_count,
        'dedicated_tests_passed': len(tests), 'max_errors': maxima,
        'nonpositive_exits': [r for r in records if r['exitflag'] <= 0],
        'first_order_tolerance_not_met': [r for r in records if r['optimality'] > 1e-5],
        'manifest_checks': manifest_checks, 'elapsed_seconds_from_launch': elapsed,
        'audit_seconds': time.time() - start, 'performance_acceptance': False,
        'conclusion_allowed': False}
    write('audit.json', audit)
    print(json.dumps(audit, ensure_ascii=False))

if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        write('audit_failure.json', {'error': repr(error), 'time_unix': time.time()})
        raise
