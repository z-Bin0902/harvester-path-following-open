"""Independent saved-array audit; never runs an optimizer or a simulation."""
from pathlib import Path
import copy
import csv
import hashlib
import json
import math
import time
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/mhe_time_varying_load_20261023'
ARMS = ('JOINT', 'NARROW_BOUNDS')
PAYLOAD_TIME = np.array([0., 5., 25.])
PAYLOAD_KG = np.array([100., 100., 300.])
WIDE_BOUNDS = np.array([[-1., .8]] * 4)
NARROW_BOUNDS = np.array([[-.5, .8], [-.3, .8], [-.8, .8], [-.1, .8]])
BOUND_TOL = 1e-6


def expected_bounds(arm):
    return NARROW_BOUNDS if arm == 'NARROW_BOUNDS' else WIDE_BOUNDS


def read(path):
    return json.loads(path.read_text())


def write(path, value):
    with path.open('x') as handle:
        json.dump(value, handle, ensure_ascii=False, indent=2, allow_nan=False)
        handle.write('\n')


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def table(path):
    return np.atleast_1d(np.genfromtxt(path, delimiter=',', names=True, encoding='utf-8-sig'))


def close(actual, expected, label, tolerance=1e-9):
    assert np.all(np.isfinite(actual)) and np.all(np.isfinite(expected)), label
    error = float(np.max(np.abs(np.asarray(actual) - np.asarray(expected))))
    assert error <= tolerance, (label, error)
    return error


def path_pose(path, station):
    xs, ys, headings, curvatures = [], [], [], []
    for s in station:
        if s >= path['totalLength']:
            x, y, psi = path['endPose']; ds = s - path['totalLength']
            xs.append(x + ds * math.cos(psi)); ys.append(y + ds * math.sin(psi))
            headings.append(psi); curvatures.append(0)
            continue
        segment = path['segments'][0]
        for item in path['segments']:
            if s >= item['s0']:
                segment = item
        ds = s - segment['s0']; k = segment['kappa']; psi0 = segment['psi0']
        psi = psi0 + k * ds
        if k == 0:
            x = segment['X0'] + ds * math.cos(psi0)
            y = segment['Y0'] + ds * math.sin(psi0)
        else:
            x = segment['X0'] + (math.sin(psi) - math.sin(psi0)) / k
            y = segment['Y0'] - (math.cos(psi) - math.cos(psi0)) / k
        xs.append(x); ys.append(y); headings.append(psi); curvatures.append(k)
    return tuple(np.asarray(a, dtype=float) for a in (xs, ys, headings, curvatures))


def audit_tracking(case, summary, declaration):
    data = table(case / 'tracking_series.csv')
    assert data['time_s'][0] == 0, 'Initial tracking error must be included.'
    assert np.all(np.diff(data['time_s']) > 0)
    maximum = 0.0
    for label, mask in [('full', np.ones(data.size, dtype=bool)),
                        ('straight', abs(data['kappa_at_true_s_per_m']) < 1e-12),
                        ('curve', abs(data['kappa_at_true_s_per_m']) >= 1e-12)]:
        ey = data['ey_truth_m'][mask]; ep = data['epsi_truth_rad'][mask]
        assert summary[label]['sample_count'] == len(ey)
        if not len(ey):
            assert not summary[label]['available']; continue
        values = {'ey_rmse_m': np.sqrt(np.mean(ey ** 2)),
                  'ey_p95_abs_m': np.quantile(abs(ey), .95),
                  'ey_peak_abs_m': max(abs(ey)),
                  'epsi_rmse_rad': np.sqrt(np.mean(ep ** 2))}
        for key, value in values.items():
            maximum = max(maximum, close(value, summary[label][key], (case.name, label, key)))
    # Independently reconstruct pose/error from raw Plant channels at SAVED true
    # reference stations. This does not independently redo nearest-point projection.
    raw = np.loadtxt(case / 'truth_raw.csv', delimiter=',', ndmin=2)
    t = data['time_s']; tx = raw[:, 0]
    x = np.interp(t, tx, raw[:, 1]); y = np.interp(t, tx, raw[:, 2])
    psi = np.interp(t, tx, np.unwrap(raw[:, 3])); lr = np.interp(t, tx, raw[:, 40])
    ref = summary.get('reference_config', {'controlPointX': 4, 'controlPointY': 0})
    dx = ref['controlPointX'] - lr; dy = ref['controlPointY']
    xc = x + dx * np.cos(psi) - dy * np.sin(psi)
    yc = y + dx * np.sin(psi) + dy * np.cos(psi)
    xr, yr, pr, kr = path_pose(declaration['path'], data['s_truth_m'])
    ey = -(xc - xr) * np.sin(pr) + (yc - yr) * np.cos(pr)
    ep = np.arctan2(np.sin(psi - pr), np.cos(psi - pr))
    pose_error = max(close(ey, data['ey_truth_m'], 'raw Truth lateral error'),
                     close(ep, data['epsi_truth_rad'], 'raw Truth heading error'))
    close(kr, data['kappa_at_true_s_per_m'], 'true-station curvature', 1e-12)
    return data, raw, maximum, pose_error


def audit_payload_and_phases(case, summary, declaration, data, truth):
    # The frozen Plant-Known output is 43 channels; adding time gives 44 CSV
    # columns. The final six channels are m, lf, lr, hG, Iz, payloadMass.
    assert truth.shape[1] == 44, 'Unexpected Plant-Known truth schema.'
    t = truth[:, 0]; payload = truth[:, 43]
    assert np.all(np.isfinite(truth[:, 38:44])) and t[0] == 0 and np.all(np.diff(t) >= 0)
    assert t[-1] > 25 and np.any((t > 5) & (t < 25)), 'The full load ramp and final hold must be observed.'
    for obj in (summary, declaration):
        close(obj['payload_schedule_time_s'], PAYLOAD_TIME, 'frozen payload schedule times', 0)
        close(obj['payload_schedule_kg'], PAYLOAD_KG, 'frozen payload schedule values', 0)
        assert obj['controller_nominal_payload_kg'] == 0
    variant = declaration['plant_variant']
    assert variant['kind'] == 'time_varying_mismatch' and declaration['load_id'] == 'variant'
    assert variant['initial_nominal_payload_kg'] == 0
    assert variant['controller_parameter_source'] == 'FIXED_NOMINAL_CONFIGURATION_NOT_SCENARIO_TRUTH'
    assert variant['parameter_interpolation'] == 'LINEAR_ENDPOINT_HOLD_QUASISTATIC'
    close(variant['time_s'], PAYLOAD_TIME, 'Plant variant schedule times', 0)
    close(variant['payload_kg'], PAYLOAD_KG, 'Plant variant schedule values', 0)
    assert variant['disturbance']['lateral_force_n'] == 0
    model = variant['plant']['massModel']
    close(model['time'], PAYLOAD_TIME, 'Plant mass-model schedule times', 0)
    close(model['payload'], PAYLOAD_KG, 'Plant mass-model schedule values', 0)
    scheduled = np.interp(t, PAYLOAD_TIME, PAYLOAD_KG)
    maximum_schedule_error = close(payload, scheduled, 'raw Truth scheduled payload', 1e-8)
    close([payload[0], payload[-1], min(payload), max(payload)], [100, 300, 100, 300], 'payload endpoints and extent', 1e-8)
    # Independently recompute every physical mass-property channel from the
    # saved primitive mass model, including nonlinear parallel-axis inertia.
    mass = model['chassisMass'] + scheduled
    lr = (model['chassisMass'] * model['chassisX'] + scheduled * model['loadX']) / mass
    lf = model['L'] - lr
    hg = (model['chassisMass'] * model['chassisH'] + scheduled * model['loadH']) / mass
    iz = (model['chassisIz'] + model['chassisMass'] * (model['chassisX'] - lr) ** 2 +
          model['loadIzPerMass'] * scheduled + scheduled * (model['loadX'] - lr) ** 2)
    property_errors = {}
    for column, name, expected in ((38, 'mass_kg', mass), (39, 'lf_m', lf),
                                   (40, 'lr_m', lr), (41, 'cg_height_m', hg), (42, 'yaw_inertia_kg_m2', iz)):
        property_errors[name] = close(truth[:, column], expected, 'raw Truth ' + name, 1e-8)
    close(declaration['nominal_snapshot']['mass_kg'], model['chassisMass'], 'empty nominal mass', 1e-10)
    close(declaration['nominal_snapshot']['yaw_inertia_kg_m2'], model['chassisIz'], 'empty nominal yaw inertia', 1e-10)
    assert declaration['nominal_anmpc']['runtime_truth_reads_allowed'] is False
    assert declaration['nominal_anmpc']['runtime_plant_parameter_reads_allowed'] is False
    exported = table(case / 'payload_series.csv')
    close(exported['time_s'], t, 'exported payload timestamps')
    close(exported['actual_payload_kg'], payload, 'exported payload measurement')
    close(exported['scheduled_payload_kg'], scheduled, 'exported payload schedule')
    actual = summary['actual_payload']
    for key, expected in (('initial_kg', payload[0]), ('final_kg', payload[-1]),
                          ('min_kg', min(payload)), ('max_kg', max(payload)),
                          ('range_kg', np.ptp(payload)), ('schedule_max_abs_error_kg', maximum_schedule_error)):
        close(actual[key], expected, 'summary payload ' + key, 1e-8)
    assert actual['nonconstant'] and actual['sample_count'] == len(t)
    phases = {}
    tracked_time = data['time_s']
    for name, mask in (('initial_hold_0_to_5s', tracked_time < 5),
                       ('load_ramp_5_to_25s', (tracked_time >= 5) & (tracked_time <= 25)),
                       ('final_hold_after_25s', tracked_time > 25)):
        ey = data['ey_truth_m'][mask]; ep = data['epsi_truth_rad'][mask]
        assert len(ey) > 0, ('Missing tracking phase', name)
        phases[name] = {'sample_count': len(ey), 'first_time_s': float(tracked_time[mask][0]),
                        'last_time_s': float(tracked_time[mask][-1]),
                        'ey_rmse_m': float(np.sqrt(np.mean(ey ** 2))),
                        'ey_p95_abs_m': float(np.quantile(abs(ey), .95)),
                        'ey_peak_abs_m': float(max(abs(ey))),
                        'epsi_rmse_rad': float(np.sqrt(np.mean(ep ** 2)))}
    return {'sample_count': len(t), 'initial_payload_kg': float(payload[0]),
            'final_payload_kg': float(payload[-1]), 'observed_payload_range_kg': float(np.ptp(payload)),
            'maximum_payload_schedule_error_kg': maximum_schedule_error,
            'mass_property_maximum_errors': property_errors,
            'full_ramp_and_final_hold_observed': True, 'phase_tracking': phases,
            'interpretation_scope': 'INITIAL_100KG_MISMATCH_PLUS_TIME_VARYING_LOAD_TO_300KG'}


def audit_mpc_and_constraints(case, summary, declaration, data, truth):
    raw = np.loadtxt(case / 'controller_raw.csv', delimiter=',', ndmin=2)
    indices = np.searchsorted(raw[:, 0], data['time_s'])
    assert np.all(indices < len(raw)); c = raw[indices]
    close(c[:, 0], data['time_s'], 'controller times')
    attempt = np.isfinite(c[:, 11]) & (c[:, 11] > .5) & np.isfinite(c[:, 5]) & (c[:, 5] > .5)
    flags = c[attempt, 7]; fallback = c[attempt, 30]
    counts = {'solver_attempt_count': int(np.sum(attempt)),
              'solver_exitflag_success_count': int(np.sum(flags == 1)),
              'solver_exitflag_zero_count': int(np.sum(flags == 0)),
              'solver_exitflag_negative_count': int(np.sum(flags < 0)),
              'solver_exitflag_positive_other_count': int(np.sum(flags > 1)),
              'solver_exitflag_nonfinite_count': int(np.sum(~np.isfinite(flags))),
              'solver_fallback_total_count': int(np.sum(fallback > 0) + np.sum(~np.isfinite(fallback))),
              'solver_controller_fault_count': int(np.sum((c[:, 10] > .5) | ~np.isfinite(c[:, 10])))}
    for key, value in counts.items():
        assert summary['mpc'][key] == value, (case.name, key, value)
    cfg = declaration['anmpc_config']; command = c[:, 13]
    rate = np.r_[command[0] / cfg['Ts'], np.diff(command) / np.diff(c[:, 0])]
    close(command, data['delta_cmd_rad'], 'command trace')
    close(rate, data['delta_cmd_rate_rad_s'], 'command rate trace')
    limits = summary.get('analysis_meta', summary.get('audit_limits'))
    assert limits is not None, 'Saved physical limits are required for independent audit.'
    ref = summary.get('reference_config', summary.get('audit_reference'))
    assert ref is not None, 'Saved hard lateral-error limit is required.'
    close(limits['uMax'], cfg['uMax'], 'command limit')
    close(limits['rateMax'], cfg['rateMax'], 'command rate limit')
    scored = truth[(truth[:, 0] >= data['time_s'][0] - 1e-9) &
                   (truth[:, 0] <= data['time_s'][-1] + 1e-9)]
    checks = [('command_angle', command, limits['uMax'], 'rad'),
              ('command_rate', rate, limits['rateMax'], 'rad_s'),
              ('physical_angle', scored[:, 7], limits['deltaPhysicalMax'], 'rad'),
              ('physical_rate', scored[:, 8], limits['physicalRateMax'], 'rad_s'),
              ('ey_soft', data['ey_truth_m'], declaration['metrics_policy']['eySoftMaxM'], 'm'),
              ('ey_hard', data['ey_truth_m'], ref['eyMax'], 'm')]
    violations = {}
    for name, values, limit, suffix in checks:
        assert np.all(np.isfinite(values)), (case.name, name)
        excess = np.maximum(abs(values) - limit, 0)
        count = int(np.sum(excess > 1e-9)); peak = float(max(excess))
        prefix = 'constraint_' + name
        assert summary['constraints'][prefix + '_sample_count'] == count, (case.name, name)
        close(peak, summary['constraints'][prefix + '_max_excess_' + suffix], (case.name, name))
        violations[name] = {'sample_count': count, 'max_excess': peak}
    return {'mpc_counts': counts, 'constraint_checks': violations,
            'command_total_variation_rad': float(np.sum(abs(np.diff(command)))),
            'command_rate_peak_abs_rad_s': float(max(abs(rate)))}


def audit_mhe(case, summary):
    estimate = table(case / 'mhe_estimate.csv'); diag = table(case / 'mhe_diagnostic.csv')
    close(estimate['time_s'], diag['time_s'], 'MHE log alignment')
    mask = estimate['time_s'] <= summary['termination']['logical_time_s'] + 1e-9
    estimate = estimate[mask]; diag = diag[mask]; t = estimate['time_s']
    assert t[0] == 0 and len(t) >= 2 and np.all(np.diff(t) > 0)
    cfg = summary['mhe']['config']; theta0 = np.asarray(cfg['theta0'])
    theta = np.column_stack([estimate[f'theta{i}'] for i in range(1, 5)])
    rho = (theta - theta0) / abs(theta0)
    close(rho[0], np.zeros(4), 'initial published rho', 1e-10)
    close(np.diff(t), cfg['Tsync'], 'consecutive MHE ticks')
    close(estimate['valid'], diag['valid'], 'MHE usability alignment')
    attempt = (diag['intervals'] >= 1) & (diag['measurementRows'] >= 8) & (diag['refValid'] > .5)
    usable = attempt & (diag['valid'] > .5)
    lower = np.asarray(cfg['runtime']['parameterLower']); upper = np.asarray(cfg['runtime']['parameterUpper'])
    assert cfg['runtime']['parameterRateLimitPerS'] == [], 'Rate limiting must be disabled in every arm.'
    close(np.column_stack((lower, upper)), expected_bounds(summary['arm']), 'frozen empirical bounds', 0)
    assert np.all(np.isfinite(rho)), 'Every published parameter must be finite.'
    lower_excess = np.maximum(lower - rho, 0)
    upper_excess = np.maximum(rho - upper, 0)
    assert np.max(lower_excess) <= BOUND_TOL and np.max(upper_excess) <= BOUND_TOL
    # Frozen anmpc_parameter_input applies its tolerance in physical theta units,
    # while MHE feasibility is checked in normalized rho units. Check that every
    # published valid candidate also satisfies that downstream input contract.
    # Controller diagnostic30 does not log its applied theta: this is an offline
    # input-selection reconstruction, not an independent applied-model log.
    theta_lower = theta0 + abs(theta0) * lower
    theta_upper = theta0 + abs(theta0) * upper
    input_tolerance = cfg['runtime']['constraintTolerance']
    input_usable = (estimate['valid'] > .5) & np.all(np.isfinite(theta), axis=1) & \
        np.all(theta >= theta_lower - input_tolerance, axis=1) & \
        np.all(theta <= theta_upper + input_tolerance, axis=1)
    rejected_valid = int(np.sum((estimate['valid'] > .5) & ~input_usable))
    assert rejected_valid == 0, (case.name, 'MHE valid candidate rejected by MPC parameter bounds')
    reconstructed = np.empty_like(theta); previous = theta0.copy()
    for i in range(len(theta)):
        if input_usable[i]:
            previous = theta[i].copy()
        reconstructed[i] = previous
    selection_error = close(reconstructed, theta, 'MPC input-contract selected theta versus published theta', 1e-10)
    lower_hits = abs(rho - lower) <= BOUND_TOL
    upper_hits = abs(rho - upper) <= BOUND_TOL
    bound_hits = lower_hits | upper_hits
    expected = {'attempt_count': int(np.sum(attempt)), 'usable_count': int(np.sum(usable)),
                'infeasible_count': int(np.sum(attempt & (~np.isfinite(diag['maxViolation']) |
                    (diag['maxViolation'] > cfg['runtime']['constraintTolerance'])))),
                'nonpositive_exit_count': int(np.sum(attempt & (~np.isfinite(diag['solverExitFlag']) |
                    (diag['solverExitFlag'] <= 0)))),
                'optimality_above_tolerance_count': int(np.sum(attempt &
                    (~np.isfinite(diag['firstOrderOptimality']) |
                     (diag['firstOrderOptimality'] > cfg['optimalityTolerance'])))),
                'published_parameter_bound_hit_tick_count': int(np.sum(usable & np.any(bound_hits, axis=1)))}
    for key, value in expected.items():
        assert summary['mhe'][key] == value, (case.name, key, value)
    close(np.sum(bound_hits[usable], axis=0), summary['mhe']['published_parameter_bound_hit_per_parameter'], 'bound hits')
    delta = np.diff(rho, axis=0); dt = np.diff(t)
    held = ~usable[1:]
    hold_error = float(np.max(abs(delta[held]))) if np.any(held) else 0.0
    assert hold_error <= 1e-10, (case.name, 'Failed/unattempted ticks must retain accepted rho', hold_error)
    info = dict(expected, empirical_bound_hits_per_parameter=np.sum(bound_hits[usable], axis=0).tolist(),
                parameter_bounds=np.column_stack((lower, upper)).tolist(),
                bound_check_scope='ALL_PUBLISHED_TICKS_INCLUDING_INITIAL_AND_HELD_VALUES',
                maximum_lower_bound_excess=float(np.max(lower_excess)),
                maximum_upper_bound_excess=float(np.max(upper_excess)),
                bound_hit_count_scope='ATTEMPTED_AND_USABLE_TICKS',
                lower_bound_hit_tick_count=int(np.sum(usable & np.any(lower_hits, axis=1))),
                upper_bound_hit_tick_count=int(np.sum(usable & np.any(upper_hits, axis=1))),
                lower_bound_hit_per_parameter=np.sum(lower_hits[usable], axis=0).tolist(),
                upper_bound_hit_per_parameter=np.sum(upper_hits[usable], axis=0).tolist(),
                held_interval_count=int(np.sum(held)), maximum_hold_error=hold_error,
                valid_candidates_rejected_by_mpc_input_bounds=rejected_valid,
                mpc_input_contract_reconstruction_max_error=selection_error,
                mpc_theta_audit_scope='FROZEN_INPUT_SELECTOR_RECONSTRUCTION_NO_APPLIED_THETA_LOG',
                maximum_component_jump=float(np.max(abs(delta))),
                l1_total_variation=float(np.sum(abs(delta))),
                l1_total_variation_per_second=float(np.sum(abs(delta)) / np.sum(dt)),
                component_total_variation=np.sum(abs(delta), axis=0).tolist(),
                maximum_component_jump_per_parameter=np.max(abs(delta), axis=0).tolist(),
                maximum_component_rate_per_second=np.max(abs(delta) / dt[:, None], axis=0).tolist(),
                rate_limiting_enabled=False,
                variation_scope='DIAGNOSTIC_ONLY_ALL_CONSECUTIVE_PUBLISHED_TICKS_INCLUDING_FIRST_SOLVE',
                rate_limit_per_second=[])
    post_start = t[:-1] >= 2 - 1e-9
    info['l1_total_variation_per_second_after_2s'] = (
        float(np.sum(abs(delta[post_start])) / np.sum(dt[post_start])) if np.any(post_start) else None)
    return info


def main():
    started = time.time(); manifest = read(OUT / 'manifest.json'); attempts = read(OUT / 'attempts.json')
    launch = read(OUT / 'launch.json'); closed = read(OUT / 'numerical_work_closed.json')
    assert len(manifest) == 2 and len(attempts) <= 2
    assert [a['case_id'] for a in attempts] == list(range(1, len(attempts) + 1))
    assert closed['elapsed_seconds'] <= 1800
    for i, entry in enumerate(manifest):
        assert entry['case_id'] == i + 1 and entry['arm'] == ARMS[i]
        assert entry['speed_m_s'] == 2 and entry['duration_s'] == 64
        close(entry['payload_schedule_time_s'], PAYLOAD_TIME, 'manifest load times', 0)
        close(entry['payload_schedule_kg'], PAYLOAD_KG, 'manifest load schedule', 0)
    for item in read(OUT / 'frozen_sources.json'):
        assert digest(ROOT.parent / item['path']) == item['sha256'], item['path']
    records = {}; declarations = {}; diagnostics = []; maximum_metric = 0.; maximum_truth = 0.
    for attempt in attempts:
        number = attempt['case_id']; case = OUT / f'case_{number:02d}'
        assert attempt['elapsed_seconds'] <= attempt['wall_limit_seconds'] + 3
        assert attempt['finished_unix'] <= launch['deadline_unix'] + 3
        if not (case / 'summary.json').is_file():
            records[number] = dict(case_id=number, arm=attempt['arm'], speed_mps=2,
                analysis_status=attempt['status'], performance_comparison_eligible=False)
            continue
        summary = read(case / 'summary.json'); records[number] = summary
        if summary['analysis_status'] != 'COMPLETED':
            continue
        declaration = read(case / 'predeclared.json'); declarations[number] = declaration
        assert declaration['case_id'] == number and declaration['arm'] == attempt['arm']
        assert declaration['speed_mps'] == 2
        assert declaration['requested_duration_s'] == 64 and declaration['global_wall_limit_s'] == 1800
        assert declaration['random_seed'] == 2026082501 and declaration['sensor_profile'] == 'SENS-IDEAL-SYNC'
        assert declaration['initial_reference_station_m'] == 2 and declaration['initial_errors'] == {'ey': .4, 'ePsi': 0}
        assert declaration['shadow_options']['stop_at_path_end']
        close(declaration['path']['totalLength'], 50 + 5.2 * math.pi, 'S-bend length')
        assert summary['truth_isolation_verified'] and not summary['conclusion_allowed']
        assert summary['actual_controller_snapshot_sha256'] == declaration['nominal_snapshot_sha256']
        assert summary['actual_weights'] == declaration['weights']
        close(summary['actual_plant']['payload_kg'], 100, 'actual initial payload')
        expected_mode = 'joint' if attempt['arm'] == 'JOINT' else 'state_marginal'
        assert summary['parameter_penalty_mode'] == declaration['parameter_penalty_mode'] == expected_mode
        assert summary['parameter_rate_limit_per_s'] == declaration['parameter_rate_limit_per_s'] == []
        assert declaration['shadow_options']['parameter_rate_limit_per_s'] == []
        bounds = expected_bounds(attempt['arm'])
        close(summary['parameter_bounds'], bounds, 'summary declared bounds', 0)
        close(declaration['parameter_bounds'], bounds, 'predeclared bounds', 0)
        if attempt['arm'] == 'NARROW_BOUNDS':
            close(declaration['shadow_options']['parameter_bounds'], bounds, 'scenario bound override', 0)
        else:
            assert declaration['shadow_options']['parameter_bounds'] == []
        data, truth, err, pose_err = audit_tracking(case, summary, declaration)
        maximum_metric = max(maximum_metric, err); maximum_truth = max(maximum_truth, pose_err)
        diag = dict(case_id=number, arm=attempt['arm'],
                    payload_schedule_time_s=PAYLOAD_TIME.tolist(), payload_schedule_kg=PAYLOAD_KG.tolist())
        diag.update(audit_mpc_and_constraints(case, summary, declaration, data, truth))
        diag['mhe'] = audit_mhe(case, summary)
        diag['payload'] = audit_payload_and_phases(case, summary, declaration, data, truth)
        diagnostics.append(diag)
    pairs = []
    ids = (1, 2)
    if all(i in declarations for i in ids):
        ds = [declarations[i] for i in ids]; ss = [records[i] for i in ids]
        for key in ('speed_mps', 'requested_duration_s', 'random_seed', 'path',
                    'nominal_snapshot_sha256', 'weights', 'initial_errors', 'initial_reference_station_m',
                    'anmpc_config', 'fixed_config', 'metrics_policy', 'plant_variant',
                    'payload_schedule_time_s', 'payload_schedule_kg', 'controller_nominal_payload_kg'):
            assert ds[0][key] == ds[1][key], ('paired conditions', key)
        configs = [copy.deepcopy(s['mhe']['config']) for s in ss]
        for cfg, arm in zip(configs, ARMS):
            assert cfg.pop('arrivalPenaltyMode') == ('joint' if arm == 'JOINT' else 'state_marginal')
            assert cfg['runtime']['parameterRateLimitPerS'] == []
            close(cfg['runtime'].pop('parameterLower'), expected_bounds(arm)[:, 0], 'configuration lower bounds', 0)
            close(cfg['runtime']['parameterUpper'], expected_bounds(arm)[:, 1], 'configuration upper bounds', 0)
        assert configs[0] == configs[1], 'MHE differs beyond approved arrival mode/parameter lower bounds.'
        pair = {'speed_mps': 2, 'initial_payload_kg': 100, 'final_payload_kg': 300,
                'load_ramp_start_s': 5, 'load_ramp_end_s': 25,
                'both_complete_and_successful': all(s['performance_comparison_eligible'] for s in ss)}
        for prefix, summary in zip(('original', 'narrow_bounds'), ss):
            for field, source in [('rmse_m', 'ey_rmse_m'), ('p95_m', 'ey_p95_abs_m'), ('peak_m', 'ey_peak_abs_m')]:
                pair[prefix + '_' + field] = summary['full'][source]
            pair[prefix + '_heading_rmse_deg'] = math.degrees(summary['full']['epsi_rmse_rad'])
        pair['narrow_vs_original_eligible'] = all(s['performance_comparison_eligible'] for s in ss)
        for field in ('ey_rmse_m', 'ey_p95_abs_m', 'ey_peak_abs_m', 'epsi_rmse_rad'):
            old = ss[0]['full'][field]; new = ss[1]['full'][field]
            pair['narrow_vs_original_' + field + '_change_percent'] = 100 * (new - old) / old if old > 1e-12 else None
        pairs.append(pair)
    write(OUT / 'comparison.json', pairs)
    if pairs:
        with (OUT / 'comparison.csv').open('x', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=list(pairs[0])); writer.writeheader(); writer.writerows(pairs)
    fields = ['case_id', 'arm', 'speed_mps', 'analysis_status', 'outcome_status',
              'path_completion_percent', 'performance_comparison_eligible', 'failure_reason']
    with (OUT / 'case_summary.csv').open('x', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=fields); writer.writeheader()
        writer.writerows({k: s.get(k) for k in fields} for s in records.values())
    write(OUT / 'audit.json', {'passed': True, 'attempts': len(attempts), 'analyzed_cases': len(declarations),
        'complete_paired_scenarios': len(pairs), 'maximum_metric_recalculation_error': maximum_metric,
        'maximum_truth_pose_reconstruction_error': maximum_truth,
        'truth_audit_scope': 'RAW_POSE_ARITHMETIC_AT_SAVED_TRUE_REFERENCE_STATIONS',
        'all_sources_frozen': True, 'all_rate_limits_disabled': True,
        'bounds_frozen_without_sweep': True,
        'wide_bounds': WIDE_BOUNDS.tolist(), 'narrow_bounds': NARROW_BOUNDS.tolist(),
        'payload_schedule_time_s': PAYLOAD_TIME.tolist(), 'payload_schedule_kg': PAYLOAD_KG.tolist(),
        'interpretation_scope': 'INITIAL_100KG_MISMATCH_PLUS_TIME_VARYING_LOAD_TO_300KG',
        'additional_optimizations': 0, 'conclusion_allowed': False,
        'cases': diagnostics, 'audit_seconds': time.time() - started, 'completed_unix': time.time(),
        'within_original_deadline': time.time() <= launch['deadline_unix']})
    print(json.dumps({'audited_cases': len(declarations), 'pairs': pairs}, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        write(OUT / 'audit_failure.json', {'error': repr(error), 'time_unix': time.time(), 'additional_optimizations': 0})
        raise
