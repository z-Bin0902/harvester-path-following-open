function series = pfcs_performance_series(run, metrics, selection)
%PFCS_PERFORMANCE_SERIES Rebuild aligned closed-loop performance signals.
%
% This pure Analysis helper uses the same Truth-error convention as
% pfcs_metrics:
%   1) interpolate Plant Truth to the 10 Hz controller grid;
%   2) transform the CG pose to the declared structural control point;
%   3) call G06 reference_error sequentially with its continuity state;
%   4) retain only the immutable scoring window stored with the run.
%
% Controller ey/ePsi are retained separately as feedback-chain values.
% They are never labelled as Truth tracking errors.
% Optional 'METRICS_POLICY' retains the exact metric scoring samples,
% including a terminal failure sample when the immutable policy includes it.
% Existing two-input callers retain the historical valid-feedback selection.

if nargin<3, selection="VALID_FEEDBACK"; end
assert(isscalar(string(selection)) && ismember(string(selection), ...
    ["VALID_FEEDBACK","METRICS_POLICY"]));

validateInputs(run, metrics);
artifactPolicy = pfcs_run_artifact_policy(run);
validateArtifactAlignment(run, metrics, artifactPolicy);

tController = run.logs.controller.t(:);
controllerValues = run.logs.controller.values;
tTruth = run.logs.truth.t(:);
truthValues = run.logs.truth.values;

truthAtController = interpolateTruth(tTruth, truthValues, tController);
[trueEy, trueEpsi, trueSStar, truePathEnd, trueRefValid, ...
    truthReferenceInputFinite] = rebuildTruthReference( ...
    truthAtController, run.path, run.refCfg);

scoreStart = metrics.scoring_start_time_s;
scoreEnd = metrics.scoring_end_time_s;
timeTolerance = 1e-9;
controllerMask = tController >= scoreStart - timeTolerance & ...
    tController <= scoreEnd + timeTolerance & ...
    controllerValues(:, 11) > 0.5 & controllerValues(:, 5) > 0.5;
truthMask = tTruth >= scoreStart - timeTolerance & ...
    tTruth <= scoreEnd + timeTolerance;
if string(selection)=="METRICS_POLICY"
    timeTolerance=metrics.policy.timeComparisonToleranceS;
    controllerMask=tController>=scoreStart-timeTolerance;
    truthMask=tTruth>=scoreStart-timeTolerance;
    if metrics.policy.includeTerminalSample
        controllerMask=controllerMask & tController<=scoreEnd+timeTolerance;
        truthMask=truthMask & tTruth<=scoreEnd+timeTolerance;
    else
        controllerMask=controllerMask & tController<scoreEnd-timeTolerance;
        truthMask=truthMask & tTruth<scoreEnd-timeTolerance;
    end
end
if ~any(controllerMask) || ~any(truthMask)
    error('PFCS:PerformanceSeries:EmptyScoringWindow', ...
        'The stored scoring window contains no usable samples.');
end

controllerCommand = controllerValues(:, 13);
commandRate = commandDerivative(tController, controllerCommand, ...
    run.meta.controller_summary.sample_period_s);

series.schema_version = "PFCS_PERFORMANCE_SERIES_V1";
series.status = artifactPolicy.status;
series.dataset_role = artifactPolicy.dataset_role;
series.conclusion_allowed = artifactPolicy.conclusion_allowed;
series.study_purpose = artifactPolicy.study_purpose;
series.tuning_set_id = artifactPolicy.tuning_set_id;
series.candidate_id = artifactPolicy.candidate_id;
series.tuning_phase = artifactPolicy.tuning_phase;
series.weight_status = artifactPolicy.weight_status;
series.controller_config_hash = ...
    artifactPolicy.controller_config_hash;
series.weight_set_hash = artifactPolicy.weight_set_hash;
series.nonweight_config_hash = artifactPolicy.nonweight_config_hash;
series.solver_profile_hash = artifactPolicy.solver_profile_hash;
series.scoring.start_time_s = scoreStart;
series.scoring.end_time_s = scoreEnd;
series.scoring.end_reason = string(metrics.scoring_end_reason);
if string(selection)=="METRICS_POLICY"
    series.scoring.selection="METRICS_POLICY";
end

series.controller.t_s = tController(controllerMask);
series.controller.time_from_score_start_s = ...
    series.controller.t_s - scoreStart;
series.controller.ey_truth_m = trueEy(controllerMask);
series.controller.epsi_truth_rad = trueEpsi(controllerMask);
series.controller.ey_feedback_m = controllerValues(controllerMask, 1);
series.controller.epsi_feedback_rad = controllerValues(controllerMask, 2);
series.controller.ey_feedback_minus_truth_m = ...
    series.controller.ey_feedback_m - series.controller.ey_truth_m;
series.controller.epsi_feedback_minus_truth_rad = ...
    series.controller.epsi_feedback_rad - ...
    series.controller.epsi_truth_rad;
series.controller.sstar_truth_m = trueSStar(controllerMask);
series.controller.path_progress_fraction = min(max( ...
    series.controller.sstar_truth_m / run.path.totalLength, 0), 1);
series.controller.path_progress_percent = ...
    100 * series.controller.path_progress_fraction;
series.controller.path_end_truth = truePathEnd(controllerMask);
series.controller.ref_valid_truth = trueRefValid(controllerMask);
series.controller.truth_reference_input_finite = ...
    truthReferenceInputFinite(controllerMask);
series.controller.kappa_ref_per_m = ...
    controllerValues(controllerMask, 4);
series.controller.delta_cmd_rad = controllerCommand(controllerMask);
series.controller.delta_cmd_rate_rad_s = commandRate(controllerMask);
series.controller.nl_mode = controllerValues(controllerMask, 6);
series.controller.exitflag = controllerValues(controllerMask, 7);
series.controller.solve_time_s = controllerValues(controllerMask, 8);
series.controller.fault = controllerValues(controllerMask, 10);
series.controller.qp_iterations = controllerValues(controllerMask, 22);
series.controller.iteration_limit_hit = controllerValues(controllerMask, 29);
series.controller.fallback_code = controllerValues(controllerMask, 30);

truthScored = truthValues(truthMask, :);
truthTime = tTruth(truthMask);
[controlPointX, controlPointY] = controlPointCoordinates( ...
    truthScored, run.refCfg);
series.truth.t_s = truthTime;
series.truth.time_from_score_start_s = truthTime - scoreStart;
series.truth.control_point_x_m = controlPointX;
series.truth.control_point_y_m = controlPointY;
series.truth.delta_rad = truthScored(:, 7);
series.truth.delta_dot_rad_s = truthScored(:, 8);
series.truth.beta_rad = atan2(truthScored(:, 5), truthScored(:, 4));
series.truth.yaw_rate_rad_s = truthScored(:, 6);
series.truth.lateral_acceleration_m_s2 = truthScored(:, 30);
series.truth.valid = truthScored(:, 31);
series.truth.implicit_residual_m_s2 = truthScored(:, 32);
series.truth.fz_n = truthScored(:, 17:20);
series.truth.fx_n = truthScored(:, 21:24);
series.truth.fy_n = truthScored(:, 25:28);
muCombined = min(run.analysis_meta.mu_x, run.analysis_meta.mu_y);
denominator = muCombined * series.truth.fz_n;
series.truth.tire_utilization = hypot(series.truth.fx_n, ...
    series.truth.fy_n) ./ denominator;
series.truth.max_tire_utilization = ...
    max(series.truth.tire_utilization, [], 2);
series.truth.min_wheel_load_n = min(series.truth.fz_n, [], 2);

sReference = linspace(0, run.path.totalLength, 1001).';
xReference = zeros(size(sReference));
yReference = zeros(size(sReference));
for k = 1:numel(sReference)
    q = reference_path_eval(run.path, sReference(k));
    xReference(k) = q.X;
    yReference(k) = q.Y;
end
series.reference.s_m = sReference;
series.reference.x_m = xReference;
series.reference.y_m = yReference;

series.limits.command_angle_rad = run.analysis_meta.uMax;
series.limits.physical_angle_rad = run.analysis_meta.deltaPhysicalMax;
series.limits.command_rate_rad_s = run.analysis_meta.rateMax;
series.limits.physical_rate_rad_s = run.analysis_meta.physicalRateMax;
series.limits.ey_soft_m = ...
    run.meta.controller_summary.ey_soft_limit_m;
series.limits.ey_hard_m = run.refCfg.eyMax;
series.limits.solver_reference_line_s = run.analysis_meta.budgetSeconds;

series.summary.ey_rmse_m = metrics.tracking_true_ey_rmse_m;
series.summary.ey_peak_abs_m = metrics.tracking_true_ey_peak_abs_m;
series.summary.epsi_rmse_rad = metrics.tracking_true_epsi_rmse_rad;
series.summary.command_saturation_fraction = ...
    metrics.control_command_angle_saturation_fraction;
series.summary.path_completion_percent = ...
    metrics.tracking_path_completion_percent;
series.summary.outcome_status = string(metrics.outcome_status);
series.summary.failure_reason = string(metrics.failure_primary_reason);
end

function validateArtifactAlignment(run, metrics, policy)
textFields = {'status', 'dataset_role', 'study_purpose'};
for i = 1:numel(textFields)
    name = textFields{i};
    if isfield(metrics, name) && string(metrics.(name)) ~= policy.(name)
        error('PFCS:PerformanceSeries:ArtifactPolicyMismatch', ...
            'metrics.%s conflicts with the run artifact policy.', name);
    end
end
if isfield(metrics, 'conclusion_allowed') && ...
        logical(metrics.conclusion_allowed) ~= policy.conclusion_allowed
    error('PFCS:PerformanceSeries:ArtifactPolicyMismatch', ...
        'metrics.conclusion_allowed conflicts with the run artifact policy.');
end
if policy.status == "TUNING_SET"
    required = {'status', 'dataset_role', 'study_purpose', ...
        'conclusion_allowed', 'tuning_set_id', 'candidate_id', ...
        'tuning_phase', 'weight_status', 'controller_config_hash', ...
        'weight_set_hash', 'nonweight_config_hash', ...
        'solver_profile_hash', 'run_request'};
    if ~all(isfield(metrics, required))
        error('PFCS:PerformanceSeries:MissingTuningIdentity', ...
            'TUNING_SET metrics lack immutable run identity fields.');
    end
    identityFields = {'tuning_set_id', 'candidate_id', 'tuning_phase', ...
        'weight_status', 'controller_config_hash', 'weight_set_hash', ...
        'nonweight_config_hash', 'solver_profile_hash'};
    for i = 1:numel(identityFields)
        name = identityFields{i};
        if string(metrics.(name)) ~= policy.(name)
            error('PFCS:PerformanceSeries:TuningIdentityMismatch', ...
                'metrics.%s does not belong to the supplied run.', name);
        end
    end
    if ~isfield(run, 'meta') || ~isfield(run.meta, 'request') || ...
            ~isequaln(metrics.run_request, run.meta.request)
        error('PFCS:PerformanceSeries:RunRequestMismatch', ...
            'metrics.run_request does not belong to the supplied run.');
    end
end
end

function validateInputs(run, metrics)
if ~isstruct(run) || ~isscalar(run) || ...
        ~isfield(run, 'logs') || ~isfield(run, 'path') || ...
        ~isfield(run, 'refCfg') || ~isfield(run, 'analysis_meta') || ...
        ~isfield(run, 'meta')
    error('PFCS:PerformanceSeries:Run', ...
        'run must be a completed fixed_mpc_scenario_runner result.');
end
if ~isstruct(metrics) || ~isscalar(metrics) || ...
        ~isfield(metrics, 'scoring_start_time_s') || ...
        ~isfield(metrics, 'scoring_end_time_s')
    error('PFCS:PerformanceSeries:Metrics', ...
        'metrics must contain the immutable scoring window.');
end
if string(run.execution_status) ~= "COMPLETED"
    error('PFCS:PerformanceSeries:NotCompleted', ...
        'Skipped or failed-to-execute runs have no performance series.');
end
if size(run.logs.truth.values, 2) ~= 43 || ...
        size(run.logs.controller.values, 2) ~= 30
    error('PFCS:PerformanceSeries:LogSchema', ...
        'Expected the declared 43-channel Truth and 30-channel controller logs.');
end
if any(diff(run.logs.truth.t(:)) <= 0) || ...
        any(diff(run.logs.controller.t(:)) <= 0)
    error('PFCS:PerformanceSeries:Time', ...
        'Truth and controller time vectors must be strictly increasing.');
end
end

function sampled = interpolateTruth(tTruth, truth, queryTime)
sampled = nan(numel(queryTime), size(truth, 2));
continuousColumns = [1:30, 32:43];
for i = continuousColumns
    if i == 3
        source = unwrap(truth(:, i));
    else
        source = truth(:, i);
    end
    sampled(:, i) = interp1(tTruth, source, queryTime, ...
        'linear', NaN);
end
sampled(:, 31) = interp1(tTruth, truth(:, 31), queryTime, ...
    'previous', NaN);
end

function [ey, epsi, sStar, pathEnd, refValid, inputFinite] = ...
        rebuildTruthReference(truth, path, refCfg)
n = size(truth, 1);
ey = nan(n, 1);
epsi = nan(n, 1);
sStar = nan(n, 1);
pathEnd = false(n, 1);
refValid = nan(n, 1);
inputFinite = all(isfinite(truth(:, [1:5, 40])), 2);
state = [];
for k = 1:n
    if ~inputFinite(k)
        inputFinite(k:end) = false;
        break;
    end
    psi = truth(k, 3);
    longitudinalOffset = refCfg.controlPointX - truth(k, 40);
    lateralOffset = refCfg.controlPointY;
    xControl = truth(k, 1) + longitudinalOffset * cos(psi) - ...
        lateralOffset * sin(psi);
    yControl = truth(k, 2) + longitudinalOffset * sin(psi) + ...
        lateralOffset * cos(psi);
    [out, state] = reference_error(path, ...
        [xControl, yControl, psi], truth(k, 4), state, refCfg);
    ey(k) = out.ey;
    epsi(k) = out.ePsi;
    sStar(k) = out.sStar;
    pathEnd(k) = out.pathEnd;
    refValid(k) = out.refValid;
end
end

function derivative = commandDerivative(time, command, defaultStep)
derivative = nan(size(command));
if isempty(command)
    return;
end
if isfinite(command(1))
    derivative(1) = command(1) / defaultStep;
end
if numel(command) > 1
    derivative(2:end) = diff(command) ./ diff(time);
end
end

function [xControl, yControl] = controlPointCoordinates(truth, refCfg)
psi = truth(:, 3);
longitudinalOffset = refCfg.controlPointX - truth(:, 40);
lateralOffset = refCfg.controlPointY;
xControl = truth(:, 1) + longitudinalOffset .* cos(psi) - ...
    lateralOffset .* sin(psi);
yControl = truth(:, 2) + longitudinalOffset .* sin(psi) + ...
    lateralOffset .* cos(psi);
end
