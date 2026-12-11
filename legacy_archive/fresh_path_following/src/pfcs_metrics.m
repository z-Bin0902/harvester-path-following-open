function metrics = pfcs_metrics(run, policy)
%PFCS_METRICS Exploratory, fail-loud metrics for one PFCS runner result.
%
%   metrics = PFCS_METRICS(run)
%   metrics = PFCS_METRICS(run, policy)
%
% This is a pure Analysis-layer function. It does not read or write files,
% mutate global state, or alter the supplied run. The expected runner
% schema is:
%
%   run.meta       scalar run metadata and declared limits
%   run.path       G06 path structure
%   run.refCfg     G06 reference configuration
%   run.controller t plus the 30-column controller diagnostic matrix
%   run.truth      t plus the 43-column Plant-Known Truth matrix
%   run.sensor     t plus the 12-column runtime Sensor matrix
%   run.applied    t plus the command delivered to the Plant port
%
% The four log structures may instead be supplied below run.logs. If both
% layouts are present, their corresponding structures must be identical;
% an ambiguous or conflicting schema fails loudly.
%
% Truth tracking is reconstructed here, independently of the controller:
% the Plant CG pose and time-varying lr are mapped to the structural control
% point, then passed sequentially through reference_error. Controller-side
% measured errors are reported separately.
%
% Missing structural fields fail loudly. Non-finite run data are never
% silently omitted: every strict statistic records a non-finite count and
% becomes unavailable when that count is nonzero.

if nargin < 2 || isempty(policy)
    policy = struct();
end
[policy, endpointCompletionEnabled] = normalizePolicy(policy);
run = normalizeRunSchema(run);
validateRun(run);
artifactPolicy = pfcs_run_artifact_policy(run);

meta = selectAnalysisMeta(run);
[tController, controllerDiag, duplicateController] = canonicalSeries( ...
    run.controller.t, run.controller.diag30, 30, 'controller');
[tTruth, truthValues, duplicateTruth] = canonicalSeries( ...
    run.truth.t, run.truth.values43, 43, 'truth');
[tSensor, sensorValues, duplicateSensor] = canonicalSeries( ...
    run.sensor.t, run.sensor.values12, 12, 'sensor');
[tApplied, appliedCommand, duplicateApplied] = canonicalSeries( ...
    run.applied.t, run.applied.deltaCmd, 1, 'applied');

validateMeta(meta, run.path, run.refCfg);

measuredEy = controllerDiag(:, 1);
measuredEpsi = controllerDiag(:, 2);
measuredSStar = controllerDiag(:, 3);
controllerRefValid = controllerDiag(:, 5);
nlMode = controllerDiag(:, 6);
exitflag = controllerDiag(:, 7);
coreTime = controllerDiag(:, 8);
failCount = controllerDiag(:, 9);
controllerFault = controllerDiag(:, 10);
sensorEnable = controllerDiag(:, 11);
deltaCommand = controllerDiag(:, 13);
terminalCacheStatus = controllerDiag(:, 17);
quadprogTime = controllerDiag(:, 20);
qpIterations = controllerDiag(:, 22);
iterationLimitHit = controllerDiag(:, 29);
fallbackCode = controllerDiag(:, 30);

truthAtController = interpolateTruth(tTruth, truthValues, tController);
[trueEy, trueEpsi, trueSStar, truePathEnd, truthRefValid, ...
    truthReferenceInputFinite] = rebuildTruthReference( ...
    tController, truthAtController, run.path, run.refCfg);

declaredRequestedEnd = tController(1) + meta.requested_duration;
declaredTimeLimit = min(meta.logical_end_time, declaredRequestedEnd);
availableLogEnd = min([tController(end), tTruth(end), ...
    tSensor(end), tApplied(end)]);
simulationFinalTime = availableLogEnd;
runnerLogicalEndReason = "";
if isfield(run, 'termination') && isstruct(run.termination) && ...
        isscalar(run.termination)
    if isfield(run.termination, 'simulation_final_time_s') && ...
            isnumeric(run.termination.simulation_final_time_s) && ...
            isscalar(run.termination.simulation_final_time_s) && ...
            isfinite(run.termination.simulation_final_time_s)
        simulationFinalTime = ...
            double(run.termination.simulation_final_time_s);
    end
    if isfield(run.termination, 'logical_reason') && ...
            (ischar(run.termination.logical_reason) || ...
            (isstring(run.termination.logical_reason) && ...
            isscalar(run.termination.logical_reason)))
        runnerLogicalEndReason = string( ...
            run.termination.logical_reason);
    end
end
timeLimit = min(declaredTimeLimit, availableLogEnd);

startCondition = isfinite(sensorEnable) & sensorEnable > 0.5 & ...
    isfinite(controllerRefValid) & controllerRefValid > 0.5;
startIndex = find(startCondition & tController <= timeLimit + ...
    policy.timeComparisonToleranceS, 1, 'first');

if isempty(startIndex)
    scoringAvailable = false;
    scoreStartTime = NaN;
    scoreEndTime = NaN;
    scoreEndReason = "NO_VALID_START";
    scoreMask = false(size(tController));
else
    scoringAvailable = true;
    scoreStartTime = tController(startIndex);

    pathEndTime = firstFlagTime(tController, truePathEnd, scoreStartTime);
    plantInvalid = ~isfinite(truthValues(:, 31)) | ...
        truthValues(:, 31) <= 0.5;
    plantInvalidTime = firstFlagTime(tTruth, plantInvalid, scoreStartTime);
    referenceInvalid = ~isfinite(controllerRefValid) | ...
        controllerRefValid <= 0.5 | ~isfinite(truthRefValid) | ...
        truthRefValid <= 0.5;
    referenceInvalidTime = firstFlagTime(tController, ...
        referenceInvalid, scoreStartTime);
    controllerFaulted = ~isfinite(controllerFault) | ...
        controllerFault > 0.5;
    controllerFaultTime = firstFlagTime(tController, ...
        controllerFaulted, scoreStartTime);
    truthReferenceUnavailableTime = firstFlagTime(tController, ...
        ~truthReferenceInputFinite, scoreStartTime);

    candidateTimes = [pathEndTime, plantInvalidTime, ...
        referenceInvalidTime, controllerFaultTime, ...
        truthReferenceUnavailableTime, timeLimit];
    candidateReasons = ["PATH_END", "PLANT_INVALID", ...
        "REFERENCE_INVALID", "CONTROLLER_FAULT", ...
        "TRUTH_REFERENCE_UNAVAILABLE", "TIME_LIMIT"];
    [scoreEndTime, reasonIndex] = min(candidateTimes);
    scoreEndReason = candidateReasons(reasonIndex);

    if policy.includeTerminalSample
        scoreMask = tController >= scoreStartTime - ...
            policy.timeComparisonToleranceS & ...
            tController <= scoreEndTime + policy.timeComparisonToleranceS;
    else
        scoreMask = tController >= scoreStartTime - ...
            policy.timeComparisonToleranceS & ...
            tController < scoreEndTime - policy.timeComparisonToleranceS;
    end
    if ~any(scoreMask)
        scoringAvailable = false;
        scoreEndReason = "EMPTY_SCORING_WINDOW";
    end
end

truthScoreMask = intervalMask(tTruth, scoreStartTime, scoreEndTime, ...
    scoringAvailable, policy.includeTerminalSample, ...
    policy.timeComparisonToleranceS);
sensorScoreMask = intervalMask(tSensor, scoreStartTime, scoreEndTime, ...
    scoringAvailable, policy.includeTerminalSample, ...
    policy.timeComparisonToleranceS);

if endpointCompletionEnabled
    metrics.schema_version = "PFCS_METRICS_V4";
else
    metrics.schema_version = "PFCS_METRICS_V3";
end
metrics.status = artifactPolicy.status;
metrics.dataset_role = artifactPolicy.dataset_role;
metrics.conclusion_allowed = artifactPolicy.conclusion_allowed;
metrics.study_purpose = artifactPolicy.study_purpose;
metrics.tuning_set_id = artifactPolicy.tuning_set_id;
metrics.candidate_id = artifactPolicy.candidate_id;
metrics.tuning_phase = artifactPolicy.tuning_phase;
metrics.weight_status = artifactPolicy.weight_status;
metrics.controller_config_hash = ...
    artifactPolicy.controller_config_hash;
metrics.weight_set_hash = artifactPolicy.weight_set_hash;
metrics.nonweight_config_hash = ...
    artifactPolicy.nonweight_config_hash;
metrics.solver_profile_hash = ...
    artifactPolicy.solver_profile_hash;
if isfield(run.meta, 'request')
    metrics.run_request = run.meta.request;
else
    metrics.run_request = struct();
end
metrics.timing_is_indicative = true;
metrics.input_log_layout = run.metricsSchemaInfo.log_layout;
metrics.input_analysis_meta_source = ...
    run.metricsSchemaInfo.analysis_meta_source;
metrics.input_refcfg_source = run.metricsSchemaInfo.refcfg_source;
metrics.policy = policy;
metrics.policy_id = policy.id;
metrics.run_status = string(meta.run_status);
metrics.scoring_available = scoringAvailable;
metrics.scoring_start_time_s = scoreStartTime;
metrics.scoring_end_time_s = scoreEndTime;
metrics.scoring_end_reason = scoreEndReason;
metrics.scoring_sample_count = sum(scoreMask);
metrics.scoring_duration_s = intervalLength(scoreStartTime, scoreEndTime);
metrics.requested_duration_s = meta.requested_duration;
metrics.logical_end_time_s = meta.logical_end_time;
metrics.available_log_end_time_s = availableLogEnd;
metrics.simulation_final_time_s = simulationFinalTime;
metrics.discrete_log_tail_gap_s = max( ...
    simulationFinalTime - availableLogEnd, 0);
metrics.runner_logical_end_reason = runnerLogicalEndReason;
% A discrete 10 Hz controller/applied stream normally ends at the final
% sample not exceeding a non-grid-aligned StopTime. Log completeness must
% therefore use the runner's actual simulation final time, not the minimum
% last timestamp across asynchronous/discrete streams. The old minimum-time
% test mislabeled ordinary held tails of 0.010--0.088 s as early stops.
metrics.run_log_ended_before_requested = ...
    simulationFinalTime < declaredRequestedEnd - ...
    policy.timeComparisonToleranceS;
metrics.controller_duplicate_time_count = duplicateController;
metrics.truth_duplicate_time_count = duplicateTruth;
metrics.sensor_duplicate_time_count = duplicateSensor;
metrics.applied_duplicate_time_count = duplicateApplied;

truthEyStats = errorStatistics(tController(scoreMask), trueEy(scoreMask));
metrics.tracking_truth_available = truthEyStats.available && ...
    all(isfinite(trueEpsi(scoreMask)));
metrics.tracking_true_nonfinite_count = ...
    truthEyStats.nonfinite_count + sum(~isfinite(trueEpsi(scoreMask)));
metrics.tracking_true_ey_rmse_m = truthEyStats.rmse;
metrics.tracking_true_ey_peak_abs_m = truthEyStats.peak_abs;
metrics.tracking_true_ey_p95_abs_m = truthEyStats.p95_abs;
metrics.tracking_true_ey_iae_m_s = truthEyStats.iae;
metrics.tracking_true_ey_final_m = truthEyStats.final;
metrics.tracking_true_ey_final_abs_m = absOrNaN(truthEyStats.final);

truthEpsiStats = errorStatistics(tController(scoreMask), ...
    trueEpsi(scoreMask));
metrics.tracking_true_epsi_rmse_rad = truthEpsiStats.rmse;
metrics.tracking_true_epsi_peak_abs_rad = truthEpsiStats.peak_abs;
metrics.tracking_true_epsi_p95_abs_rad = truthEpsiStats.p95_abs;
metrics.tracking_true_epsi_final_rad = truthEpsiStats.final;

measuredEyStats = errorStatistics(tController(scoreMask), ...
    measuredEy(scoreMask));
measuredEpsiStats = errorStatistics(tController(scoreMask), ...
    measuredEpsi(scoreMask));
metrics.tracking_measured_available = measuredEyStats.available && ...
    measuredEpsiStats.available;
metrics.tracking_measured_nonfinite_count = ...
    measuredEyStats.nonfinite_count + measuredEpsiStats.nonfinite_count;
metrics.tracking_measured_ey_rmse_m = measuredEyStats.rmse;
metrics.tracking_measured_ey_peak_abs_m = measuredEyStats.peak_abs;
metrics.tracking_measured_ey_p95_abs_m = measuredEyStats.p95_abs;
metrics.tracking_measured_ey_iae_m_s = measuredEyStats.iae;
metrics.tracking_measured_ey_final_m = measuredEyStats.final;
metrics.tracking_measured_ey_final_abs_m = ...
    absOrNaN(measuredEyStats.final);
metrics.tracking_measured_epsi_rmse_rad = measuredEpsiStats.rmse;
metrics.tracking_measured_epsi_peak_abs_rad = ...
    measuredEpsiStats.peak_abs;
metrics.tracking_measured_epsi_p95_abs_rad = ...
    measuredEpsiStats.p95_abs;

[settlingReached, settlingIndex] = settlingPoint( ...
    tController(scoreMask), trueEy(scoreMask), trueEpsi(scoreMask), ...
    policy.steadyEyAbsMaxM, policy.steadyEpsiAbsMaxRad, ...
    policy.steadyHoldS);
metrics.tracking_settling_reached = settlingReached;
if settlingReached
    scoredTimes = tController(scoreMask);
    scoredS = trueSStar(scoreMask);
    metrics.tracking_settling_time_s = ...
        scoredTimes(settlingIndex) - scoredTimes(1);
    metrics.tracking_settling_distance_m = max( ...
        scoredS(settlingIndex) - scoredS(1), 0);
else
    metrics.tracking_settling_time_s = NaN;
    metrics.tracking_settling_distance_m = NaN;
end

if scoringAvailable && all(isfinite(trueSStar(scoreMask)))
    scoredProgress = max(trueSStar(scoreMask));
    remainingLength = meta.path_length - meta.path_start_s;
    completion = (scoredProgress - meta.path_start_s) / remainingLength;
    metrics.tracking_path_completion_available = true;
    metrics.tracking_path_completion_fraction = ...
        min(max(completion, 0), 1);
    metrics.tracking_path_completion_percent = ...
        100 * metrics.tracking_path_completion_fraction;
else
    metrics.tracking_path_completion_available = false;
    metrics.tracking_path_completion_fraction = NaN;
    metrics.tracking_path_completion_percent = NaN;
end
metrics.tracking_path_end_reached = any(truePathEnd(scoreMask));
metrics.tracking_truth_reference_nonfinite_input_count = ...
    sum(~truthReferenceInputFinite(scoreMask));
metrics.tracking_measured_sstar_final_m = ...
    finalFiniteOrNaN(measuredSStar(scoreMask));
metrics.tracking_true_sstar_final_m = ...
    finalFiniteOrNaN(trueSStar(scoreMask));

commandRate = commandDerivative(tController, deltaCommand, ...
    policy.controllerTsS);
commandStats = strictSignalStatistics(deltaCommand(scoreMask));
commandRateStats = strictSignalStatistics(commandRate(scoreMask));
actualDeltaStats = strictContinuousSignalStatistics( ...
    tTruth(truthScoreMask), truthValues(truthScoreMask, 7));
actualDeltaDotStats = strictContinuousSignalStatistics( ...
    tTruth(truthScoreMask), truthValues(truthScoreMask, 8));

metrics.control_command_delta_available = commandStats.available;
metrics.control_command_delta_peak_abs_rad = commandStats.peak_abs;
metrics.control_command_delta_rms_rad = commandStats.rms;
metrics.control_command_delta_dot_available = commandRateStats.available;
metrics.control_command_delta_dot_peak_abs_rad_s = ...
    commandRateStats.peak_abs;
metrics.control_command_delta_dot_rms_rad_s = commandRateStats.rms;
metrics.control_actual_delta_available = actualDeltaStats.available;
metrics.control_actual_delta_peak_abs_rad = actualDeltaStats.peak_abs;
metrics.control_actual_delta_rms_rad = actualDeltaStats.rms;
metrics.control_actual_delta_dot_available = actualDeltaDotStats.available;
metrics.control_actual_delta_dot_peak_abs_rad_s = ...
    actualDeltaDotStats.peak_abs;
metrics.control_actual_delta_dot_rms_rad_s = actualDeltaDotStats.rms;
metrics.control_command_total_variation_rad = totalVariation( ...
    deltaCommand, scoreMask);
metrics.control_actual_total_variation_rad = totalVariation( ...
    truthValues(:, 7), truthScoreMask);

commandAngleSaturation = saturationStatistics( ...
    tController(scoreMask), deltaCommand(scoreMask), ...
    meta.uMax - policy.saturationAngleToleranceRad);
commandRateSaturation = saturationStatistics( ...
    tController(scoreMask), commandRate(scoreMask), ...
    meta.rateMax - policy.saturationRateToleranceRadS);
actualAngleSaturation = saturationStatistics( ...
    tTruth(truthScoreMask), truthValues(truthScoreMask, 7), ...
    meta.deltaPhysicalMax - policy.saturationAngleToleranceRad);
actualRateSaturation = saturationStatistics( ...
    tTruth(truthScoreMask), truthValues(truthScoreMask, 8), ...
    meta.physicalRateMax - policy.saturationRateToleranceRadS);
metrics = assignSaturation(metrics, ...
    'control_command_angle_saturation', commandAngleSaturation);
metrics = assignSaturation(metrics, ...
    'control_command_rate_saturation', commandRateSaturation);
metrics = assignSaturation(metrics, ...
    'control_actual_angle_saturation', actualAngleSaturation);
metrics = assignSaturation(metrics, ...
    'control_actual_rate_saturation', actualRateSaturation);
metrics.control_nonfinite_count = ...
    commandAngleSaturation.nonfinite_count + ...
    commandRateSaturation.nonfinite_count + ...
    actualAngleSaturation.nonfinite_count + ...
    actualRateSaturation.nonfinite_count;

metrics.control_command_limit_margin_rad = ...
    meta.uMax - commandStats.peak_abs;
metrics.control_command_limit_margin_deg = ...
    rad2deg(metrics.control_command_limit_margin_rad);
metrics.control_physical_delta_limit_margin_rad = ...
    meta.deltaPhysicalMax - actualDeltaStats.peak_abs;
metrics.control_physical_delta_limit_margin_deg = ...
    rad2deg(metrics.control_physical_delta_limit_margin_rad);
metrics.control_command_rate_limit_margin_rad_s = ...
    meta.rateMax - commandRateStats.peak_abs;
metrics.control_actual_rate_limit_margin_rad_s = ...
    meta.physicalRateMax - actualDeltaDotStats.peak_abs;

appliedAtController = previousSample(tApplied, appliedCommand, tController);
appliedErrorStats = strictSignalStatistics( ...
    appliedAtController(scoreMask) - deltaCommand(scoreMask));
metrics.link_command_publication_available = appliedErrorStats.available;
metrics.link_command_publication_rmse_rad = appliedErrorStats.rms;
metrics.link_command_publication_max_abs_error_rad = ...
    appliedErrorStats.peak_abs;

commandAngleViolation = violationStatistics(tController(scoreMask), ...
    abs(deltaCommand(scoreMask)) - meta.uMax, ...
    policy.constraintTolerance);
commandRateViolation = violationStatistics(tController(scoreMask), ...
    abs(commandRate(scoreMask)) - meta.rateMax, ...
    policy.constraintTolerance);
physicalAngleViolation = violationStatistics(tTruth(truthScoreMask), ...
    abs(truthValues(truthScoreMask, 7)) - meta.deltaPhysicalMax, ...
    policy.constraintTolerance);
physicalRateViolation = violationStatistics(tTruth(truthScoreMask), ...
    abs(truthValues(truthScoreMask, 8)) - meta.physicalRateMax, ...
    policy.constraintTolerance);
eySoftViolation = violationStatistics(tController(scoreMask), ...
    abs(trueEy(scoreMask)) - policy.eySoftMaxM, ...
    policy.constraintTolerance);
eyHardViolation = violationStatistics(tController(scoreMask), ...
    abs(trueEy(scoreMask)) - run.refCfg.eyMax, ...
    policy.constraintTolerance);

metrics = assignViolation(metrics, 'constraint_command_angle', ...
    commandAngleViolation, 'rad');
metrics = assignViolation(metrics, 'constraint_command_rate', ...
    commandRateViolation, 'rad_s');
metrics = assignViolation(metrics, 'constraint_physical_angle', ...
    physicalAngleViolation, 'rad');
metrics = assignViolation(metrics, 'constraint_physical_rate', ...
    physicalRateViolation, 'rad_s');
metrics = assignViolation(metrics, 'constraint_ey_soft', ...
    eySoftViolation, 'm');
metrics = assignViolation(metrics, 'constraint_ey_hard', ...
    eyHardViolation, 'm');

[controlGridViolation, controlGridMaximum] = ...
    combinedConstraintViolationGrid(tController(scoreMask), ...
    [deltaCommand(scoreMask), commandRate(scoreMask), ...
    trueEy(scoreMask), trueEy(scoreMask)], ...
    [meta.uMax, meta.rateMax, policy.eySoftMaxM, ...
    run.refCfg.eyMax], policy);
[plantGridViolation, plantGridMaximum] = ...
    combinedConstraintViolationGrid(tTruth(truthScoreMask), ...
    truthValues(truthScoreMask, [7, 8]), ...
    [meta.deltaPhysicalMax, meta.physicalRateMax], policy);
[totalViolation, totalNormalizedExcess] = ...
    combinedConstraintViolationAsync( ...
    tController(scoreMask), ...
    [deltaCommand(scoreMask), commandRate(scoreMask), ...
    trueEy(scoreMask), trueEy(scoreMask)], ...
    [meta.uMax, meta.rateMax, policy.eySoftMaxM, ...
    run.refCfg.eyMax], tTruth(truthScoreMask), ...
    truthValues(truthScoreMask, [7, 8]), ...
    [meta.deltaPhysicalMax, meta.physicalRateMax], policy);
metrics = assignViolation(metrics, 'constraint_control_grid_total', ...
    controlGridViolation, 'normalized_ratio');
metrics.constraint_control_grid_total_max_normalized_excess_ratio = ...
    controlGridMaximum;
metrics = assignViolation(metrics, 'constraint_plant_grid_total', ...
    plantGridViolation, 'normalized_ratio');
metrics.constraint_plant_grid_total_max_normalized_excess_ratio = ...
    plantGridMaximum;
metrics = assignViolation(metrics, 'constraint_total', ...
    totalViolation, 'normalized_ratio');
metrics.constraint_total_max_normalized_excess_ratio = ...
    totalNormalizedExcess;

beta = atan2(truthValues(truthScoreMask, 5), ...
    truthValues(truthScoreMask, 4));
betaStats = strictContinuousSignalStatistics( ...
    tTruth(truthScoreMask), beta);
yawRateStats = strictContinuousSignalStatistics( ...
    tTruth(truthScoreMask), truthValues(truthScoreMask, 6));
lateralAccelerationStats = strictContinuousSignalStatistics( ...
    tTruth(truthScoreMask), truthValues(truthScoreMask, 30));
alphaEffectiveStats = strictSignalStatistics( ...
    truthValues(truthScoreMask, 13:16));
metrics.safety_beta_available = betaStats.available;
metrics.safety_beta_peak_abs_rad = betaStats.peak_abs;
metrics.safety_beta_rms_rad = betaStats.rms;
metrics.safety_yaw_rate_available = yawRateStats.available;
metrics.safety_yaw_rate_peak_abs_rad_s = yawRateStats.peak_abs;
metrics.safety_yaw_rate_rms_rad_s = yawRateStats.rms;
metrics.safety_lateral_acceleration_available = ...
    lateralAccelerationStats.available;
metrics.safety_lateral_acceleration_peak_abs_m_s2 = ...
    lateralAccelerationStats.peak_abs;
metrics.safety_lateral_acceleration_rms_m_s2 = ...
    lateralAccelerationStats.rms;
metrics.safety_tire_slip_angle_available = alphaEffectiveStats.available;
metrics.safety_tire_slip_angle_peak_abs_rad = ...
    alphaEffectiveStats.peak_abs;

fz = truthValues(truthScoreMask, 17:20);
fx = truthValues(truthScoreMask, 21:24);
fy = truthValues(truthScoreMask, 25:28);
[minimumFz, minimumFzAvailable, fzNonfiniteCount] = strictMinimum(fz);
metrics.safety_min_fz_available = minimumFzAvailable;
metrics.safety_min_fz_n = minimumFz;
metrics.safety_min_fz_nonfinite_count = fzNonfiniteCount;

muMinimum = min(meta.mu_x, meta.mu_y);
tireDenominator = muMinimum .* fz;
tireUtilization = hypot(fx, fy) ./ tireDenominator;
tireUtilizationInvalid = ~isfinite(tireUtilization) | ...
    tireDenominator <= 0;
metrics.safety_tire_utilization_nonfinite_count = ...
    sum(tireUtilizationInvalid(:));
if ~isempty(tireUtilization) && ~any(tireUtilizationInvalid(:))
    metrics.safety_tire_utilization_available = true;
    metrics.safety_tire_utilization_max_ratio = ...
        max(tireUtilization(:));
    metrics.safety_tire_utilization_p95_ratio = ...
        percentile(tireUtilization(:), 95);
else
    metrics.safety_tire_utilization_available = false;
    metrics.safety_tire_utilization_max_ratio = NaN;
    metrics.safety_tire_utilization_p95_ratio = NaN;
end

plantValidScored = truthValues(truthScoreMask, 31);
plantInvalidScored = ~isfinite(plantValidScored) | ...
    plantValidScored <= 0.5;
plantInvalidStats = flagStatistics(tTruth(truthScoreMask), ...
    plantInvalidScored);
metrics.plant_valid_available = ~isempty(plantValidScored) && ...
    all(isfinite(plantValidScored));
metrics.plant_valid_fraction = oneMinusFraction(plantInvalidStats);
metrics.plant_invalid_sample_count = plantInvalidStats.sample_count;
metrics.plant_invalid_episode_count = plantInvalidStats.episode_count;
metrics.plant_invalid_duration_s = plantInvalidStats.duration_s;
metrics.plant_first_invalid_time_s = firstFlagTime(tTruth, ...
    ~isfinite(truthValues(:, 31)) | truthValues(:, 31) <= 0.5, ...
    scoreStartTime);
metrics.plant_first_invalid_time_s = finiteOrNaN( ...
    metrics.plant_first_invalid_time_s);

implicitStats = strictDistribution(truthValues(truthScoreMask, 32));
metrics.plant_implicit_residual_available = implicitStats.available;
metrics.plant_implicit_residual_nonfinite_count = ...
    implicitStats.nonfinite_count;
metrics.plant_implicit_residual_median_m_s2 = implicitStats.median;
metrics.plant_implicit_residual_p95_m_s2 = implicitStats.p95;
metrics.plant_implicit_residual_max_m_s2 = implicitStats.maximum;
implicitIterationStats = strictDistribution( ...
    truthValues(truthScoreMask, 33));
metrics.plant_implicit_iterations_available = ...
    implicitIterationStats.available;
metrics.plant_implicit_iterations_p95 = implicitIterationStats.p95;
metrics.plant_implicit_iterations_max = implicitIterationStats.maximum;
metrics.safety_truth_nonfinite_count = ...
    sum(~isfinite(truthValues(truthScoreMask, :)), 'all');

attemptMask = scoreMask & isfinite(sensorEnable) & ...
    sensorEnable > 0.5 & isfinite(controllerRefValid) & ...
    controllerRefValid > 0.5;
attemptExitflag = exitflag(attemptMask);
metrics.solver_attempt_count = sum(attemptMask);
metrics.solver_exitflag_success_count = sum(attemptExitflag == 1);
metrics.solver_exitflag_zero_count = sum(attemptExitflag == 0);
metrics.solver_exitflag_negative_count = sum(attemptExitflag < 0);
metrics.solver_exitflag_positive_other_count = ...
    sum(attemptExitflag > 1);
metrics.solver_exitflag_nonfinite_count = ...
    sum(~isfinite(attemptExitflag));
[exitflagValues, ~, exitflagGroup] = unique( ...
    attemptExitflag(isfinite(attemptExitflag)));
metrics.solver_exitflag_values = exitflagValues(:).';
if isempty(exitflagValues)
    metrics.solver_exitflag_counts = zeros(1, 0);
else
    metrics.solver_exitflag_counts = accumarray(exitflagGroup, 1, ...
        [numel(exitflagValues), 1]).';
end
metrics.solver_success_fraction = safeFraction( ...
    metrics.solver_exitflag_success_count, metrics.solver_attempt_count);

iterationStats = strictDistribution(qpIterations(attemptMask));
coreTimeStats = strictDistribution(coreTime(attemptMask));
quadprogTimeStats = strictDistribution(quadprogTime(attemptMask));
metrics.solver_iterations_available = iterationStats.available;
metrics.solver_iterations_nonfinite_count = ...
    iterationStats.nonfinite_count;
metrics.solver_iterations_median = iterationStats.median;
metrics.solver_iterations_p95 = iterationStats.p95;
metrics.solver_iterations_max = iterationStats.maximum;
metrics.solver_core_time_available = coreTimeStats.available;
metrics.solver_core_time_nonfinite_count = coreTimeStats.nonfinite_count;
metrics.solver_core_time_mean_s = coreTimeStats.mean;
metrics.solver_core_time_median_s = coreTimeStats.median;
metrics.solver_core_time_p95_s = coreTimeStats.p95;
metrics.solver_core_time_max_s = coreTimeStats.maximum;
metrics.solver_quadprog_time_available = quadprogTimeStats.available;
metrics.solver_quadprog_time_nonfinite_count = ...
    quadprogTimeStats.nonfinite_count;
metrics.solver_quadprog_time_mean_s = quadprogTimeStats.mean;
metrics.solver_quadprog_time_median_s = quadprogTimeStats.median;
metrics.solver_quadprog_time_p95_s = quadprogTimeStats.p95;
metrics.solver_quadprog_time_max_s = quadprogTimeStats.maximum;
metrics.solver_core_budget_s = meta.budgetSeconds;
metrics.solver_core_deadline_exceed_count = sum( ...
    isfinite(coreTime(attemptMask)) & ...
    coreTime(attemptMask) > meta.budgetSeconds);
metrics.solver_core_deadline_exceed_fraction = safeFraction( ...
    metrics.solver_core_deadline_exceed_count, ...
    metrics.solver_attempt_count);
metrics.solver_iteration_limit_hit_count = sum( ...
    iterationLimitHit(attemptMask) > 0.5 | ...
    ~isfinite(iterationLimitHit(attemptMask)));
metrics.solver_iteration_limit_headroom = ...
    policy.solverMaxIterations - iterationStats.maximum;

attemptFallback = fallbackCode(attemptMask);
metrics.solver_fallback_shift_count = sum(attemptFallback == 1);
metrics.solver_fallback_ramp_count = sum(attemptFallback == 2);
metrics.solver_fallback_other_count = sum(isfinite(attemptFallback) & ...
    ~ismember(attemptFallback, [0, 1, 2]));
metrics.solver_fallback_nonfinite_count = ...
    sum(~isfinite(attemptFallback));
metrics.solver_fallback_total_count = sum(attemptFallback > 0) + ...
    metrics.solver_fallback_nonfinite_count;
metrics.solver_fallback_fraction = safeFraction( ...
    metrics.solver_fallback_total_count, metrics.solver_attempt_count);
metrics.solver_controller_fault_count = sum( ...
    controllerFault(scoreMask) > 0.5 | ...
    ~isfinite(controllerFault(scoreMask)));
metrics.solver_fail_count_peak = strictMaximum(failCount(scoreMask));

attemptMode = nlMode(attemptMask);
metrics.solver_mode_invalid_count = sum(~isfinite(attemptMode) | ...
    ~ismember(attemptMode, [0, 1]));
if isempty(attemptMode) || metrics.solver_mode_invalid_count > 0
    metrics.solver_mode_available = false;
    metrics.solver_ltv_fraction = NaN;
    metrics.solver_nl_fraction = NaN;
    metrics.solver_mode_switch_count = NaN;
else
    metrics.solver_mode_available = true;
    metrics.solver_ltv_fraction = mean(attemptMode < 0.5);
    metrics.solver_nl_fraction = mean(attemptMode > 0.5);
    metrics.solver_mode_switch_count = sum(diff(attemptMode > 0.5) ~= 0);
end

attemptCache = terminalCacheStatus(attemptMask);
metrics.dare_cache_hit_count = sum(attemptCache == 1);
metrics.dare_cache_miss_count = sum(attemptCache == 0);
metrics.dare_cache_invalid_count = sum(~isfinite(attemptCache) | ...
    ~ismember(attemptCache, [0, 1]));
metrics.dare_cache_decision_count = metrics.dare_cache_hit_count + ...
    metrics.dare_cache_miss_count;
metrics.dare_cache_hit_fraction_available = ...
    metrics.dare_cache_decision_count > 0;
metrics.dare_cache_hit_fraction = safeFraction( ...
    metrics.dare_cache_hit_count, metrics.dare_cache_decision_count);

if isfield(run.controller, 'endToEndTime')
    endToEnd = vectorColumn(run.controller.endToEndTime, ...
        numel(run.controller.t), 'controller.endToEndTime');
    [~, endToEnd, ~] = canonicalSeries(run.controller.t, ...
        endToEnd, 1, 'controller.endToEndTime');
    endToEndStats = strictDistribution(endToEnd(attemptMask));
    metrics.solver_fixed_end_to_end_time_available = ...
        endToEndStats.available;
    metrics.solver_fixed_end_to_end_time_p95_s = endToEndStats.p95;
    metrics.solver_fixed_end_to_end_time_max_s = endToEndStats.maximum;
    metrics.solver_fixed_end_to_end_time_nonfinite_count = ...
        endToEndStats.nonfinite_count;
else
    metrics.solver_fixed_end_to_end_time_available = false;
    metrics.solver_fixed_end_to_end_time_p95_s = NaN;
    metrics.solver_fixed_end_to_end_time_max_s = NaN;
    metrics.solver_fixed_end_to_end_time_nonfinite_count = NaN;
end

logicalControllerMask = tController <= timeLimit + ...
    policy.timeComparisonToleranceS;
sensorUnavailable = ~isfinite(sensorEnable(logicalControllerMask)) | ...
    sensorEnable(logicalControllerMask) <= 0.5;
sensorHealth = flagStatistics(tController(logicalControllerMask), ...
    sensorUnavailable);
metrics.link_sensor_enable_available = ...
    any(logicalControllerMask) && ...
    all(isfinite(sensorEnable(logicalControllerMask)));
metrics.link_sensor_enable_fraction = oneMinusFraction(sensorHealth);
metrics.link_sensor_invalid_sample_count = sensorHealth.sample_count;
metrics.link_sensor_invalid_episode_count = sensorHealth.episode_count;
metrics.link_sensor_invalid_duration_s = sensorHealth.duration_s;
metrics.link_sensor_first_enable_time_s = firstFlagTime(tController, ...
    isfinite(sensorEnable) & sensorEnable > 0.5, tController(1));
metrics.link_sensor_first_enable_time_s = finiteOrNaN( ...
    metrics.link_sensor_first_enable_time_s);

referenceEvaluationMask = logicalControllerMask & ...
    isfinite(sensorEnable) & sensorEnable > 0.5;
referenceUnavailable = logicalControllerMask & ...
    (~isfinite(controllerRefValid) | controllerRefValid <= 0.5);
referenceInvalidEvaluated = referenceEvaluationMask & ...
    referenceUnavailable;
referenceHealth = flagStatistics(tController(logicalControllerMask), ...
    referenceInvalidEvaluated(logicalControllerMask));
metrics.link_reference_valid_available = ...
    any(referenceEvaluationMask) && ...
    all(isfinite(controllerRefValid(referenceEvaluationMask)));
metrics.link_reference_evaluated_sample_count = ...
    sum(referenceEvaluationMask);
if metrics.link_reference_valid_available
    metrics.link_reference_valid_fraction = mean( ...
        controllerRefValid(referenceEvaluationMask) > 0.5);
else
    metrics.link_reference_valid_fraction = NaN;
end
metrics.link_reference_invalid_sample_count = ...
    referenceHealth.sample_count;
metrics.link_reference_invalid_episode_count = ...
    referenceHealth.episode_count;
metrics.link_reference_invalid_duration_s = referenceHealth.duration_s;
metrics.link_reference_first_invalid_time_s = firstFlagTime( ...
    tController, referenceInvalidEvaluated, ...
    tController(1));
metrics.link_reference_first_invalid_time_s = finiteOrNaN( ...
    metrics.link_reference_first_invalid_time_s);

sensorAgeStats = strictDistribution(sensorValues(sensorScoreMask, 12));
metrics.link_gnss_age_available = sensorAgeStats.available;
metrics.link_gnss_age_nonfinite_count = sensorAgeStats.nonfinite_count;
metrics.link_gnss_age_median_s = sensorAgeStats.median;
metrics.link_gnss_age_p95_s = sensorAgeStats.p95;
metrics.link_gnss_age_max_s = sensorAgeStats.maximum;
controllerDt = diff(tController(logicalControllerMask));
metrics.link_controller_tick_gap_count = sum( ...
    controllerDt > policy.controllerTsS + ...
    policy.timeComparisonToleranceS);
metrics.link_controller_tick_max_abs_period_error_s = ...
    maximumOrNaN(abs(controllerDt - policy.controllerTsS));
metrics.link_truth_path_end_count = sum(truePathEnd(scoreMask));
metrics.truth_leakage_runtime_metric_available = false;

normalEnd = metrics.tracking_path_end_reached && ...
    (scoreEndReason == "PATH_END" || scoreEndReason == "TIME_LIMIT");
solverFailureObserved = metrics.solver_exitflag_success_count < ...
    metrics.solver_attempt_count || ...
    metrics.solver_fallback_total_count > 0;
runStatusFailureObserved = ~strcmpi(string(meta.run_status), "COMPLETED");
dataFailureObserved = ~scoringAvailable || ...
    metrics.tracking_true_nonfinite_count > 0 || ...
    metrics.safety_truth_nonfinite_count > 0 || ...
    metrics.control_nonfinite_count > 0;
metrics.failure_occurred = ~normalEnd || solverFailureObserved || ...
    runStatusFailureObserved || dataFailureObserved || ...
    metrics.plant_invalid_sample_count > 0;
if ~normalEnd
    if scoreEndReason == "TIME_LIMIT" && ...
            metrics.run_log_ended_before_requested
        metrics.failure_primary_reason = "LOG_ENDED_EARLY";
    elseif scoreEndReason == "TIME_LIMIT" && ...
            runnerLogicalEndReason == "PATH_END_REACHED"
        % The controller/reference chain declared path_end, but the
        % independently reconstructed Truth control point had not crossed
        % the exact endpoint. Keep this conservative endpoint-consistency
        % failure; only correct the formerly misleading log-truncation
        % label.
        metrics.failure_primary_reason = ...
            "TRUTH_INCOMPLETE_AT_CONTROLLER_PATH_END";
    elseif scoreEndReason == "TIME_LIMIT"
        metrics.failure_primary_reason = ...
            "PATH_INCOMPLETE_AT_TIME_LIMIT";
    else
        metrics.failure_primary_reason = scoreEndReason;
    end
elseif solverFailureObserved
    metrics.failure_primary_reason = "SOLVER_FAILURE_OR_FALLBACK";
elseif runStatusFailureObserved
    metrics.failure_primary_reason = "RUN_STATUS_NOT_COMPLETED";
elseif dataFailureObserved
    metrics.failure_primary_reason = "NONFINITE_OR_MISSING_DATA";
elseif metrics.plant_invalid_sample_count > 0
    metrics.failure_primary_reason = "PLANT_INVALID";
else
    metrics.failure_primary_reason = "NONE";
end

% Stable, deliberately small aliases used by characterization drivers.
% The complete audit record above remains authoritative.
if metrics.failure_occurred
    metrics.outcome_status = "FAILURE";
else
    metrics.outcome_status = "SUCCESS";
end
metrics.result_failure = metrics.failure_occurred;
metrics.path_completed = metrics.tracking_path_end_reached;
metrics.truth_ey_rmse_m = metrics.tracking_true_ey_rmse_m;
metrics.tire_utilization_max = ...
    metrics.safety_tire_utilization_max_ratio;
metrics.command_margin_min_rad = ...
    metrics.control_command_limit_margin_rad;
metrics.solver_time_median = metrics.solver_core_time_median_s;
metrics.solver_time_p95 = metrics.solver_core_time_p95_s;
metrics.solver_time_max = metrics.solver_core_time_max_s;
metrics.ltv_mode_ratio = metrics.solver_ltv_fraction;
metrics.nl_mode_ratio = metrics.solver_nl_fraction;
metrics.fallback_ratio = metrics.solver_fallback_fraction;
if endpointCompletionEnabled
    metrics = applyEndpointCompletionPolicy(metrics, run, meta, policy, ...
        tController, controllerDiag, tTruth, truthValues, tSensor, ...
        sensorValues, tApplied, appliedCommand, availableLogEnd, ...
        measuredSStar, trueSStar, truePathEnd, trueEy, ...
        truthReferenceInputFinite, controllerRefValid, sensorEnable, ...
        exitflag, coreTime, controllerFault, deltaCommand, commandRate, ...
        qpIterations, iterationLimitHit, fallbackCode, truthAtController, ...
        appliedAtController);
end
schemaInfo = pfcs_metrics_schema_info(metrics);
if endpointCompletionEnabled
    expectedSchema = "PFCS_METRICS_V4";
    expectedFieldCount = 327;
else
    expectedSchema = "PFCS_METRICS_V3";
    expectedFieldCount = 299;
end
if ~schemaInfo.write_allowed || ...
        schemaInfo.schema_version ~= expectedSchema || ...
        schemaInfo.field_count ~= expectedFieldCount
    error('PFCS:Metrics:OutputSchema', ...
        ['PFCS metrics output must use the selected %s/%d-field ' ...
         'shape.'], expectedSchema, expectedFieldCount);
end
end

function metrics = applyEndpointCompletionPolicy(metrics, run, meta, ...
        policy, tController, controllerDiag, tTruth, truthValues, ...
        tSensor, sensorValues, tApplied, appliedCommand, availableLogEnd, ...
        measuredSStar, trueSStar, truePathEnd, trueEy, ...
        truthReferenceInputFinite, controllerRefValid, sensorEnable, ...
        exitflag, coreTime, controllerFault, deltaCommand, commandRate, ...
        qpIterations, iterationLimitHit, fallbackCode, truthAtController, ...
        appliedAtController)
strictPathCompleted = logical(metrics.path_completed);
strictResultFailure = logical(metrics.result_failure);
strictOutcomeStatus = string(metrics.outcome_status);
strictFailurePrimaryReason = string(metrics.failure_primary_reason);

runnerPathEndReached = false;
controllerPathEndTime = NaN;
if isfield(run, 'termination') && isstruct(run.termination) && ...
        isscalar(run.termination)
    if isfield(run.termination, 'path_end_reached') && ...
            isscalar(run.termination.path_end_reached) && ...
            (islogical(run.termination.path_end_reached) || ...
            (isnumeric(run.termination.path_end_reached) && ...
            isreal(run.termination.path_end_reached) && ...
            isfinite(run.termination.path_end_reached) && ...
            ismember(run.termination.path_end_reached, [0, 1])))
        runnerPathEndReached = logical( ...
            run.termination.path_end_reached);
    end
    if isfield(run.termination, 'path_end_time_s') && ...
            isnumeric(run.termination.path_end_time_s) && ...
            isreal(run.termination.path_end_time_s) && ...
            isscalar(run.termination.path_end_time_s)
        controllerPathEndTime = double( ...
            run.termination.path_end_time_s);
    end
end

sensorAtController = previousSampleColumns( ...
    tSensor, sensorValues, tController);
controllerEssential = [measuredSStar, controllerRefValid, exitflag, ...
    coreTime, controllerFault, sensorEnable, deltaCommand, ...
    qpIterations, iterationLimitHit, fallbackCode, commandRate, ...
    trueEy, trueSStar, truthAtController, sensorAtController, ...
    appliedAtController];

completionData.controller_time_s = tController;
completionData.truth_time_s = tTruth;
completionData.sensor_time_s = tSensor;
completionData.applied_time_s = tApplied;
completionData.controller_path_end_time_s = controllerPathEndTime;
completionData.available_log_end_time_s = availableLogEnd;
completionData.runner_path_end_reached = runnerPathEndReached;
completionData.strict_path_completed = strictPathCompleted;
completionData.truth_path_end_at_controller = truePathEnd;
completionData.measured_sstar_m = measuredSStar;
completionData.truth_sstar_m = trueSStar;
completionData.controller_guard_solver_failure = ...
    ~isfinite(exitflag) | exitflag ~= 1 | ...
    ~isfinite(coreTime) | coreTime > meta.budgetSeconds | ...
    ~isfinite(iterationLimitHit) | iterationLimitHit > 0.5;
completionData.controller_guard_fallback = ...
    ~isfinite(fallbackCode) | fallbackCode ~= 0;
completionData.controller_guard_controller_fault = ...
    ~isfinite(controllerFault) | controllerFault > 0.5;
completionData.controller_guard_constraint_violation = ...
    finiteExcess(abs(deltaCommand) - meta.uMax, ...
    policy.constraintTolerance) | ...
    finiteExcess(abs(commandRate) - meta.rateMax, ...
    policy.constraintTolerance) | ...
    finiteExcess(abs(trueEy) - policy.eySoftMaxM, ...
    policy.constraintTolerance) | ...
    finiteExcess(abs(trueEy) - run.refCfg.eyMax, ...
    policy.constraintTolerance) | ...
    finiteExcess(abs(truthAtController(:, 7)) - ...
    meta.deltaPhysicalMax, policy.constraintTolerance) | ...
    finiteExcess(abs(truthAtController(:, 8)) - ...
    meta.physicalRateMax, policy.constraintTolerance);
completionData.controller_guard_plant_invalid = ...
    ~isfinite(truthAtController(:, 31)) | ...
    truthAtController(:, 31) <= 0.5;
completionData.controller_guard_data_invalid = ...
    any(~isfinite(controllerEssential), 2) | ...
    ~logical(truthReferenceInputFinite);
completionData.controller_guard_link_invalid = ...
    ~isfinite(controllerRefValid) | controllerRefValid <= 0.5 | ...
    ~isfinite(sensorEnable) | sensorEnable <= 0.5 | ...
    ~isfinite(sensorAtController(:, 1)) | ...
    sensorAtController(:, 1) <= 0.5;
completionData.truth_guard_constraint_violation = ...
    finiteExcess(abs(truthValues(:, 7)) - meta.deltaPhysicalMax, ...
    policy.constraintTolerance) | ...
    finiteExcess(abs(truthValues(:, 8)) - meta.physicalRateMax, ...
    policy.constraintTolerance);
completionData.truth_guard_plant_invalid = ...
    ~isfinite(truthValues(:, 31)) | truthValues(:, 31) <= 0.5;
completionData.truth_guard_data_invalid = ...
    any(~isfinite(truthValues), 2);
completionData.sensor_guard_data_invalid = ...
    any(~isfinite(sensorValues), 2);
completionData.sensor_guard_link_invalid = ...
    ~isfinite(sensorValues(:, 1)) | sensorValues(:, 1) <= 0.5;
completionData.applied_guard_data_invalid = ~isfinite(appliedCommand);

completionPolicy.completionPolicyId = ...
    "PFCS_ENDPOINT_COMPLETION_POLICY_ONE_TICK_V1";
completionPolicy.completionMaxGraceControllerTicks = ...
    policy.completionMaxGraceControllerTicks;
completionPolicy.completionRequireSafeGrace = ...
    policy.completionRequireSafeGrace;
completionPolicy.controllerTsS = policy.controllerTsS;
completionPolicy.timeComparisonToleranceS = ...
    policy.timeComparisonToleranceS;
completion = pfcs_classify_endpoint_completion( ...
    completionData, completionPolicy);

completionFieldNames = { ...
    'completion_policy_id', 'completion_status', ...
    'completion_failure_reason', 'completion_available', ...
    'completion_path_completed', ...
    'completion_truth_path_end_at_anchor', ...
    'completion_truth_path_end_at_confirmation', ...
    'completion_grace_used', 'completion_guard_evaluated', ...
    'completion_guard_passed', 'completion_anchor_time_s', ...
    'completion_confirmation_time_s', ...
    'completion_confirmation_delay_s', ...
    'completion_confirmation_tick_count', ...
    'completion_measured_sstar_at_anchor_m', ...
    'completion_truth_sstar_at_anchor_m', ...
    'completion_truth_sstar_at_confirmation_m', ...
    'completion_guard_solver_failure_count', ...
    'completion_guard_fallback_count', ...
    'completion_guard_controller_fault_count', ...
    'completion_guard_constraint_violation_count', ...
    'completion_guard_plant_invalid_sample_count', ...
    'completion_guard_data_invalid_sample_count', ...
    'completion_guard_link_invalid_sample_count'};
for i = 1:numel(completionFieldNames)
    name = completionFieldNames{i};
    metrics.(name) = completion.(name);
end
metrics.strict_path_completed = strictPathCompleted;
metrics.strict_result_failure = strictResultFailure;
metrics.strict_outcome_status = strictOutcomeStatus;
metrics.strict_failure_primary_reason = strictFailurePrimaryReason;

independentFailureReason = endpointIndependentFailureReason(metrics, meta);
if strlength(independentFailureReason) > 0
    metrics.failure_occurred = true;
    metrics.failure_primary_reason = independentFailureReason;
elseif strictResultFailure && strictFailurePrimaryReason ~= ...
        "TRUTH_INCOMPLETE_AT_CONTROLLER_PATH_END"
    metrics.failure_occurred = true;
    metrics.failure_primary_reason = strictFailurePrimaryReason;
elseif ~completion.completion_path_completed
    metrics.failure_occurred = true;
    metrics.failure_primary_reason = completion.completion_failure_reason;
else
    metrics.failure_occurred = false;
    metrics.failure_primary_reason = "NONE";
end
metrics.result_failure = metrics.failure_occurred;
metrics.path_completed = completion.completion_path_completed;
if metrics.failure_occurred
    metrics.outcome_status = "FAILURE";
else
    metrics.outcome_status = "SUCCESS";
end
end

function reason = endpointIndependentFailureReason(metrics, meta)
solverFailureObserved = metrics.solver_exitflag_success_count < ...
    metrics.solver_attempt_count || ...
    metrics.solver_fallback_total_count > 0;
runStatusFailureObserved = ~strcmpi(string(meta.run_status), "COMPLETED");
dataFailureObserved = ~metrics.scoring_available || ...
    metrics.tracking_true_nonfinite_count > 0 || ...
    metrics.safety_truth_nonfinite_count > 0 || ...
    metrics.control_nonfinite_count > 0;
if solverFailureObserved
    reason = "SOLVER_FAILURE_OR_FALLBACK";
elseif runStatusFailureObserved
    reason = "RUN_STATUS_NOT_COMPLETED";
elseif dataFailureObserved
    reason = "NONFINITE_OR_MISSING_DATA";
elseif metrics.plant_invalid_sample_count > 0
    reason = "PLANT_INVALID";
else
    reason = "";
end
end

function flag = finiteExcess(signedExcess, tolerance)
flag = isfinite(signedExcess) & signedExcess > tolerance;
end

function [policy, endpointCompletionEnabled] = normalizePolicy(userPolicy)
defaults.id = "PFCS_METRICS_POLICY_EXPLORATORY_V1";
defaults.steadyEyAbsMaxM = 0.10;
defaults.steadyEpsiAbsMaxRad = deg2rad(2.0);
defaults.steadyHoldS = 2.0;
defaults.eySoftMaxM = 1.5;
defaults.controllerTsS = 0.1;
defaults.solverMaxIterations = 200;
defaults.constraintTolerance = 1.0e-9;
defaults.saturationAngleToleranceRad = 1.0e-6;
defaults.saturationRateToleranceRadS = 1.0e-6;
defaults.timeComparisonToleranceS = 1.0e-9;
defaults.includeTerminalSample = true;

if ~isstruct(userPolicy) || ~isscalar(userPolicy)
    error('PFCS:Metrics:PolicyType', ...
        'policy must be an empty value or a scalar struct.');
end
endpointCompletionEnabled = false;
if isfield(userPolicy, 'id') && ...
        string(userPolicy.id) == "PFCS_METRICS_POLICY_EXPLORATORY_V2"
    endpointCompletionEnabled = true;
    defaults.id = "PFCS_METRICS_POLICY_EXPLORATORY_V2";
    defaults.performanceScoringWindowRule = ...
        "UNCHANGED_EXPLORATORY_V1";
    defaults.completionAnchorRule = ...
        "RUNNER_CONTROLLER_PATH_END_TICK";
    defaults.completionTruthAlignmentRule = ...
        "INTERPOLATED_TRUTH_AT_CONTROLLER_TICKS";
    defaults.completionMaxGraceControllerTicks = 1;
    defaults.completionRequireSafeGrace = true;
end
defaultNames = fieldnames(defaults);
userNames = fieldnames(userPolicy);
unknown = setdiff(userNames, defaultNames);
if ~isempty(unknown)
    error('PFCS:Metrics:UnknownPolicyField', ...
        'Unknown policy field "%s".', unknown{1});
end
policy = defaults;
for i = 1:numel(userNames)
    policy.(userNames{i}) = userPolicy.(userNames{i});
end

positiveFields = {'steadyEyAbsMaxM', 'steadyEpsiAbsMaxRad', ...
    'steadyHoldS', 'eySoftMaxM', 'controllerTsS', ...
    'solverMaxIterations'};
for i = 1:numel(positiveFields)
    value = policy.(positiveFields{i});
    if ~isscalar(value) || ~isfinite(value) || value <= 0
        error('PFCS:Metrics:PolicyValue', ...
            'policy.%s must be a finite positive scalar.', ...
            positiveFields{i});
    end
end
nonnegativeFields = {'constraintTolerance', ...
    'saturationAngleToleranceRad', ...
    'saturationRateToleranceRadS', 'timeComparisonToleranceS'};
for i = 1:numel(nonnegativeFields)
    value = policy.(nonnegativeFields{i});
    if ~isscalar(value) || ~isfinite(value) || value < 0
        error('PFCS:Metrics:PolicyValue', ...
            'policy.%s must be a finite nonnegative scalar.', ...
            nonnegativeFields{i});
    end
end
if ~isscalar(policy.includeTerminalSample) || ...
        ~(islogical(policy.includeTerminalSample) || ...
        isnumeric(policy.includeTerminalSample))
    error('PFCS:Metrics:PolicyValue', ...
        'policy.includeTerminalSample must be a logical scalar.');
end
policy.includeTerminalSample = logical(policy.includeTerminalSample);
policy.id = string(policy.id);
if ~isscalar(policy.id) || ismissing(policy.id) || strlength(policy.id) == 0
    error('PFCS:Metrics:PolicyId', ...
        'policy.id must be a nonempty string scalar.');
end
if policy.solverMaxIterations ~= fix(policy.solverMaxIterations)
    error('PFCS:Metrics:PolicyValue', ...
        'policy.solverMaxIterations must be a positive integer.');
end
if endpointCompletionEnabled
    policy.performanceScoringWindowRule = string( ...
        policy.performanceScoringWindowRule);
    policy.completionAnchorRule = string(policy.completionAnchorRule);
    policy.completionTruthAlignmentRule = string( ...
        policy.completionTruthAlignmentRule);
    if policy.performanceScoringWindowRule ~= ...
            "UNCHANGED_EXPLORATORY_V1" || ...
            policy.completionAnchorRule ~= ...
            "RUNNER_CONTROLLER_PATH_END_TICK" || ...
            policy.completionTruthAlignmentRule ~= ...
            "INTERPOLATED_TRUTH_AT_CONTROLLER_TICKS"
        error('PFCS:Metrics:PolicyValue', ...
            'The reviewed endpoint policy rules cannot be changed.');
    end
    if ~isnumeric(policy.completionMaxGraceControllerTicks) || ...
            ~isreal(policy.completionMaxGraceControllerTicks) || ...
            ~isscalar(policy.completionMaxGraceControllerTicks) || ...
            ~isfinite(policy.completionMaxGraceControllerTicks) || ...
            policy.completionMaxGraceControllerTicks ~= 1
        error('PFCS:Metrics:PolicyValue', ...
            'The endpoint policy requires exactly one grace tick.');
    end
    if ~isscalar(policy.completionRequireSafeGrace) || ...
            ~(islogical(policy.completionRequireSafeGrace) || ...
            (isnumeric(policy.completionRequireSafeGrace) && ...
            isreal(policy.completionRequireSafeGrace) && ...
            isfinite(policy.completionRequireSafeGrace) && ...
            ismember(policy.completionRequireSafeGrace, [0, 1]))) || ...
            ~logical(policy.completionRequireSafeGrace)
        error('PFCS:Metrics:PolicyValue', ...
            'The endpoint confirmation health guard cannot be disabled.');
    end
    policy.completionRequireSafeGrace = true;
end
end

function run = normalizeRunSchema(run)
if ~isstruct(run) || ~isscalar(run)
    error('PFCS:Metrics:RunType', 'run must be a scalar struct.');
end
schemaInfo.log_layout = "TOP_LEVEL";
schemaInfo.refcfg_source = "RUN_REFCFG";
schemaInfo.analysis_meta_source = "RUN_META";
logNames = {'controller', 'truth', 'sensor', 'applied'};
if isfield(run, 'logs')
    if ~isstruct(run.logs) || ~isscalar(run.logs)
        error('PFCS:Metrics:LogsType', ...
            'run.logs must be a scalar struct when provided.');
    end
    schemaInfo.log_layout = "RUN_LOGS";
    for i = 1:numel(logNames)
        name = logNames{i};
        topLevelPresent = isfield(run, name);
        nestedPresent = isfield(run.logs, name);
        if topLevelPresent && nestedPresent
            if ~isequaln(run.(name), run.logs.(name))
                error('PFCS:Metrics:ConflictingLogSchema', ...
                    ['run.%s and run.logs.%s are both present but ' ...
                    'differ; provide one unambiguous log source.'], ...
                    name, name);
            end
        elseif nestedPresent
            run.(name) = run.logs.(name);
        end
    end
end

if isfield(run, 'controller')
    run.controller = aliasNumericLogField(run.controller, ...
        'diag30', 'values', 30, 'controller');
end
if isfield(run, 'truth')
    run.truth = aliasNumericLogField(run.truth, ...
        'values43', 'values', 43, 'truth');
end
if isfield(run, 'sensor')
    run.sensor = aliasNumericLogField(run.sensor, ...
        'values12', 'values', 12, 'sensor');
end
if isfield(run, 'applied')
    run.applied = aliasNumericLogField(run.applied, ...
        'deltaCmd', 'values', 1, 'applied');
end

if ~isfield(run, 'refCfg')
    run.refCfg = verifiedReferenceConfigFallback(run);
    schemaInfo.refcfg_source = ...
        "CURRENT_REFERENCE_CONFIG_VERIFIED_AGAINST_RUN";
end

if isfield(run, 'analysis_meta')
    schemaInfo.analysis_meta_source = "RUN_ANALYSIS_META";
elseif isfield(run, 'meta') && isstruct(run.meta) && ...
        isscalar(run.meta) && isfield(run.meta, 'analysis_meta')
    schemaInfo.analysis_meta_source = "RUN_META_ANALYSIS_META";
end
run.metricsSchemaInfo = schemaInfo;
end

function channel = aliasNumericLogField(channel, canonicalName, ...
        runnerName, width, label)
if ~isstruct(channel) || ~isscalar(channel)
    error('PFCS:Metrics:SchemaType', ...
        'run.%s must be a scalar struct.', label);
end
canonicalPresent = isfield(channel, canonicalName);
runnerPresent = isfield(channel, runnerName);
if canonicalPresent && runnerPresent
    if ~isequaln(channel.(canonicalName), channel.(runnerName))
        error('PFCS:Metrics:ConflictingLogField', ...
            'run.%s.%s and run.%s.%s differ.', ...
            label, canonicalName, label, runnerName);
    end
elseif runnerPresent
    channel.(canonicalName) = channel.(runnerName);
end
if isfield(channel, canonicalName)
    values = channel.(canonicalName);
    if ~isnumeric(values) || ~isreal(values) || ...
            (~isempty(values) && size(values, 2) ~= width)
        error('PFCS:Metrics:LogWidth', ...
            'run.%s.%s must have exactly %d column(s).', ...
            label, canonicalName, width);
    end
end
end

function refCfg = verifiedReferenceConfigFallback(run)
if ~isfield(run, 'meta') || ~isstruct(run.meta) || ...
        ~isscalar(run.meta) || ~isfield(run.meta, 'initialization') || ...
        ~isfield(run.meta, 'plant_summary')
    error('PFCS:Metrics:MissingReferenceConfig', ...
        ['run.refCfg is absent and the run lacks metadata needed to ' ...
        'verify a reference_config() fallback.']);
end
initialization = run.meta.initialization;
plantSummary = run.meta.plant_summary;
requireFields(initialization, {'actual_cg_to_control_point_m'}, ...
    'run.meta.initialization');
requireFields(plantSummary, {'lr_m'}, 'run.meta.plant_summary');
refCfg = reference_config();
declaredOffset = refCfg.controlPointX - plantSummary.lr_m;
recordedOffset = initialization.actual_cg_to_control_point_m;
if ~isscalar(recordedOffset) || ~isfinite(recordedOffset) || ...
        abs(declaredOffset - recordedOffset) > 1.0e-10
    error('PFCS:Metrics:ReferenceConfigMismatch', ...
        ['Current reference_config() does not reproduce the run''s ' ...
        'recorded CG-to-control-point geometry.']);
end
end

function meta = selectAnalysisMeta(run)
if isfield(run, 'analysis_meta')
    meta = run.analysis_meta;
    sourceOwner = 'run.analysis_meta';
elseif isfield(run.meta, 'analysis_meta')
    meta = run.meta.analysis_meta;
    sourceOwner = 'run.meta.analysis_meta';
else
    meta = run.meta;
    sourceOwner = 'run.meta';
end
if ~isstruct(meta) || ~isscalar(meta)
    error('PFCS:Metrics:AnalysisMetaType', ...
        '%s must be a scalar struct.', sourceOwner);
end

% A duplicated flat field may not contradict the preferred snapshot.
if sourceOwner ~= "run.meta"
    names = fieldnames(meta);
    for i = 1:numel(names)
        name = names{i};
        if isfield(run.meta, name) && ...
                ~isequaln(run.meta.(name), meta.(name))
            error('PFCS:Metrics:ConflictingAnalysisMeta', ...
                'run.meta.%s conflicts with %s.%s.', ...
                name, sourceOwner, name);
        end
    end
end
end

function validateRun(run)
if ~isstruct(run) || ~isscalar(run)
    error('PFCS:Metrics:RunType', 'run must be a scalar struct.');
end
requireFields(run, {'meta', 'path', 'refCfg', 'controller', ...
    'truth', 'sensor', 'applied'}, 'run');
requireFields(run.controller, {'t', 'diag30'}, 'run.controller');
requireFields(run.truth, {'t', 'values43'}, 'run.truth');
requireFields(run.sensor, {'t', 'values12'}, 'run.sensor');
requireFields(run.applied, {'t', 'deltaCmd'}, 'run.applied');
end

function validateMeta(meta, path, refCfg)
if ~isstruct(meta) || ~isscalar(meta)
    error('PFCS:Metrics:MetaType', 'run.meta must be a scalar struct.');
end
required = {'run_status', 'logical_end_time', 'requested_duration', ...
    'path_length', 'path_start_s', 'mu_x', 'mu_y', 'uMax', ...
    'rateMax', 'deltaPhysicalMax', 'physicalRateMax', ...
    'budgetSeconds'};
requireFields(meta, required, 'run.meta');
numericFields = required(2:end);
for i = 1:numel(numericFields)
    value = meta.(numericFields{i});
    if ~isscalar(value) || ~isfinite(value)
        error('PFCS:Metrics:MetaValue', ...
            'run.meta.%s must be a finite scalar.', numericFields{i});
    end
end
positiveFields = {'requested_duration', 'path_length', 'mu_x', ...
    'mu_y', 'uMax', 'rateMax', 'deltaPhysicalMax', ...
    'physicalRateMax', 'budgetSeconds'};
for i = 1:numel(positiveFields)
    if meta.(positiveFields{i}) <= 0
        error('PFCS:Metrics:MetaValue', ...
            'run.meta.%s must be positive.', positiveFields{i});
    end
end
if meta.path_start_s < 0 || meta.path_start_s >= meta.path_length
    error('PFCS:Metrics:PathStart', ...
        'path_start_s must lie in [0, path_length).');
end
runStatus = string(meta.run_status);
if ~isscalar(runStatus) || ismissing(runStatus) || ...
        strlength(runStatus) == 0
    error('PFCS:Metrics:RunStatus', ...
        'run.meta.run_status must be a nonempty string scalar.');
end
if ~isstruct(path) || ~isscalar(path) || ...
        ~isfield(path, 'totalLength')
    error('PFCS:Metrics:PathSchema', ...
        'run.path must be a scalar G06 path with totalLength.');
end
if abs(path.totalLength - meta.path_length) > ...
        1.0e-8 * max(meta.path_length, 1)
    error('PFCS:Metrics:PathLengthMismatch', ...
        'run.meta.path_length and run.path.totalLength disagree.');
end
if ~isstruct(refCfg) || ~isscalar(refCfg)
    error('PFCS:Metrics:ReferenceConfig', ...
        'run.refCfg must be a scalar reference configuration.');
end
requireFields(refCfg, {'controlPointX', 'controlPointY', 'eyMax'}, ...
    'run.refCfg');
end

function requireFields(value, names, owner)
if ~isstruct(value) || ~isscalar(value)
    error('PFCS:Metrics:SchemaType', '%s must be a scalar struct.', owner);
end
for i = 1:numel(names)
    if ~isfield(value, names{i})
        error('PFCS:Metrics:MissingField', ...
            '%s.%s is required.', owner, names{i});
    end
end
end

function [time, values, duplicateCount] = canonicalSeries( ...
        time, values, width, label)
if ~isnumeric(time) || ~isreal(time)
    error('PFCS:Metrics:TimeType', '%s time must be real numeric.', label);
end
time = time(:);
if isempty(time) || any(~isfinite(time))
    error('PFCS:Metrics:TimeValue', ...
        '%s time must be nonempty and finite.', label);
end
if ~isnumeric(values) || ~isreal(values)
    error('PFCS:Metrics:ValueType', ...
        '%s values must be real numeric.', label);
end
if isvector(values) && width == 1
    values = values(:);
elseif size(values, 1) ~= numel(time) && ...
        size(values, 2) == numel(time)
    values = values.';
end
if size(values, 1) ~= numel(time) || size(values, 2) ~= width
    error('PFCS:Metrics:SeriesSize', ...
        '%s values must have size numel(t)-by-%d.', label, width);
end
timeDifference = diff(time);
if any(timeDifference < 0)
    error('PFCS:Metrics:TimeOrder', ...
        '%s time must be nondecreasing.', label);
end
keep = [timeDifference > 0; true];
duplicateCount = sum(~keep);
time = time(keep);
values = values(keep, :);
end

function value = vectorColumn(value, expectedLength, label)
if ~isnumeric(value) || ~isreal(value)
    error('PFCS:Metrics:ValueType', '%s must be real numeric.', label);
end
value = value(:);
if numel(value) ~= expectedLength
    error('PFCS:Metrics:SeriesSize', ...
        '%s must have one value per controller time.', label);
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
    sampled(:, i) = linearSample(tTruth, source, queryTime);
end
sampled(:, 31) = previousSample(tTruth, truth(:, 31), queryTime);
end

function sampled = linearSample(time, values, queryTime)
sampled = interp1(time, values, queryTime, 'linear', NaN);
sampled = sampled(:);
end

function sampled = previousSample(time, values, queryTime)
sampled = interp1(time, values, queryTime, 'previous', NaN);
sampled = sampled(:);
end

function sampled = previousSampleColumns(time, values, queryTime)
sampled = nan(numel(queryTime), size(values, 2));
for i = 1:size(values, 2)
    sampled(:, i) = previousSample(time, values(:, i), queryTime);
end
end

function [ey, epsi, sStar, pathEnd, refValid, inputFinite] = ...
        rebuildTruthReference(time, truth, path, refCfg)
n = numel(time);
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
    Xc = truth(k, 1) + longitudinalOffset*cos(psi) - ...
        lateralOffset*sin(psi);
    Yc = truth(k, 2) + longitudinalOffset*sin(psi) + ...
        lateralOffset*cos(psi);
    [out, state] = reference_error(path, [Xc, Yc, psi], ...
        truth(k, 4), state, refCfg);
    ey(k) = out.ey;
    epsi(k) = out.ePsi;
    sStar(k) = out.sStar;
    pathEnd(k) = out.pathEnd;
    refValid(k) = out.refValid;
end
end

function time = firstFlagTime(times, flag, lowerBound)
time = inf;
if ~isfinite(lowerBound)
    return;
end
flag = logical(flag(:));
index = find(times >= lowerBound & flag, 1, 'first');
if ~isempty(index)
    time = times(index);
end
end

function mask = intervalMask(time, startTime, endTime, available, ...
        includeTerminal, tolerance)
mask = false(size(time));
if ~available || ~isfinite(startTime) || ~isfinite(endTime)
    return;
end
if includeTerminal
    mask = time >= startTime - tolerance & time <= endTime + tolerance;
else
    mask = time >= startTime - tolerance & time < endTime - tolerance;
end
end

function duration = intervalLength(startTime, endTime)
if isfinite(startTime) && isfinite(endTime) && endTime >= startTime
    duration = endTime - startTime;
else
    duration = NaN;
end
end

function stats = errorStatistics(time, values)
stats.available = ~isempty(values) && all(isfinite(time)) && ...
    all(isfinite(values));
stats.nonfinite_count = sum(~isfinite(values)) + sum(~isfinite(time));
stats.rmse = NaN;
stats.peak_abs = NaN;
stats.p95_abs = NaN;
stats.iae = NaN;
stats.final = NaN;
if ~stats.available
    return;
end
stats.rmse = sqrt(mean(values.^2));
stats.peak_abs = max(abs(values));
stats.p95_abs = percentile(abs(values), 95);
stats.final = values(end);
if numel(values) == 1
    stats.iae = 0;
else
    stats.iae = trapz(time, abs(values));
end
end

function stats = strictSignalStatistics(values)
stats.available = ~isempty(values) && all(isfinite(values(:)));
stats.nonfinite_count = sum(~isfinite(values(:)));
stats.peak_abs = NaN;
stats.rms = NaN;
if stats.available
    stats.peak_abs = max(abs(values(:)));
    stats.rms = sqrt(mean(values(:).^2));
end
end

function stats = strictContinuousSignalStatistics(time, values)
time = time(:);
stats.available = ~isempty(values) && size(values, 1) == numel(time) && ...
    all(isfinite(time)) && all(isfinite(values(:)));
stats.nonfinite_count = sum(~isfinite(time)) + ...
    sum(~isfinite(values(:)));
stats.peak_abs = NaN;
stats.rms = NaN;
if ~stats.available
    return;
end
stats.peak_abs = max(abs(values(:)));
instantaneousMeanSquare = mean(values.^2, 2);
if numel(time) == 1 || time(end) == time(1)
    stats.rms = sqrt(mean(instantaneousMeanSquare));
else
    stats.rms = sqrt(trapz(time, instantaneousMeanSquare) / ...
        (time(end) - time(1)));
end
end

function stats = strictDistribution(values)
values = values(:);
stats.n = numel(values);
stats.nonfinite_count = sum(~isfinite(values));
stats.available = ~isempty(values) && stats.nonfinite_count == 0;
stats.mean = NaN;
stats.median = NaN;
stats.p95 = NaN;
stats.maximum = NaN;
if stats.available
    stats.mean = mean(values);
    stats.median = median(values);
    stats.p95 = percentile(values, 95);
    stats.maximum = max(values);
end
end

function value = percentile(values, probability)
values = sort(values(:));
if isempty(values) || any(~isfinite(values))
    value = NaN;
    return;
end
if numel(values) == 1
    value = values(1);
    return;
end
position = 1 + (numel(values) - 1) * probability / 100;
lower = floor(position);
upper = ceil(position);
weight = position - lower;
value = values(lower) * (1 - weight) + values(upper) * weight;
end

function [reached, index] = settlingPoint(time, ey, epsi, ...
        eyThreshold, epsiThreshold, holdTime)
reached = false;
index = NaN;
if isempty(time) || any(~isfinite([time(:); ey(:); epsi(:)]))
    return;
end
inside = abs(ey) <= eyThreshold & abs(epsi) <= epsiThreshold;
start = 1;
while start <= numel(time)
    if ~inside(start)
        start = start + 1;
        continue;
    end
    finish = start;
    while finish < numel(time) && inside(finish + 1)
        finish = finish + 1;
    end
    if time(finish) - time(start) >= holdTime
        reached = true;
        index = start;
        return;
    end
    start = finish + 1;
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

function variation = totalVariation(command, scoreMask)
index = find(scoreMask);
if isempty(index) || any(~isfinite(command(index)))
    variation = NaN;
    return;
end
if index(1) > 1 && isfinite(command(index(1) - 1))
    previous = command(index(1) - 1);
else
    previous = 0;
end
variation = sum(abs(diff([previous; command(index)])));
end

function stats = saturationStatistics(time, signal, threshold)
time = time(:);
signal = signal(:);
if ~isscalar(threshold) || ~isfinite(threshold) || threshold < 0
    error('PFCS:Metrics:SaturationThreshold', ...
        'A saturation threshold must be a finite nonnegative scalar.');
end
stats.available = ~isempty(signal) && numel(time) == numel(signal) && ...
    all(isfinite(time)) && all(isfinite(signal));
stats.nonfinite_count = sum(~isfinite(time)) + ...
    sum(~isfinite(signal));
stats.sample_count = NaN;
stats.episode_count = NaN;
stats.duration_s = NaN;
stats.fraction = NaN;
if ~stats.available
    return;
end
flagStats = flagStatistics(time, abs(signal) >= threshold);
stats.sample_count = flagStats.sample_count;
stats.episode_count = flagStats.episode_count;
stats.duration_s = flagStats.duration_s;
stats.fraction = flagStats.fraction;
end

function metrics = assignSaturation(metrics, prefix, stats)
metrics.([prefix '_available']) = stats.available;
metrics.([prefix '_nonfinite_count']) = stats.nonfinite_count;
metrics.([prefix '_sample_count']) = stats.sample_count;
metrics.([prefix '_episode_count']) = stats.episode_count;
metrics.([prefix '_duration_s']) = stats.duration_s;
metrics.([prefix '_fraction']) = stats.fraction;
end

function stats = flagStatistics(time, flag)
time = time(:);
flag = flag(:);
stats.available = ~isempty(flag) && numel(time) == numel(flag) && ...
    all(isfinite(time)) && all(isfinite(double(flag)));
stats.sample_count = NaN;
stats.episode_count = NaN;
stats.duration_s = NaN;
stats.fraction = NaN;
if ~stats.available
    return;
end
flag = logical(flag);
stats.sample_count = sum(flag);
stats.episode_count = sum(flag & [true; ~flag(1:end-1)]);
if numel(time) == 1
    stats.duration_s = 0;
    stats.fraction = double(flag);
else
    stats.duration_s = sum(diff(time) .* double(flag(1:end-1)));
    totalDuration = time(end) - time(1);
    if totalDuration > 0
        stats.fraction = stats.duration_s / totalDuration;
    else
        stats.fraction = mean(flag);
    end
end
end

function stats = violationStatistics(time, signedExcess, tolerance)
stats.available = ~isempty(signedExcess) && ...
    numel(time) == numel(signedExcess) && all(isfinite(time)) && ...
    all(isfinite(signedExcess));
stats.sample_count = NaN;
stats.episode_count = NaN;
stats.duration_s = NaN;
stats.fraction = NaN;
stats.max_excess = NaN;
if ~stats.available
    return;
end
positiveExcess = max(signedExcess(:), 0);
flag = positiveExcess > tolerance;
flagStats = flagStatistics(time, flag);
stats.sample_count = flagStats.sample_count;
stats.episode_count = flagStats.episode_count;
stats.duration_s = flagStats.duration_s;
stats.fraction = flagStats.fraction;
stats.max_excess = max(positiveExcess);
end

function metrics = assignViolation(metrics, prefix, stats, unitSuffix)
metrics.([prefix '_available']) = stats.available;
metrics.([prefix '_sample_count']) = stats.sample_count;
metrics.([prefix '_episode_count']) = stats.episode_count;
metrics.([prefix '_duration_s']) = stats.duration_s;
metrics.([prefix '_fraction']) = stats.fraction;
metrics.([prefix '_max_excess_' unitSuffix]) = stats.max_excess;
end

function [stats, maximumNormalizedExcess] = ...
        combinedConstraintViolationGrid(time, signals, limits, policy)
[normalizedExcess, available] = normalizedConstraintExcess( ...
    time, signals, limits);
if ~available
    stats = violationStatistics(time, nan(size(time)), ...
        policy.constraintTolerance);
    maximumNormalizedExcess = NaN;
    return;
end
perSampleMaximum = max(normalizedExcess, [], 2);
stats = violationStatistics(time, perSampleMaximum, ...
    policy.constraintTolerance);
maximumNormalizedExcess = max(perSampleMaximum);
end

function [stats, maximumNormalizedExcess] = ...
        combinedConstraintViolationAsync(controllerTime, ...
        controllerSignals, controllerLimits, plantTime, plantSignals, ...
        plantLimits, policy)
[controllerExcess, controllerAvailable] = normalizedConstraintExcess( ...
    controllerTime, controllerSignals, controllerLimits);
[plantExcess, plantAvailable] = normalizedConstraintExcess( ...
    plantTime, plantSignals, plantLimits);
if ~controllerAvailable || ~plantAvailable
    stats = violationStatistics([], NaN, ...
        policy.constraintTolerance);
    maximumNormalizedExcess = NaN;
    return;
end

controllerMaximum = max(controllerExcess, [], 2);
plantMaximum = max(plantExcess, [], 2);
unionTime = unique([controllerTime(:); plantTime(:)]);
unionTime = unionTime(unionTime >= controllerTime(1) & ...
    unionTime >= plantTime(1) & unionTime <= plantTime(end));
controllerAtUnion = previousSampleWithHold(controllerTime, ...
    controllerMaximum, unionTime);
plantAtUnion = linearSampleStrict(plantTime, plantMaximum, unionTime);
perSampleMaximum = max(controllerAtUnion, plantAtUnion);
stats = violationStatistics(unionTime, perSampleMaximum, ...
    policy.constraintTolerance);
maximumNormalizedExcess = max([controllerMaximum; plantMaximum]);
end

function [normalizedExcess, available] = normalizedConstraintExcess( ...
        time, signals, limits)
time = time(:);
limits = limits(:).';
available = ~isempty(time) && ~isempty(signals) && ...
    size(signals, 1) == numel(time) && ...
    size(signals, 2) == numel(limits) && all(isfinite(time)) && ...
    all(isfinite(signals(:))) && all(isfinite(limits)) && ...
    all(limits > 0);
if ~available
    normalizedExcess = nan(numel(time), 1);
    return;
end
normalizedExcess = max(abs(signals) ./ limits - 1, 0);
end

function sampled = previousSampleWithHold(time, values, queryTime)
time = time(:);
values = values(:);
queryTime = queryTime(:);
if numel(time) == 1
    sampled = nan(size(queryTime));
    sampled(queryTime >= time(1)) = values(1);
    return;
end
sampled = interp1(time, values, queryTime, 'previous', 'extrap');
sampled(queryTime < time(1)) = NaN;
end

function sampled = linearSampleStrict(time, values, queryTime)
time = time(:);
values = values(:);
queryTime = queryTime(:);
if numel(time) == 1
    sampled = nan(size(queryTime));
    sampled(queryTime == time(1)) = values(1);
    return;
end
sampled = interp1(time, values, queryTime, 'linear', NaN);
end

function [minimum, available, nonfiniteCount] = strictMinimum(values)
nonfiniteCount = sum(~isfinite(values(:)));
available = ~isempty(values) && nonfiniteCount == 0;
if available
    minimum = min(values(:));
else
    minimum = NaN;
end
end

function value = oneMinusFraction(stats)
if stats.available
    value = 1 - stats.fraction;
else
    value = NaN;
end
end

function fraction = safeFraction(numerator, denominator)
if isfinite(numerator) && isfinite(denominator) && denominator > 0
    fraction = numerator / denominator;
else
    fraction = NaN;
end
end

function value = strictMaximum(values)
if isempty(values) || any(~isfinite(values))
    value = NaN;
else
    value = max(values);
end
end

function value = maximumOrNaN(values)
if isempty(values) || any(~isfinite(values))
    value = NaN;
else
    value = max(values);
end
end

function value = finalFiniteOrNaN(values)
if isempty(values) || ~isfinite(values(end))
    value = NaN;
else
    value = values(end);
end
end

function value = absOrNaN(value)
if isfinite(value)
    value = abs(value);
else
    value = NaN;
end
end

function value = finiteOrNaN(value)
if ~isscalar(value) || ~isfinite(value)
    value = NaN;
end
end
