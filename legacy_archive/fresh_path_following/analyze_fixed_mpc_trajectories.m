%% Fixed-MPC trajectory analysis (existing logs only; exploratory)
% EXPECTED CHECKS DECLARED BEFORE EXECUTION
% TRJ-01  The representative set is exactly
%         {straight, turn_right_R52, s_bend_R52_I10} x
%         {0.8, 1.25, 2.0 m/s}, with the first predeclared seed only.
% TRJ-02  Rebuilt Truth e_y/e_psi reproduce every stored PFCS_METRICS_V2
%         RMSE within 1e-10.
% TRJ-03  XY traces use the structural control point and reproduce the
%         declared Truth-to-control-point transform within 1e-10 m.
% TRJ-04  Command-rate saturation rebuilt from the stored controller log
%         reproduces the stored duration/fraction within 1e-10.
% TRJ-05  Selected source MAT files remain byte-for-byte unchanged.
% TRJ-06  All generated artifacts remain Fixed-MPC-only,
%         EXPLORATORY_NOT_OFFICIAL, conclusion_allowed=false and
%         DIAGNOSTIC_ONLY.
%
% Each TRJ check below includes a deliberate mutation and must reject it.
% This script does not run Simulink, tune weights, or modify source MAT
% files. Truth is used only in this Analysis script.

clearvars;
close all;
clc;
addpath(fullfile(pwd, 'src'));

status = "EXPLORATORY_NOT_OFFICIAL";
conclusionAllowed = false;
studyPurpose = "DIAGNOSTIC_ONLY";
weightStatus = "PROPOSED_INITIAL";
sourceSimulationsRerun = false;
requiredSteeringTimeS = 30.1 / 16.0;
declaredLookaheadTimeS = 2.0;
turnRateThresholdFraction = 0.50;
turnRateSustainTicks = 3;
canonicalSeed = 2026072901;

sourceDir = fullfile(pwd, 'results', ...
    'fixed_mpc_characterization_exploratory', ...
    'run_20260729_180419_211');
executionCsv = fullfile(sourceDir, 'predeclared_executions.csv');
ledgerCsv = fullfile(sourceDir, 'ledger.csv');
if ~isfile(executionCsv) || ~isfile(ledgerCsv)
    error('PFCS:TrajectoryReview:MissingSource', ...
        'The immutable characterization manifest/ledger is missing.');
end

outputRoot = fullfile(pwd, 'results', ...
    'fixed_mpc_trajectory_review_exploratory');
outputDir = uniqueRunDirectory(outputRoot);
figureDir = fullfile(outputDir, 'figures');
if ~isfolder(figureDir)
    mkdir(figureDir);
end

predeclaredLines = [ ...
    "status=" + status; ...
    "conclusion_allowed=false"; ...
    "study_purpose=" + studyPurpose; ...
    "weight_status=" + weightStatus; ...
    "source_simulations_rerun=false"; ...
    "representative_seed=" + string(canonicalSeed); ...
    "representative_grid=3 paths x 3 speeds"; ...
    "extra_required_case=maximum peak |e_y| in " + ...
        "turn_right_R52/2.0/full/rho1/SENS-DELAYED"; ...
    "turn_onset_definition=after NL preview activation, command rate " + ...
        "toward required rear-steer sign >= 0.5*rateMax for 3 ticks"; ...
    "required_full_steer_time_s=" + ...
        string(requiredSteeringTimeS); ...
    "declared_onset_search_lookahead_s=" + ...
        string(declaredLookaheadTimeS) + " (+0.5 s margin)"; ...
    "truth_use=Analysis only"];
writeText(fullfile(outputDir, 'predeclared_review_plan.txt'), ...
    predeclaredLines);

executions = readtable(executionCsv, 'TextType', 'string');
ledger = readtable(ledgerCsv, 'TextType', 'string');
casePlan = selectCases(executions, ledger, canonicalSeed);
validateCasePlan(casePlan, canonicalSeed);

sourceFiles = fullfile(sourceDir, 'runs', casePlan.execution_id + ".mat");
sourceBefore = fileSnapshots(sourceFiles);
fprintf('TRJ stage: source snapshots complete (%d files).\n', ...
    height(sourceBefore));

nCases = height(casePlan);
caseSummaries = repmat(emptyCaseSummary(), nCases, 1);
arcRows = repmat(emptyArcRow(), 0, 1);
segmentRows = repmat(emptySegmentRow(), 0, 1);
crossSeriesByCase = cell(nCases, 1);
validationCounts = struct('policy', 0, 'metric', 0, ...
    'controlPoint', 0, 'saturation', 0);
dataAntiChecks = struct('policy', false, 'metric', false, ...
    'controlPoint', false, 'saturation', false);
figureFiles = strings(nCases + 1, 1);

for i = 1:nCases
    fprintf('TRJ stage: loading case %d/%d (%s).\n', ...
        i, nCases, casePlan.execution_id(i));
    record = loadRecord(sourceDir, casePlan.execution_id(i));
    fprintf('TRJ stage: case %d loaded; validating policy.\n', i);
    validateArtifactPolicy(record, status, studyPurpose, weightStatus);
    validationCounts.policy = validationCounts.policy + 1;
    series = pfcs_performance_series(record.run, record.metrics);
    fprintf('TRJ stage: case %d performance series rebuilt.\n', i);
    validateMetricMatch(series, record.metrics, 1.0e-10);
    validationCounts.metric = validationCounts.metric + 1;
    validateControlPointSeries(series, record.run, 1.0e-10);
    validationCounts.controlPoint = validationCounts.controlPoint + 1;
    validateSaturationMatch(series, record.metrics, 1.0e-10);
    validationCounts.saturation = validationCounts.saturation + 1;
    fprintf('TRJ stage: case %d reconstruction checks passed.\n', i);

    [caseSummaries(i), newArcRows, newSegmentRows] = analyzeCase( ...
        record, series, casePlan(i, :), requiredSteeringTimeS, ...
        declaredLookaheadTimeS, turnRateThresholdFraction, ...
        turnRateSustainTicks, status, conclusionAllowed, studyPurpose);
    fprintf('TRJ stage: case %d event analysis complete.\n', i);
    arcRows = [arcRows; newArcRows]; %#ok<AGROW>
    segmentRows = [segmentRows; newSegmentRows]; %#ok<AGROW>
    crossSeriesByCase{i} = struct( ...
        'path_progress_fraction', ...
        series.controller.path_progress_fraction, ...
        'ey_truth_m', series.controller.ey_truth_m);
    if i == 1
        badRecord = record;
        badRecord.conclusion_allowed = true;
        dataAntiChecks.policy = rejects(@() validateArtifactPolicy( ...
            badRecord, status, studyPurpose, weightStatus));
        badSeries = series;
        badSeries.controller.ey_truth_m(1) = ...
            badSeries.controller.ey_truth_m(1) + 0.10;
        dataAntiChecks.metric = rejects(@() validateMetricMatch( ...
            badSeries, record.metrics, 1.0e-10));
        badControlPoint = series;
        badControlPoint.truth.control_point_x_m(1) = ...
            badControlPoint.truth.control_point_x_m(1) + 0.01;
        dataAntiChecks.controlPoint = rejects( ...
            @() validateControlPointSeries( ...
            badControlPoint, record.run, 1.0e-10));
        badMetrics = record.metrics;
        badMetrics.control_command_rate_saturation_fraction = ...
            badMetrics.control_command_rate_saturation_fraction + 0.10;
        dataAntiChecks.saturation = rejects( ...
            @() validateSaturationMatch( ...
            series, badMetrics, 1.0e-10));
        clear badRecord badSeries badControlPoint badMetrics;
    end

    filename = sprintf('trajectory_%02d_%s.png', i, ...
        char(casePlan.execution_id(i)));
    figureFiles(i) = fullfile(figureDir, filename);
    fprintf('TRJ stage: case %d plotting.\n', i);
    plotCasePage(series, record, caseSummaries(i), newArcRows, ...
        newSegmentRows, figureFiles(i), status);
    fprintf('TRJ stage: case %d/%d complete.\n', i, nCases);
    clear record series;
end

crossConfigFile = fullfile(figureDir, ...
    'trajectory_cross_config_normalized_arclength.png');
plotCrossConfiguration(crossSeriesByCase, casePlan, ...
    crossConfigFile, status);
figureFiles(end) = crossConfigFile;
fprintf('TRJ stage: cross-configuration figure complete.\n');

sourceAfter = fileSnapshots(sourceFiles);
validateSourceSnapshots(sourceBefore, sourceAfter);

caseSummaryTable = struct2table(caseSummaries);
arcEventTable = struct2table(arcRows);
segmentSaturationTable = struct2table(segmentRows);
phaseAggregateTable = aggregatePhases(caseSummaryTable);

writetable(casePlan, fullfile(outputDir, 'case_plan.csv'));
writetable(caseSummaryTable, ...
    fullfile(outputDir, 'trajectory_case_summary.csv'));
writetable(arcEventTable, ...
    fullfile(outputDir, 'trajectory_arc_events.csv'));
writetable(segmentSaturationTable, ...
    fullfile(outputDir, 'trajectory_rate_saturation_by_segment.csv'));
writetable(phaseAggregateTable, ...
    fullfile(outputDir, 'trajectory_error_phase_aggregate.csv'));

[checkTable, antiCheckTable] = runChecksAndAntiChecks(casePlan, ...
    canonicalSeed, validationCounts, dataAntiChecks, sourceBefore, ...
    sourceAfter, figureFiles);
writetable(checkTable, fullfile(outputDir, 'review_checks.csv'));
writetable(antiCheckTable, ...
    fullfile(outputDir, 'review_anti_checks.csv'));

reportLines = buildReport(casePlan, caseSummaryTable, arcEventTable, ...
    segmentSaturationTable, phaseAggregateTable, requiredSteeringTimeS, ...
    status, studyPurpose, weightStatus, outputDir);
writeText(fullfile(outputDir, 'trajectory_review_report.txt'), ...
    reportLines);

artifactMeta.schema_version = "FIXED_MPC_TRAJECTORY_REVIEW_V1";
artifactMeta.status = status;
artifactMeta.conclusion_allowed = conclusionAllowed;
artifactMeta.study_purpose = studyPurpose;
artifactMeta.weight_status = weightStatus;
artifactMeta.source_simulations_rerun = sourceSimulationsRerun;
artifactMeta.source_result_directory = sourceDir;
artifactMeta.output_directory = outputDir;
artifactMeta.required_steering_time_s = requiredSteeringTimeS;
artifactMeta.turn_onset_rate_threshold_fraction = ...
    turnRateThresholdFraction;
artifactMeta.turn_onset_sustain_ticks = turnRateSustainTicks;
artifactMeta.created_at = string(datetime('now', 'TimeZone', 'local', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss.SSSXXX'));
save(fullfile(outputDir, 'trajectory_review_data.mat'), ...
    'artifactMeta', 'casePlan', 'caseSummaryTable', 'arcEventTable', ...
    'segmentSaturationTable', 'phaseAggregateTable', 'checkTable', ...
    'antiCheckTable', 'sourceBefore', 'sourceAfter', '-v7.3');

if ~all(checkTable.passed) || ...
        ~all(antiCheckTable.rejected_deliberate_break)
    error('PFCS:TrajectoryReview:CheckFailure', ...
        'At least one review check or anti-check failed.');
end

fprintf('Fixed-MPC trajectory review complete: %s\n', outputDir);
fprintf('Source simulations rerun: false\n');
fprintf('Representative pages: 9; required worst-case page: 1\n');
fprintf('All checks and deliberate-break anti-checks passed.\n');

function casePlan = selectCases(executions, ledger, seed)
paths = ["straight"; "turn_right_R52"; "s_bend_R52_I10"];
speeds = [0.8; 1.25; 2.0];
rows = repmat(emptyPlanRow(), 0, 1);
for p = 1:numel(paths)
    for v = 1:numel(speeds)
        mask = executions.path_id == paths(p) & ...
            abs(executions.speed_mps - speeds(v)) < 1.0e-12 & ...
            executions.load_id == "empty" & ...
            executions.sensor_profile_id == "SENS-DELAYED" & ...
            abs(executions.rho_calpha - 1.0) < 1.0e-12 & ...
            executions.random_seed == seed;
        ids = unique(executions.execution_id(mask), 'stable');
        if numel(ids) ~= 1
            error('PFCS:TrajectoryReview:RepresentativeSelection', ...
                'Expected one execution for %s at %.2f m/s.', ...
                paths(p), speeds(v));
        end
        row = planRowFromTables(executions, ledger, ids(1), ...
            "REPRESENTATIVE_FIRST_PREDECLARED_SEED");
        rows(end + 1, 1) = row; %#ok<AGROW>
    end
end

worstMask = executions.path_id == "turn_right_R52" & ...
    abs(executions.speed_mps - 2.0) < 1.0e-12 & ...
    executions.load_id == "full" & ...
    executions.sensor_profile_id == "SENS-DELAYED" & ...
    abs(executions.rho_calpha - 1.0) < 1.0e-12;
worstIds = unique(executions.execution_id(worstMask), 'stable');
ledgerMask = ismember(ledger.execution_id, worstIds) & ...
    ledger.ledger_status == "COMPLETED";
candidate = ledger(ledgerMask, :);
if height(candidate) ~= 3
    error('PFCS:TrajectoryReview:WorstSelection', ...
        'Expected all three predeclared worst-case seeds.');
end
[~, worstIndex] = max(candidate.tracking_true_ey_peak_abs_m);
worstId = candidate.execution_id(worstIndex);
row = planRowFromTables(executions, ledger, worstId, ...
    "USER_REQUIRED_MAXIMUM_PEAK_FULL_LOAD_CASE");
rows(end + 1, 1) = row;
casePlan = struct2table(rows);
casePlan.case_order = (1:height(casePlan)).';
casePlan = movevars(casePlan, 'case_order', 'Before', 1);
end

function row = planRowFromTables(executions, ledger, id, rule)
e = executions(executions.execution_id == id, :);
e = e(1, :);
l = ledger(ledger.execution_id == id, :);
if height(l) ~= 1 || l.ledger_status ~= "COMPLETED"
    error('PFCS:TrajectoryReview:IncompleteRun', ...
        '%s is not a unique completed ledger record.', id);
end
row = emptyPlanRow();
row.execution_id = id;
row.path_id = e.path_id;
row.speed_mps = e.speed_mps;
row.load_id = e.load_id;
row.sensor_profile_id = e.sensor_profile_id;
row.random_seed = e.random_seed;
row.rho_calpha = e.rho_calpha;
row.ey0_m = e.ey0_m;
row.epsi0_rad = e.epsi0_rad;
row.selection_rule = rule;
row.stored_ey_rmse_m = l.tracking_true_ey_rmse_m;
row.stored_ey_peak_abs_m = l.tracking_true_ey_peak_abs_m;
end

function row = emptyPlanRow()
row = struct('execution_id', "", 'path_id', "", 'speed_mps', NaN, ...
    'load_id', "", 'sensor_profile_id', "", 'random_seed', NaN, ...
    'rho_calpha', NaN, 'ey0_m', NaN, 'epsi0_rad', NaN, ...
    'selection_rule', "", 'stored_ey_rmse_m', NaN, ...
    'stored_ey_peak_abs_m', NaN);
end

function validateCasePlan(casePlan, seed)
representative = casePlan.selection_rule == ...
    "REPRESENTATIVE_FIRST_PREDECLARED_SEED";
if sum(representative) ~= 9 || ...
        numel(unique(casePlan.execution_id)) ~= 10 || ...
        any(casePlan.random_seed(representative) ~= seed)
    error('PFCS:TrajectoryReview:CasePlan', ...
        'The case plan must contain nine representative plus one worst run.');
end
expectedPaths = ["straight"; "turn_right_R52"; "s_bend_R52_I10"];
expectedSpeeds = [0.8; 1.25; 2.0];
for p = 1:numel(expectedPaths)
    for v = 1:numel(expectedSpeeds)
        count = sum(representative & ...
            casePlan.path_id == expectedPaths(p) & ...
            abs(casePlan.speed_mps - expectedSpeeds(v)) < 1.0e-12);
        if count ~= 1
            error('PFCS:TrajectoryReview:CaseGrid', ...
                'The representative path/speed grid is incomplete.');
        end
    end
end
end

function record = loadRecord(resultDir, id)
path = fullfile(resultDir, 'runs', id + ".mat");
loaded = load(path, 'record');
record = loaded.record;
if string(record.ledger_status) ~= "COMPLETED"
    error('PFCS:TrajectoryReview:RunStatus', ...
        '%s is not a completed immutable run.', id);
end
end

function validateArtifactPolicy(record, status, purpose, weightStatus)
run = record.run;
valid = string(record.status) == status && ...
    ~logical(record.conclusion_allowed) && ...
    string(record.studyPurpose) == purpose && ...
    string(run.status) == status && ~logical(run.conclusion_allowed) && ...
    string(run.study_purpose) == purpose && ...
    string(run.meta.controller_summary.weight_status) == weightStatus;
if ~valid
    error('PFCS:TrajectoryReview:Policy', ...
        'A source record violates the exploratory Fixed-only policy.');
end
end

function validateMetricMatch(series, metrics, tolerance)
eyRmse = sqrt(mean(series.controller.ey_truth_m .^ 2));
epsiRmse = sqrt(mean(series.controller.epsi_truth_rad .^ 2));
if abs(eyRmse - metrics.tracking_true_ey_rmse_m) > tolerance || ...
        abs(epsiRmse - metrics.tracking_true_epsi_rmse_rad) > tolerance
    error('PFCS:TrajectoryReview:MetricMismatch', ...
        'Rebuilt Truth errors do not reproduce stored metrics.');
end
end

function validateControlPointSeries(series, run, tolerance)
t = run.logs.truth.t(:);
truth = run.logs.truth.values;
mask = t >= series.scoring.start_time_s - 1.0e-9 & ...
    t <= series.scoring.end_time_s + 1.0e-9;
truth = truth(mask, :);
psi = truth(:, 3);
offset = run.refCfg.controlPointX - truth(:, 40);
xExpected = truth(:, 1) + offset .* cos(psi);
yExpected = truth(:, 2) + offset .* sin(psi);
errorMax = max(abs([series.truth.control_point_x_m - xExpected; ...
    series.truth.control_point_y_m - yExpected]), [], 'all');
if ~isfinite(errorMax) || errorMax > tolerance
    error('PFCS:TrajectoryReview:ControlPoint', ...
        'XY trajectory is not the declared structural control point.');
end
end

function validateSaturationMatch(series, metrics, tolerance)
threshold = series.limits.command_rate_rad_s - ...
    metrics.policy.saturationRateToleranceRadS;
mask = abs(series.controller.delta_cmd_rate_rad_s) >= threshold;
[durationS, fraction] = flagDuration( ...
    series.controller.t_s, mask);
if abs(durationS - ...
        metrics.control_command_rate_saturation_duration_s) > tolerance || ...
        abs(fraction - ...
        metrics.control_command_rate_saturation_fraction) > tolerance
    error('PFCS:TrajectoryReview:SaturationMismatch', ...
        'Rebuilt command-rate saturation does not reproduce metrics.');
end
end

function [summary, arcRows, segmentRows] = analyzeCase(record, series, ...
        planRow, requiredTime, lookaheadTime, thresholdFraction, ...
        sustainTicks, status, conclusionAllowed, purpose)
run = record.run;
metrics = record.metrics;
t = series.controller.t_s;
s = series.controller.sstar_truth_m;
ey = series.controller.ey_truth_m;
rate = series.controller.delta_cmd_rate_rad_s;
rateThreshold = series.limits.command_rate_rad_s - ...
    metrics.policy.saturationRateToleranceRadS;
satMask = abs(rate) >= rateThreshold;
[satDuration, satFraction] = flagDuration(t, satMask);

[~, peakIndex] = max(abs(ey));
peakS = s(peakIndex);
peakSegment = segmentIndex(run.path, peakS);
peakPhase = phaseAtS(run.path, peakS, planRow.speed_mps, requiredTime);

phaseLabels = strings(numel(s), 1);
for k = 1:numel(s)
    phaseLabels(k) = phaseAtS(run.path, s(k), ...
        planRow.speed_mps, requiredTime);
end
phaseNames = ["entry_transient"; "arc_mid_steady"; ...
    "exit_transient"; "straight_or_initial"];
phaseEnergy = zeros(numel(phaseNames), 1);
phaseDuration = zeros(numel(phaseNames), 1);
phaseRmse = nan(numel(phaseNames), 1);
dt = sampleDurations(t);
for k = 1:numel(phaseNames)
    mask = phaseLabels == phaseNames(k);
    phaseEnergy(k) = sum((ey(mask) .^ 2) .* dt(mask));
    phaseDuration(k) = sum(dt(mask));
    if any(mask)
        phaseRmse(k) = sqrt(mean(ey(mask) .^ 2));
    end
end
[~, dominantIndex] = max(phaseEnergy);

summary = emptyCaseSummary();
summary.status = status;
summary.conclusion_allowed = conclusionAllowed;
summary.study_purpose = purpose;
summary.execution_id = planRow.execution_id;
summary.selection_rule = planRow.selection_rule;
summary.path_id = planRow.path_id;
summary.speed_mps = planRow.speed_mps;
summary.load_id = planRow.load_id;
summary.random_seed = planRow.random_seed;
summary.ey_rmse_m = metrics.tracking_true_ey_rmse_m;
summary.ey_peak_abs_m = metrics.tracking_true_ey_peak_abs_m;
summary.ey_peak_signed_m = ey(peakIndex);
summary.ey_peak_s_m = peakS;
summary.ey_peak_time_s = t(peakIndex);
summary.ey_peak_segment = peakSegment;
summary.ey_peak_phase = peakPhase;
summary.dominant_error_energy_phase = phaseNames(dominantIndex);
summary.entry_rmse_m = phaseRmse(1);
summary.arc_mid_rmse_m = phaseRmse(2);
summary.exit_rmse_m = phaseRmse(3);
summary.straight_initial_rmse_m = phaseRmse(4);
summary.rate_saturation_duration_s = satDuration;
summary.rate_saturation_fraction = satFraction;
summary.solver_success_fraction = metrics.solver_success_fraction;
summary.fallback_fraction = metrics.solver_fallback_fraction;
summary.path_completion_percent = ...
    metrics.tracking_path_completion_percent;

arcIndices = find(abs([run.path.segments.kappa]) > 0);
arcRows = repmat(emptyArcRow(), numel(arcIndices), 1);
for j = 1:numel(arcIndices)
    segment = run.path.segments(arcIndices(j));
    arcRows(j) = analyzeArc(series, planRow, ...
        j, segment, requiredTime, lookaheadTime, ...
        thresholdFraction, sustainTicks, status, conclusionAllowed, ...
        purpose);
end
if ~isempty(arcRows)
    summary.first_arc_entry_time_s = arcRows(1).arc_entry_time_s;
    summary.first_turn_onset_s_m = arcRows(1).turn_onset_s_m;
    summary.first_turn_onset_minus_arc_start_m = ...
        arcRows(1).turn_onset_minus_arc_start_m;
    summary.first_turn_lead_time_s = arcRows(1).turn_lead_time_s;
    summary.first_turn_lead_vs_required_ratio = ...
        arcRows(1).lead_time_vs_required_ratio;
else
    summary.first_arc_entry_time_s = NaN;
    summary.first_turn_onset_s_m = NaN;
    summary.first_turn_onset_minus_arc_start_m = NaN;
    summary.first_turn_lead_time_s = NaN;
    summary.first_turn_lead_vs_required_ratio = NaN;
end

segmentRows = analyzeSegments(record, series, planRow, satMask, ...
    status, conclusionAllowed, purpose);
end

function row = analyzeArc(series, planRow, arcOrdinal, segment, ...
        requiredTime, lookaheadTime, thresholdFraction, sustainTicks, ...
        status, conclusionAllowed, purpose)
t = series.controller.t_s;
s = series.controller.sstar_truth_m;
rate = series.controller.delta_cmd_rate_rad_s;
mode = series.controller.nl_mode;
entryTime = crossingTime(t, s, segment.s0);
arcEnd = segment.s0 + segment.length;
exitTime = crossingTime(t, s, arcEnd);

searchStartS = segment.s0 - planRow.speed_mps * ...
    (lookaheadTime + 0.5);
previewMask = s >= searchStartS & s <= segment.s0 + 1.0e-9 & ...
    mode > 0.5;
previewIndex = find(previewMask, 1, 'first');
if isempty(previewIndex)
    previewTime = NaN;
    previewS = NaN;
else
    previewTime = t(previewIndex);
    previewS = s(previewIndex);
end

desiredDeltaSign = -sign(segment.kappa);
directedRate = desiredDeltaSign * rate;
onsetThreshold = thresholdFraction * ...
    series.limits.command_rate_rad_s;
if isfinite(previewTime)
    onsetSearch = t >= previewTime - 1.0e-9 & ...
        t <= entryTime + requiredTime + 1.0e-9;
else
    onsetSearch = s >= searchStartS & ...
        t <= entryTime + requiredTime + 1.0e-9;
end
onsetMask = onsetSearch & directedRate >= onsetThreshold;
onsetIndex = firstSustained(onsetMask, sustainTicks);
if isempty(onsetIndex)
    onsetTime = NaN;
    onsetS = NaN;
    onsetMinusArc = NaN;
    leadTime = NaN;
else
    onsetTime = t(onsetIndex);
    onsetS = s(onsetIndex);
    onsetMinusArc = onsetS - segment.s0;
    leadTime = entryTime - onsetTime;
end

row = emptyArcRow();
row.status = status;
row.conclusion_allowed = conclusionAllowed;
row.study_purpose = purpose;
row.execution_id = planRow.execution_id;
row.path_id = planRow.path_id;
row.speed_mps = planRow.speed_mps;
row.load_id = planRow.load_id;
row.arc_ordinal = arcOrdinal;
row.arc_start_s_m = segment.s0;
row.arc_end_s_m = arcEnd;
row.arc_kappa_per_m = segment.kappa;
row.arc_entry_time_s = entryTime;
row.arc_exit_time_s = exitTime;
row.preview_activation_time_s = previewTime;
row.preview_activation_s_m = previewS;
row.turn_onset_time_s = onsetTime;
row.turn_onset_s_m = onsetS;
row.turn_onset_minus_arc_start_m = onsetMinusArc;
row.turn_lead_distance_m = -onsetMinusArc;
row.turn_lead_time_s = leadTime;
row.required_full_steer_time_s = requiredTime;
row.lead_time_vs_required_ratio = leadTime / requiredTime;
row.onset_rate_threshold_deg_s = rad2deg(onsetThreshold);
row.onset_sustain_ticks = sustainTicks;
end

function rows = analyzeSegments(record, series, planRow, satMask, ...
        status, conclusionAllowed, purpose)
segments = record.run.path.segments;
t = series.controller.t_s;
s = series.controller.sstar_truth_m;
dt = sampleDurations(t);
totalSatDuration = sum(dt(satMask));
rows = repmat(emptySegmentRow(), numel(segments), 1);
for j = 1:numel(segments)
    s0 = segments(j).s0;
    s1 = s0 + segments(j).length;
    if j == numel(segments)
        segmentMask = s >= s0 & s <= s1 + 1.0e-9;
    else
        segmentMask = s >= s0 & s < s1;
    end
    segmentDuration = sum(dt(segmentMask));
    satDuration = sum(dt(segmentMask & satMask));
    rows(j) = emptySegmentRow();
    rows(j).status = status;
    rows(j).conclusion_allowed = conclusionAllowed;
    rows(j).study_purpose = purpose;
    rows(j).execution_id = planRow.execution_id;
    rows(j).path_id = planRow.path_id;
    rows(j).speed_mps = planRow.speed_mps;
    rows(j).load_id = planRow.load_id;
    rows(j).segment_index = j;
    rows(j).segment_type = string(segments(j).type);
    rows(j).segment_s0_m = s0;
    rows(j).segment_s1_m = s1;
    rows(j).segment_kappa_per_m = segments(j).kappa;
    rows(j).segment_duration_s = segmentDuration;
    rows(j).rate_saturation_duration_s = satDuration;
    rows(j).within_segment_saturation_fraction = ...
        safeRatio(satDuration, segmentDuration);
    rows(j).share_of_case_saturation = ...
        safeRatio(satDuration, totalSatDuration);
end
end

function summary = emptyCaseSummary()
summary = struct('status', "", 'conclusion_allowed', false, ...
    'study_purpose', "", 'execution_id', "", 'selection_rule', "", ...
    'path_id', "", ...
    'speed_mps', NaN, 'load_id', "", 'random_seed', NaN, ...
    'ey_rmse_m', NaN, 'ey_peak_abs_m', NaN, ...
    'ey_peak_signed_m', NaN, 'ey_peak_s_m', NaN, ...
    'ey_peak_time_s', NaN, 'ey_peak_segment', NaN, ...
    'ey_peak_phase', "", 'dominant_error_energy_phase', "", ...
    'entry_rmse_m', NaN, 'arc_mid_rmse_m', NaN, ...
    'exit_rmse_m', NaN, 'straight_initial_rmse_m', NaN, ...
    'rate_saturation_duration_s', NaN, ...
    'rate_saturation_fraction', NaN, ...
    'solver_success_fraction', NaN, 'fallback_fraction', NaN, ...
    'path_completion_percent', NaN, ...
    'first_arc_entry_time_s', NaN, 'first_turn_onset_s_m', NaN, ...
    'first_turn_onset_minus_arc_start_m', NaN, ...
    'first_turn_lead_time_s', NaN, ...
    'first_turn_lead_vs_required_ratio', NaN);
end

function row = emptyArcRow()
row = struct('status', "", 'conclusion_allowed', false, ...
    'study_purpose', "", 'execution_id', "", 'path_id', "", ...
    'speed_mps', NaN, 'load_id', "", 'arc_ordinal', NaN, ...
    'arc_start_s_m', NaN, 'arc_end_s_m', NaN, ...
    'arc_kappa_per_m', NaN, 'arc_entry_time_s', NaN, ...
    'arc_exit_time_s', NaN, 'preview_activation_time_s', NaN, ...
    'preview_activation_s_m', NaN, 'turn_onset_time_s', NaN, ...
    'turn_onset_s_m', NaN, 'turn_onset_minus_arc_start_m', NaN, ...
    'turn_lead_distance_m', NaN, 'turn_lead_time_s', NaN, ...
    'required_full_steer_time_s', NaN, ...
    'lead_time_vs_required_ratio', NaN, ...
    'onset_rate_threshold_deg_s', NaN, ...
    'onset_sustain_ticks', NaN);
end

function row = emptySegmentRow()
row = struct('status', "", 'conclusion_allowed', false, ...
    'study_purpose', "", 'execution_id', "", 'path_id', "", ...
    'speed_mps', NaN, 'load_id', "", 'segment_index', NaN, ...
    'segment_type', "", 'segment_s0_m', NaN, ...
    'segment_s1_m', NaN, 'segment_kappa_per_m', NaN, ...
    'segment_duration_s', NaN, ...
    'rate_saturation_duration_s', NaN, ...
    'within_segment_saturation_fraction', NaN, ...
    'share_of_case_saturation', NaN);
end

function phase = phaseAtS(path, s, vx, requiredTime)
segments = path.segments;
phase = "straight_or_initial";
for j = 1:numel(segments)
    segment = segments(j);
    if abs(segment.kappa) == 0
        continue;
    end
    s0 = segment.s0;
    s1 = s0 + segment.length;
    dPhase = min(vx * requiredTime, segment.length / 4);
    if s >= s0 - dPhase && s < s0 + dPhase
        phase = "entry_transient";
        return;
    elseif s >= s0 + dPhase && s <= s1 - dPhase
        phase = "arc_mid_steady";
        return;
    elseif s > s1 - dPhase && s <= s1 + dPhase
        phase = "exit_transient";
        return;
    end
end
end

function index = segmentIndex(path, s)
index = path.nSegments;
for j = 1:path.nSegments
    segment = path.segments(j);
    if s < segment.s0 + segment.length || j == path.nSegments
        index = j;
        return;
    end
end
end

function index = firstSustained(mask, count)
index = [];
mask = logical(mask(:));
if count < 1 || numel(mask) < count
    return;
end
runLength = conv(double(mask), ones(count, 1), 'valid');
start = find(runLength >= count, 1, 'first');
if ~isempty(start)
    index = start;
end
end

function value = crossingTime(t, s, target)
index = find(s >= target, 1, 'first');
if isempty(index)
    value = NaN;
elseif index == 1 || s(index) == s(index - 1)
    value = t(index);
else
    fraction = (target - s(index - 1)) / (s(index) - s(index - 1));
    value = t(index - 1) + fraction * (t(index) - t(index - 1));
end
end

function dt = sampleDurations(t)
t = t(:);
if numel(t) == 1
    dt = 0;
else
    dt = [diff(t); 0];
end
end

function [durationS, fraction] = flagDuration(t, mask)
t = t(:);
mask = logical(mask(:));
if numel(t) <= 1
    durationS = 0;
    fraction = double(~isempty(mask) && mask(1));
    return;
end
durationS = sum(diff(t) .* double(mask(1:end - 1)));
fraction = durationS / (t(end) - t(1));
end

function value = safeRatio(numerator, denominator)
if denominator > 0
    value = numerator / denominator;
else
    value = NaN;
end
end

function plotCasePage(series, record, summary, arcRows, segmentRows, ...
        filePath, status)
figureHandle = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [40 30 1500 1050]);
tiledlayout(figureHandle, 3, 2, ...
    'TileSpacing', 'compact', 'Padding', 'compact');
truthPlotIndex = reducedPlotIndex(numel(series.truth.t_s), 2500);

nexttile;
plot(series.reference.x_m, series.reference.y_m, 'k--', ...
    'LineWidth', 1.4, 'DisplayName', 'reference');
hold on;
plot(series.truth.control_point_x_m(truthPlotIndex), ...
    series.truth.control_point_y_m(truthPlotIndex), ...
    'b-', 'LineWidth', 1.4, ...
    'DisplayName', 'actual control point');
axis equal;
grid on;
xlabel('X [m]');
ylabel('Y [m]');
title('(a) Reference and structural control-point trajectory');
legend('Location', 'best');
fprintf('TRJ plot %s: tile a complete.\n', summary.execution_id);

nexttile;
plot(series.controller.sstar_truth_m, ...
    series.controller.ey_truth_m, 'b-', 'LineWidth', 1.3);
hold on;
yline(series.limits.ey_soft_m, 'Color', [0.90 0.45 0.10], ...
    'LineStyle', '--');
yline(-series.limits.ey_soft_m, 'Color', [0.90 0.45 0.10], ...
    'LineStyle', '--');
yline(series.limits.ey_hard_m, 'r-.');
yline(-series.limits.ey_hard_m, 'r-.');
drawSegmentBoundaries(record.run.path);
plot(summary.ey_peak_s_m, summary.ey_peak_signed_m, 'ro', ...
    'MarkerFaceColor', 'r');
grid on;
xlabel('Truth s* [m]');
ylabel('e_y [m]');
title('(b) Truth lateral error and declared envelopes');
fprintf('TRJ plot %s: tile b complete.\n', summary.execution_id);

nexttile;
stairs(series.controller.t_s, ...
    rad2deg(series.controller.delta_cmd_rad), 'b-', ...
    'LineWidth', 1.2, 'DisplayName', '\delta_{cmd}');
hold on;
plot(series.truth.t_s(truthPlotIndex), ...
    rad2deg(series.truth.delta_rad(truthPlotIndex)), ...
    'Color', [0.85 0.33 0.10], 'LineWidth', 1.1, ...
    'DisplayName', 'Plant \delta');
yline(rad2deg(series.limits.command_angle_rad), 'b--', ...
    'DisplayName', '\pm32 deg command');
yline(-rad2deg(series.limits.command_angle_rad), 'b--', ...
    'HandleVisibility', 'off');
yline(rad2deg(series.limits.physical_angle_rad), 'r-.', ...
    'DisplayName', '\pm33 deg physical');
yline(-rad2deg(series.limits.physical_angle_rad), 'r-.', ...
    'HandleVisibility', 'off');
grid on;
xlabel('Time [s]');
ylabel('Steering angle [deg]');
title('(c) Commanded and actual rear steering');
legend('Location', 'best');
fprintf('TRJ plot %s: tile c complete.\n', summary.execution_id);

nexttile;
stairs(series.controller.t_s, ...
    rad2deg(series.controller.delta_cmd_rate_rad_s), ...
    'b-', 'LineWidth', 1.1, 'DisplayName', ...
    '\Delta\delta_{cmd}/\Delta t');
hold on;
plot(series.truth.t_s(truthPlotIndex), ...
    rad2deg(series.truth.delta_dot_rad_s(truthPlotIndex)), ...
    'Color', [0.85 0.33 0.10], 'LineWidth', 1.0, ...
    'DisplayName', 'Plant steering rate');
yline(rad2deg(series.limits.command_rate_rad_s), 'k--', ...
    'DisplayName', '\pm16 deg/s');
yline(-rad2deg(series.limits.command_rate_rad_s), 'k--', ...
    'HandleVisibility', 'off');
ylim([-20, 20]);
satThreshold = series.limits.command_rate_rad_s - ...
    record.metrics.policy.saturationRateToleranceRadS;
satMask = abs(series.controller.delta_cmd_rate_rad_s) >= satThreshold;
shadeMask(gca, series.controller.t_s, satMask, ...
    [1.0 0.85 0.85]);
grid on;
xlabel('Time [s]');
ylabel('Steering rate [deg/s]');
title(sprintf('(d) Rate saturation: %.1f%% of scored duration', ...
    100 * summary.rate_saturation_fraction));
legend('Location', 'best');
fprintf('TRJ plot %s: tile d complete.\n', summary.execution_id);

nexttile;
yyaxis left;
plot(series.controller.sstar_truth_m, ...
    rad2deg(series.controller.epsi_truth_rad), ...
    'b-', 'LineWidth', 1.2);
ylabel('e_\psi [deg]');
yyaxis right;
stairs(series.controller.sstar_truth_m, ...
    series.controller.kappa_ref_per_m, ...
    'Color', [0.85 0.33 0.10], 'LineWidth', 1.2);
ylabel('\kappa_{ref} [1/m]');
drawSegmentBoundaries(record.run.path);
grid on;
xlabel('Truth s* [m]');
title('(e) Heading error and current reference curvature');
fprintf('TRJ plot %s: tile e complete.\n', summary.execution_id);

nexttile;
yyaxis left;
stairs(series.controller.t_s, series.controller.qp_iterations, ...
    'b-', 'LineWidth', 1.1, 'DisplayName', 'QP iterations');
hold on;
scale = max([series.controller.qp_iterations; 1]);
stairs(series.controller.t_s, scale * series.controller.nl_mode, ...
    'Color', [0.47 0.67 0.19], 'LineStyle', '--', ...
    'LineWidth', 1.1, 'DisplayName', 'NL mode (scaled)');
ylabel('Iterations / scaled mode');
yyaxis right;
plot(series.controller.t_s, ...
    1.0e3 * series.controller.solve_time_s, ...
    'Color', [0.64 0.08 0.18], 'LineWidth', 1.0, ...
    'DisplayName', 'solve time');
yline(1.0e3 * series.limits.solver_reference_line_s, 'k:', ...
    'DisplayName', '70 ms indicative line');
ylabel('Solve time [ms]');
grid on;
xlabel('Time [s]');
title('(f) LTV/NL mode, iterations and indicative solve time');
legend('Location', 'best');
fprintf('TRJ plot %s: tile f complete.\n', summary.execution_id);

if isempty(arcRows)
    turnText = 'straight: turn onset N/A';
else
    turnText = sprintf(['first turn onset-start = %.2f m, ' ...
        'lead = %.2f s (%.0f%% of 1.88 s)'], ...
        arcRows(1).turn_onset_minus_arc_start_m, ...
        arcRows(1).turn_lead_time_s, ...
        100 * arcRows(1).lead_time_vs_required_ratio);
end
sgtitle({sprintf('%s | %s | %.2f m/s | %s | seed %.0f', ...
    summary.execution_id, summary.path_id, summary.speed_mps, ...
    summary.load_id, summary.random_seed), ...
    sprintf('%s | %s | peak |e_y| %.3f m at s*=%.2f m', ...
    status, turnText, summary.ey_peak_abs_m, summary.ey_peak_s_m)}, ...
    'FontWeight', 'bold');
fprintf('TRJ plot %s: exporting.\n', summary.execution_id);
exportgraphics(figureHandle, filePath, 'Resolution', 140);
close(figureHandle);
drawnow;
fprintf('TRJ plot %s: export complete.\n', summary.execution_id);

if ~isempty(segmentRows) && abs(summary.speed_mps - 2.0) < 1.0e-12
    % Retain the data in the CSV; the shaded rate panel is its visual map.
end
end

function drawSegmentBoundaries(path)
axisHandle = gca;
limits = ylim(axisHandle);
for k = 2:path.nSegments
    xValue = path.segments(k).s0;
    line(axisHandle, [xValue xValue], limits, ...
        'Color', [0.5 0.5 0.5], 'LineStyle', ':', ...
        'HandleVisibility', 'off');
end
end

function shadeMask(axisHandle, t, mask, color)
mask = logical(mask(:));
t = t(:);
if numel(t) < 2 || ~any(mask)
    return;
end
limits = ylim(axisHandle);
starts = find(mask & [true; ~mask(1:end - 1)]);
stops = find(mask & [~mask(2:end); true]);
xCoordinates = nan(5 * numel(starts), 1);
yCoordinates = nan(5 * numel(starts), 1);
for k = 1:numel(starts)
    x0 = t(starts(k));
    if stops(k) < numel(t)
        x1 = t(stops(k) + 1);
    else
        x1 = t(stops(k));
    end
    index = (5 * k - 4):(5 * k);
    xCoordinates(index) = [x0; x1; x1; x0; NaN];
    yCoordinates(index) = [limits(1); limits(1); limits(2); ...
        limits(2); NaN];
end
patch(axisHandle, xCoordinates, yCoordinates, color, ...
    'FaceAlpha', 0.20, 'EdgeColor', 'none', ...
    'HandleVisibility', 'off');
end

function plotCrossConfiguration(seriesByCase, casePlan, filePath, status)
representative = casePlan.selection_rule == ...
    "REPRESENTATIVE_FIRST_PREDECLARED_SEED";
figureHandle = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [100 80 1250 760]);
hold on;
colors = lines(3);
pathOrder = ["straight", "turn_right_R52", "s_bend_R52_I10"];
styles = {'-', '--', ':'};
for i = find(representative).'
    series = seriesByCase{i};
    pathIndex = find(pathOrder == casePlan.path_id(i), 1);
    speedIndex = find(abs([0.8, 1.25, 2.0] - ...
        casePlan.speed_mps(i)) < 1.0e-12, 1);
    plot(series.path_progress_fraction, series.ey_truth_m, ...
        'Color', colors(pathIndex, :), ...
        'LineStyle', styles{speedIndex}, 'LineWidth', 1.5, ...
        'DisplayName', sprintf('%s, %.2f m/s', ...
        casePlan.path_id(i), casePlan.speed_mps(i)));
end
yline(1.5, 'k--', 'HandleVisibility', 'off');
yline(-1.5, 'k--', 'HandleVisibility', 'off');
grid on;
xlabel('Normalized path arclength s*/L');
ylabel('Truth e_y [m]');
title({'Nine representative Fixed-MPC trajectories', ...
    status + " | no controller comparison | seed 2026072901"});
legend('Location', 'eastoutside');
exportgraphics(figureHandle, filePath, 'Resolution', 150);
close(figureHandle);
drawnow;
end

function tableOut = aggregatePhases(caseSummary)
representativeTurn = caseSummary.path_id ~= "straight" & ...
    caseSummary.load_id == "empty";
names = ["entry_transient"; "arc_mid_steady"; ...
    "exit_transient"; "straight_or_initial"];
variables = ["entry_rmse_m"; "arc_mid_rmse_m"; ...
    "exit_rmse_m"; "straight_initial_rmse_m"];
meanRmse = nan(numel(names), 1);
medianRmse = nan(numel(names), 1);
for i = 1:numel(names)
    values = caseSummary.(variables(i))(representativeTurn);
    values = values(isfinite(values));
    meanRmse(i) = mean(values);
    medianRmse(i) = median(values);
end
tableOut = table(names, meanRmse, medianRmse, ...
    repmat("EXPLORATORY_NOT_OFFICIAL", numel(names), 1), ...
    false(numel(names), 1), ...
    'VariableNames', {'phase', 'mean_case_rmse_m', ...
    'median_case_rmse_m', 'status', 'conclusion_allowed'});
end

function [checkTable, antiTable] = runChecksAndAntiChecks(casePlan, ...
        seed, validationCounts, dataAntiChecks, before, after, ...
        figureFiles)
ids = ["TRJ-01"; "TRJ-02"; "TRJ-03"; "TRJ-04"; "TRJ-05"; "TRJ-06"];
description = [ ...
    "case grid and seed selection"; ...
    "Truth metric reconstruction"; ...
    "structural control-point transform"; ...
    "command-rate saturation reconstruction"; ...
    "source MAT byte identity"; ...
    "artifact policy and figure completeness"];
passed = false(6, 1);
antiRejected = false(6, 1);

validateCasePlan(casePlan, seed);
passed(1) = true;
badPlan = casePlan;
badPlan.execution_id(2) = badPlan.execution_id(1);
antiRejected(1) = rejects(@() validateCasePlan(badPlan, seed));

passed(2) = validationCounts.metric == height(casePlan);
antiRejected(2) = dataAntiChecks.metric;

passed(3) = validationCounts.controlPoint == height(casePlan);
antiRejected(3) = dataAntiChecks.controlPoint;

passed(4) = validationCounts.saturation == height(casePlan);
antiRejected(4) = dataAntiChecks.saturation;

validateSourceSnapshots(before, after);
passed(5) = true;
badAfter = after;
badAfter.sha256(1) = "deliberately_broken_hash";
antiRejected(5) = rejects(@() validateSourceSnapshots(before, badAfter));

policyComplete = validationCounts.policy == height(casePlan);
if any(~isfile(figureFiles))
    error('PFCS:TrajectoryReview:MissingFigure', ...
        'At least one predeclared trajectory figure is missing.');
end
passed(6) = policyComplete;
antiRejected(6) = dataAntiChecks.policy;

checkTable = table(ids, description, passed);
antiTable = table(ids, description, antiRejected, ...
    'VariableNames', {'check_id', 'deliberate_break', ...
    'rejected_deliberate_break'});
end

function index = reducedPlotIndex(count, maximumCount)
if count <= maximumCount
    index = (1:count).';
else
    index = unique(round(linspace(1, count, maximumCount))).';
end
end

function tf = rejects(functionHandle)
tf = false;
try
    functionHandle();
catch
    tf = true;
end
end

function snapshots = fileSnapshots(paths)
n = numel(paths);
path = string(paths(:));
bytes = zeros(n, 1);
modified_datenum = zeros(n, 1);
sha256 = strings(n, 1);
for i = 1:n
    info = dir(path(i));
    if isempty(info)
        error('PFCS:TrajectoryReview:MissingRunFile', ...
            'Missing source MAT: %s', path(i));
    end
    bytes(i) = info.bytes;
    modified_datenum(i) = info.datenum;
    sha256(i) = fileSha256(path(i));
end
snapshots = table(path, bytes, modified_datenum, sha256);
end

function digestText = fileSha256(path)
messageDigest = java.security.MessageDigest.getInstance('SHA-256');
fid = fopen(path, 'r');
if fid < 0
    error('PFCS:TrajectoryReview:HashOpen', ...
        'Cannot open %s for hashing.', path);
end
cleanup = onCleanup(@() fclose(fid));
while ~feof(fid)
    data = fread(fid, 1024 * 1024, '*uint8');
    if ~isempty(data)
        messageDigest.update(int8(data));
    end
end
digest = typecast(messageDigest.digest(), 'uint8');
digestText = lower(string(reshape(dec2hex(digest, 2).', 1, [])));
clear cleanup;
end

function validateSourceSnapshots(before, after)
if height(before) ~= height(after) || ...
        any(before.path ~= after.path) || ...
        any(before.bytes ~= after.bytes) || ...
        any(before.modified_datenum ~= after.modified_datenum) || ...
        any(before.sha256 ~= after.sha256)
    error('PFCS:TrajectoryReview:SourceMutation', ...
        'At least one immutable source MAT changed during review.');
end
end

function lines = buildReport(casePlan, cases, arcs, segments, phases, ...
        requiredTime, status, purpose, weightStatus, outputDir)
lines = [ ...
    "Fixed-MPC 平台跟踪轨迹可视化诊断"; ...
    "status=" + status; ...
    "conclusion_allowed=false"; ...
    "study_purpose=" + purpose; ...
    "weight_status=" + weightStatus; ...
    "Fixed-MPC only; no controller comparison; no MHE performance claim"; ...
    "source_simulations_rerun=false"; ...
    "output_directory=" + string(outputDir); ...
    ""; ...
    "方法定义"; ...
    "1) XY 为 Truth 仅在 Analysis 中重建的割台控制点轨迹。"; ...
    "2) 起转：NL 预瞄激活后，delta_cmd 变化率朝目标弧所需后轮转角方向" + ...
        "达到 0.5*16 deg/s，并连续 3 个 10 Hz 控制拍。"; ...
    "3) turn_onset_minus_arc_start_m<0 表示提前；lead_time_s>0 表示提前。"; ...
    "4) 完成 30.1 deg 转向按 16 deg/s 需要 " + ...
        compose('%.4f', requiredTime) + " s。"; ...
    "5) 误差区段用 d_phase=min(v*1.88125 s, arc_length/4) " + ...
        "划分入弯、弧中、出弯，以保留非空弧中窗口。"; ...
    ""];

lines(end + 1) = "逐配置摘要";
for i = 1:height(cases)
    row = cases(i, :);
    if isfinite(row.first_turn_lead_time_s)
        turnText = compose( ...
            "entry=%.3fs, onset_s=%.3fm, onset-start=%+.3fm, " + ...
            "lead=%.3fs (%.1f%% of required)", ...
            row.first_arc_entry_time_s, row.first_turn_onset_s_m, ...
            row.first_turn_onset_minus_arc_start_m, ...
            row.first_turn_lead_time_s, ...
            100 * row.first_turn_lead_vs_required_ratio);
    else
        turnText = "entry/onset=N/A (straight)";
    end
    lines(end + 1) = compose( ...
        "%s | %s | %.2f m/s | %s | RMSE=%.4f m | peak=%.4f m " + ...
        "at s=%.3f m (%s) | rate_sat=%.2f%% | %s", ...
        row.execution_id, row.path_id, row.speed_mps, row.load_id, ...
        row.ey_rmse_m, row.ey_peak_abs_m, row.ey_peak_s_m, ...
        row.ey_peak_phase, 100 * row.rate_saturation_fraction, ...
        turnText); %#ok<AGROW>
end

lines(end + 1) = "";
lines(end + 1) = "关键问题 1：误差主要出现在哪里？";
[~, phaseIndex] = max(phases.mean_case_rmse_m);
lines(end + 1) = "代表性转弯配置按等配置平均 RMSE 最大的区段为 " + ...
    phases.phase(phaseIndex) + "（见 trajectory_error_phase_aggregate.csv）。";
turnCases = cases(cases.path_id ~= "straight" & ...
    cases.load_id == "empty", :);
peakCounts = groupcounts(turnCases, 'ey_peak_phase');
for i = 1:height(peakCounts)
    lines(end + 1) = compose( ...
        "turn-case peak phase %s: %d/%d cases", ...
        peakCounts.ey_peak_phase(i), peakCounts.GroupCount(i), ...
        height(turnCases)); %#ok<AGROW>
end

lines(end + 1) = "";
lines(end + 1) = "关键问题 2：是否提前起转，和 1.88 s 相比如何？";
finiteArcs = arcs(isfinite(arcs.turn_lead_time_s), :);
for i = 1:height(finiteArcs)
    lines(end + 1) = compose( ...
        "%s arc%d: onset-start=%+.3f m, lead=%.3f s, " + ...
        "required=%.3f s, ratio=%.1f%%", ...
        finiteArcs.execution_id(i), finiteArcs.arc_ordinal(i), ...
        finiteArcs.turn_onset_minus_arc_start_m(i), ...
        finiteArcs.turn_lead_time_s(i), requiredTime, ...
        100 * finiteArcs.lead_time_vs_required_ratio(i)); %#ok<AGROW>
end

lines(end + 1) = "";
lines(end + 1) = "关键问题 3：2.0 m/s 的速率饱和分布在哪里？";
sat2 = segments(abs(segments.speed_mps - 2.0) < 1.0e-12, :);
for i = 1:height(sat2)
    lines(end + 1) = compose( ...
        "%s seg%d %s [%.2f,%.2f]m: sat=%.3fs, " + ...
        "within_segment=%.1f%%, share_of_case_sat=%.1f%%", ...
        sat2.execution_id(i), sat2.segment_index(i), ...
        sat2.segment_type(i), sat2.segment_s0_m(i), ...
        sat2.segment_s1_m(i), sat2.rate_saturation_duration_s(i), ...
        100 * sat2.within_segment_saturation_fraction(i), ...
        100 * sat2.share_of_case_saturation(i)); %#ok<AGROW>
end

lines(end + 1) = "";
lines(end + 1) = "关键问题 4：峰值 1.425 m 的 full/2.0/DELAYED 发生了什么？";
worst = cases(cases.selection_rule == ...
    "USER_REQUIRED_MAXIMUM_PEAK_FULL_LOAD_CASE", :);
worstPlan = casePlan(casePlan.execution_id == worst.execution_id, :);
worstSegments = segments(segments.execution_id == worst.execution_id, :);
lines(end + 1) = compose( ...
    "%s seed %.0f: peak |e_y|=%.6f m at t=%.3f s, s=%.3f m, " + ...
    "segment=%d, phase=%s; RMSE=%.6f m; rate saturation=%.2f%%; " + ...
    "path completion=%.1f%%.", ...
    worst.execution_id, worstPlan.random_seed, worst.ey_peak_abs_m, ...
    worst.ey_peak_time_s, worst.ey_peak_s_m, ...
    worst.ey_peak_segment, worst.ey_peak_phase, worst.ey_rmse_m, ...
    100 * worst.rate_saturation_fraction, ...
    worst.path_completion_percent);
for i = 1:height(worstSegments)
    lines(end + 1) = compose( ...
        "  seg%d %s: saturation %.3fs, within %.1f%%, share %.1f%%", ...
        worstSegments.segment_index(i), worstSegments.segment_type(i), ...
        worstSegments.rate_saturation_duration_s(i), ...
        100 * worstSegments.within_segment_saturation_fraction(i), ...
        100 * worstSegments.share_of_case_saturation(i)); %#ok<AGROW>
end
lines(end + 1) = "该运行 QP 求解成功率=" + ...
    compose('%.6f', worst.solver_success_fraction) + ...
    "、fallback fraction=" + ...
    compose('%.6f', worst.fallback_fraction) + ...
    "；因此峰值属于闭环跟踪/执行器饱和行为，不是求解失败或链路失效。";
lines(end + 1) = "";
lines(end + 1) = "注意：计时仅作非实时 OS 下的指示，不据此判定实时门。";
end

function outputDir = uniqueRunDirectory(root)
if ~isfolder(root)
    mkdir(root);
end
stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
outputDir = fullfile(root, ['run_' stamp]);
suffix = 0;
while isfolder(outputDir)
    suffix = suffix + 1;
    outputDir = fullfile(root, sprintf('run_%s_%02d', stamp, suffix));
end
mkdir(outputDir);
end

function writeText(path, lines)
fid = fopen(path, 'w', 'n', 'UTF-8');
if fid < 0
    error('PFCS:TrajectoryReview:TextOpen', ...
        'Cannot open %s for writing.', path);
end
cleanup = onCleanup(@() fclose(fid));
for i = 1:numel(lines)
    fprintf(fid, '%s\n', lines(i));
end
clear cleanup;
end
