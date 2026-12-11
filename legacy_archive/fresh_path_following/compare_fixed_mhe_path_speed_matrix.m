function report = compare_fixed_mhe_path_speed_matrix( ...
        fixedSourceDir, mheSourceDir, action)
%COMPARE_FIXED_MHE_PATH_SPEED_MATRIX Pair two sealed exploratory matrices.
%
% REPORT = COMPARE_FIXED_MHE_PATH_SPEED_MATRIX() reads the latest sealed
% Fixed-MPC and MHE-ANMPC 4-path x 3-speed matrices, verifies a one-to-one
% scenario pairing and equal Plant-t0 controller snapshots, writes paired
% data plus twenty comparison figures, and seals the comparison artifact.
% It never reruns Simulink and never writes either source directory.

if nargin < 1
    fixedSourceDir = "";
end
if nargin < 2
    mheSourceDir = "";
end
if nargin < 3
    action = "run";
end
if ~isTextScalar(action)
    error('PFCS:FixedMheComparison:Action', ...
        'action must be "run" or "plan".');
end
action = lower(string(action));
if ~any(action == ["run", "plan"])
    error('PFCS:FixedMheComparison:Action', ...
        'action must be "run" or "plan".');
end

rootDir = fileparts(mfilename('fullpath'));
addpath(rootDir, fullfile(rootDir, 'src'));
fixedRoot = fullfile(rootDir, 'results', ...
    'fixed_mpc_path_speed_matrix');
mheRoot = fullfile(rootDir, 'results', ...
    'mhe_anmpc_path_speed_matrix');
fixedSourceDir = resolveSourceDirectory(fixedRoot, fixedSourceDir, ...
    'PFCS:FixedMheComparison:FixedSource');
mheSourceDir = resolveSourceDirectory(mheRoot, mheSourceDir, ...
    'PFCS:FixedMheComparison:MheSource');
fixedLifecycle = validateLifecycle(fixedRoot, fixedSourceDir, "Fixed-MPC");
mheLifecycle = validateLifecycle(mheRoot, mheSourceDir, "MHE-ANMPC");
fixedSummary = readSummary(fixedSourceDir, "fixed-MPC");
mheSummary = readSummary(mheSourceDir, "MHE-ANMPC");
[fixedSummary, mheSummary] = pairSummaries(fixedSummary, mheSummary);
figurePlan = buildFigurePlan(fixedSummary, mheSummary);

plan = struct();
plan.schema_version = "PFCS_FIXED_MHE_MATRIX_COMPARISON_PLAN_V1";
plan.status = "EXPLORATORY_NOT_OFFICIAL";
plan.dataset_role = "DIAGNOSTIC_ONLY";
plan.study_purpose = "FIXED_VS_MHE_ANMPC_PAIRED_COMPARISON";
plan.conclusion_allowed = false;
plan.controller_comparison = true;
plan.simulations_rerun = false;
plan.controllers_share_mpc_core = false;
plan.numerical_mpc_structure_equal_at_t0 = ...
    numericControllerConfigurationsEqual();
plan.fixed_source_directory = string(fixedSourceDir);
plan.mhe_source_directory = string(mheSourceDir);
plan.fixed_source_lifecycle = fixedLifecycle;
plan.mhe_source_lifecycle = mheLifecycle;
plan.fixed_summary = fixedSummary;
plan.mhe_summary = mheSummary;
plan.figure_plan = figurePlan;
if action == "plan"
    report = plan;
    return;
end

outputRoot = fullfile(rootDir, 'results', ...
    'fixed_vs_mhe_path_speed_comparison');
if ~isfolder(outputRoot)
    mkdir(outputRoot);
end
outputDir = uniqueRunDirectory(outputRoot);
identity = lifecycleIdentity(plan, rootDir);
[creationInfo, lease] = pfcs_result_lifecycle( ...
    "create", outputRoot, outputDir, identity);
cleanupLifecycle = onCleanup(@() safeReleaseLifecycle( ...
    outputRoot, outputDir, lease));
guard = struct('allowed_root', outputRoot, ...
    'run_directory', outputDir, 'lease', lease);
figureDir = fullfile(outputDir, 'figures');
dataDir = fullfile(outputDir, 'paired_data');
ensureDirectory(figureDir, guard);
ensureDirectory(dataDir, guard);

writeTableChecked(figurePlan, fullfile(outputDir, ...
    'predeclared_figure_plan.csv'), guard);
writeTableChecked(fixedSummary, fullfile(outputDir, ...
    'fixed_source_summary.csv'), guard);
writeTableChecked(mheSummary, fullfile(outputDir, ...
    'mhe_source_summary.csv'), guard);
writeTextChecked(fullfile(outputDir, 'predeclared_comparison_scope.txt'), ...
    predeclaredLines(plan), guard);

[pairs, rebuildChecks] = loadPairs(fixedSourceDir, mheSourceDir, ...
    fixedSummary, mheSummary);
pairedSummary = buildPairedSummary(fixedSummary, mheSummary);
writeTableChecked(pairedSummary, fullfile(outputDir, ...
    'paired_performance_summary.csv'), guard);
writeTableChecked(rebuildChecks, fullfile(outputDir, ...
    'source_rebuild_checks.csv'), guard);
for pairIndex = 1:numel(pairs)
    native = pairedNativeSeriesTable(pairs{pairIndex});
    writeTableChecked(native, fullfile(dataDir, ...
        lower(pairs{pairIndex}.id) + "_paired_native_timeseries.csv"), guard);
end

manifest = generateFigures(pairs, pairedSummary, figurePlan, ...
    figureDir, guard);
writeTableChecked(manifest, fullfile(outputDir, ...
    'figure_manifest.csv'), guard);

fixedAfter = validateLifecycle(fixedRoot, fixedSourceDir, "Fixed-MPC");
mheAfter = validateLifecycle(mheRoot, mheSourceDir, "MHE-ANMPC");
checks = comparisonChecks(plan, pairedSummary, rebuildChecks, manifest, ...
    fixedLifecycle, fixedAfter, mheLifecycle, mheAfter, figureDir);
writeTableChecked(checks, fullfile(outputDir, ...
    'comparison_checks.csv'), guard);
writeTextChecked(fullfile(outputDir, 'README_zh.txt'), ...
    reportLines(plan, pairedSummary, manifest, checks), guard);

artifactMeta = struct();
artifactMeta.schema_version = ...
    "PFCS_FIXED_MHE_MATRIX_COMPARISON_ARTIFACT_V1";
artifactMeta.status = plan.status;
artifactMeta.dataset_role = plan.dataset_role;
artifactMeta.study_purpose = plan.study_purpose;
artifactMeta.conclusion_allowed = false;
artifactMeta.simulations_rerun = false;
artifactMeta.fixed_source_directory = string(fixedSourceDir);
artifactMeta.mhe_source_directory = string(mheSourceDir);
artifactMeta.fixed_source_lifecycle_before = fixedLifecycle;
artifactMeta.fixed_source_lifecycle_after = fixedAfter;
artifactMeta.mhe_source_lifecycle_before = mheLifecycle;
artifactMeta.mhe_source_lifecycle_after = mheAfter;
artifactMeta.output_directory = string(outputDir);
artifactMeta.output_lifecycle_at_creation = creationInfo;
artifactMeta.created_at_local = string(datetime('now', ...
    'TimeZone', 'local', ...
    'Format', "yyyy-MM-dd'T'HH:mm:ss.SSSXXX"));
writeMatChecked(fullfile(outputDir, 'comparison_data.mat'), ...
    struct('artifact_meta', artifactMeta, 'plan', plan, ...
    'pairs', {pairs}, 'paired_summary', pairedSummary, ...
    'rebuild_checks', rebuildChecks, 'figure_manifest', manifest, ...
    'comparison_checks', checks), guard);

sealed = pfcs_result_lifecycle("seal", outputRoot, outputDir, lease);
clear cleanupLifecycle;
inspected = pfcs_result_lifecycle("inspect", outputRoot, outputDir);
if string(inspected.state) ~= "SEALED" || ...
        string(inspected.integrity_status) ~= "MATCH" || ...
        ~logical(inspected.manifest_verified)
    error('PFCS:FixedMheComparison:Seal', ...
        'The comparison artifact failed post-seal integrity verification.');
end

report = struct();
report.schema_version = artifactMeta.schema_version;
report.status = plan.status;
report.dataset_role = plan.dataset_role;
report.study_purpose = plan.study_purpose;
report.conclusion_allowed = false;
report.simulations_rerun = false;
report.fixed_source_directory = string(fixedSourceDir);
report.mhe_source_directory = string(mheSourceDir);
report.output_directory = string(outputDir);
report.figure_count = height(manifest);
report.paired_summary = pairedSummary;
report.figure_manifest = manifest;
report.checks = checks;
report.lifecycle = sealed;
report.integrity = inspected;
end

function tf = isTextScalar(value)
tf = (ischar(value) && isrow(value)) || ...
    (isstring(value) && isscalar(value));
end

function sourceDir = resolveSourceDirectory(sourceRoot, raw, errorId)
if ~isTextScalar(raw)
    error(errorId, 'Source directory must be a text scalar.');
end
raw = strtrim(string(raw));
if strlength(raw) > 0
    sourceDir = char(raw);
    return;
end
entries = dir(fullfile(sourceRoot, 'run_*'));
entries = entries([entries.isdir]);
[~, order] = sort([entries.datenum], 'descend');
sourceDir = "";
for entryIndex = order
    candidate = fullfile(entries(entryIndex).folder, ...
        entries(entryIndex).name);
    try
        info = pfcs_result_lifecycle("inspect", sourceRoot, candidate);
        if string(info.state) == "SEALED" && ...
                string(info.integrity_status) == "MATCH"
            sourceDir = string(candidate);
            break;
        end
    catch
    end
end
if strlength(sourceDir) == 0
    error(errorId, ...
        'No sealed, integrity-matched matrix source was found.');
end
sourceDir = char(sourceDir);
end

function lifecycle = validateLifecycle(sourceRoot, sourceDir, label)
lifecycle = pfcs_result_lifecycle("inspect", sourceRoot, sourceDir);
if string(lifecycle.state) ~= "SEALED" || ...
        string(lifecycle.integrity_status) ~= "MATCH" || ...
        ~logical(lifecycle.manifest_verified)
    error('PFCS:FixedMheComparison:SourceLifecycle', ...
        '%s source must be sealed and integrity matched.', label);
end
end

function summary = readSummary(sourceDir, classification)
file = fullfile(sourceDir, 'scenario_summary.csv');
if ~isfile(file)
    error('PFCS:FixedMheComparison:MissingSummary', ...
        'Missing source summary %s.', file);
end
summary = readtable(file, 'TextType', 'string');
textFields = {'scenario_id','path_id','status','dataset_role', ...
    'controller_classification','ledger_status','execution_status', ...
    'termination_reason','outcome_status','raw_mat_relative_path'};
for fieldIndex = 1:numel(textFields)
    summary.(textFields{fieldIndex}) = ...
        string(summary.(textFields{fieldIndex}));
end
expectedPaths = ["straight_L60"; "turn_left_R52"; ...
    "turn_right_R52"; "compound_omega_L60_S3_R52"];
expectedSpeeds = [0.8; 1.25; 2.0];
keys = summary.path_id + "|" + compose('%.17g', summary.speed_mps);
if height(summary) ~= 12 || numel(unique(keys)) ~= 12 || ...
        ~all(ismember(summary.path_id, expectedPaths)) || ...
        ~all(ismember(summary.speed_mps, expectedSpeeds))
    error('PFCS:FixedMheComparison:SourceGrid', ...
        'A source is not the declared four-path by three-speed grid.');
end
if any(summary.status ~= "EXPLORATORY_NOT_OFFICIAL") || ...
        any(summary.dataset_role ~= "DIAGNOSTIC_ONLY") || ...
        any(summary.controller_classification ~= classification) || ...
        any(logical(summary.conclusion_allowed))
    error('PFCS:FixedMheComparison:SourcePolicy', ...
        'A source has an incompatible exploratory policy.');
end
end

function [fixed, mhe] = pairSummaries(fixed, mhe)
fixed.key = fixed.path_id + "|" + compose('%.17g', fixed.speed_mps);
mhe.key = mhe.path_id + "|" + compose('%.17g', mhe.speed_mps);
[~, fixedOrder] = sort(fixed.key);
[~, mheOrder] = sort(mhe.key);
fixed = fixed(fixedOrder, :);
mhe = mhe(mheOrder, :);
if ~isequal(fixed.key, mhe.key)
    error('PFCS:FixedMheComparison:Pairing', ...
        'Fixed-MPC and MHE-ANMPC scenario grids do not pair one to one.');
end
fixed.scenario_order = (1:height(fixed)).';
mhe.scenario_order = fixed.scenario_order;
end

function figurePlan = buildFigurePlan(fixed, mhe)
n = 20;
figureId = strings(n, 1);
filename = strings(n, 1);
figureType = strings(n, 1);
sourceIds = strings(n, 1);
description = strings(n, 1);
row = 0;
for scenarioIndex = 1:12
    row = row + 1;
    figureId(row) = "paired_scenario_" + compose('%02d', scenarioIndex);
    filename(row) = figureId(row) + "_" + ...
        lower(fixed.path_id(scenarioIndex)) + "_v" + ...
        replace(compose('%.2f', fixed.speed_mps(scenarioIndex)), '.', 'p') + ...
        ".png";
    figureType(row) = "PAIRED_SCENARIO_DASHBOARD";
    sourceIds(row) = fixed.scenario_id(scenarioIndex) + ";" + ...
        mhe.scenario_id(scenarioIndex);
    description(row) = "同一路径速度下两控制器轨迹、误差、命令和求解对比";
end
paths = ["straight_L60"; "turn_left_R52"; ...
    "turn_right_R52"; "compound_omega_L60_S3_R52"];
for pathIndex = 1:numel(paths)
    row = row + 1;
    figureId(row) = "paired_path_" + lower(paths(pathIndex));
    filename(row) = figureId(row) + ".png";
    figureType(row) = "PAIRED_PATH_SPEED_COMPARISON";
    mask = fixed.path_id == paths(pathIndex);
    sourceIds(row) = strjoin([fixed.scenario_id(mask); ...
        mhe.scenario_id(mask)], ";");
    description(row) = "同一路径三档速度的双控制器性能对比";
end
summaryIds = ["paired_summary_tracking"; ...
    "paired_summary_control_runtime"; ...
    "paired_summary_outcomes"; ...
    "paired_summary_mhe_initialization"];
summaryDescriptions = ["十二场景跟踪误差配对对比"; ...
    "转向命令与MPC运行时间配对对比"; ...
    "完成度、求解成功和失败状态对比"; ...
    "同初始快照审计与MHE输出诊断"];
for summaryIndex = 1:numel(summaryIds)
    row = row + 1;
    figureId(row) = summaryIds(summaryIndex);
    filename(row) = summaryIds(summaryIndex) + ".png";
    figureType(row) = "PAIRED_MATRIX_SUMMARY";
    sourceIds(row) = strjoin([fixed.scenario_id; mhe.scenario_id], ";");
    description(row) = summaryDescriptions(summaryIndex);
end
figurePlan = table(figureId, filename, figureType, sourceIds, ...
    description, repmat("EXPLORATORY_NOT_OFFICIAL", n, 1), ...
    false(n, 1), 'VariableNames', {'figure_id','filename', ...
    'figure_type','source_scenario_ids','description','status', ...
    'conclusion_allowed'});
end

function identity = lifecycleIdentity(plan, rootDir)
identity = struct();
identity.schema_version = "PFCS_FIXED_MHE_COMPARISON_LIFECYCLE_V1";
identity.status = plan.status;
identity.dataset_role = plan.dataset_role;
identity.study_purpose = plan.study_purpose;
identity.conclusion_allowed = false;
identity.fixed_source_directory = plan.fixed_source_directory;
identity.mhe_source_directory = plan.mhe_source_directory;
identity.fixed_source_content_tree_sha256 = ...
    plan.fixed_source_lifecycle.content_tree_sha256;
identity.mhe_source_content_tree_sha256 = ...
    plan.mhe_source_lifecycle.content_tree_sha256;
identity.figure_plan = plan.figure_plan;
identity.driver_sha256 = fileSha256(fullfile(rootDir, ...
    'compare_fixed_mhe_path_speed_matrix.m'));
end

function lines = predeclaredLines(plan)
lines = [ ...
    "Fixed-MPC 与 MHE-ANMPC 路径—速度配对比较预声明"; ...
    "status=" + plan.status; ...
    "dataset_role=" + plan.dataset_role; ...
    "conclusion_allowed=false"; ...
    "controller_comparison=true"; ...
    "simulations_rerun=false"; ...
    "controllers_share_mpc_core=false"; ...
    "numerical_mpc_structure_equal_at_t0=" + ...
        string(plan.numerical_mpc_structure_equal_at_t0); ...
    "pair_count=12"; ...
    "figure_count=20"; ...
    "fixed_source=" + plan.fixed_source_directory; ...
    "mhe_source=" + plan.mhe_source_directory; ...
    "metric_delta_rule=MHE minus Fixed"; ...
    "relative_change_percent=100*(MHE-Fixed)/abs(Fixed)" ];
end

function [pairs, checks] = loadPairs(fixedDir, mheDir, fixed, mhe)
n = height(fixed);
pairs = cell(n, 1);
scenarioKey = fixed.key;
fixedMetricError = nan(n, 1);
mheMetricError = nan(n, 1);
recordValid = false(n, 1);
for pairIndex = 1:n
    fixedRecord = loadRecord(fixedDir, ...
        fixed.raw_mat_relative_path(pairIndex));
    mheRecord = loadRecord(mheDir, mhe.raw_mat_relative_path(pairIndex));
    fixedSeries = pfcs_performance_series( ...
        fixedRecord.run, fixedRecord.metrics);
    mheSeries = pfcs_performance_series(mheRecord.run, mheRecord.metrics);
    fixedRebuilt = pfcs_metrics(fixedRecord.run);
    mheRebuilt = pfcs_metrics(mheRecord.run);
    fixedMetricError(pairIndex) = max(abs([ ...
        fixedRebuilt.tracking_true_ey_rmse_m - ...
        fixed.truth_ey_rmse_m(pairIndex), ...
        fixedRebuilt.tracking_true_epsi_rmse_rad - ...
        fixed.truth_epsi_rmse_rad(pairIndex)]));
    mheMetricError(pairIndex) = max(abs([ ...
        mheRebuilt.tracking_true_ey_rmse_m - ...
        mhe.truth_ey_rmse_m(pairIndex), ...
        mheRebuilt.tracking_true_epsi_rmse_rad - ...
        mhe.truth_epsi_rmse_rad(pairIndex)]));
    recordValid(pairIndex) = ...
        string(fixedRecord.controller_classification) == "fixed-MPC" && ...
        string(mheRecord.controller_classification) == "MHE-ANMPC";
    item = struct();
    item.id = "PAIR_" + upper(fixed.path_id(pairIndex)) + "_V" + ...
        replace(compose('%.2f', fixed.speed_mps(pairIndex)), '.', 'P');
    item.key = scenarioKey(pairIndex);
    item.fixed_summary = fixed(pairIndex, :);
    item.mhe_summary = mhe(pairIndex, :);
    item.fixed_record = fixedRecord;
    item.mhe_record = mheRecord;
    item.fixed_run = fixedRecord.run;
    item.mhe_run = mheRecord.run;
    item.fixed_series = fixedSeries;
    item.mhe_series = mheSeries;
    pairs{pairIndex} = item;
end
passed = fixedMetricError <= 1e-10 & mheMetricError <= 1e-10 & recordValid;
checks = table(scenarioKey, fixedMetricError, mheMetricError, ...
    recordValid, passed);
if ~all(passed)
    error('PFCS:FixedMheComparison:RebuildMismatch', ...
        'At least one source record failed metric reconstruction.');
end
end

function record = loadRecord(sourceDir, relativePath)
path = fullfile(sourceDir, strrep(relativePath, '\', filesep));
saved = load(path, 'record');
if ~isfield(saved, 'record') || ~isstruct(saved.record) || ...
        ~isscalar(saved.record) || ~isfield(saved.record, 'run')
    error('PFCS:FixedMheComparison:RecordSchema', ...
        'Source record %s is missing or malformed.', path);
end
record = saved.record;
end

function paired = buildPairedSummary(fixed, mhe)
n = height(fixed);
paired = table((1:n).', fixed.key, fixed.path_id, fixed.speed_mps, ...
    fixed.scenario_id, mhe.scenario_id, fixed.ledger_status, ...
    mhe.ledger_status, fixed.outcome_status, mhe.outcome_status, ...
    'VariableNames', {'pair_order','scenario_key','path_id','speed_mps', ...
    'fixed_scenario_id','mhe_scenario_id','fixed_ledger_status', ...
    'mhe_ledger_status','fixed_outcome_status','mhe_outcome_status'});
paired.fixed_ey_rmse_m = fixed.truth_ey_rmse_m;
paired.mhe_ey_rmse_m = mhe.truth_ey_rmse_m;
paired.ey_rmse_delta_m = mhe.truth_ey_rmse_m - fixed.truth_ey_rmse_m;
paired.ey_rmse_relative_change_percent = relativeChange( ...
    fixed.truth_ey_rmse_m, mhe.truth_ey_rmse_m);
paired.fixed_ey_peak_abs_m = fixed.truth_ey_peak_abs_m;
paired.mhe_ey_peak_abs_m = mhe.truth_ey_peak_abs_m;
paired.ey_peak_delta_m = mhe.truth_ey_peak_abs_m - ...
    fixed.truth_ey_peak_abs_m;
paired.fixed_epsi_rmse_rad = fixed.truth_epsi_rmse_rad;
paired.mhe_epsi_rmse_rad = mhe.truth_epsi_rmse_rad;
paired.epsi_rmse_delta_rad = mhe.truth_epsi_rmse_rad - ...
    fixed.truth_epsi_rmse_rad;
paired.fixed_path_completion_percent = fixed.path_completion_percent;
paired.mhe_path_completion_percent = mhe.path_completion_percent;
paired.completion_delta_percent = mhe.path_completion_percent - ...
    fixed.path_completion_percent;
paired.fixed_command_peak_abs_rad = fixed.command_peak_abs_rad;
paired.mhe_command_peak_abs_rad = mhe.command_peak_abs_rad;
paired.command_peak_delta_rad = mhe.command_peak_abs_rad - ...
    fixed.command_peak_abs_rad;
paired.fixed_mpc_core_time_p95_ms = fixed.mpc_core_time_p95_ms;
paired.mhe_mpc_core_time_p95_ms = mhe.mpc_core_time_p95_ms;
paired.mpc_core_time_p95_delta_ms = mhe.mpc_core_time_p95_ms - ...
    fixed.mpc_core_time_p95_ms;
paired.fixed_mpc_solver_success_fraction = ...
    fixed.mpc_solver_success_fraction;
paired.mhe_mpc_solver_success_fraction = mhe.mpc_solver_success_fraction;
paired.mhe_valid_fraction = mhe.mhe_valid_fraction;
paired.mhe_solve_time_p95_ms = mhe.mhe_solve_time_p95_ms;
paired.fixed_initial_snapshot_sha256 = ...
    string(fixed.fixed_initial_parameter_snapshot_sha256);
paired.mhe_initial_snapshot_sha256 = ...
    string(mhe.anmpc_initial_parameter_snapshot_sha256);
paired.initial_snapshot_hash_equal = ...
    paired.fixed_initial_snapshot_sha256 == ...
    paired.mhe_initial_snapshot_sha256;
paired.status = repmat("EXPLORATORY_NOT_OFFICIAL", n, 1);
paired.conclusion_allowed = false(n, 1);
end

function value = relativeChange(fixed, mhe)
value = 100*(mhe-fixed)./abs(fixed);
value(abs(fixed) <= eps) = NaN;
end

function tbl = pairedNativeSeriesTable(item)
fixed = nativeControllerTable(item.fixed_series.controller, ...
    "fixed-MPC", item.key);
mhe = nativeControllerTable(item.mhe_series.controller, ...
    "MHE-ANMPC", item.key);
tbl = [fixed; mhe];
end

function tbl = nativeControllerTable(series, controllerId, scenarioKey)
n = numel(series.t_s);
tbl = table(repmat(scenarioKey, n, 1), repmat(controllerId, n, 1), ...
    series.t_s, series.time_from_score_start_s, ...
    series.path_progress_percent, series.ey_truth_m, ...
    rad2deg(series.epsi_truth_rad), rad2deg(series.delta_cmd_rad), ...
    rad2deg(series.delta_cmd_rate_rad_s), 1e3*series.solve_time_s, ...
    series.exitflag, series.fallback_code, ...
    repmat("EXPLORATORY_NOT_OFFICIAL", n, 1), false(n, 1), ...
    'VariableNames', {'scenario_key','controller_id','time_s', ...
    'time_from_score_start_s','path_progress_percent','ey_truth_m', ...
    'epsi_truth_deg','delta_cmd_deg','delta_cmd_rate_deg_s', ...
    'mpc_solve_time_ms','exitflag','fallback_code','status', ...
    'conclusion_allowed'});
end

function manifest = generateFigures(pairs, paired, figurePlan, ...
        figureDir, guard)
generated = false(height(figurePlan), 1);
bytes = zeros(height(figurePlan), 1);
widthPx = zeros(height(figurePlan), 1);
heightPx = zeros(height(figurePlan), 1);
row = 0;
for pairIndex = 1:numel(pairs)
    row = row + 1;
    file = fullfile(figureDir, figurePlan.filename(row));
    plotPairedScenario(pairs{pairIndex}, file, guard);
    [generated(row), bytes(row), widthPx(row), heightPx(row)] = ...
        inspectFigure(file);
end
paths = ["straight_L60"; "turn_left_R52"; ...
    "turn_right_R52"; "compound_omega_L60_S3_R52"];
for pathIndex = 1:numel(paths)
    row = row + 1;
    file = fullfile(figureDir, figurePlan.filename(row));
    plotPairedPath(paired(paired.path_id == paths(pathIndex), :), ...
        paths(pathIndex), file, guard);
    [generated(row), bytes(row), widthPx(row), heightPx(row)] = ...
        inspectFigure(file);
end
row = row + 1;
file = fullfile(figureDir, figurePlan.filename(row));
plotTrackingSummary(paired, file, guard);
[generated(row), bytes(row), widthPx(row), heightPx(row)] = ...
    inspectFigure(file);
row = row + 1;
file = fullfile(figureDir, figurePlan.filename(row));
plotControlRuntimeSummary(paired, file, guard);
[generated(row), bytes(row), widthPx(row), heightPx(row)] = ...
    inspectFigure(file);
row = row + 1;
file = fullfile(figureDir, figurePlan.filename(row));
plotOutcomeSummary(paired, file, guard);
[generated(row), bytes(row), widthPx(row), heightPx(row)] = ...
    inspectFigure(file);
row = row + 1;
file = fullfile(figureDir, figurePlan.filename(row));
plotMheInitializationSummary(pairs, paired, file, guard);
[generated(row), bytes(row), widthPx(row), heightPx(row)] = ...
    inspectFigure(file);
manifest = figurePlan;
manifest.generated = generated;
manifest.bytes = bytes;
manifest.width_px = widthPx;
manifest.height_px = heightPx;
if row ~= height(figurePlan) || ~all(generated)
    error('PFCS:FixedMheComparison:FigureSet', ...
        'The declared twenty-figure comparison set is incomplete.');
end
end

function plotPairedScenario(item, file, guard)
sf = item.fixed_series;
sm = item.mhe_series;
f = newFigure(1750, 1250);
cleanup = onCleanup(@() close(f));
tiledlayout(f, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile;
plot(ax, sf.reference.x_m, sf.reference.y_m, 'k--', 'LineWidth', 1.4);
hold(ax, 'on');
plot(ax, sf.truth.control_point_x_m, sf.truth.control_point_y_m, ...
    'b-', 'LineWidth', 1.3);
plot(ax, sm.truth.control_point_x_m, sm.truth.control_point_y_m, ...
    'r-', 'LineWidth', 1.3);
axis(ax, 'equal'); grid(ax, 'on'); xlabel(ax, 'X [m]'); ylabel(ax, 'Y [m]');
title(ax, '参考路径与控制点轨迹');
legend(ax, '参考', 'Fixed-MPC', 'MHE-ANMPC', 'Location', 'best');
plotProgressPair(nexttile, sf.controller, sm.controller, ...
    'ey_truth_m', 1, 'e_y [m]', '真实横向误差');
plotProgressPair(nexttile, sf.controller, sm.controller, ...
    'epsi_truth_rad', 180/pi, 'e_\psi [deg]', '真实航向误差');
plotProgressPair(nexttile, sf.controller, sm.controller, ...
    'delta_cmd_rad', 180/pi, '\delta_{cmd} [deg]', '转向命令');
ax = nexttile;
plot(ax, sf.controller.time_from_score_start_s, ...
    1e3*sf.controller.solve_time_s, 'b-', 'LineWidth', 1.0);
hold(ax, 'on');
plot(ax, sm.controller.time_from_score_start_s, ...
    1e3*sm.controller.solve_time_s, 'r-', 'LineWidth', 1.0);
grid(ax, 'on'); xlabel(ax, '评分时间 [s]'); ylabel(ax, 'MPC时间 [ms]');
title(ax, '独立MPC核心运行时间');
legend(ax, 'Fixed-MPC', 'MHE-ANMPC', 'Location', 'best');
ax = nexttile;
estimate = item.mhe_run.logs.mhe.estimate;
valid = estimate.values(:, 2) > 0.5;
theta0 = item.mhe_run.meta.controller_summary.theta0(:).';
ratio = estimate.values(:, 9:12)./theta0;
ratio(~valid, :) = NaN;
plot(ax, estimate.t, ratio, 'LineWidth', 1.0);
hold(ax, 'on'); yline(ax, 1, 'k:', 'HandleVisibility', 'off');
grid(ax, 'on'); xlabel(ax, '仿真时间 [s]'); ylabel(ax, '\theta/\theta_{MPC,0}');
title(ax, 'MHE参数直接进入预测模型');
legend(ax, '\theta_1', '\theta_2', '\theta_3', '\theta_4', ...
    'Location', 'best');
sgtitle(f, prettyPath(item.fixed_summary.path_id) + " @ " + ...
    compose('%.2f m/s', item.fixed_summary.speed_mps) + ...
    " | Fixed-MPC vs MHE-ANMPC | 探索性、非正式", ...
    'FontWeight', 'bold');
exportFigure(f, file, guard);
clear cleanup;
end

function plotProgressPair(ax, fixed, mhe, field, scale, yLabelText, titleText)
plot(ax, fixed.path_progress_percent, scale*fixed.(field), ...
    'b-', 'LineWidth', 1.2);
hold(ax, 'on');
plot(ax, mhe.path_progress_percent, scale*mhe.(field), ...
    'r-', 'LineWidth', 1.2);
yline(ax, 0, 'k:', 'HandleVisibility', 'off');
grid(ax, 'on'); xlabel(ax, '路径进度 [%]'); ylabel(ax, yLabelText);
title(ax, titleText);
legend(ax, 'Fixed-MPC', 'MHE-ANMPC', 'Location', 'best');
end

function plotPairedPath(rows, pathId, file, guard)
[~, order] = sort(rows.speed_mps);
rows = rows(order, :);
f = newFigure(1550, 1050);
cleanup = onCleanup(@() close(f));
tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
plotTwoSeries(nexttile, rows.speed_mps, rows.fixed_ey_rmse_m, ...
    rows.mhe_ey_rmse_m, 'e_y RMSE [m]', '横向误差RMSE');
plotTwoSeries(nexttile, rows.speed_mps, rows.fixed_ey_peak_abs_m, ...
    rows.mhe_ey_peak_abs_m, '|e_y|_{peak} [m]', '横向误差峰值');
plotTwoSeries(nexttile, rows.speed_mps, ...
    rad2deg(rows.fixed_epsi_rmse_rad), ...
    rad2deg(rows.mhe_epsi_rmse_rad), 'e_\psi RMSE [deg]', ...
    '航向误差RMSE');
plotTwoSeries(nexttile, rows.speed_mps, ...
    rows.fixed_path_completion_percent, rows.mhe_path_completion_percent, ...
    '完成度 [%]', '路径完成度');
sgtitle(f, prettyPath(pathId) + ...
    '：三档速度配对对比 | 探索性、非正式', 'FontWeight', 'bold');
exportFigure(f, file, guard);
clear cleanup;
end

function plotTwoSeries(ax, x, fixed, mhe, yLabelText, titleText)
plot(ax, x, fixed, 'bo-', 'LineWidth', 1.4, 'MarkerFaceColor', 'b');
hold(ax, 'on');
plot(ax, x, mhe, 'rs-', 'LineWidth', 1.4, 'MarkerFaceColor', 'r');
grid(ax, 'on'); xlabel(ax, '速度 [m/s]'); ylabel(ax, yLabelText);
title(ax, titleText); legend(ax, 'Fixed-MPC', 'MHE-ANMPC', ...
    'Location', 'best');
end

function plotTrackingSummary(rows, file, guard)
f = newFigure(1750, 1050);
cleanup = onCleanup(@() close(f));
tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
pairedBars(nexttile, rows.fixed_ey_rmse_m, rows.mhe_ey_rmse_m, ...
    'e_y RMSE [m]', '横向误差RMSE');
pairedBars(nexttile, rows.fixed_ey_peak_abs_m, rows.mhe_ey_peak_abs_m, ...
    '|e_y|_{peak} [m]', '横向误差峰值');
pairedBars(nexttile, rad2deg(rows.fixed_epsi_rmse_rad), ...
    rad2deg(rows.mhe_epsi_rmse_rad), 'e_\psi RMSE [deg]', ...
    '航向误差RMSE');
bar(nexttile, rows.ey_rmse_relative_change_percent, ...
    'FaceColor', [0.49 0.18 0.56]);
ax = gca; hold(ax, 'on'); yline(ax, 0, 'k:'); grid(ax, 'on');
xlabel(ax, '配对场景'); ylabel(ax, '变化 [%]');
title(ax, 'MHE相对Fixed的横向RMSE变化（负值较小）');
sgtitle(f, '十二场景跟踪性能配对对比 | 探索性、非正式', ...
    'FontWeight', 'bold');
exportFigure(f, file, guard);
clear cleanup;
end

function pairedBars(ax, fixed, mhe, yLabelText, titleText)
bar(ax, [fixed, mhe], 'grouped'); grid(ax, 'on');
xlabel(ax, '配对场景'); ylabel(ax, yLabelText); title(ax, titleText);
legend(ax, 'Fixed-MPC', 'MHE-ANMPC', 'Location', 'best');
end

function plotControlRuntimeSummary(rows, file, guard)
f = newFigure(1750, 1050);
cleanup = onCleanup(@() close(f));
tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
pairedBars(nexttile, rad2deg(rows.fixed_command_peak_abs_rad), ...
    rad2deg(rows.mhe_command_peak_abs_rad), '|\delta|_{peak} [deg]', ...
    '转向命令峰值');
pairedBars(nexttile, rows.fixed_mpc_core_time_p95_ms, ...
    rows.mhe_mpc_core_time_p95_ms, 'p95 [ms]', '独立MPC核心时间');
bar(nexttile, rows.mpc_core_time_p95_delta_ms, ...
    'FaceColor', [0.85 0.45 0.10]);
ax = gca; hold(ax, 'on'); yline(ax, 0, 'k:'); grid(ax, 'on');
xlabel(ax, '配对场景'); ylabel(ax, 'MHE-Fixed [ms]');
title(ax, 'MPC p95时间差');
bar(nexttile, rows.mhe_solve_time_p95_ms, ...
    'FaceColor', [0.20 0.60 0.35]);
ax = gca; hold(ax, 'on'); yline(ax, 80, 'r--', '80 ms'); grid(ax, 'on');
xlabel(ax, '配对场景'); ylabel(ax, 'MHE p95 [ms]');
title(ax, 'MHE额外估计运行时间');
sgtitle(f, '控制量与运行时间配对诊断 | 探索性、非正式', ...
    'FontWeight', 'bold');
exportFigure(f, file, guard);
clear cleanup;
end

function plotOutcomeSummary(rows, file, guard)
f = newFigure(1750, 1050);
cleanup = onCleanup(@() close(f));
tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
pairedBars(nexttile, rows.fixed_path_completion_percent, ...
    rows.mhe_path_completion_percent, '完成度 [%]', '路径完成度');
pairedBars(nexttile, 100*rows.fixed_mpc_solver_success_fraction, ...
    100*rows.mhe_mpc_solver_success_fraction, '成功比例 [%]', ...
    'MPC求解成功比例');
bar(nexttile, rows.completion_delta_percent, ...
    'FaceColor', [0.49 0.18 0.56]);
ax = gca; hold(ax, 'on'); yline(ax, 0, 'k:'); grid(ax, 'on');
xlabel(ax, '配对场景'); ylabel(ax, 'MHE-Fixed [%]');
title(ax, '路径完成度差');
ax = nexttile;
fixedFailure = rows.fixed_outcome_status == "FAILURE" | ...
    rows.fixed_ledger_status ~= "COMPLETED";
mheFailure = rows.mhe_outcome_status == "FAILURE" | ...
    rows.mhe_ledger_status ~= "COMPLETED";
bar(ax, [double(fixedFailure), double(mheFailure)], 'grouped');
grid(ax, 'on'); xlabel(ax, '配对场景'); ylabel(ax, '失败/异常标志');
ylim(ax, [0 1.2]); title(ax, '保留的失败与异常');
legend(ax, 'Fixed-MPC', 'MHE-ANMPC', 'Location', 'best');
sgtitle(f, '结果状态与求解诊断 | 探索性、非正式', ...
    'FontWeight', 'bold');
exportFigure(f, file, guard);
clear cleanup;
end

function plotMheInitializationSummary(pairs, rows, file, guard)
n = height(rows);
finalRatio = nan(n, 4);
for pairIndex = 1:n
    estimate = pairs{pairIndex}.mhe_run.logs.mhe.estimate;
    valid = find(estimate.values(:, 2) > 0.5, 1, 'last');
    if ~isempty(valid)
        theta0 = pairs{pairIndex}.mhe_run.meta.controller_summary.theta0(:).';
        finalRatio(pairIndex, :) = estimate.values(valid, 9:12)./theta0;
    end
end
f = newFigure(1750, 1050);
cleanup = onCleanup(@() close(f));
tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile;
bar(ax, double(rows.initial_snapshot_hash_equal), ...
    'FaceColor', [0.20 0.60 0.35]);
ylim(ax, [0 1.2]); grid(ax, 'on'); xlabel(ax, '配对场景');
ylabel(ax, '快照哈希相同'); title(ax, '两控制器Plant时刻零快照');
ax = nexttile;
bar(ax, 100*rows.mhe_valid_fraction, 'FaceColor', [0.20 0.45 0.80]);
ylim(ax, [0 105]); grid(ax, 'on'); xlabel(ax, '配对场景');
ylabel(ax, '有效比例 [%]'); title(ax, 'MHE有效输出比例');
ax = nexttile([1 2]);
bar(ax, finalRatio, 'grouped'); hold(ax, 'on'); yline(ax, 1, 'k:');
grid(ax, 'on'); xlabel(ax, '配对场景'); ylabel(ax, '\theta_{final}/\theta_{MPC,0}');
title(ax, 'MHE最终有效参数相对ANMPC初始模型');
legend(ax, '\theta_1', '\theta_2', '\theta_3', '\theta_4', ...
    'Location', 'best');
sgtitle(f, '同初始快照与MHE参数更新诊断 | 探索性、非正式', ...
    'FontWeight', 'bold');
exportFigure(f, file, guard);
clear cleanup;
end

function checks = comparisonChecks(plan, paired, rebuild, manifest, ...
        fixedBefore, fixedAfter, mheBefore, mheAfter, figureDir)
name = [ ...
    "两套源矩阵均封存且内容校验匹配"; ...
    "两套源矩阵在比较前后内容树不变"; ...
    "十二个路径速度场景一一配对"; ...
    "十二组源指标均可从原始记录重建"; ...
    "两控制器十二组Plant时刻零快照哈希均相同"; ...
    "两套独立MPC数值结构在时刻零一致"; ...
    "二十张预声明对比图均生成且尺寸合格"; ...
    "图清单为十二张场景、四张路径和四张总览"; ...
    "所有输出保持探索性且禁止结论"; ...
    "比较过程未重新运行仿真" ];
fixedSame = sameLifecycleTree(fixedBefore, fixedAfter);
mheSame = sameLifecycleTree(mheBefore, mheAfter);
filesExist = all(isfile(fullfile(figureDir, manifest.filename)));
figureClassesPass = ...
    sum(manifest.figure_type == "PAIRED_SCENARIO_DASHBOARD") == 12 && ...
    sum(manifest.figure_type == "PAIRED_PATH_SPEED_COMPARISON") == 4 && ...
    sum(manifest.figure_type == "PAIRED_MATRIX_SUMMARY") == 4;
passed = [ ...
    string(fixedBefore.state) == "SEALED" && ...
        string(fixedBefore.integrity_status) == "MATCH" && ...
        string(mheBefore.state) == "SEALED" && ...
        string(mheBefore.integrity_status) == "MATCH"; ...
    fixedSame && mheSame; ...
    height(paired) == 12 && numel(unique(paired.scenario_key)) == 12; ...
    height(rebuild) == 12 && all(rebuild.passed); ...
    all(paired.initial_snapshot_hash_equal); ...
    plan.numerical_mpc_structure_equal_at_t0 && ...
        ~plan.controllers_share_mpc_core; ...
    height(manifest) == 20 && all(manifest.generated) && filesExist; ...
    figureClassesPass; ...
    all(manifest.status == "EXPLORATORY_NOT_OFFICIAL") && ...
        ~any(manifest.conclusion_allowed); ...
    ~plan.simulations_rerun ];
observed = [ ...
    "fixed=" + fixedBefore.state + "/" + fixedBefore.integrity_status + ...
        ",mhe=" + mheBefore.state + "/" + mheBefore.integrity_status; ...
    "fixed_unchanged=" + string(fixedSame) + ...
        ",mhe_unchanged=" + string(mheSame); ...
    "pair_count=" + string(height(paired)); ...
    "rebuilt_count=" + string(sum(rebuild.passed)); ...
    "equal_snapshot_count=" + ...
        string(sum(paired.initial_snapshot_hash_equal)); ...
    "numeric_structure_equal=" + ...
        string(plan.numerical_mpc_structure_equal_at_t0) + ...
        ",shared_core=false"; ...
    "generated=" + string(sum(manifest.generated)) + "/20"; ...
    "scenario=12,path=4,summary=4"; ...
    "exploratory_only=true"; ...
    "simulations_rerun=false" ];
checks = table(name, logical(passed), observed, ...
    'VariableNames', {'name','passed','observed'});
if ~all(checks.passed)
    error('PFCS:FixedMheComparison:Checks', ...
        'At least one comparison integrity check failed.');
end
end

function tf = sameLifecycleTree(before, after)
tf = string(before.content_tree_sha256) == ...
    string(after.content_tree_sha256) && ...
    before.manifest_file_count == after.manifest_file_count;
end

function tf = numericControllerConfigurationsEqual()
fixed = controller_config();
mhe = anmpc_config();
fields = {'Ts','Np','Nc','moveBlocks','uMax','rateMax','deltaSoftMax', ...
    'eySoftMax','kappaSwitch','lookaheadTime','qEy','qEpsi','qVy','qR', ...
    'qDelta','qDeltaDot','rDu','rTerminalInput','slackWeight', ...
    'solver','solverAlgorithm','solverMaxIterations', ...
    'solverOptimalityTolerance','solverConstraintTolerance', ...
    'warmStartRuleId','coldStartRuleId','iterationLimitPolicyId', ...
    'fallbackRuleId','failMax','vxFloor','rtiSubsteps', ...
    'terminalSpeedQuantum','budgetSeconds','runtimeProfileId', ...
    'latencyCompEnabled'};
tf = true;
for fieldIndex = 1:numel(fields)
    tf = tf && isequaln(fixed.(fields{fieldIndex}), ...
        mhe.(fields{fieldIndex}));
end
fixedOptions = fixed.solverOptions;
mheOptions = mhe.solverOptions;
optionFields = {'Algorithm','MaxIterations','OptimalityTolerance', ...
    'ConstraintTolerance','StepTolerance','ObjectiveLimit'};
for fieldIndex = 1:numel(optionFields)
    tf = tf && isequaln(fixedOptions.(optionFields{fieldIndex}), ...
        mheOptions.(optionFields{fieldIndex}));
end
end

function lines = reportLines(plan, paired, manifest, checks)
lines = [ ...
    "Fixed-MPC 与 MHE-ANMPC 路径—速度性能对比包"; ...
    "结果等级：探索性、非正式，不允许形成论文结论。"; ...
    "Fixed源结果：" + plan.fixed_source_directory; ...
    "MHE源结果：" + plan.mhe_source_directory; ...
    "两控制器共享MPC核心：否"; ...
    "时刻零MPC数值结构相同：" + ...
        string(plan.numerical_mpc_structure_equal_at_t0); ...
    "时刻零参数快照哈希相同：" + ...
        string(sum(paired.initial_snapshot_hash_equal)) + "/12"; ...
    "配对场景：" + string(height(paired)); ...
    "配对场景图：" + string(sum(manifest.figure_type == ...
        "PAIRED_SCENARIO_DASHBOARD")); ...
    "路径速度图：" + string(sum(manifest.figure_type == ...
        "PAIRED_PATH_SPEED_COMPARISON")); ...
    "矩阵总览图：" + string(sum(manifest.figure_type == ...
        "PAIRED_MATRIX_SUMMARY")); ...
    "图表总数：" + string(height(manifest)); ...
    "检查通过：" + string(sum(checks.passed)) + "/" + ...
        string(height(checks)); ...
    "比较过程重新运行仿真：否"; ...
    "限制：差值仅描述本次探索性同场景结果，不证明正式统计优势。" ];
end

function names = prettyPath(pathIds)
pathIds = string(pathIds);
names = strings(size(pathIds));
names(pathIds == "straight_L60") = "直线";
names(pathIds == "turn_left_R52") = "左转 R=5.2 m";
names(pathIds == "turn_right_R52") = "右转 R=5.2 m";
names(pathIds == "compound_omega_L60_S3_R52") = ...
    "双Ω复合路径 3 m行距";
end

function f = newFigure(widthPx, heightPx)
f = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [60 40 widthPx heightPx]);
set(f, 'DefaultAxesFontName', 'Microsoft YaHei', ...
    'DefaultTextFontName', 'Microsoft YaHei', ...
    'DefaultAxesFontSize', 10);
end

function exportFigure(f, file, guard)
assertOutputWrite(guard, file);
exportgraphics(f, file, 'Resolution', 180);
end

function [generated, bytes, widthPx, heightPx] = inspectFigure(file)
generated = isfile(file);
bytes = 0;
widthPx = 0;
heightPx = 0;
if generated
    info = dir(file);
    imageInfo = imfinfo(file);
    bytes = info.bytes;
    widthPx = imageInfo.Width;
    heightPx = imageInfo.Height;
    generated = bytes > 0 && widthPx >= 1000 && heightPx >= 700;
end
end

function outputDir = uniqueRunDirectory(outputRoot)
stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
base = fullfile(outputRoot, ['run_' stamp]);
outputDir = base;
suffix = 0;
while isfolder(outputDir)
    suffix = suffix + 1;
    outputDir = sprintf('%s_%02d', base, suffix);
end
end

function ensureDirectory(path, guard)
assertOutputWrite(guard, path);
if ~isfolder(path)
    mkdir(path);
end
end

function writeTableChecked(tbl, path, guard)
assertOutputWrite(guard, path);
writetable(tbl, path);
end

function writeTextChecked(path, lines, guard)
assertOutputWrite(guard, path);
[fid, message] = fopen(path, 'w', 'n', 'UTF-8');
if fid < 0
    error('PFCS:FixedMheComparison:Write', ...
        'Unable to write %s: %s', path, message);
end
cleanup = onCleanup(@() fclose(fid));
for lineIndex = 1:numel(lines)
    fprintf(fid, '%s\n', lines(lineIndex));
end
clear cleanup;
end

function writeMatChecked(path, payload, guard)
assertOutputWrite(guard, path);
save(path, '-struct', 'payload', '-v7.3');
end

function assertOutputWrite(guard, target)
pfcs_result_lifecycle("assert_writable", guard.allowed_root, ...
    guard.run_directory, guard.lease, target);
end

function safeReleaseLifecycle(root, runDir, lease)
try
    pfcs_result_lifecycle("release", root, runDir, lease);
catch
end
end

function digest = fileSha256(path)
stream = java.io.FileInputStream(java.io.File(path));
cleanup = onCleanup(@() stream.close());
md = java.security.MessageDigest.getInstance('SHA-256');
buffer = zeros(1, 8192, 'int8');
while true
    count = stream.read(buffer, 0, numel(buffer));
    if count < 0
        break;
    end
    md.update(buffer(1:count));
end
raw = typecast(md.digest(), 'uint8');
digest = lower(string(reshape(dec2hex(raw, 2).', 1, [])));
clear cleanup;
end
