function report = plot_fixed_mpc_path_speed_matrix(sourceDir, action)
%PLOT_FIXED_MPC_PATH_SPEED_MATRIX Plot a sealed exploratory matrix result.
%
%   REPORT = PLOT_FIXED_MPC_PATH_SPEED_MATRIX(SOURCE_DIR) reads the sealed
%   twelve-scenario fixed-MPC result, regenerates Analysis-layer series,
%   writes twenty figures to a new lifecycle-managed result directory and
%   seals that directory. It never runs Simulink or writes SOURCE_DIR.
%
%   PLAN = PLOT_FIXED_MPC_PATH_SPEED_MATRIX(SOURCE_DIR, "plan") validates
%   the sealed source and returns the immutable figure declaration without
%   creating files.

if nargin < 1
    sourceDir = "";
end
if nargin < 2
    action = "run";
end
if ~isTextScalar(action)
    error('PFCS:FixedMpcPlots:Action', ...
        'action must be "run" or "plan".');
end
action = lower(string(action));
if ~any(action == ["run", "plan"])
    error('PFCS:FixedMpcPlots:Action', ...
        'action must be "run" or "plan".');
end

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
addpath(rootDir, srcDir);
sourceRoot = fullfile(rootDir, 'results', ...
    'fixed_mpc_path_speed_matrix');
sourceDir = resolveSourceDirectory(sourceRoot, sourceDir);
sourceLifecycle = validateSourceLifecycle(sourceRoot, sourceDir);
summary = readSourceSummary(sourceDir);
figurePlan = buildFigurePlan(summary);
plan = struct();
plan.schema_version = "PFCS_FIXED_MPC_MATRIX_PLOT_PLAN_V1";
plan.status = "EXPLORATORY_NOT_OFFICIAL";
plan.dataset_role = "DIAGNOSTIC_ONLY";
plan.study_purpose = "FIXED_MPC_PATH_SPEED_MATRIX_VISUALIZATION";
plan.conclusion_allowed = false;
plan.controller_classification = "fixed-MPC";
plan.source_simulations_rerun = false;
plan.source_directory = string(sourceDir);
plan.source_lifecycle = sourceLifecycle;
plan.source_summary = summary;
plan.figure_plan = figurePlan;
if action == "plan"
    report = plan;
    return;
end

outputRoot = fullfile(rootDir, 'results', ...
    'fixed_mpc_path_speed_matrix_plots');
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
dataDir = fullfile(outputDir, 'plot_data');
ensureDirectory(figureDir, guard);
ensureDirectory(dataDir, guard);

writeTableChecked(figurePlan, fullfile(outputDir, ...
    'predeclared_figure_plan.csv'), guard);
writeTableChecked(summary, fullfile(outputDir, ...
    'source_scenario_summary.csv'), guard);
writeTextChecked(fullfile(outputDir, 'predeclared_plot_scope.txt'), ...
    predeclaredLines(plan), guard);

[cases, rebuildChecks] = loadCases(sourceDir, summary);
writeTableChecked(rebuildChecks, fullfile(outputDir, ...
    'source_rebuild_checks.csv'), guard);
for caseIndex = 1:numel(cases)
    aligned = alignedControllerTable(cases{caseIndex});
    writeTableChecked(aligned, fullfile(dataDir, ...
        cases{caseIndex}.id + "_aligned_controller.csv"), guard);
end

manifest = generateFigures(cases, summary, figurePlan, figureDir, guard);
writeTableChecked(manifest, fullfile(outputDir, ...
    'figure_manifest.csv'), guard);

sourceAfter = validateSourceLifecycle(sourceRoot, sourceDir);
checks = plotChecks(plan, cases, rebuildChecks, manifest, ...
    sourceLifecycle, sourceAfter, figureDir);
writeTableChecked(checks, fullfile(outputDir, ...
    'plot_checks.csv'), guard);
writeTextChecked(fullfile(outputDir, 'README_zh.txt'), ...
    reportLines(plan, manifest, checks), guard);

artifactMeta = struct();
artifactMeta.schema_version = ...
    "PFCS_FIXED_MPC_MATRIX_PLOT_ARTIFACT_V1";
artifactMeta.status = plan.status;
artifactMeta.dataset_role = plan.dataset_role;
artifactMeta.study_purpose = plan.study_purpose;
artifactMeta.conclusion_allowed = false;
artifactMeta.controller_classification = ...
    plan.controller_classification;
artifactMeta.source_directory = string(sourceDir);
artifactMeta.source_lifecycle_before = sourceLifecycle;
artifactMeta.source_lifecycle_after = sourceAfter;
artifactMeta.source_simulations_rerun = false;
artifactMeta.output_directory = string(outputDir);
artifactMeta.output_lifecycle_at_creation = creationInfo;
artifactMeta.created_at_local = string(datetime('now', ...
    'TimeZone', 'local', ...
    'Format', "yyyy-MM-dd'T'HH:mm:ss.SSSXXX"));
writeMatChecked(fullfile(outputDir, 'plot_data.mat'), ...
    struct('artifact_meta', artifactMeta, 'plan', plan, ...
    'cases', {cases}, 'rebuild_checks', rebuildChecks, ...
    'figure_manifest', manifest, 'plot_checks', checks), guard);

sealed = pfcs_result_lifecycle("seal", outputRoot, outputDir, lease);
clear cleanupLifecycle;
inspected = pfcs_result_lifecycle("inspect", outputRoot, outputDir);
if string(inspected.state) ~= "SEALED" || ...
        string(inspected.integrity_status) ~= "MATCH" || ...
        ~logical(inspected.manifest_verified)
    error('PFCS:FixedMpcPlots:Seal', ...
        'The plot result failed post-seal integrity verification.');
end

report = struct();
report.schema_version = artifactMeta.schema_version;
report.status = plan.status;
report.dataset_role = plan.dataset_role;
report.study_purpose = plan.study_purpose;
report.conclusion_allowed = false;
report.source_simulations_rerun = false;
report.source_directory = string(sourceDir);
report.output_directory = string(outputDir);
report.figure_count = height(manifest);
report.figure_manifest = manifest;
report.checks = checks;
report.lifecycle = sealed;
report.integrity = inspected;
end

function tf = isTextScalar(value)
tf = (ischar(value) && isrow(value)) || ...
    (isstring(value) && isscalar(value));
end

function sourceDir = resolveSourceDirectory(sourceRoot, raw)
if ~isTextScalar(raw)
    error('PFCS:FixedMpcPlots:SourceDirectory', ...
        'sourceDir must be a text scalar.');
end
raw = strtrim(string(raw));
if strlength(raw) > 0
    sourceDir = char(raw);
    return;
end
entries = dir(fullfile(sourceRoot, 'run_*'));
entries = entries([entries.isdir]);
if isempty(entries)
    error('PFCS:FixedMpcPlots:MissingSource', ...
        'No matrix result directory exists under %s.', sourceRoot);
end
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
    error('PFCS:FixedMpcPlots:MissingSource', ...
        'No sealed, integrity-matched matrix result was found.');
end
sourceDir = char(sourceDir);
end

function info = validateSourceLifecycle(sourceRoot, sourceDir)
info = pfcs_result_lifecycle("inspect", sourceRoot, sourceDir);
if string(info.state) ~= "SEALED"
    error('PFCS:FixedMpcPlots:SourceNotSealed', ...
        'The source matrix must be SEALED.');
end
if string(info.integrity_status) ~= "MATCH" || ...
        ~logical(info.manifest_verified)
    error('PFCS:FixedMpcPlots:SourceIntegrity', ...
        'The source matrix failed manifest verification.');
end
end

function summary = readSourceSummary(sourceDir)
path = fullfile(sourceDir, 'scenario_summary.csv');
if ~isfile(path)
    error('PFCS:FixedMpcPlots:MissingSummary', ...
        'The sealed source lacks scenario_summary.csv.');
end
summary = readtable(path, 'TextType', 'string');
textNames = {'scenario_id', 'path_id', 'status', 'dataset_role', ...
    'study_purpose', 'controller_classification', ...
    'initial_parameter_policy', ...
    'fixed_initial_parameter_snapshot_sha256', ...
    'ledger_status', 'execution_status', 'termination_reason', ...
    'outcome_status', 'raw_mat_relative_path'};
for nameIndex = 1:numel(textNames)
    summary.(textNames{nameIndex}) = ...
        string(summary.(textNames{nameIndex}));
end
expectedPaths = ["straight_L60"; "turn_left_R52"; ...
    "turn_right_R52"; "compound_omega_L60_S3_R52"];
expectedSpeeds = [0.8; 1.25; 2.0];
keys = summary.path_id + "|" + compose('%.17g', summary.speed_mps);
if height(summary) ~= 12 || numel(unique(keys)) ~= 12 || ...
        numel(unique(summary.scenario_id)) ~= 12 || ...
        ~all(ismember(summary.path_id, expectedPaths)) || ...
        ~all(ismember(summary.speed_mps, expectedSpeeds))
    error('PFCS:FixedMpcPlots:SourceGrid', ...
        'The source is not the declared four-path by three-speed grid.');
end
if any(summary.status ~= "EXPLORATORY_NOT_OFFICIAL") || ...
        any(summary.dataset_role ~= "DIAGNOSTIC_ONLY") || ...
        any(summary.controller_classification ~= "fixed-MPC") || ...
        any(logical(summary.conclusion_allowed))
    error('PFCS:FixedMpcPlots:SourcePolicy', ...
        'The source labels do not permit exploratory plotting.');
end
end

function plan = buildFigurePlan(summary)
nScenario = height(summary);
nPath = 4;
nSummary = 3;
nFailure = 1;
n = nScenario + nPath + nSummary + nFailure;
figureId = strings(n, 1);
filename = strings(n, 1);
figureType = strings(n, 1);
sourceIds = strings(n, 1);
description = strings(n, 1);
row = 0;
for scenarioIndex = 1:nScenario
    row = row + 1;
    figureId(row) = "scenario_" + compose('%02d', scenarioIndex);
    filename(row) = figureId(row) + "_" + ...
        lower(summary.scenario_id(scenarioIndex)) + ".png";
    figureType(row) = "SCENARIO_DASHBOARD";
    sourceIds(row) = summary.scenario_id(scenarioIndex);
    description(row) = "单场景路径、误差、转向、MPC求解和Fixed初始参数诊断";
end
paths = ["straight_L60"; "turn_left_R52"; ...
    "turn_right_R52"; "compound_omega_L60_S3_R52"];
for pathIndex = 1:numel(paths)
    row = row + 1;
    figureId(row) = "path_comparison_" + lower(paths(pathIndex));
    filename(row) = figureId(row) + ".png";
    figureType(row) = "PATH_SPEED_COMPARISON";
    sourceIds(row) = strjoin(summary.scenario_id( ...
        summary.path_id == paths(pathIndex)), ";");
    description(row) = "同一路径三档速度的跟踪与MPC求解对比";
end
summaryIds = ["summary_tracking_speed"; "summary_mpc_runtime"; ...
    "summary_fixed_initial_parameters"];
summaryDescriptions = ["跟踪指标随速度变化"; ...
    "MPC求解时间、超期比例、成功比例和fallback"; ...
    "Fixed时刻零参数相对Plant时刻零参数"];
for summaryIndex = 1:numel(summaryIds)
    row = row + 1;
    figureId(row) = summaryIds(summaryIndex);
    filename(row) = summaryIds(summaryIndex) + ".png";
    figureType(row) = "MATRIX_SUMMARY";
    sourceIds(row) = strjoin(summary.scenario_id, ";");
    description(row) = summaryDescriptions(summaryIndex);
end
row = row + 1;
figureId(row) = "outcome_constraint_failure_diagnostic";
filename(row) = figureId(row) + ".png";
figureType(row) = "OUTCOME_CONSTRAINT_DIAGNOSTIC";
sourceIds(row) = strjoin(summary.scenario_id, ";");
description(row) = "十二场景结果、命令约束、求解成功与失败诊断";
plan = table(figureId, filename, figureType, sourceIds, description, ...
    repmat("EXPLORATORY_NOT_OFFICIAL", n, 1), false(n, 1), ...
    'VariableNames', {'figure_id', 'filename', 'figure_type', ...
    'source_scenario_ids', 'description', 'status', ...
    'conclusion_allowed'});
end

function identity = lifecycleIdentity(plan, rootDir)
identity = struct();
identity.schema_version = ...
    "PFCS_FIXED_MPC_MATRIX_PLOT_LIFECYCLE_V1";
identity.status = plan.status;
identity.dataset_role = plan.dataset_role;
identity.study_purpose = plan.study_purpose;
identity.conclusion_allowed = false;
identity.controller_classification = plan.controller_classification;
identity.source_directory = plan.source_directory;
identity.source_content_tree_sha256 = ...
    plan.source_lifecycle.content_tree_sha256;
identity.source_manifest_file_count = ...
    plan.source_lifecycle.manifest_file_count;
identity.figure_plan = plan.figure_plan;
identity.plot_driver_sha256 = fileSha256(fullfile(rootDir, ...
    'plot_fixed_mpc_path_speed_matrix.m'));
end

function lines = predeclaredLines(plan)
lines = [ ...
    "fixed-MPC 路径—速度矩阵绘图预声明"; ...
    "status=" + plan.status; ...
    "dataset_role=" + plan.dataset_role; ...
    "study_purpose=" + plan.study_purpose; ...
    "conclusion_allowed=false"; ...
    "controller_classification=" + plan.controller_classification; ...
    "source_directory=" + plan.source_directory; ...
    "source_state=" + plan.source_lifecycle.state; ...
    "source_integrity=" + plan.source_lifecycle.integrity_status; ...
    "source_content_tree_sha256=" + ...
        plan.source_lifecycle.content_tree_sha256; ...
    "source_simulations_rerun=false"; ...
    "scenario_dashboard_count=12"; ...
    "path_speed_comparison_count=4"; ...
    "matrix_summary_count=3"; ...
    "outcome_constraint_diagnostic_count=1"; ...
    "total_figure_count=" + string(height(plan.figure_plan)); ...
    "source_write_allowed=false" ];
end

function [cases, checks] = loadCases(sourceDir, summary)
n = height(summary);
cases = cell(n, 1);
scenarioId = summary.scenario_id;
rebuiltEyRmse = nan(n, 1);
storedEyRmse = summary.truth_ey_rmse_m;
rebuiltEpsiRmse = nan(n, 1);
storedEpsiRmse = summary.truth_epsi_rmse_rad;
maximumMetricError = nan(n, 1);
sourceRecordValid = false(n, 1);
for caseIndex = 1:n
    relative = strrep(summary.raw_mat_relative_path(caseIndex), ...
        '\', filesep);
    path = fullfile(sourceDir, relative);
    saved = load(path, 'record');
    if ~isfield(saved, 'record') || ~isstruct(saved.record) || ...
            ~isscalar(saved.record)
        error('PFCS:FixedMpcPlots:RecordSchema', ...
            'Source record %s is missing or malformed.', path);
    end
    record = saved.record;
    series = pfcs_performance_series(record.run, record.metrics);
    rebuiltMetrics = pfcs_metrics(record.run);
    rebuiltEyRmse(caseIndex) = ...
        rebuiltMetrics.tracking_true_ey_rmse_m;
    rebuiltEpsiRmse(caseIndex) = ...
        rebuiltMetrics.tracking_true_epsi_rmse_rad;
    maximumMetricError(caseIndex) = max(abs([ ...
        rebuiltEyRmse(caseIndex) - storedEyRmse(caseIndex), ...
        rebuiltEpsiRmse(caseIndex) - storedEpsiRmse(caseIndex)]));
    sourceRecordValid(caseIndex) = ...
        string(record.status) == "EXPLORATORY_NOT_OFFICIAL" && ...
        ~logical(record.conclusion_allowed) && ...
        string(record.controller_classification) == "fixed-MPC" && ...
        string(record.declaration.scenario_id) == scenarioId(caseIndex);
    item = struct();
    item.id = scenarioId(caseIndex);
    item.summary = summary(caseIndex, :);
    item.record = record;
    item.run = record.run;
    item.metrics = record.metrics;
    item.series = series;
    cases{caseIndex} = item;
end
passed = maximumMetricError <= 1e-10 & sourceRecordValid;
checks = table(scenarioId, storedEyRmse, rebuiltEyRmse, ...
    storedEpsiRmse, rebuiltEpsiRmse, maximumMetricError, ...
    sourceRecordValid, passed);
if ~all(passed)
    error('PFCS:FixedMpcPlots:RebuildMismatch', ...
        'At least one rebuilt Analysis series differs from its source metric.');
end
end

function tbl = alignedControllerTable(item)
s = item.series.controller;
n = numel(s.t_s);
scenarioId = repmat(item.id, n, 1);
status = repmat("EXPLORATORY_NOT_OFFICIAL", n, 1);
conclusionAllowed = false(n, 1);
tbl = table(scenarioId, status, conclusionAllowed, s.t_s, ...
    s.time_from_score_start_s, s.path_progress_percent, ...
    s.ey_truth_m, rad2deg(s.epsi_truth_rad), s.ey_feedback_m, ...
    rad2deg(s.epsi_feedback_rad), rad2deg(s.delta_cmd_rad), ...
    rad2deg(s.delta_cmd_rate_rad_s), 1e3*s.solve_time_s, ...
    s.qp_iterations, s.exitflag, s.fallback_code, ...
    'VariableNames', {'scenario_id', 'status', 'conclusion_allowed', ...
    'time_s', 'time_from_score_start_s', 'path_progress_percent', ...
    'ey_truth_m', 'epsi_truth_deg', 'ey_feedback_m', ...
    'epsi_feedback_deg', 'delta_cmd_deg', 'delta_cmd_rate_deg_s', ...
    'mpc_solve_time_ms', 'qp_iterations', 'exitflag', ...
    'fallback_code'});
end

function manifest = generateFigures(cases, summary, figurePlan, ...
        figureDir, guard)
generated = false(height(figurePlan), 1);
bytes = zeros(height(figurePlan), 1);
widthPx = zeros(height(figurePlan), 1);
heightPx = zeros(height(figurePlan), 1);
row = 0;
for caseIndex = 1:numel(cases)
    row = row + 1;
    file = fullfile(figureDir, figurePlan.filename(row));
    plotScenarioDashboard(cases{caseIndex}, file, guard);
    [generated(row), bytes(row), widthPx(row), heightPx(row)] = ...
        inspectFigure(file);
end
paths = ["straight_L60"; "turn_left_R52"; ...
    "turn_right_R52"; "compound_omega_L60_S3_R52"];
for pathIndex = 1:numel(paths)
    row = row + 1;
    file = fullfile(figureDir, figurePlan.filename(row));
    indices = find(summary.path_id == paths(pathIndex));
    plotPathSpeedComparison(cases, indices, paths(pathIndex), file, guard);
    [generated(row), bytes(row), widthPx(row), heightPx(row)] = ...
        inspectFigure(file);
end
row = row + 1;
file = fullfile(figureDir, figurePlan.filename(row));
plotTrackingSummary(summary, file, guard);
[generated(row), bytes(row), widthPx(row), heightPx(row)] = ...
    inspectFigure(file);
row = row + 1;
file = fullfile(figureDir, figurePlan.filename(row));
plotMpcRuntimeSummary(summary, file, guard);
[generated(row), bytes(row), widthPx(row), heightPx(row)] = ...
    inspectFigure(file);
row = row + 1;
file = fullfile(figureDir, figurePlan.filename(row));
plotFixedInitialParameterSummary(summary, file, guard);
[generated(row), bytes(row), widthPx(row), heightPx(row)] = ...
    inspectFigure(file);
row = row + 1;
file = fullfile(figureDir, figurePlan.filename(row));
plotOutcomeConstraintSummary(cases, summary, file, guard);
[generated(row), bytes(row), widthPx(row), heightPx(row)] = ...
    inspectFigure(file);
manifest = figurePlan;
manifest.generated = generated;
manifest.bytes = bytes;
manifest.width_px = widthPx;
manifest.height_px = heightPx;
if row ~= height(figurePlan) || ~all(generated)
    error('PFCS:FixedMpcPlots:FigureSet', ...
        'The declared figure set was not generated completely.');
end
end

function plotScenarioDashboard(item, file, guard)
s = item.series;
run = item.run;
summary = item.summary;
f = newFigure(1750, 1250);
cleanup = onCleanup(@() close(f));
tiledlayout(f, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax = nexttile;
plot(ax, s.reference.x_m, s.reference.y_m, 'k--', 'LineWidth', 1.4);
hold(ax, 'on');
plot(ax, s.truth.control_point_x_m, s.truth.control_point_y_m, ...
    'b-', 'LineWidth', 1.4);
axis(ax, 'equal'); grid(ax, 'on'); xlabel(ax, 'X [m]'); ylabel(ax, 'Y [m]');
title(ax, '参考路径与控制点轨迹');
legend(ax, '参考路径', '实际控制点', 'Location', 'best');

ax = nexttile;
t = s.controller.time_from_score_start_s;
plot(ax, t, s.controller.ey_truth_m, 'b-', 'LineWidth', 1.3);
hold(ax, 'on');
plot(ax, t, s.controller.ey_feedback_m, 'r--', 'LineWidth', 1.0);
yline(ax, 0, 'k:', 'HandleVisibility', 'off'); grid(ax, 'on');
xlabel(ax, '评分时间 [s]'); ylabel(ax, 'e_y [m]');
title(ax, sprintf('横向误差：RMSE %.3f m，峰值 %.3f m', ...
    summary.truth_ey_rmse_m, summary.truth_ey_peak_abs_m));
legend(ax, 'Analysis Truth', '控制器反馈', 'Location', 'best');

ax = nexttile;
plot(ax, t, rad2deg(s.controller.epsi_truth_rad), ...
    'b-', 'LineWidth', 1.3);
hold(ax, 'on');
plot(ax, t, rad2deg(s.controller.epsi_feedback_rad), ...
    'r--', 'LineWidth', 1.0);
yline(ax, 0, 'k:', 'HandleVisibility', 'off'); grid(ax, 'on');
xlabel(ax, '评分时间 [s]'); ylabel(ax, 'e_\psi [deg]');
title(ax, '航向误差');
legend(ax, 'Analysis Truth', '控制器反馈', 'Location', 'best');

ax = nexttile;
yyaxis(ax, 'left');
plot(ax, t, rad2deg(s.controller.delta_cmd_rad), ...
    'b-', 'LineWidth', 1.2);
ylabel(ax, '\delta_{cmd} [deg]');
yyaxis(ax, 'right');
plot(ax, t, rad2deg(s.controller.delta_cmd_rate_rad_s), ...
    'Color', [0.85 0.33 0.10], 'LineWidth', 1.0);
ylabel(ax, 'd\delta_{cmd}/dt [deg/s]');
grid(ax, 'on'); xlabel(ax, '评分时间 [s]'); title(ax, '转向指令与速率');

ax = nexttile;
controller = run.logs.controller;
plot(ax, controller.t, 1000 * controller.values(:, 8), ...
    'b-', 'LineWidth', 1.0);
hold(ax, 'on');
yline(ax, summary.mpc_deadline_ms, 'r--', ...
    compose('%.0f ms', summary.mpc_deadline_ms), ...
    'HandleVisibility', 'off');
grid(ax, 'on'); xlabel(ax, '仿真时间 [s]'); ylabel(ax, 'MPC求解 [ms]');
title(ax, sprintf('MPC求解：p95 %.3f ms，最大 %.3f ms', ...
    summary.mpc_core_time_p95_ms, summary.mpc_core_time_max_ms));

ax = nexttile;
ratios = [summary.fixed_initial_mass_kg / summary.plant_t0_mass_kg, ...
    summary.fixed_initial_yaw_inertia_kg_m2 / ...
        summary.plant_t0_yaw_inertia_kg_m2, ...
    summary.fixed_initial_lf_m / summary.plant_t0_lf_m, ...
    summary.fixed_initial_lr_m / summary.plant_t0_lr_m, ...
    summary.fixed_initial_cf_n_per_rad / summary.plant_t0_cf_n_per_rad, ...
    summary.fixed_initial_cr_n_per_rad / summary.plant_t0_cr_n_per_rad];
bar(ax, ratios, 'FaceColor', [0.20 0.60 0.35]);
hold(ax, 'on'); yline(ax, 1, 'k:', 'HandleVisibility', 'off');
xticks(ax, 1:6); xticklabels(ax, {'m','I_z','l_f','l_r','C_f','C_r'});
ylim(ax, [0.95 1.05]); grid(ax, 'on'); ylabel(ax, 'Fixed(0) / Plant(0)');
title(ax, "初始参数匹配=" + ...
    string(summary.fixed_initial_matches_plant_t0) + ...
    " | 运行时更新=" + ...
    string(summary.fixed_runtime_parameter_updates_allowed));

sgtitle(f, prettyScenarioTitle(summary) + ...
    " | 探索性、非正式，不允许结论", 'FontWeight', 'bold');
exportFigure(f, file, guard);
clear cleanup;
end

function plotPathSpeedComparison(cases, indices, pathId, file, guard)
[~, order] = sort(cellfun(@(c) c.summary.speed_mps, cases(indices)));
indices = indices(order);
colors = lines(numel(indices));
f = newFigure(1750, 1250);
cleanup = onCleanup(@() close(f));
tiledlayout(f, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax = nexttile;
first = cases{indices(1)};
plot(ax, first.series.reference.x_m, first.series.reference.y_m, ...
    'k--', 'LineWidth', 1.4); hold(ax, 'on');
for itemIndex = 1:numel(indices)
    item = cases{indices(itemIndex)};
    plot(ax, item.series.truth.control_point_x_m, ...
        item.series.truth.control_point_y_m, 'Color', colors(itemIndex, :), ...
        'LineWidth', 1.3);
end
axis(ax, 'equal'); grid(ax, 'on'); xlabel(ax, 'X [m]'); ylabel(ax, 'Y [m]');
title(ax, '三档速度控制点轨迹');
legend(ax, ["参考路径"; speedLabels(cases, indices)], 'Location', 'best');

ax = nexttile;
plotProgressCurves(ax, cases, indices, colors, 'ey_truth_m', 1.0);
yline(ax, 0, 'k:', 'HandleVisibility', 'off');
ylabel(ax, 'e_y [m]'); title(ax, '真实横向误差');

ax = nexttile;
plotProgressCurves(ax, cases, indices, colors, 'epsi_truth_rad', 180/pi);
yline(ax, 0, 'k:', 'HandleVisibility', 'off');
ylabel(ax, 'e_\psi [deg]'); title(ax, '真实航向误差');

ax = nexttile;
plotProgressCurves(ax, cases, indices, colors, 'delta_cmd_rad', 180/pi);
yline(ax, 0, 'k:', 'HandleVisibility', 'off');
ylabel(ax, '\delta_{cmd} [deg]'); title(ax, '转向指令');

ax = nexttile;
for itemIndex = 1:numel(indices)
    item = cases{indices(itemIndex)};
    controller = item.run.logs.controller;
    plot(ax, controller.t, 1000 * controller.values(:, 8), ...
        'Color', colors(itemIndex, :), 'LineWidth', 1.0); hold(ax, 'on');
end
yline(ax, cases{indices(1)}.summary.mpc_deadline_ms, 'r--', ...
    '采样周期', 'HandleVisibility', 'off');
grid(ax, 'on');
xlabel(ax, '仿真时间 [s]'); ylabel(ax, 'MPC求解 [ms]');
title(ax, 'MPC求解时间'); legend(ax, speedLabels(cases, indices), ...
    'Location', 'best');

ax = nexttile;
speeds = cellfun(@(c) c.summary.speed_mps, cases(indices));
p95 = cellfun(@(c) c.summary.mpc_core_time_p95_ms, cases(indices));
maximum = cellfun(@(c) c.summary.mpc_core_time_max_ms, cases(indices));
bar(ax, speeds, [p95(:), maximum(:)], 'grouped'); grid(ax, 'on');
hold(ax, 'on'); yline(ax, cases{indices(1)}.summary.mpc_deadline_ms, ...
    'r--', '采样周期', 'HandleVisibility', 'off');
xlabel(ax, '速度 [m/s]'); ylabel(ax, 'MPC求解 [ms]');
title(ax, 'MPC求解p95与最大值');
legend(ax, 'p95', '最大值', 'Location', 'best');

sgtitle(f, prettyPath(pathId) + ...
    "：三档速度对比 | 探索性、非正式", 'FontWeight', 'bold');
exportFigure(f, file, guard);
clear cleanup;
end

function plotProgressCurves(ax, cases, indices, colors, fieldName, scale)
for itemIndex = 1:numel(indices)
    item = cases{indices(itemIndex)};
    plot(ax, item.series.controller.path_progress_percent, ...
        scale*item.series.controller.(fieldName), ...
        'Color', colors(itemIndex, :), 'LineWidth', 1.2);
    hold(ax, 'on');
end
grid(ax, 'on'); xlabel(ax, '路径进度 [%]');
legend(ax, speedLabels(cases, indices), 'Location', 'best');
end

function labels = speedLabels(cases, indices)
labels = strings(numel(indices), 1);
for labelIndex = 1:numel(indices)
    labels(labelIndex) = compose('%.2f m/s', ...
        cases{indices(labelIndex)}.summary.speed_mps);
end
end

function plotTrackingSummary(summary, file, guard)
f = newFigure(1550, 1050);
cleanup = onCleanup(@() close(f));
tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
plotSummaryMetric(nexttile, summary, 'truth_ey_rmse_m', ...
    'e_y RMSE [m]', '真实横向误差RMSE');
plotSummaryMetric(nexttile, summary, 'truth_ey_peak_abs_m', ...
    '|e_y|_{peak} [m]', '真实横向误差峰值');
plotSummaryMetric(nexttile, summary, 'truth_epsi_rmse_rad', ...
    'e_\psi RMSE [deg]', '真实航向误差RMSE', 180/pi);
plotSummaryMetric(nexttile, summary, 'path_completion_percent', ...
    '完成度 [%]', '路径完成度');
sgtitle(f, '路径—速度跟踪结果总览 | 探索性、非正式', ...
    'FontWeight', 'bold');
exportFigure(f, file, guard);
clear cleanup;
end

function plotSummaryMetric(ax, summary, fieldName, yLabelText, ...
        titleText, scale)
if nargin < 6
    scale = 1.0;
end
paths = ["straight_L60"; "turn_left_R52"; ...
    "turn_right_R52"; "compound_omega_L60_S3_R52"];
colors = lines(numel(paths));
for pathIndex = 1:numel(paths)
    mask = summary.path_id == paths(pathIndex);
    [speed, order] = sort(summary.speed_mps(mask));
    values = scale*summary.(fieldName)(mask);
    values = values(order);
    plot(ax, speed, values, '-o', 'Color', colors(pathIndex, :), ...
        'LineWidth', 1.4, 'MarkerFaceColor', colors(pathIndex, :));
    hold(ax, 'on');
end
failure = summary.outcome_status == "FAILURE";
plot(ax, summary.speed_mps(failure), scale*summary.(fieldName)(failure), ...
    'rx', 'MarkerSize', 14, 'LineWidth', 2.5);
grid(ax, 'on'); xlabel(ax, '速度 [m/s]'); ylabel(ax, yLabelText);
title(ax, titleText);
legend(ax, [prettyPath(paths); "失败场景"], 'Location', 'best');
end

function plotMpcRuntimeSummary(summary, file, guard)
f = newFigure(1550, 1050);
cleanup = onCleanup(@() close(f));
tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile;
plotSummaryMetric(ax, summary, 'mpc_core_time_p95_ms', ...
    'p95 [ms]', 'MPC核心求解时间p95');
yline(ax, max(summary.mpc_deadline_ms), 'r--', '采样周期', ...
    'HandleVisibility', 'off');
ax = nexttile;
plotSummaryMetric(ax, summary, 'mpc_core_time_max_ms', ...
    '最大值 [ms]', 'MPC核心求解时间最大值');
yline(ax, max(summary.mpc_deadline_ms), 'r--', '采样周期', ...
    'HandleVisibility', 'off');
runtime = summary;
runtime.deadline_fraction = summary.mpc_deadline_exceeded_count ./ ...
    max(summary.mpc_total_sample_count, 1);
plotSummaryMetric(nexttile, runtime, 'deadline_fraction', ...
    '超期比例 [%]', '超过采样周期的拍比例', 100);
plotSummaryMetric(nexttile, summary, 'mpc_solver_success_fraction', ...
    '成功比例 [%]', 'MPC求解成功比例', 100);
sgtitle(f, 'Fixed-MPC运行诊断总览 | 探索性、非正式', ...
    'FontWeight', 'bold');
exportFigure(f, file, guard);
clear cleanup;
end

function plotFixedInitialParameterSummary(summary, file, guard)
f = newFigure(1550, 1050);
cleanup = onCleanup(@() close(f));
tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
plotRatioBar(nexttile, summary.fixed_initial_mass_kg ./ ...
    summary.plant_t0_mass_kg, {'m'}, '质量');
plotRatioBar(nexttile, summary.fixed_initial_yaw_inertia_kg_m2 ./ ...
    summary.plant_t0_yaw_inertia_kg_m2, {'I_z'}, '横摆转动惯量');
stiffnessRatios = [summary.fixed_initial_cf_n_per_rad ./ ...
    summary.plant_t0_cf_n_per_rad, ...
    summary.fixed_initial_cr_n_per_rad ./ summary.plant_t0_cr_n_per_rad];
plotRatioBar(nexttile, stiffnessRatios, {'C_f','C_r'}, '侧偏刚度');
geometryRatios = [summary.fixed_initial_lf_m ./ summary.plant_t0_lf_m, ...
    summary.fixed_initial_lr_m ./ summary.plant_t0_lr_m];
plotRatioBar(nexttile, geometryRatios, {'l_f','l_r'}, '轴距几何');
sgtitle(f, 'Fixed初始参数 / Plant时刻零参数 | 探索性、非正式', ...
    'FontWeight', 'bold');
exportFigure(f, file, guard);
clear cleanup;
end

function plotRatioBar(ax, ratios, labels, titleText)
bar(ax, 1:size(ratios, 1), ratios, 'grouped');
hold(ax, 'on');
yline(ax, 1, 'k:', 'HandleVisibility', 'off');
grid(ax, 'on');
xlabel(ax, '场景顺序');
ylabel(ax, 'Fixed(0) / Plant(0)');
title(ax, string(titleText) + "比值");
legend(ax, labels, 'Location', 'best');
finiteValues = ratios(isfinite(ratios));
if isempty(finiteValues)
    ylim(ax, [0 1.1]);
else
    spread = max(0.01, max(abs(finiteValues - 1)));
    ylim(ax, [1 - 1.5*spread, 1 + 1.5*spread]);
end
end

function plotOutcomeConstraintSummary(cases, summary, file, guard)
n = height(summary);
x = (1:n).';
failed = summary.outcome_status == "FAILURE" | ...
    summary.ledger_status ~= "COMPLETED";
f = newFigure(1750, 1150);
cleanup = onCleanup(@() close(f));
tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax = nexttile;
bars = bar(ax, x, summary.path_completion_percent);
bars.FaceColor = 'flat';
bars.CData = repmat([0.20 0.60 0.35], n, 1);
bars.CData(failed, :) = repmat([0.85 0.20 0.15], sum(failed), 1);
grid(ax, 'on'); xlabel(ax, '场景顺序'); ylabel(ax, '路径完成度 [%]');
title(ax, "结果状态：成功 " + string(sum(~failed)) + ...
    "，失败/异常 " + string(sum(failed)));

commandLimitDeg = rad2deg( ...
    cases{1}.run.meta.controller_summary.command_limit_rad);
ax = nexttile;
bar(ax, x, rad2deg(summary.command_peak_abs_rad), ...
    'FaceColor', [0.20 0.45 0.80]);
hold(ax, 'on'); yline(ax, commandLimitDeg, 'r--', '命令约束');
grid(ax, 'on'); xlabel(ax, '场景顺序'); ylabel(ax, '|\delta|_{peak} [deg]');
title(ax, '转向命令峰值与约束');

rateLimitDeg = rad2deg( ...
    cases{1}.run.meta.controller_summary.command_rate_limit_rad_s);
ax = nexttile;
bar(ax, x, rad2deg(summary.command_rate_peak_abs_rad_s), ...
    'FaceColor', [0.85 0.45 0.10]);
hold(ax, 'on'); yline(ax, rateLimitDeg, 'r--', '速率约束');
grid(ax, 'on'); xlabel(ax, '场景顺序');
ylabel(ax, '|d\delta/dt|_{peak} [deg/s]');
title(ax, '转向速率峰值与约束');

ax = nexttile;
yyaxis(ax, 'left');
plot(ax, x, 100*summary.mpc_solver_success_fraction, 'o-', ...
    'LineWidth', 1.3, 'MarkerFaceColor', [0.20 0.45 0.80]);
ylabel(ax, '求解成功比例 [%]');
ylim(ax, [0 105]);
yyaxis(ax, 'right');
bar(ax, x, summary.mpc_fallback_total_count, 0.45, ...
    'FaceAlpha', 0.35, 'FaceColor', [0.85 0.20 0.15]);
ylabel(ax, 'fallback次数');
grid(ax, 'on'); xlabel(ax, '场景顺序');
title(ax, 'MPC求解与fallback诊断');

sgtitle(f, 'Fixed-MPC结果、约束与失败诊断 | 探索性、非正式', ...
    'FontWeight', 'bold');
exportFigure(f, file, guard);
clear cleanup;
end
function titleText = prettyScenarioTitle(summaryRow)
titleText = prettyPath(summaryRow.path_id) + " @ " + ...
    compose('%.2f m/s', summaryRow.speed_mps) + " | " + ...
    summaryRow.outcome_status;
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

function checks = plotChecks(plan, cases, rebuildChecks, manifest, ...
        sourceBefore, sourceAfter, figureDir)
name = [ ...
    "源结果封存且内容校验匹配"; ...
    "源结果绘图前后内容树不变"; ...
    "十二个场景均重建并复现源指标"; ...
    "二十张预声明图均生成且尺寸合格"; ...
    "图清单包含十二张单场景综合图"; ...
    "图清单包含四张路径速度对比图"; ...
    "图清单包含三张矩阵总览图"; ...
    "图清单包含一张结果、约束与失败诊断图"; ...
    "全部图保持探索性且禁止结论"; ...
    "未重新运行源仿真" ];
filesExist = all(isfile(fullfile(figureDir, manifest.filename)));
sourceSame = string(sourceBefore.content_tree_sha256) == ...
    string(sourceAfter.content_tree_sha256) && ...
    sourceBefore.manifest_file_count == sourceAfter.manifest_file_count;
passed = [ ...
    string(sourceBefore.state) == "SEALED" && ...
        string(sourceBefore.integrity_status) == "MATCH"; ...
    sourceSame; ...
    numel(cases) == 12 && all(rebuildChecks.passed); ...
    height(manifest) == 20 && all(manifest.generated) && filesExist; ...
    sum(manifest.figure_type == "SCENARIO_DASHBOARD") == 12; ...
    sum(manifest.figure_type == "PATH_SPEED_COMPARISON") == 4; ...
    sum(manifest.figure_type == "MATRIX_SUMMARY") == 3; ...
    sum(manifest.figure_type == "OUTCOME_CONSTRAINT_DIAGNOSTIC") == 1; ...
    all(manifest.status == "EXPLORATORY_NOT_OFFICIAL") && ...
        ~any(manifest.conclusion_allowed); ...
    ~plan.source_simulations_rerun ];
observed = [ ...
    "source=" + sourceBefore.state + "/" + ...
        sourceBefore.integrity_status; ...
    "source_tree_unchanged=" + string(sourceSame); ...
    "rebuilt=" + string(sum(rebuildChecks.passed)) + "/12"; ...
    "generated=" + string(sum(manifest.generated)) + "/20"; ...
    "scenario_dashboards=" + string(sum(manifest.figure_type == ...
        "SCENARIO_DASHBOARD")); ...
    "path_comparisons=" + string(sum(manifest.figure_type == ...
        "PATH_SPEED_COMPARISON")); ...
    "matrix_summaries=" + string(sum(manifest.figure_type == ...
        "MATRIX_SUMMARY")); ...
    "outcome_constraint_diagnostics=" + ...
        string(sum(manifest.figure_type == ...
        "OUTCOME_CONSTRAINT_DIAGNOSTIC")); ...
    "exploratory_only=true"; ...
    "source_simulations_rerun=false" ];
checks = table(name, logical(passed), observed, ...
    'VariableNames', {'name', 'passed', 'observed'});
if ~all(checks.passed)
    error('PFCS:FixedMpcPlots:Checks', ...
        'At least one plot integrity check failed.');
end
end

function lines = reportLines(plan, manifest, checks)
lines = [ ...
    "fixed-MPC 路径—速度矩阵图表包"; ...
    "结果等级：探索性、非正式，不允许形成论文结论。"; ...
    "源结果：" + plan.source_directory; ...
    "源结果状态：" + plan.source_lifecycle.state + ...
        " / " + plan.source_lifecycle.integrity_status; ...
    "源仿真重新运行：否"; ...
    "单场景综合图：" + string(sum(manifest.figure_type == ...
        "SCENARIO_DASHBOARD")); ...
    "路径速度对比图：" + string(sum(manifest.figure_type == ...
        "PATH_SPEED_COMPARISON")); ...
    "矩阵总览图：" + string(sum(manifest.figure_type == ...
        "MATRIX_SUMMARY")); ...
    "结果、约束与失败诊断图：" + ...
        string(sum(manifest.figure_type == ...
        "OUTCOME_CONSTRAINT_DIAGNOSTIC")); ...
    "图表总数：" + string(height(manifest)); ...
    "检查通过：" + string(sum(checks.passed)) + ...
        "/" + string(height(checks)); ...
    "限制：图表仅可用于诊断已封存的 Fixed-MPC 探索结果，" + ...
        "不证明相对控制收益、实时性或正式论文结论。" ];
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
    error('PFCS:FixedMpcPlots:Write', ...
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

function digestText = fileSha256(path)
messageDigest = java.security.MessageDigest.getInstance('SHA-256');
fid = fopen(path, 'r');
if fid < 0
    error('PFCS:FixedMpcPlots:HashOpen', ...
        'Cannot open %s for hashing.', path);
end
cleanup = onCleanup(@() fclose(fid));
while ~feof(fid)
    data = fread(fid, 1024*1024, '*uint8');
    if ~isempty(data)
        messageDigest.update(int8(data));
    end
end
digest = typecast(messageDigest.digest(), 'uint8');
digestText = lower(string(reshape(dec2hex(digest, 2).', 1, [])));
clear cleanup;
end
