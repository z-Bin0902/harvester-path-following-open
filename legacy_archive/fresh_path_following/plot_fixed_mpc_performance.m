%% Fixed-MPC closed-loop performance plots (exploratory, Fixed-only)
% EXPECTED CHECKS DECLARED BEFORE EXECUTION
% PLOT-01  Rebuilt Truth e_y/e_psi reproduce the stored PFCS_METRICS_V2
%          RMSE values for every selected record within 1e-10.
% PLOT-02  Every plotted sample lies inside the immutable stored scoring
%          window; delayed startup placeholders and post-path extensions
%          are excluded.
% PLOT-03  The XY trace uses the declared structural control point, not CG.
% PLOT-04  Angle/rate limits come from each saved run metadata.
% PLOT-05  Speed, sensor and stiffness comparisons use predeclared strict
%          pairings; no simulation, tuning or scenario mutation occurs.
% PLOT-06  Every figure and data artifact is marked
%          EXPLORATORY_NOT_OFFICIAL, conclusion_allowed=false,
%          Fixed-MPC only, with the controller weight status declared by
%          the immutable source metadata.
% PLOT-07  The legacy characterization directory is read-only. All derived
%          artifacts are written to a new, unique sibling result tree.
%
% This script reads immutable run MAT files only. It does not run Simulink.

clearvars;
close all;
clc;
rootDir = fileparts(mfilename('fullpath'));
addpath(fullfile(rootDir, 'src'));

sourceRoot = fullfile(rootDir, 'results', ...
    'fixed_mpc_characterization_exploratory');
resultDir = fullfile(sourceRoot, ...
    'run_20260729_180419_211');
sourceConfiguration = loadSourceContext(resultDir);
sourceLifecycle = pfcs_result_lifecycle("inspect", sourceRoot, resultDir);
if ~ismember(string(sourceLifecycle.state), ...
        ["LEGACY_READ_ONLY", "SEALED"])
    error('PFCS:PerformancePlots:SourceNotSealed', ...
        'Performance plots require a read-only source result directory.');
end
if string(sourceLifecycle.state) == "SEALED" && ...
        string(sourceLifecycle.integrity_status) ~= "MATCH"
    error('PFCS:PerformancePlots:SourceIntegrity', ...
        'The managed source result directory failed seal verification.');
end

outputRoot = fullfile(rootDir, 'results', ...
    'fixed_mpc_performance_plots_exploratory');
if ~isfolder(outputRoot)
    mkdir(outputRoot);
end
outputDir = uniqueRunDirectory(outputRoot);
outputIdentity.schema_version = ...
    "PFCS_PERFORMANCE_PLOTS_LIFECYCLE_IDENTITY_V1";
outputIdentity.driver_id = "FIXED_MPC_PERFORMANCE_PLOTS";
outputIdentity.status = sourceConfiguration.status;
outputIdentity.conclusion_allowed = sourceConfiguration.conclusion_allowed;
outputIdentity.study_purpose = sourceConfiguration.study_purpose;
outputIdentity.source_relative_run_path = string(fullfile( ...
    'run_20260729_180419_211'));
outputIdentity.source_lifecycle_classification = ...
    string(sourceLifecycle.classification);
outputIdentity.source_controller_profile = ...
    sourceConfiguration.controller_profile;
[outputLifecycle, lifecycleLease] = pfcs_result_lifecycle( ...
    "create", outputRoot, outputDir, outputIdentity);
lifecycleCleanup = onCleanup(@() safeReleaseLifecycle( ...
    outputRoot, outputDir, lifecycleLease));
writeGuard.allowed_root = outputRoot;
writeGuard.run_directory = outputDir;
writeGuard.lease = lifecycleLease;
dataDir = fullfile(outputDir, 'aligned_data');
assertOutputWrite(writeGuard, dataDir);
mkdir(dataDir);

status = sourceConfiguration.status;
conclusionAllowed = sourceConfiguration.conclusion_allowed;
studyPurpose = sourceConfiguration.study_purpose;
weightStatus = sourceConfiguration.weight_status;
disclaimer = "Fixed-MPC only; no controller comparison; " + ...
    status + "; " + weightStatus + " weights";

casePlan.nominal = "EXEC-0071";
casePlan.worst = "EXEC-0124";
casePlan.speed = ["EXEC-0043", "EXEC-0050", "EXEC-0057"];
casePlan.sensor = ["EXEC-0120", "EXEC-0121", "EXEC-0124"];
casePlan.stiffness = [ ...
    "EXEC-0058", "EXEC-0175"; ...
    "EXEC-0059", "EXEC-0176"; ...
    "EXEC-0060", "EXEC-0177"];
casePlan.selection_rules.nominal = ...
    "Representative unsaturated R5.8/1.25 mps/empty/IDEAL nominal case";
casePlan.selection_rules.worst = ...
    "Global maximum stored Truth e_y RMSE among completed executions";
casePlan.selection_rules.speed = ...
    "Strict path/load/sensor/seed/rho/initial-error pairing";
casePlan.selection_rules.sensor = ...
    "Strict path/speed/load/seed/rho/initial-error pairing";
casePlan.selection_rules.stiffness = ...
    "All three declared seeds for the strict rho=1 versus rho=1.5 pairing";

allIds = unique([casePlan.nominal, casePlan.worst, ...
    casePlan.speed, casePlan.sensor, reshape(casePlan.stiffness, 1, [])], ...
    'stable');
records = struct();
series = struct();
for k = 1:numel(allIds)
    id = allIds(k);
    record = loadRecord(resultDir, id);
    field = char(id);
    field = matlab.lang.makeValidName(field);
    records.(field) = record;
    series.(field) = pfcs_performance_series(record.run, record.metrics);
    verifySeries(series.(field), record.metrics, id);
    writeAlignedCsv(series.(field), record.request, ...
        fullfile(dataDir, id + "_aligned.csv"), writeGuard);
end

manifest = strings(0, 7);
manifest(end + 1, :) = plotDashboard(seriesFor(series, casePlan.nominal), ...
    recordsFor(records, casePlan.nominal), outputDir, ...
    "performance_01_nominal_EXEC-0071.png", ...
    "Representative nominal closed-loop response", disclaimer, writeGuard);
manifest(end + 1, :) = plotDashboard(seriesFor(series, casePlan.worst), ...
    recordsFor(records, casePlan.worst), outputDir, ...
    "performance_02_worst_EXEC-0124.png", ...
    "Worst observed closed-loop response (selected by maximum RMSE)", ...
    disclaimer, writeGuard);
manifest(end + 1, :) = plotSpeedComparison(series, records, ...
    casePlan.speed, outputDir, disclaimer, writeGuard);
manifest(end + 1, :) = plotSensorComparison(series, records, ...
    casePlan.sensor, outputDir, disclaimer, writeGuard);
manifest(end + 1, :) = plotStiffnessComparison(series, records, ...
    casePlan.stiffness, outputDir, disclaimer, writeGuard);
manifest(end + 1, :) = plotWorstDiagnostics( ...
    seriesFor(series, casePlan.worst), ...
    recordsFor(records, casePlan.worst), outputDir, disclaimer, writeGuard);

plotManifest = array2table(manifest, 'VariableNames', { ...
    'figure_id', 'filename', 'case_ids', 'selection_rule', ...
    'status', 'conclusion_allowed', 'study_purpose'});
plotManifestFile = fullfile(outputDir, 'performance_plot_manifest.csv');
assertOutputWrite(writeGuard, plotManifestFile);
writetable(plotManifest, plotManifestFile);

artifactMeta.status = status;
artifactMeta.conclusion_allowed = conclusionAllowed;
artifactMeta.study_purpose = studyPurpose;
artifactMeta.weight_status = weightStatus;
artifactMeta.disclaimer = disclaimer;
artifactMeta.source_result_directory = resultDir;
artifactMeta.source_result_lifecycle = sourceLifecycle;
artifactMeta.source_configuration = sourceConfiguration;
artifactMeta.source_simulations_rerun = false;
artifactMeta.output_directory = outputDir;
% This is deliberately the creation-time snapshot. The authoritative final
% SEALED state and content hash live in run_lifecycle.mat, which is committed
% only after this analysis MAT file has been written.
artifactMeta.output_lifecycle_at_creation = outputLifecycle;
artifactMeta.case_plan = casePlan;
artifactMeta.created_at = string(datetime('now', 'TimeZone', 'local', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss.SSSXXX'));
plotDataFile = fullfile(outputDir, 'performance_plot_data.mat');
assertOutputWrite(writeGuard, plotDataFile);
save(plotDataFile, ...
    'artifactMeta', 'casePlan', 'series', 'plotManifest', '-v7.3');

summaryLines = [ ...
    "仅 Fixed-MPC 单栈闭环性能图；非控制器对比；权重为 " + ...
        weightStatus + "；正式实验矩阵与正式配置冻结尚未完成，" + ...
        "不得作为论文正式结果"; ...
    "status=" + status; ...
    "conclusion_allowed=false"; ...
    "studyPurpose=" + studyPurpose; ...
    "weight_status=" + weightStatus; ...
    "source_result_directory=" + string(resultDir); ...
    "source_result_lifecycle_state=" + sourceLifecycle.state; ...
    "source_result_write_allowed=false"; ...
    "source_simulations_rerun=false"; ...
    "complete_run_logs_preserved=true"; ...
    "aligned_truth_error_schema=PFCS_PERFORMANCE_SERIES_V1"; ...
    "figures_generated=" + string(height(plotManifest)); ...
    "selected_execution_count=" + string(numel(allIds)); ...
    "output_directory=" + string(outputDir)];
writeText(fullfile(outputDir, 'README.txt'), summaryLines, writeGuard);
sealedLifecycle = pfcs_result_lifecycle("seal", outputRoot, outputDir, ...
    lifecycleLease);
clear lifecycleCleanup

fprintf('Fixed-MPC performance plots: %d figures generated.\n', ...
    height(plotManifest));
fprintf('Source simulations rerun: false\n');
fprintf('Output lifecycle: %s (%s)\n', sealedLifecycle.state, ...
    sealedLifecycle.content_tree_sha256);
fprintf('Output: %s\n', outputDir);

function configuration = loadSourceContext(resultDir)
preMetaFile = fullfile(resultDir, 'predeclared_meta.mat');
if ~isfile(preMetaFile)
    error('PFCS:PerformancePlots:MissingSourceMetadata', ...
        'Missing immutable source metadata: %s', preMetaFile);
end
loaded = load(preMetaFile, 'meta');
if ~isfield(loaded, 'meta') || ~isstruct(loaded.meta) || ...
        ~isscalar(loaded.meta)
    error('PFCS:PerformancePlots:InvalidSourceMetadata', ...
        'Source predeclared_meta.mat must contain one scalar meta struct.');
end
meta = loaded.meta;
if ~isfield(meta, 'design') || ~isstruct(meta.design) || ...
        ~isscalar(meta.design) || ...
        ~isfield(meta.design, 'controller_profile') || ...
        ~isstruct(meta.design.controller_profile) || ...
        ~isscalar(meta.design.controller_profile)
    error('PFCS:PerformancePlots:MissingSourceConfiguration', ...
        'Source metadata lacks design.controller_profile.');
end
profile = meta.design.controller_profile;
weightStatus = requiredScalarText(profile, 'weight_status', ...
    'design.controller_profile');
if isfield(meta, 'weight_status')
    declaredWeightStatus = requiredScalarText(meta, 'weight_status', 'meta');
    if declaredWeightStatus ~= weightStatus
        error('PFCS:PerformancePlots:SourceConfigurationConflict', ...
            ['Source metadata weight_status conflicts with the actual ' ...
             'predeclared controller profile.']);
    end
end

configuration.schema_version = "PFCS_PERFORMANCE_SOURCE_CONFIG_V1";
configuration.status = requiredScalarText(meta, 'status', 'meta');
configuration.conclusion_allowed = requiredScalarLogical( ...
    meta, 'conclusion_allowed', 'meta');
configuration.study_purpose = requiredScalarText( ...
    meta, 'studyPurpose', 'meta');
configuration.weight_status = weightStatus;
configuration.controller_profile = profile;
if isfield(meta, 'schema_version')
    configuration.source_meta_schema_version = string(meta.schema_version);
else
    configuration.source_meta_schema_version = "";
end
if configuration.status ~= "EXPLORATORY_NOT_OFFICIAL" || ...
        configuration.conclusion_allowed || ...
        configuration.study_purpose ~= "DIAGNOSTIC_ONLY"
    error('PFCS:PerformancePlots:SourceStatus', ...
        ['Performance plots require an exploratory, non-conclusive, ' ...
         'diagnostic-only source.']);
end
end

function value = requiredScalarText(owner, fieldName, ownerName)
if ~isfield(owner, fieldName)
    error('PFCS:PerformancePlots:MissingSourceMetadataField', ...
        'Source %s lacks required field %s.', ownerName, fieldName);
end
value = string(owner.(fieldName));
if ~isscalar(value) || ismissing(value) || strlength(strtrim(value)) == 0
    error('PFCS:PerformancePlots:InvalidSourceMetadataField', ...
        'Source %s.%s must be a nonempty text scalar.', ...
        ownerName, fieldName);
end
end

function value = requiredScalarLogical(owner, fieldName, ownerName)
if ~isfield(owner, fieldName)
    error('PFCS:PerformancePlots:MissingSourceMetadataField', ...
        'Source %s lacks required field %s.', ownerName, fieldName);
end
value = owner.(fieldName);
if ~islogical(value) || ~isscalar(value)
    error('PFCS:PerformancePlots:InvalidSourceMetadataField', ...
        'Source %s.%s must be a logical scalar.', ownerName, fieldName);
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

function record = loadRecord(resultDir, id)
path = fullfile(resultDir, 'runs', id + ".mat");
if ~isfile(path)
    error('PFCS:PerformancePlots:MissingRun', ...
        'Missing immutable run record: %s', path);
end
loaded = load(path, 'record');
record = loaded.record;
if string(record.ledger_status) ~= "COMPLETED"
    error('PFCS:PerformancePlots:NotCompleted', ...
        '%s is not a completed simulation.', id);
end
end

function out = seriesFor(series, id)
out = series.(matlab.lang.makeValidName(char(id)));
end

function out = recordsFor(records, id)
out = records.(matlab.lang.makeValidName(char(id)));
end

function verifySeries(s, metrics, id)
eyRmse = sqrt(mean(s.controller.ey_truth_m .^ 2));
epsiRmse = sqrt(mean(s.controller.epsi_truth_rad .^ 2));
if abs(eyRmse - metrics.tracking_true_ey_rmse_m) > 1e-10 || ...
        abs(epsiRmse - metrics.tracking_true_epsi_rmse_rad) > 1e-10
    error('PFCS:PerformancePlots:MetricMismatch', ...
        '%s reconstructed Truth error does not reproduce PFCS_METRICS_V2.', ...
        id);
end
if any(s.controller.t_s < s.scoring.start_time_s - 1e-9) || ...
        any(s.controller.t_s > s.scoring.end_time_s + 1e-9)
    error('PFCS:PerformancePlots:ScoringWindow', ...
        '%s contains samples outside its stored scoring window.', id);
end
if any(~s.controller.truth_reference_input_finite) || ...
        any(s.controller.ref_valid_truth < 0.5)
    error('PFCS:PerformancePlots:TruthReference', ...
        '%s contains invalid rebuilt Truth reference samples.', id);
end
end

function writeAlignedCsv(s, request, path, writeGuard)
n = numel(s.controller.t_s);
executionId = repmat(string(request.execution_id), n, 1);
status = repmat("EXPLORATORY_NOT_OFFICIAL", n, 1);
conclusionAllowed = false(n, 1);
T = table(executionId, status, conclusionAllowed, ...
    s.controller.t_s, s.controller.time_from_score_start_s, ...
    s.controller.path_progress_percent, s.controller.ey_truth_m, ...
    rad2deg(s.controller.epsi_truth_rad), ...
    s.controller.ey_feedback_m, ...
    rad2deg(s.controller.epsi_feedback_rad), ...
    s.controller.ey_feedback_minus_truth_m, ...
    rad2deg(s.controller.epsi_feedback_minus_truth_rad), ...
    rad2deg(s.controller.delta_cmd_rad), ...
    rad2deg(s.controller.delta_cmd_rate_rad_s), ...
    s.controller.kappa_ref_per_m, s.controller.nl_mode, ...
    1e3 * s.controller.solve_time_s, s.controller.qp_iterations, ...
    s.controller.exitflag, s.controller.fallback_code, ...
    'VariableNames', { ...
    'execution_id', 'status', 'conclusion_allowed', 'time_s', ...
    'time_from_score_start_s', 'path_progress_percent', ...
    'ey_truth_m', 'epsi_truth_deg', 'ey_feedback_m', ...
    'epsi_feedback_deg', 'ey_feedback_minus_truth_m', ...
    'epsi_feedback_minus_truth_deg', 'delta_cmd_deg', ...
    'delta_cmd_rate_deg_s', 'kappa_ref_per_m', 'nl_mode', ...
    'solve_time_ms', 'qp_iterations', 'exitflag', 'fallback_code'});
assertOutputWrite(writeGuard, path);
writetable(T, path);
end

function row = plotDashboard(s, record, outputDir, filename, pageTitle, ...
        disclaimer, writeGuard)
f = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [80 40 1700 1250]);
tiledlayout(f, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(s.reference.x_m, s.reference.y_m, 'k--', 'LineWidth', 1.5);
hold on;
plot(s.truth.control_point_x_m, s.truth.control_point_y_m, ...
    'b-', 'LineWidth', 1.4);
axis equal;
grid on;
xlabel('X [m]');
ylabel('Y [m]');
title('Reference and Truth control-point path');
legend('reference', 'Truth control point', 'Location', 'best');

nexttile;
plot(s.controller.time_from_score_start_s, ...
    s.controller.ey_truth_m, 'b-', 'LineWidth', 1.5);
hold on;
plot(s.controller.time_from_score_start_s, ...
    s.controller.ey_feedback_m, 'Color', [0.85 0.33 0.10], ...
    'LineStyle', '--', 'LineWidth', 1.0);
yline(0, 'k:');
yline(0.10, 'Color', [0.3 0.6 0.3], 'LineStyle', ':');
yline(-0.10, 'Color', [0.3 0.6 0.3], 'LineStyle', ':');
grid on;
xlabel('Time from scoring start [s]');
ylabel('e_y [m]');
title(sprintf('Lateral error: RMSE %.3f m, peak %.3f m', ...
    s.summary.ey_rmse_m, s.summary.ey_peak_abs_m));
legend('Analysis Truth', 'controller feedback', 'zero', ...
    '\pm0.10 m band', 'Location', 'best');

nexttile;
plot(s.controller.time_from_score_start_s, ...
    rad2deg(s.controller.epsi_truth_rad), ...
    'b-', 'LineWidth', 1.5);
hold on;
plot(s.controller.time_from_score_start_s, ...
    rad2deg(s.controller.epsi_feedback_rad), ...
    'Color', [0.85 0.33 0.10], 'LineStyle', '--', ...
    'LineWidth', 1.0);
yline(0, 'k:');
yline(2, 'Color', [0.3 0.6 0.3], 'LineStyle', ':');
yline(-2, 'Color', [0.3 0.6 0.3], 'LineStyle', ':');
grid on;
xlabel('Time from scoring start [s]');
ylabel('e_\psi [deg]');
title(sprintf('Heading error: RMSE %.2f deg', ...
    rad2deg(s.summary.epsi_rmse_rad)));
legend('Analysis Truth', 'controller feedback', 'zero', ...
    '\pm2 deg band', 'Location', 'best');

nexttile;
stairs(s.controller.time_from_score_start_s, ...
    rad2deg(s.controller.delta_cmd_rad), ...
    'Color', [0.85 0.33 0.10], 'LineWidth', 1.2);
hold on;
plot(s.truth.time_from_score_start_s, rad2deg(s.truth.delta_rad), ...
    'b-', 'LineWidth', 1.2);
yline(rad2deg(s.limits.command_angle_rad), 'r--');
yline(-rad2deg(s.limits.command_angle_rad), 'r--');
yline(rad2deg(s.limits.physical_angle_rad), 'k:');
yline(-rad2deg(s.limits.physical_angle_rad), 'k:');
grid on;
xlabel('Time from scoring start [s]');
ylabel('\delta [deg]');
title('Steering command and actuator response');
legend('\delta_{cmd}', '\delta', '\pm32 deg command', ...
    '\pm33 deg physical', 'Location', 'best');

nexttile;
stairs(s.controller.time_from_score_start_s, ...
    rad2deg(s.controller.delta_cmd_rate_rad_s), ...
    'Color', [0.85 0.33 0.10], 'LineWidth', 1.1);
hold on;
plot(s.truth.time_from_score_start_s, ...
    rad2deg(s.truth.delta_dot_rad_s), 'b-', 'LineWidth', 1.1);
yline(rad2deg(s.limits.command_rate_rad_s), 'r--');
yline(-rad2deg(s.limits.command_rate_rad_s), 'r--');
grid on;
xlabel('Time from scoring start [s]');
ylabel('Steering rate [deg/s]');
title('Commanded and physical steering rate');
legend('commanded delta rate', 'actual delta rate', ...
    '+/-16 deg/s', 'Location', 'best', 'Interpreter', 'none');

nexttile;
stairs(s.controller.time_from_score_start_s, ...
    s.controller.nl_mode, 'LineWidth', 1.2);
hold on;
stairs(s.controller.time_from_score_start_s, ...
    s.controller.kappa_ref_per_m / max( ...
    max(abs(s.controller.kappa_ref_per_m)), eps), ...
    'LineStyle', '--', 'LineWidth', 1.0);
ylim([-0.1 1.1]);
yticks([0 1]);
yticklabels({'LTV', 'nonlinear'});
grid on;
xlabel('Time from scoring start [s]');
ylabel('Controller mode');
title('Controller mode and normalized reference curvature');
legend('mode', '\kappa_{ref}/max|\kappa_{ref}|', ...
    'Location', 'best');

request = record.request;
sgtitle({pageTitle + " — " + string(request.execution_id), ...
    sprintf('%s | %s | %.2f m/s | %s | rho=%.2f | %s', ...
    string(request.path_id), string(request.load_id), ...
    request.speed_mps, string(request.sensor_profile_id), ...
    request.rho_calpha, disclaimer)}, 'FontWeight', 'bold', ...
    'Interpreter', 'none');
path = fullfile(outputDir, filename);
assertOutputWrite(writeGuard, path);
exportgraphics(f, path, 'Resolution', 180);
close(f);
row = manifestRow(extractBefore(filename, ".png"), filename, ...
    string(request.execution_id), pageTitle, record);
end

function row = plotSpeedComparison(series, records, ids, outputDir, ...
        disclaimer, writeGuard)
labels = ["0.8 m/s", "1.25 m/s", "2.0 m/s"];
colors = lines(numel(ids));
f = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [100 50 1500 1150]);
tiledlayout(f, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
for panel = 1:3
    nexttile;
    hold on;
    for k = 1:numel(ids)
        s = seriesFor(series, ids(k));
        x = s.controller.path_progress_percent;
        if panel == 1
            y = s.controller.ey_truth_m;
        elseif panel == 2
            y = rad2deg(s.controller.epsi_truth_rad);
        else
            y = rad2deg(s.controller.delta_cmd_rad);
        end
        plot(x, y, 'Color', colors(k, :), 'LineWidth', 1.5);
    end
    grid on;
    xlim([0 100]);
    xlabel('Truth path progress [%]');
    if panel == 1
        ylabel('e_y Truth [m]');
        title('Lateral-error evolution');
    elseif panel == 2
        ylabel('e_\psi Truth [deg]');
        title('Heading-error evolution');
    else
        ylabel('\delta_{cmd} [deg]');
        title('Steering-command evolution');
        yline(32, 'r--');
        yline(-32, 'r--');
    end
    legend(labels, 'Location', 'best');
end
sgtitle({"Strictly paired speed comparison", disclaimer}, ...
    'FontWeight', 'bold', 'Interpreter', 'none');
filename = "performance_03_speed_error_comparison.png";
path = fullfile(outputDir, filename);
assertOutputWrite(writeGuard, path);
exportgraphics(f, path, 'Resolution', 180);
close(f);
record = recordsFor(records, ids(1));
row = manifestRow("performance_03_speed_error_comparison", filename, ...
    strjoin(ids, ","), ...
    "Strict speed pairing; x-axis is Truth path progress", record);
end

function row = plotSensorComparison(series, records, ids, outputDir, ...
        disclaimer, writeGuard)
labels = ["IDEAL", "NOISY", "DELAYED"];
colors = lines(numel(ids));
f = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [100 50 1600 1150]);
tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for panel = 1:4
    nexttile;
    hold on;
    for k = 1:numel(ids)
        s = seriesFor(series, ids(k));
        x = s.controller.time_from_score_start_s;
        if panel == 1
            y = s.controller.ey_truth_m;
        elseif panel == 2
            y = s.controller.ey_feedback_m;
        elseif panel == 3
            y = s.controller.ey_feedback_minus_truth_m;
        else
            y = rad2deg(s.controller.delta_cmd_rad);
        end
        plot(x, y, 'Color', colors(k, :), 'LineWidth', 1.35);
    end
    grid on;
    xlabel('Time from scoring start [s]');
    if panel == 1
        ylabel('e_y Truth [m]');
        title('Actual tracking error');
    elseif panel == 2
        ylabel('e_y feedback [m]');
        title('Error seen by Fixed-MPC');
    elseif panel == 3
        ylabel('feedback - Truth [m]');
        title('Feedback-chain error');
    else
        ylabel('\delta_{cmd} [deg]');
        title('Steering command');
        yline(32, 'r--');
        yline(-32, 'r--');
    end
    legend(labels, 'Location', 'best');
end
sgtitle({"Strictly paired sensor-chain comparison", disclaimer}, ...
    'FontWeight', 'bold', 'Interpreter', 'none');
filename = "performance_04_sensor_error_comparison.png";
path = fullfile(outputDir, filename);
assertOutputWrite(writeGuard, path);
exportgraphics(f, path, 'Resolution', 180);
close(f);
record = recordsFor(records, ids(1));
row = manifestRow("performance_04_sensor_error_comparison", filename, ...
    strjoin(ids, ","), ...
    "Strict sensor-profile pairing; same declared random realization", ...
    record);
end

function row = plotStiffnessComparison(series, records, idPairs, ...
        outputDir, disclaimer, writeGuard)
f = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [100 50 1500 1200]);
tiledlayout(f, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
for seedIndex = 1:size(idPairs, 1)
    nexttile;
    hold on;
    for rhoIndex = 1:2
        s = seriesFor(series, idPairs(seedIndex, rhoIndex));
        if rhoIndex == 1
            style = '--';
            color = [0.00 0.45 0.74];
        else
            style = '-';
            color = [0.85 0.33 0.10];
        end
        plot(s.controller.path_progress_percent, ...
            s.controller.ey_truth_m, 'Color', color, ...
            'LineStyle', style, 'LineWidth', 1.5);
    end
    grid on;
    xlim([0 100]);
    xlabel('Truth path progress [%]');
    ylabel('e_y Truth [m]');
    title("Declared seed " + string(seedIndex));
    legend('\rho_{C\alpha}=1.0', '\rho_{C\alpha}=1.5', ...
        'Location', 'best');
end
sgtitle({"All-seed stiffness pairing; rho=0.75 was out of domain", ...
    disclaimer}, 'FontWeight', 'bold', 'Interpreter', 'none');
filename = "performance_05_stiffness_error_comparison.png";
path = fullfile(outputDir, filename);
assertOutputWrite(writeGuard, path);
exportgraphics(f, path, 'Resolution', 180);
close(f);
record = recordsFor(records, idPairs(1, 1));
row = manifestRow("performance_05_stiffness_error_comparison", ...
    filename, strjoin(reshape(idPairs, 1, []), ","), ...
    "All three strict rho pairings; no best-seed selection", record);
end

function row = plotWorstDiagnostics(s, record, outputDir, disclaimer, ...
        writeGuard)
f = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [100 40 1600 1250]);
tiledlayout(f, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(s.truth.time_from_score_start_s, rad2deg(s.truth.beta_rad), ...
    'LineWidth', 1.2);
grid on;
xlabel('Time [s]');
ylabel('\beta [deg]');
title('Vehicle sideslip');

nexttile;
plot(s.truth.time_from_score_start_s, ...
    rad2deg(s.truth.yaw_rate_rad_s), 'LineWidth', 1.2);
grid on;
xlabel('Time [s]');
ylabel('r [deg/s]');
title('Yaw rate');

nexttile;
plot(s.truth.time_from_score_start_s, ...
    s.truth.lateral_acceleration_m_s2, 'LineWidth', 1.2);
grid on;
xlabel('Time [s]');
ylabel('a_y [m/s^2]');
title('Lateral acceleration');

nexttile;
plot(s.truth.time_from_score_start_s, ...
    s.truth.max_tire_utilization, 'LineWidth', 1.2);
hold on;
yline(1, 'r--');
grid on;
xlabel('Time [s]');
ylabel('max tire utilization');
title('Maximum four-wheel tire utilization');

nexttile;
plot(s.controller.time_from_score_start_s, ...
    1e3 * s.controller.solve_time_s, 'LineWidth', 1.1);
hold on;
yline(1e3 * s.limits.solver_reference_line_s, 'r--');
grid on;
xlabel('Time [s]');
ylabel('MPC core time [ms]');
title('Indicative desktop timing');
legend('observed', '70 ms reference', 'Location', 'best');

nexttile;
stairs(s.controller.time_from_score_start_s, ...
    s.controller.qp_iterations, 'LineWidth', 1.1);
hold on;
stairs(s.controller.time_from_score_start_s, ...
    20 * s.controller.nl_mode, 'LineStyle', '--', ...
    'LineWidth', 1.0);
grid on;
xlabel('Time [s]');
ylabel('iterations / scaled mode');
title('QP iterations and controller mode');
legend('QP iterations', '20 x nonlinear mode', 'Location', 'best');

sgtitle({"Worst-observed case: dynamics and solver diagnostics", ...
    disclaimer}, 'FontWeight', 'bold', 'Interpreter', 'none');
filename = "performance_06_worst_dynamics_solver.png";
path = fullfile(outputDir, filename);
assertOutputWrite(writeGuard, path);
exportgraphics(f, path, 'Resolution', 180);
close(f);
row = manifestRow("performance_06_worst_dynamics_solver", filename, ...
    string(record.request.execution_id), ...
    "Diagnostics for global maximum-RMSE observation", record);
end

function row = manifestRow(figureId, filename, ids, rule, record)
row = [string(figureId), string(filename), string(ids), string(rule), ...
    "EXPLORATORY_NOT_OFFICIAL", "false", "DIAGNOSTIC_ONLY"];
if string(record.status) ~= "EXPLORATORY_NOT_OFFICIAL" || ...
        record.conclusion_allowed
    error('PFCS:PerformancePlots:Status', ...
        'A selected record lacks the required exploratory status.');
end
end

function writeText(path, lines, writeGuard)
assertOutputWrite(writeGuard, path);
fid = fopen(path, 'w', 'n', 'UTF-8');
if fid < 0
    error('PFCS:PerformancePlots:Write', ...
        'Unable to open %s for writing.', path);
end
cleanup = onCleanup(@() fclose(fid));
for k = 1:numel(lines)
    fprintf(fid, '%s\n', lines(k));
end
clear cleanup;
end

function assertOutputWrite(writeGuard, targetPath)
pfcs_result_lifecycle("assert_writable", writeGuard.allowed_root, ...
    writeGuard.run_directory, writeGuard.lease, targetPath);
end

function safeReleaseLifecycle(allowedRoot, runDirectory, lease)
try
    pfcs_result_lifecycle("release", allowedRoot, runDirectory, lease);
catch
    % Cleanup cannot hide the original analysis or persistence failure.
end
end
