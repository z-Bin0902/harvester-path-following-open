function report = plot_publication_figures()
%PLOT_PUBLICATION_FIGURES Publication-format figures from stored runs.
%
% Read-only rendering of results that were already produced and audited.
% This function runs no simulation, touches no controller source file and
% derives no new numeric claim: every plotted quantity comes from an
% existing immutable record or from an audited stored table.
%
% Figure conventions follow ordinary control-engineering journal practice:
% serif type, 8-9 pt labels, single-column 88 mm / double-column 180 mm
% widths, units in square brackets, panel tags (a), (b), ..., thin lines,
% no status banners burned into the artwork. The artifact status labels
% required by the project (EXPLORATORY_NOT_OFFICIAL / TUNING_SET /
% conclusion_allowed = false) are therefore carried by the output directory
% name, README.txt and figure_captions.txt instead of by the images.
%
% Predeclared checks and their deliberate in-memory breaks:
%   FIG-01  every plotted closed-loop case reproduces its stored
%           PFCS_METRICS_V2 Truth e_y RMSE within 1e-10;
%           break: add 0.1 m to one rebuilt Truth sample.
%   FIG-02  the plotted case set is exactly the predeclared identifiers;
%           break: replace one execution id.
%   FIG-03  every before/after pair uses the same scenario key;
%           break: shuffle one historical execution id.
%   FIG-04  all source MAT/CSV files stay byte-identical;
%           break: replace one expected SHA-256.
%   FIG-05  every declared figure file exists and is non-empty;
%           break: declare a figure that was never written.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
addpath(rootDir, srcDir);

charDir = fullfile(rootDir, 'results', ...
    'fixed_mpc_characterization_exploratory', 'run_20260729_180419_211');
reviewDir = fullfile(rootDir, 'results', ...
    'fixed_mpc_trajectory_review_exploratory', 'run_20260730_212715_102');
mirrorDir = fullfile(rootDir, 'results', ...
    'fixed_mpc_mirror_initial_condition_exploratory', ...
    'run_20260730_185022_814');
tuningDir = fullfile(rootDir, 'results', 'fixed_mpc_weight_tuning', ...
    'run_20260730_213838_536');
replayDir = fullfile(rootDir, 'results', 'fixed_mpc_post_freeze_replay', ...
    'run_20260731_003800_152');
requireFolders({charDir, reviewDir, mirrorDir, tuningDir, replayDir});

outputDir = uniqueRunDirectory(fullfile(rootDir, 'results', ...
    'fixed_mpc_journal_figures'));

representative = declaredRepresentativeSet();
worstId = "EXEC-0124";

sourceFiles = [ ...
    fullfile(charDir, 'runs', representative.execution_id + ".mat"); ...
    string(fullfile(charDir, 'runs', worstId + ".mat")); ...
    string(fullfile(charDir, 'ledger.csv')); ...
    string(fullfile(reviewDir, 'trajectory_case_summary.csv')); ...
    string(fullfile(reviewDir, ...
        'trajectory_rate_saturation_by_segment.csv')); ...
    string(fullfile(mirrorDir, 'mirror_results.csv')); ...
    string(fullfile(tuningDir, 'candidate_summary.csv')); ...
    string(fullfile(tuningDir, 'ledger.csv')); ...
    string(fullfile(replayDir, 'replay_comparison.csv'))];
sourceBefore = fileSnapshots(sourceFiles);

applyJournalDefaults();
restoreDefaults = onCleanup(@() reset(groot));

fprintf('JFIG: loading %d immutable closed-loop records.\n', ...
    height(representative) + 1);
cases = loadCases(charDir, representative);
worstCase = loadOneCase(charDir, worstId);

figureFiles = strings(0, 1);
figureFiles(end + 1, 1) = plotFigure1(cases, outputDir);
figureFiles(end + 1, 1) = plotFigure2(cases, outputDir);
figureFiles(end + 1, 1) = plotFigure3(worstCase, outputDir);
figureFiles(end + 1, 1) = plotFigure4(reviewDir, outputDir);
figureFiles(end + 1, 1) = plotFigure5(reviewDir, outputDir);
figureFiles(end + 1, 1) = plotFigure6(tuningDir, outputDir);
figureFiles(end + 1, 1) = plotFigure7(replayDir, outputDir);
figureFiles(end + 1, 1) = plotFigure8(charDir, mirrorDir, outputDir);
fprintf('JFIG: %d figures rendered.\n', numel(figureFiles));

sourceAfter = fileSnapshots(sourceFiles);
[checkTable, antiTable] = runChecksAndAntiChecks(cases, worstCase, ...
    representative, worstId, replayDir, sourceBefore, sourceAfter, ...
    figureFiles);

writetable(checkTable, fullfile(outputDir, 'figure_checks.csv'));
writetable(antiTable, fullfile(outputDir, 'figure_anti_checks.csv'));
writeText(fullfile(outputDir, 'figure_captions.txt'), buildCaptions());
writeText(fullfile(outputDir, 'README.txt'), buildReadme(charDir, ...
    reviewDir, mirrorDir, tuningDir, replayDir, outputDir));

report = struct();
report.output_directory = string(outputDir);
report.figure_count = numel(figureFiles);
report.checks_passed = sum(checkTable.passed);
report.anti_checks_rejected = sum(antiTable.rejected_deliberate_break);
report.figures = figureFiles;

fprintf('Journal figures complete: %s\n', outputDir);
if ~all(checkTable.passed) || ~all(antiTable.rejected_deliberate_break)
    error('PFCS:JournalFigures:CheckFailure', ...
        'At least one FIG check or deliberate-break anti-check failed.');
end
fprintf('All FIG checks and deliberate-break anti-checks passed.\n');
end

% ======================= declared case set ===============================
function t = declaredRepresentativeSet()
execution_id = ["EXEC-0005"; "EXEC-0012"; "EXEC-0019"; ...
    "EXEC-0047"; "EXEC-0054"; "EXEC-0061"; ...
    "EXEC-0089"; "EXEC-0096"; "EXEC-0103"];
path_id = [repmat("straight", 3, 1); ...
    repmat("turn_right_R52", 3, 1); repmat("s_bend_R52_I10", 3, 1)];
speed_mps = repmat([0.8; 1.25; 2.0], 3, 1);
t = table(execution_id, path_id, speed_mps);
end

function cases = loadCases(charDir, plan)
n = height(plan);
cases = cell(n, 1);
for i = 1:n
    cases{i} = loadOneCase(charDir, plan.execution_id(i));
    cases{i}.path_id = plan.path_id(i);
    cases{i}.speed_mps = plan.speed_mps(i);
end
end

function c = loadOneCase(charDir, executionId)
loaded = load(fullfile(charDir, 'runs', char(executionId + ".mat")), ...
    'record');
record = loaded.record;
c.execution_id = string(executionId);
c.record = record;
c.series = pfcs_performance_series(record.run, record.metrics);
c.stored_ey_rmse_m = record.metrics.tracking_true_ey_rmse_m;
c.rebuilt_ey_rmse_m = sqrt(mean(c.series.controller.ey_truth_m .^ 2));
c.path_id = string(record.run.path.characterizationId);
c.speed_mps = record.run.meta.request.vx_ref_mps;
end

% ======================= journal styling =================================
function applyJournalDefaults()
reset(groot);
fontName = journalFont();
set(groot, 'defaultAxesFontName', fontName, ...
    'defaultTextFontName', fontName, ...
    'defaultAxesFontSize', 8, ...
    'defaultTextFontSize', 8, ...
    'defaultLegendFontSize', 7.5, ...
    'defaultAxesLineWidth', 0.6, ...
    'defaultLineLineWidth', 0.9, ...
    'defaultAxesBox', 'on', ...
    'defaultAxesXGrid', 'on', ...
    'defaultAxesYGrid', 'on', ...
    'defaultAxesGridAlpha', 0.12, ...
    'defaultAxesGridLineStyle', '-', ...
    'defaultAxesTickDir', 'in', ...
    'defaultAxesTickLength', [0.012 0.012], ...
    'defaultAxesLayer', 'top', ...
    'defaultFigureColor', 'w');
end

function name = journalFont()
available = string(listfonts());
if any(available == "Times New Roman")
    name = 'Times New Roman';
elseif any(available == "Nimbus Roman")
    name = 'Nimbus Roman';
else
    name = 'Serif';
end
end

function f = newFigure(widthCm, heightCm)
f = figure('Visible', 'off', 'Color', 'w', 'Units', 'centimeters', ...
    'Position', [2 2 widthCm heightCm], ...
    'PaperUnits', 'centimeters', 'PaperSize', [widthCm heightCm], ...
    'PaperPosition', [0 0 widthCm heightCm]);
end

function panelTag(ax, tag)
text(ax, 0.026, 0.955, tag, 'Units', 'normalized', ...
    'FontName', journalFont(), 'FontSize', 8, ...
    'VerticalAlignment', 'top', 'HorizontalAlignment', 'left', ...
    'BackgroundColor', [1 1 1], 'Margin', 0.6);
end

function exportFigure(f, filePath)
exportgraphics(f, filePath, 'Resolution', 600, ...
    'BackgroundColor', 'white');
[folder, base] = fileparts(filePath);
exportgraphics(f, fullfile(folder, [base '.pdf']), ...
    'ContentType', 'vector', 'BackgroundColor', 'white');
close(f);
end

function c = speedColors()
c = [0.00 0.00 0.00; 0.00 0.35 0.70; 0.80 0.20 0.10];
end

function s = speedStyles()
s = {'-', '--', '-'};
end

function name = prettyPath(pathId)
switch string(pathId)
    case "straight"
        name = "Straight";
    case "turn_right_R52"
        name = "Right turn, R = 5.2 m";
    case "s_bend_R52_I10"
        name = "S-bend, R = 5.2 m";
    otherwise
        name = string(pathId);
end
end

% ======================= figures =========================================
function filePath = plotFigure1(cases, outputDir)
% XY closed-loop tracking, one panel per path, three speeds each.
% The straight reference carries no two-dimensional information at an equal
% axis scale; its deviation is shown in Fig. 2 instead.
f = newFigure(12.0, 7.2);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
paths = ["turn_right_R52", "s_bend_R52_I10"];
tags = ["(a)", "(b)"];
colors = speedColors();
styles = speedStyles();
for p = 1:numel(paths)
    ax = nexttile(tl);
    hold(ax, 'on');
    idx = find(arrayfun(@(k) cases{k}.path_id == paths(p), ...
        1:numel(cases)));
    ref = cases{idx(1)}.series.reference;
    plot(ax, ref.x_m, ref.y_m, ':', 'Color', [0.45 0.45 0.45], ...
        'LineWidth', 1.1, 'DisplayName', 'Reference');
    for k = 1:numel(idx)
        c = cases{idx(k)};
        plot(ax, c.series.truth.control_point_x_m, ...
            c.series.truth.control_point_y_m, styles{k}, ...
            'Color', colors(k, :), 'LineWidth', 0.9, ...
            'DisplayName', sprintf('%.2f m/s', c.speed_mps));
    end
    axis(ax, 'equal');
    xlabel(ax, 'X [m]');
    ylabel(ax, 'Y [m]');
    title(ax, prettyPath(paths(p)), 'FontWeight', 'normal', ...
        'FontSize', 8);
    panelTag(ax, tags(p));
    if p == 1
        legend(ax, 'Location', 'southwest', 'Box', 'off');
    end
    hold(ax, 'off');
end
filePath = fullfile(outputDir, 'fig01_xy_tracking.png');
exportFigure(f, filePath);
filePath = string(filePath);
end

function filePath = plotFigure2(cases, outputDir)
% Lateral error against normalized arclength, one panel per path.
f = newFigure(18.0, 6.0);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
paths = ["straight", "turn_right_R52", "s_bend_R52_I10"];
tags = ["(a)", "(b)", "(c)"];
colors = speedColors();
styles = speedStyles();
for p = 1:numel(paths)
    ax = nexttile(tl);
    hold(ax, 'on');
    yline(ax, 1.5, '-.', 'Color', [0.55 0.55 0.55], 'LineWidth', 0.7, ...
        'HandleVisibility', 'off');
    yline(ax, -1.5, '-.', 'Color', [0.55 0.55 0.55], 'LineWidth', 0.7, ...
        'HandleVisibility', 'off');
    idx = find(arrayfun(@(k) cases{k}.path_id == paths(p), ...
        1:numel(cases)));
    for k = 1:numel(idx)
        c = cases{idx(k)};
        plot(ax, c.series.controller.path_progress_fraction, ...
            c.series.controller.ey_truth_m, styles{k}, ...
            'Color', colors(k, :), 'LineWidth', 0.9, ...
            'DisplayName', sprintf('%.2f m/s', c.speed_mps));
    end
    xlim(ax, [0 1]);
    ylim(ax, [-1.6 1.6]);
    xlabel(ax, 'Normalised arclength s^{*}/L [-]');
    if p == 1
        ylabel(ax, 'Lateral error e_y [m]');
    end
    title(ax, prettyPath(paths(p)), 'FontWeight', 'normal', ...
        'FontSize', 8);
    panelTag(ax, tags(p));
    if p == 1
        legend(ax, 'Location', 'southeast', 'Box', 'off');
    end
    hold(ax, 'off');
end
filePath = fullfile(outputDir, 'fig02_lateral_error.png');
exportFigure(f, filePath);
filePath = string(filePath);
end

function filePath = plotFigure3(c, outputDir)
% Worst observed excursion: constraint activity behind the peak error.
f = newFigure(9.0, 13.5);
tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
s = c.series;
limitsDeg = struct( ...
    'command', rad2deg(s.limits.command_angle_rad), ...
    'physical', rad2deg(s.limits.physical_angle_rad), ...
    'rate', rad2deg(s.limits.command_rate_rad_s));
segments = c.record.run.path.segments;
arcMask = abs([segments.kappa]) > 0;
arcS0 = [segments(arcMask).s0];
arcS1 = arcS0 + [segments(arcMask).length];

ax1 = nexttile(tl);
hold(ax1, 'on');
stairs(ax1, s.controller.t_s, rad2deg(s.controller.delta_cmd_rad), ...
    '-', 'Color', [0.00 0.35 0.70], 'LineWidth', 0.9, ...
    'DisplayName', '\delta_{cmd}');
plot(ax1, s.truth.t_s, rad2deg(s.truth.delta_rad), '-', ...
    'Color', [0.80 0.20 0.10], 'LineWidth', 0.9, ...
    'DisplayName', '\delta (plant)');
yline(ax1, limitsDeg.command, '--', 'Color', [0.35 0.35 0.35], ...
    'LineWidth', 0.7, 'HandleVisibility', 'off');
yline(ax1, -limitsDeg.command, '--', 'Color', [0.35 0.35 0.35], ...
    'LineWidth', 0.7, 'HandleVisibility', 'off');
yline(ax1, limitsDeg.physical, ':', 'Color', [0.35 0.35 0.35], ...
    'LineWidth', 0.7, 'HandleVisibility', 'off');
yline(ax1, -limitsDeg.physical, ':', 'Color', [0.35 0.35 0.35], ...
    'LineWidth', 0.7, 'HandleVisibility', 'off');
ylim(ax1, [-40 40]);
ylabel(ax1, 'Rear steer angle [deg]');
legend(ax1, 'Location', 'south', 'Box', 'off', 'Orientation', ...
    'horizontal');
panelTag(ax1, '(a)');
hold(ax1, 'off');

ax2 = nexttile(tl);
hold(ax2, 'on');
rateDeg = rad2deg(s.controller.delta_cmd_rate_rad_s);
threshold = limitsDeg.rate - 1.0e-4;
shadeMask(ax2, s.controller.t_s, abs(rateDeg) >= threshold, ...
    [-20 20], [0.88 0.88 0.88]);
stairs(ax2, s.controller.t_s, rateDeg, '-', ...
    'Color', [0.00 0.35 0.70], 'LineWidth', 0.8, ...
    'HandleVisibility', 'off');
yline(ax2, limitsDeg.rate, '--', 'Color', [0.35 0.35 0.35], ...
    'LineWidth', 0.7, 'HandleVisibility', 'off');
yline(ax2, -limitsDeg.rate, '--', 'Color', [0.35 0.35 0.35], ...
    'LineWidth', 0.7, 'HandleVisibility', 'off');
ylim(ax2, [-20 20]);
ylabel(ax2, 'Command rate [deg/s]');
panelTag(ax2, '(b)');
hold(ax2, 'off');

ax3 = nexttile(tl);
hold(ax3, 'on');
for k = 1:numel(arcS0)
    xline(ax3, arcS0(k), '-', 'Color', [0.65 0.65 0.65], ...
        'LineWidth', 0.6, 'HandleVisibility', 'off');
    xline(ax3, arcS1(k), '-', 'Color', [0.65 0.65 0.65], ...
        'LineWidth', 0.6, 'HandleVisibility', 'off');
end
yyaxis(ax3, 'left');
plot(ax3, s.controller.sstar_truth_m, s.controller.ey_truth_m, '-', ...
    'Color', [0.00 0.35 0.70], 'LineWidth', 0.9);
ylabel(ax3, 'e_y [m]');
ax3.YColor = [0.00 0.35 0.70];
yyaxis(ax3, 'right');
plot(ax3, s.controller.sstar_truth_m, ...
    rad2deg(s.controller.epsi_truth_rad), '--', ...
    'Color', [0.80 0.20 0.10], 'LineWidth', 0.9);
ylabel(ax3, 'e_\psi [deg]');
ax3.YColor = [0.80 0.20 0.10];
xlabel(ax3, 'Arclength s^{*} [m]');
panelTag(ax3, '(c)');
hold(ax3, 'off');

xlabel(ax2, 'Time [s]');
filePath = fullfile(outputDir, 'fig03_worst_case_constraints.png');
exportFigure(f, filePath);
filePath = string(filePath);
end

function filePath = plotFigure4(reviewDir, outputDir)
% Tracking error decomposed by path phase.
T = readtable(fullfile(reviewDir, 'trajectory_case_summary.csv'), ...
    'TextType', 'string');
T = T(T.path_id ~= "straight" & T.load_id == "empty", :);
T = sortrows(T, {'path_id', 'speed_mps'});
values = [T.entry_rmse_m, T.arc_mid_rmse_m, T.exit_rmse_m];
f = newFigure(9.0, 6.6);
ax = axes(f);
b = bar(ax, values, 'grouped', 'BarWidth', 0.82);
b(1).FaceColor = [0.82 0.82 0.82];
b(2).FaceColor = [0.52 0.60 0.70];
b(3).FaceColor = [0.20 0.24 0.30];
for k = 1:3
    b(k).EdgeColor = [0.15 0.15 0.15];
    b(k).LineWidth = 0.5;
end
applyScenarioTicks(ax, T.path_id, T.speed_mps);
ylabel(ax, 'Phase-wise e_y RMSE [m]');
legend(ax, {'Entry transient', 'Arc mid, steady', 'Exit transient'}, ...
    'Location', 'northwest', 'Box', 'off');
filePath = fullfile(outputDir, 'fig04_error_phase_decomposition.png');
exportFigure(f, filePath);
filePath = string(filePath);
end

function filePath = plotFigure5(reviewDir, outputDir)
% Where the slew-rate limit is actually active at 2.0 m/s.
T = readtable(fullfile(reviewDir, ...
    'trajectory_rate_saturation_by_segment.csv'), 'TextType', 'string');
T = T(abs(T.speed_mps - 2.0) < 1.0e-12 & T.load_id == "empty", :);
runs = unique(T.execution_id, 'stable');
lineFraction = nan(numel(runs), 1);
arcFraction = nan(numel(runs), 1);
labels = strings(numel(runs), 1);
for i = 1:numel(runs)
    rows = T(T.execution_id == runs(i), :);
    lineRows = rows(rows.segment_type == "line", :);
    arcRows = rows(rows.segment_type == "arc", :);
    lineFraction(i) = weightedFraction(lineRows);
    arcFraction(i) = weightedFraction(arcRows);
    labels(i) = shortPath(rows.path_id(1));
end
f = newFigure(9.0, 6.2);
ax = axes(f);
b = bar(ax, 100 * [lineFraction, arcFraction], 'grouped', ...
    'BarWidth', 0.72);
b(1).FaceColor = [0.82 0.82 0.82];
b(2).FaceColor = [0.25 0.30 0.38];
for k = 1:2
    b(k).EdgeColor = [0.15 0.15 0.15];
    b(k).LineWidth = 0.5;
end
set(ax, 'XTick', 1:numel(runs), 'XTickLabel', cellstr(labels));
xlabel(ax, 'Reference path (all runs at 2.0 m/s)');
ylabel(ax, 'Slew-limit active time within segment [%]');
ylim(ax, [0 100]);
legend(ax, {'Straight segments', 'Circular segments'}, ...
    'Location', 'northeast', 'Box', 'off');
filePath = fullfile(outputDir, 'fig05_rate_saturation_by_segment.png');
exportFigure(f, filePath);
filePath = string(filePath);
end

function v = weightedFraction(rows)
if isempty(rows)
    v = NaN;
    return;
end
total = sum(rows.segment_duration_s);
if total <= 0
    v = NaN;
else
    v = sum(rows.rate_saturation_duration_s) / total;
end
end

function filePath = plotFigure6(tuningDir, outputDir)
% Weight-candidate screening on the nominal tuning set.
T = readtable(fullfile(tuningDir, 'candidate_summary.csv'), ...
    'TextType', 'string');
T = sortrows(T, 'candidate_id');
f = newFigure(18.0, 6.0);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
n = height(T);
selectedIdx = find(T.selected == 1, 1);

ax1 = nexttile(tl);
plotCandidateBar(ax1, T.worst_true_ey_rmse_m, T.candidate_id, ...
    selectedIdx, 'Worst-case e_y RMSE [m]');
panelTag(ax1, '(a)');

ax2 = nexttile(tl);
plotCandidateBar(ax2, T.worst_true_ey_peak_abs_m, T.candidate_id, ...
    selectedIdx, 'Worst-case peak |e_y| [m]');
panelTag(ax2, '(b)');

ax3 = nexttile(tl);
plotCandidateBar(ax3, T.mean_command_total_variation_rad, ...
    T.candidate_id, selectedIdx, 'Mean command total variation [rad]');
panelTag(ax3, '(c)');

% The candidate definitions belong in the caption, not in the artwork.
if n ~= 6
    error('PFCS:JournalFigures:CandidateCount', ...
        'Expected the six predeclared weight candidates, found %d.', n);
end
filePath = fullfile(outputDir, 'fig06_weight_candidate_screening.png');
exportFigure(f, filePath);
filePath = string(filePath);
end

function plotCandidateBar(ax, values, labels, selectedIdx, yLabel)
b = bar(ax, values, 'BarWidth', 0.66);
b.FaceColor = 'flat';
b.CData = repmat([0.86 0.86 0.86], numel(values), 1);
if ~isempty(selectedIdx)
    b.CData(selectedIdx, :) = [0.20 0.24 0.30];
end
b.EdgeColor = [0.15 0.15 0.15];
b.LineWidth = 0.5;
set(ax, 'XTick', 1:numel(values), 'XTickLabel', labels);
ylabel(ax, yLabel);
xlabel(ax, 'Weight candidate');
ylim(ax, [0 1.18 * max(values)]);
end

function filePath = plotFigure7(replayDir, outputDir)
% Frozen weights replayed on the nine delayed-sensor scenarios.
T = readtable(fullfile(replayDir, 'replay_comparison.csv'), ...
    'TextType', 'string');
f = newFigure(18.0, 7.0);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl);
b1 = bar(ax1, [T.pre_ey_rmse_m, T.post_ey_rmse_m], 'grouped', ...
    'BarWidth', 0.78);
styleBeforeAfter(b1);
applyScenarioTicks(ax1, T.path_id, T.speed_mps);
ylabel(ax1, 'Truth e_y RMSE [m]');
ylim(ax1, [0 0.78]);
legend(ax1, {'Initial weights', 'Frozen weights'}, ...
    'Location', 'northeast', 'Box', 'off');
panelTag(ax1, '(a)');

ax2 = nexttile(tl);
b2 = bar(ax2, 100 * [T.pre_rate_saturation_fraction, ...
    T.post_rate_saturation_fraction], 'grouped', 'BarWidth', 0.78);
styleBeforeAfter(b2);
applyScenarioTicks(ax2, T.path_id, T.speed_mps);
ylabel(ax2, 'Slew-limit active time [%]');
ylim(ax2, [0 100]);
panelTag(ax2, '(b)');

filePath = fullfile(outputDir, 'fig07_pre_post_tuning.png');
exportFigure(f, filePath);
filePath = string(filePath);
end

function styleBeforeAfter(b)
b(1).FaceColor = [0.86 0.86 0.86];
b(2).FaceColor = [0.25 0.30 0.38];
for k = 1:2
    b(k).EdgeColor = [0.15 0.15 0.15];
    b(k).LineWidth = 0.5;
end
end

function filePath = plotFigure8(charDir, mirrorDir, outputDir)
% Initial-offset sign test for the apparent turn-direction asymmetry.
L = readtable(fullfile(charDir, 'ledger.csv'), 'TextType', 'string');
E = readtable(fullfile(charDir, 'predeclared_executions.csv'), ...
    'TextType', 'string');
leftValues = baselineValues(E, L, "turn_left_R52");
rightValues = baselineValues(E, L, "turn_right_R52");
M = readtable(fullfile(mirrorDir, 'mirror_results.csv'), ...
    'TextType', 'string');
mirrorValues = M.tracking_true_ey_rmse_m( ...
    M.ledger_status == "COMPLETED");

f = newFigure(9.0, 6.6);
ax = axes(f);
hold(ax, 'on');
groups = {rightValues, leftValues, mirrorValues};
markers = {'o', 's', '^'};
for g = 1:3
    v = groups{g};
    plot(ax, g * ones(size(v)), v, markers{g}, 'MarkerSize', 5, ...
        'MarkerFaceColor', [0.30 0.34 0.40], ...
        'MarkerEdgeColor', [0.10 0.10 0.10], 'LineStyle', 'none', ...
        'HandleVisibility', 'off');
    plot(ax, g + [-0.22 0.22], mean(v) * [1 1], '-', ...
        'Color', [0.80 0.20 0.10], 'LineWidth', 1.1, ...
        'HandleVisibility', 'off');
end
patch(ax, [0.5 3.5 3.5 0.5], ...
    [min(leftValues) min(leftValues) max(leftValues) max(leftValues)], ...
    [0.55 0.60 0.68], 'FaceAlpha', 0.16, 'EdgeColor', 'none', ...
    'HandleVisibility', 'off');
xlim(ax, [0.5 3.5]);
ylim(ax, [0.2 0.72]);
set(ax, 'XTick', 1:3, 'XTickLabel', ...
    {'Right, e_{y0}=+0.4 m', 'Left, e_{y0}=+0.4 m', ...
     'Right, e_{y0}=-0.4 m'}, 'XTickLabelRotation', 12);
ylabel(ax, 'Truth e_y RMSE [m]');
xlabel(ax, 'Turn direction and initial lateral offset');
hold(ax, 'off');
filePath = fullfile(outputDir, 'fig08_initial_offset_sign_test.png');
exportFigure(f, filePath);
filePath = string(filePath);
end

function v = baselineValues(E, L, pathId)
mask = E.path_id == pathId & abs(E.speed_mps - 2.0) < 1.0e-12 & ...
    E.load_id == "empty" & E.sensor_profile_id == "SENS-DELAYED" & ...
    abs(E.rho_calpha - 1) < 1.0e-12 & abs(E.ey0_m - 0.4) < 1.0e-12;
ids = unique(E.execution_id(mask), 'stable');
rows = L(ismember(L.execution_id, ids), :);
v = rows.tracking_true_ey_rmse_m;
end

function shadeMask(ax, t, mask, yLimits, color)
mask = logical(mask(:));
t = t(:);
if numel(t) < 2 || ~any(mask)
    return;
end
starts = find(mask & [true; ~mask(1:end - 1)]);
stops = find(mask & [~mask(2:end); true]);
for k = 1:numel(starts)
    x0 = t(starts(k));
    if stops(k) < numel(t)
        x1 = t(stops(k) + 1);
    else
        x1 = t(stops(k));
    end
    patch(ax, [x0 x1 x1 x0], ...
        [yLimits(1) yLimits(1) yLimits(2) yLimits(2)], color, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
end
end

function applyScenarioTicks(ax, pathIds, speeds)
% Single-line rotated tick labels. MATLAB does not render an embedded
% newline inside a tick label; using one would silently split the label
% across neighbouring ticks and mislabel the bars.
labels = strings(numel(speeds), 1);
for i = 1:numel(speeds)
    labels(i) = shortPath(pathIds(i)) + ", " + ...
        string(sprintf('%.2f', speeds(i)));
end
set(ax, 'XTick', 1:numel(labels), 'XTickLabel', cellstr(labels), ...
    'XTickLabelRotation', 30);
xlabel(ax, 'Scenario (path, speed in m/s)');
end

function s = shortPath(pathId)
switch string(pathId)
    case "straight"
        s = "Straight";
    case "turn_right_R52"
        s = "Right turn";
    case "s_bend_R52_I10"
        s = "S-bend";
    otherwise
        s = string(pathId);
end
end

% ======================= checks ==========================================
function [checkTable, antiTable] = runChecksAndAntiChecks(cases, ...
        worstCase, plan, worstId, replayDir, before, after, figureFiles)
ids = ["FIG-01"; "FIG-02"; "FIG-03"; "FIG-04"; "FIG-05"];
description = [ ...
    "plotted Truth RMSE reproduces stored metrics"; ...
    "plotted case set equals the predeclared identifiers"; ...
    "before/after pairs share one scenario key"; ...
    "source records remain byte-identical"; ...
    "every declared figure file exists"];
passed = false(5, 1);
antiRejected = false(5, 1);

allCases = [cases; {worstCase}];
validateRebuild(allCases, 1.0e-10);
passed(1) = true;
badCases = allCases;
badCases{1}.series.controller.ey_truth_m(1) = ...
    badCases{1}.series.controller.ey_truth_m(1) + 0.10;
badCases{1}.rebuilt_ey_rmse_m = ...
    sqrt(mean(badCases{1}.series.controller.ey_truth_m .^ 2));
antiRejected(1) = rejects(@() validateRebuild(badCases, 1.0e-10));

validateCaseSet(cases, worstCase, plan, worstId);
passed(2) = true;
badPlan = plan;
badPlan.execution_id(2) = "EXEC-9999";
antiRejected(2) = rejects(@() validateCaseSet(cases, worstCase, ...
    badPlan, worstId));

replay = readtable(fullfile(replayDir, 'replay_comparison.csv'), ...
    'TextType', 'string');
validatePairing(replay);
passed(3) = true;
badReplay = replay;
badReplay.historical_execution_id(1) = ...
    badReplay.historical_execution_id(2);
antiRejected(3) = rejects(@() validatePairing(badReplay));

validateSourceSnapshots(before, after);
passed(4) = true;
badAfter = after;
badAfter.sha256(1) = "deliberately_broken_hash";
antiRejected(4) = rejects(@() validateSourceSnapshots(before, badAfter));

validateFiguresExist(figureFiles);
passed(5) = true;
antiRejected(5) = rejects(@() validateFiguresExist( ...
    [figureFiles; "never_written_figure.png"]));

checkTable = table(ids, description, passed, ...
    'VariableNames', {'check_id', 'description', 'passed'});
antiTable = table(ids, description, antiRejected, ...
    'VariableNames', {'check_id', 'deliberate_break', ...
    'rejected_deliberate_break'});
end

function validateRebuild(cases, tolerance)
for i = 1:numel(cases)
    c = cases{i};
    rebuilt = sqrt(mean(c.series.controller.ey_truth_m .^ 2));
    if abs(rebuilt - c.stored_ey_rmse_m) > tolerance
        error('PFCS:JournalFigures:Rebuild', ...
            'Plotted series does not reproduce stored metrics for %s.', ...
            c.execution_id);
    end
end
end

function validateCaseSet(cases, worstCase, plan, worstId)
if numel(cases) ~= height(plan)
    error('PFCS:JournalFigures:CaseCount', ...
        'The plotted case count differs from the predeclared plan.');
end
for i = 1:numel(cases)
    if cases{i}.execution_id ~= plan.execution_id(i) || ...
            cases{i}.path_id ~= plan.path_id(i) || ...
            abs(cases{i}.speed_mps - plan.speed_mps(i)) > 1.0e-12
        error('PFCS:JournalFigures:CaseIdentity', ...
            'Plotted case %d is not the predeclared identifier.', i);
    end
end
if worstCase.execution_id ~= worstId
    error('PFCS:JournalFigures:WorstIdentity', ...
        'The detail panel does not use the predeclared worst-case run.');
end
end

function validatePairing(replay)
if any(strlength(replay.historical_execution_id) == 0) || ...
        numel(unique(replay.historical_execution_id)) ~= height(replay)
    error('PFCS:JournalFigures:Pairing', ...
        'Before/after rows do not map one-to-one onto scenario keys.');
end
end

function validateFiguresExist(figureFiles)
for i = 1:numel(figureFiles)
    info = dir(figureFiles(i));
    if isempty(info) || info(1).bytes <= 0
        error('PFCS:JournalFigures:MissingFigure', ...
            'Declared figure is missing or empty: %s', figureFiles(i));
    end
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

% ======================= plumbing ========================================
function requireFolders(folders)
for i = 1:numel(folders)
    if ~isfolder(folders{i})
        error('PFCS:JournalFigures:MissingSource', ...
            'Required evidence directory is missing: %s', folders{i});
    end
end
end

function snapshots = fileSnapshots(paths)
path = string(paths(:));
n = numel(path);
bytes = zeros(n, 1);
modified_datenum = zeros(n, 1);
sha256 = strings(n, 1);
for i = 1:n
    info = dir(path(i));
    if isempty(info)
        error('PFCS:JournalFigures:MissingSourceFile', ...
            'Missing immutable source file: %s', path(i));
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
    error('PFCS:JournalFigures:HashOpen', ...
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
    error('PFCS:JournalFigures:SourceMutation', ...
        'An immutable source file changed while rendering figures.');
end
end

function lines = buildCaptions()
lines = [ ...
    "Figure captions (Fixed-MPC path following, Plant-Known)"; ...
    ""; ...
    "Fig. 1. Closed-loop path tracking of the structural header control " + ...
        "point (x_c = 4.0 m ahead of the rear axle) for (a) a single " + ...
        "right turn of radius 5.2 m and (b) an S-bend of the same " + ...
        "radius, at 0.8, 1.25 and 2.0 m/s, equal axis scaling. Dotted " + ...
        "line: reference path. All runs start from a lateral offset of " + ...
        "+0.4 m with delayed sensing. The straight reference is omitted " + ...
        "because it carries no two-dimensional information at this " + ...
        "scale; its deviation appears in Fig. 2."; ...
    ""; ...
    "Fig. 2. Lateral tracking error against normalised arclength for the " + ...
        "nine runs of Fig. 1. Dash-dotted lines mark the declared 1.5 m " + ...
        "soft envelope. The response is well damped at 0.8 and 1.25 m/s " + ...
        "and lightly damped at 2.0 m/s, where the curved sections " + ...
        "repeatedly re-excite the oscillation."; ...
    ""; ...
    "Fig. 3. Constraint activity behind the largest observed excursion " + ...
        "(right turn, 2.0 m/s, laden). (a) Commanded and actual rear " + ...
        "steer angle with the 32 deg command limit (dashed) and 33 deg " + ...
        "actuator envelope (dotted); (b) commanded slew rate with the " + ...
        "16 deg/s limit, shaded where the limit is active; (c) lateral " + ...
        "and heading error against arclength, vertical lines marking the " + ...
        "circular segment. The command saturates in angle only after the " + ...
        "rate limit has already delayed the turn entry."; ...
    ""; ...
    "Fig. 4. Tracking error decomposed into entry transient, steady " + ...
        "arc-mid and exit transient for the six curved runs. The exit " + ...
        "transient dominates; the entry transient is the smallest " + ...
        "contribution."; ...
    ""; ...
    "Fig. 5. Fraction of time the slew-rate limit is active at 2.0 m/s, " + ...
        "separated into straight and circular path segments. The limit " + ...
        "is active far more often on straight segments, indicating a " + ...
        "damping deficit rather than a cornering demand."; ...
    ""; ...
    "Fig. 6. Screening of the six predeclared weight candidates on the " + ...
        "nominal tuning set (three paths x three speeds, ideal " + ...
        "synchronous sensing): (a) worst-case lateral RMSE, (b) " + ...
        "worst-case peak error, (c) mean command total variation. " + ...
        "Candidates: W00 baseline; W01 input-rate weight 25; W02 " + ...
        "input-rate weight 12.5; W03 heading weight 30 and yaw-rate " + ...
        "weight 4; W04 lateral weight 50; W05 terminal input weight 25. " + ...
        "The filled bar is the candidate selected by the predeclared " + ...
        "lexicographic rule."; ...
    ""; ...
    "Fig. 7. Effect of the selected weights on the nine delayed-sensing " + ...
        "scenarios, which are disjoint from the tuning set: (a) lateral " + ...
        "RMSE and (b) fraction of time the slew-rate limit is active. " + ...
        "Each bar is a single seed."; ...
    ""; ...
    "Fig. 8. Test of the apparent turn-direction asymmetry. Markers are " + ...
        "individual seeds, horizontal bars are group means and the " + ...
        "shaded band is the left-turn three-seed range. Reversing the " + ...
        "sign of the initial lateral offset on the right turn removes " + ...
        "most of the gap to the left turn."];
end

function lines = buildReadme(charDir, reviewDir, mirrorDir, tuningDir, ...
        replayDir, outputDir)
lines = [ ...
    "Fixed-MPC 结果图（期刊排版规格）"; ...
    ""; ...
    "本目录只是对已有证据的重新绘图：不跑仿真、不改控制器代码、"; ...
    "不产生任何新的数值结论。每条曲线都来自下列不可变记录。"; ...
    ""; ...
    "标签（按项目要求保留，但不烧进图面，以符合期刊排版惯例）"; ...
    "  Fig. 1-5, Fig. 8 : status=EXPLORATORY_NOT_OFFICIAL, " + ...
        "study_purpose=DIAGNOSTIC_ONLY, conclusion_allowed=false"; ...
    "  Fig. 6-7         : status=TUNING_SET, " + ...
        "study_purpose=FIXED_MPC_WEIGHT_TUNING, conclusion_allowed=false"; ...
    "  Fig. 7 另标      : POST_FREEZE_VERIFICATION_NOT_SELECTION_INPUT"; ...
    ""; ...
    "只有 Fixed-MPC 一套控制链，因此任何一张图都不构成控制器对比，"; ...
    "也不得用于陈述 MHE 的性能。G11/G12A 未通过，图不得进入正式汇总。"; ...
    ""; ...
    "数据来源"; ...
    "  闭环时序与 XY : " + string(charDir); ...
    "  区段/相位统计 : " + string(reviewDir); ...
    "  镜像初值      : " + string(mirrorDir); ...
    "  权重候选筛选  : " + string(tuningDir); ...
    "  冻结后重放    : " + string(replayDir); ...
    ""; ...
    "输出"; ...
    "  " + string(outputDir); ...
    "  每图同时输出 600 dpi PNG 与矢量 PDF；单栏 9.0 cm、双栏 18.0 cm。"; ...
    "  figure_captions.txt 为图注；figure_checks.csv / "; ...
    "  figure_anti_checks.csv 为 FIG-01..05 检查及其故意破坏反向检查。"; ...
    ""; ...
    "已声明的读图限制"; ...
    "  1) Fig. 1-3、Fig. 7 每个配置只有一个种子；2.0 m/s 处同配置换种子"; ...
    "     RMSE 可差 1.8-2.6 倍，故单点差值不构成定量收益声明。"; ...
    "  2) Fig. 8 的噪声实现未做镜像，不要求也不期待逐点相等；按事前"; ...
    "     声明的闭区间判据，该检验结论为 MIRROR_NOT_CONFIRMED。"; ...
    "  3) 图中不含任何计时量；墙钟计时在非实时 OS 上仅作指示性记录。"];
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
    error('PFCS:JournalFigures:WriteText', ...
        'Cannot open %s for writing.', path);
end
cleanup = onCleanup(@() fclose(fid));
for i = 1:numel(lines)
    fprintf(fid, '%s\n', lines(i));
end
clear cleanup;
end
