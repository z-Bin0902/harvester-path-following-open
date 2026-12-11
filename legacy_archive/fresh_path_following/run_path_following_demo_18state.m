function metrics = run_path_following_demo_18state()
%RUN_PATH_FOLLOWING_DEMO_18STATE Exercise and diagnose the upgraded Plant.
%
% The controller in this integration run is only a smoke-test fixture. The
% generated metrics and figures validate Plant execution and interfaces;
% they are not Fixed-MPC versus MHE-ANMPC research conclusions.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
resultDir = fullfile(rootDir, 'results');
addpath(rootDir, srcDir);
if ~exist(resultDir, 'dir')
    mkdir(resultDir);
end

PFCS = init_pfcs18_params();
assignin('base', 'PFCS', PFCS);
modelPath = build_path_following_model_18state();
[~, model] = fileparts(modelPath);
load_system(modelPath);
modelCleanup = onCleanup(@() closeLoadedModel(model));

simIn = Simulink.SimulationInput(model);
simIn = simIn.setVariable('PFCS', PFCS);
simIn = simIn.setModelParameter( ...
    'StopTime', num2str(PFCS.sim.stop_time, '%.15g'));
simOut = sim(simIn);

truth = simOut.get('truth18_log');
measurement = simOut.get('measurement18_log');
pathData = simOut.get('path18_log');
mpcData = simOut.get('mpc18_log');
speedData = simOut.get('speed18_log');

[t, truthValues] = unpackStructureWithTime(truth);
[tMeasurement, measurementValues] = ...
    unpackStructureWithTime(measurement);
[tPath, pathValues] = unpackStructureWithTime(pathData);
[tMpc, mpcValues] = unpackStructureWithTime(mpcData);
if size(truthValues, 2) ~= 43
    error('PFCS:run18:UnexpectedTruthWidth', ...
        'Expected 43 Plant outputs, received %d.', ...
        size(truthValues, 2));
end

ey = pathValues(:, 1);
epsi = pathValues(:, 2);
deltaCommand = mpcValues(:, 1);
mpcOk = mpcValues(:, 2) > 0.5;
valid = truthValues(:, 31) > 0.5;
residual = truthValues(:, 32);
vx = measurementValues(:, 4);

delta = truthValues(:, 7);
zh = truthValues(:, 34);
xiV = truthValues(:, 35);
driveTorque = truthValues(:, 36);
rawTorque = truthValues(:, 37);
mass = truthValues(:, 38);
lf = truthValues(:, 39);
lr = truthValues(:, 40);
hG = truthValues(:, 41);
Iz = truthValues(:, 42);
loadMass = truthValues(:, 43);
wheelLoad = truthValues(:, 17:20);

deltaCommandOnTruth = interp1(tMpc, deltaCommand, t, ...
    'previous', 'extrap');
verticalBalance = sum(wheelLoad, 2) - mass .* PFCS.plant.g;
torqueDifference = rawTorque - driveTorque;

metrics.status = PFCS.meta.status;
metrics.controller_status = PFCS.meta.controller_status;
metrics.conclusion_allowed = PFCS.meta.conclusion_allowed;
metrics.rmse_ey_m = sqrt(mean(ey.^2));
metrics.peak_abs_ey_m = max(abs(ey));
metrics.final_abs_ey_m = abs(ey(end));
metrics.rmse_epsi_deg = rad2deg(sqrt(mean(epsi.^2)));
metrics.peak_abs_delta_command_deg = ...
    rad2deg(max(abs(deltaCommand)));
metrics.rmse_speed_mps = ...
    sqrt(mean((vx - PFCS.mission.vx_ref).^2));
metrics.plant_valid_fraction = mean(valid);
metrics.mpc_success_fraction = mean(mpcOk);
metrics.max_implicit_residual = max(residual);
metrics.max_vertical_balance_error_N = max(abs(verticalBalance));
metrics.minimum_wheel_load_N = min(wheelLoad, [], 'all');
metrics.mass_gain_kg = mass(end) - mass(1);
metrics.load_mass_gain_kg = loadMass(end) - loadMass(1);
metrics.cg_forward_shift_m = lr(end) - lr(1);
metrics.cg_height_shift_m = hG(end) - hG(1);
metrics.yaw_inertia_gain_kgm2 = Iz(end) - Iz(1);
metrics.max_command_memory_gap_deg = ...
    rad2deg(max(abs(deltaCommandOnTruth - zh)));
metrics.max_memory_actuator_gap_deg = ...
    rad2deg(max(abs(zh - delta)));
metrics.speed_integrator_peak_abs = max(abs(xiV));
metrics.torque_saturation_fraction = ...
    mean(abs(torqueDifference) > 1.0e-8);
metrics.pass = ...
    metrics.rmse_ey_m <= PFCS.acceptance.smoke_rmse_ey_max && ...
    metrics.peak_abs_ey_m <= PFCS.acceptance.smoke_peak_ey_max && ...
    metrics.plant_valid_fraction >= ...
        PFCS.acceptance.min_valid_fraction && ...
    metrics.mpc_success_fraction >= ...
        PFCS.acceptance.min_mpc_success_fraction && ...
    metrics.max_implicit_residual <= ...
        PFCS.acceptance.max_implicit_residual && ...
    metrics.mass_gain_kg >= PFCS.acceptance.min_mass_gain && ...
    metrics.minimum_wheel_load_N > PFCS.plant.FzMin;

xPlot = measurementValues(:, 1) + ...
    PFCS.path.control_point_offset .* cos(measurementValues(:, 3));
yPlot = measurementValues(:, 2) + ...
    PFCS.path.control_point_offset .* sin(measurementValues(:, 3));
yReferencePlot = PFCS.path.amplitude .* ...
    sin(PFCS.path.wave_number .* xPlot);

resultFigure = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [100 100 1500 900]);
tiledlayout(resultFigure, 2, 2, ...
    'Padding', 'compact', 'TileSpacing', 'compact');

nexttile;
plot(xPlot, yReferencePlot, 'k--', 'LineWidth', 1.8);
hold on;
plot(xPlot, yPlot, 'b-', 'LineWidth', 1.8);
axis equal;
grid on;
xlabel('X [m]');
ylabel('Y [m]');
title('Plant integration path following');
legend('Reference', 'Current smoke control point', ...
    'Location', 'best');

nexttile;
plot(tPath, ey, 'b-', 'LineWidth', 1.5);
hold on;
yline(0, 'k:');
grid on;
xlabel('Time [s]');
ylabel('e_y [m]');
title(sprintf('Smoke tracking: RMSE %.3f m', metrics.rmse_ey_m));

nexttile;
plot(tMpc, rad2deg(deltaCommand), 'r-', 'LineWidth', 1.5);
hold on;
plot(t, rad2deg(delta), 'Color', [0.2 0.2 0.7], ...
    'LineWidth', 1.2);
grid on;
xlabel('Time [s]');
ylabel('Rear steer [deg]');
title('Smoke command and physical actuator');
legend('Command', 'Actuator', 'Location', 'best');

nexttile;
plot(tMeasurement, vx, 'Color', [0.05 0.55 0.25], ...
    'LineWidth', 1.5);
hold on;
yline(PFCS.mission.vx_ref, 'k--');
grid on;
xlabel('Time [s]');
ylabel('v_x [m/s]');
title(sprintf('Internal speed loop: RMSE %.3f m/s', ...
    metrics.rmse_speed_mps));

sgtitle(sprintf( ...
    '18-State Plant-Known — %s — integration pass=%d', ...
    PFCS.meta.status, metrics.pass), 'Interpreter', 'none');
exportgraphics(resultFigure, ...
    fullfile(resultDir, 'path_following_18state_result.png'), ...
    'Resolution', 180);
close(resultFigure);

diagnosticFigure = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [80 80 1650 980]);
tiledlayout(diagnosticFigure, 2, 3, ...
    'Padding', 'compact', 'TileSpacing', 'compact');

nexttile;
plot(t, mass, 'b-', 'LineWidth', 1.5);
hold on;
plot(t, loadMass, 'Color', [0.85 0.35 0.05], ...
    'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Mass [kg]');
title(sprintf('Mass schedule: total gain %.0f kg', ...
    metrics.mass_gain_kg));
legend('Total mass m', 'Carried load m_g', 'Location', 'best');

nexttile;
plot(t, lf, 'Color', [0.1 0.45 0.75], 'LineWidth', 1.5);
hold on;
plot(t, lr, 'Color', [0.75 0.3 0.15], 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('CG-to-axle distance [m]');
title(sprintf('CG forward shift %.3f m', ...
    metrics.cg_forward_shift_m));
legend('l_f', 'l_r', 'Location', 'best');

nexttile;
yyaxis left;
plot(t, Iz, 'Color', [0.45 0.15 0.65], 'LineWidth', 1.5);
ylabel('I_z [kg m^2]');
yyaxis right;
plot(t, hG, 'Color', [0.1 0.6 0.45], 'LineWidth', 1.5);
ylabel('h_G [m]');
grid on;
xlabel('Time [s]');
title('Scheduled yaw inertia and CG height');

nexttile;
plot(t, rad2deg(deltaCommandOnTruth), 'k--', 'LineWidth', 1.3);
hold on;
plot(t, rad2deg(zh), 'Color', [0.9 0.45 0.05], ...
    'LineWidth', 1.5);
plot(t, rad2deg(delta), 'Color', [0.1 0.35 0.75], ...
    'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Rear steer [deg]');
title('Play memory and steering actuator');
legend('\delta_{cmd}', 'z_h', '\delta', 'Location', 'best');

nexttile;
plot(t, wheelLoad, 'LineWidth', 1.2);
hold on;
yline(PFCS.plant.FzMin, 'k--');
grid on;
xlabel('Time [s]');
ylabel('Raw F_z [N]');
title(sprintf('Four raw wheel loads: minimum %.0f N', ...
    metrics.minimum_wheel_load_N));
legend('FL', 'FR', 'RL', 'RR', 'Validity floor', ...
    'Location', 'best');

nexttile;
semilogy(t, max(residual, realmin), ...
    'Color', [0.65 0.1 0.15], 'LineWidth', 1.3);
hold on;
yline(PFCS.acceptance.max_implicit_residual, 'k--');
grid on;
xlabel('Time [s]');
ylabel('Implicit residual');
title(sprintf('Closure residual: max %.2e, valid %.4f', ...
    metrics.max_implicit_residual, metrics.plant_valid_fraction));
legend('Residual', 'Acceptance ceiling', 'Location', 'best');

sgtitle( ...
    '18-State Plant diagnostics — values are UNVALIDATED', ...
    'Interpreter', 'none');
exportgraphics(diagnosticFigure, ...
    fullfile(resultDir, 'plant18_diagnostics.png'), ...
    'Resolution', 180);
close(diagnosticFigure);

save(fullfile(resultDir, 'path_following_18state_results.mat'), ...
    'PFCS', 'metrics', 'truth', 'measurement', 'pathData', ...
    'mpcData', 'speedData');

summaryFile = fullfile(resultDir, 'metrics_18state.txt');
writeMetrics(summaryFile, PFCS, metrics);

try
    open_system(model);
    set_param(model, 'ZoomFactor', 'FitSystem');
    print(['-s' model], '-dpng', '-r150', ...
        fullfile(resultDir, 'simulink_model_18state.png'));
catch diagramError
    warning('PFCS:DiagramExport18', ...
        'Model ran, but diagram export failed: %s', ...
        diagramError.message);
end

disp(metrics);
clear modelCleanup;
closeLoadedModel(model);
end

function [time, values] = unpackStructureWithTime(signal)
time = signal.time;
values = squeeze(signal.signals.values);
if size(values, 1) ~= numel(time)
    values = values.';
end
end

function writeMetrics(filename, PFCS, metrics)
fid = fopen(filename, 'w');
if fid < 0
    error('PFCS:run18:MetricsFile', ...
        'Could not open metrics file: %s', filename);
end
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, 'Plant status: %s\n', PFCS.meta.status);
fprintf(fid, 'Controller status: %s\n', ...
    PFCS.meta.controller_status);
fprintf(fid, 'Scientific conclusion allowed: %d\n', ...
    PFCS.meta.conclusion_allowed);
fprintf(fid, 'Pass integration thresholds: %d\n', metrics.pass);
fprintf(fid, 'Cross-track RMSE [m]: %.9f\n', metrics.rmse_ey_m);
fprintf(fid, 'Cross-track peak abs [m]: %.9f\n', ...
    metrics.peak_abs_ey_m);
fprintf(fid, 'Cross-track final abs [m]: %.9f\n', ...
    metrics.final_abs_ey_m);
fprintf(fid, 'Heading-error RMSE [deg]: %.9f\n', ...
    metrics.rmse_epsi_deg);
fprintf(fid, 'Steering-command peak abs [deg]: %.9f\n', ...
    metrics.peak_abs_delta_command_deg);
fprintf(fid, 'Speed RMSE [m/s]: %.9f\n', ...
    metrics.rmse_speed_mps);
fprintf(fid, 'Plant valid fraction: %.9f\n', ...
    metrics.plant_valid_fraction);
fprintf(fid, 'MPC smoke solve success fraction: %.9f\n', ...
    metrics.mpc_success_fraction);
fprintf(fid, 'Maximum implicit residual: %.9e\n', ...
    metrics.max_implicit_residual);
fprintf(fid, 'Maximum vertical balance error [N]: %.9e\n', ...
    metrics.max_vertical_balance_error_N);
fprintf(fid, 'Minimum raw wheel load [N]: %.9f\n', ...
    metrics.minimum_wheel_load_N);
fprintf(fid, 'Total mass gain [kg]: %.9f\n', ...
    metrics.mass_gain_kg);
fprintf(fid, 'Carried-load mass gain [kg]: %.9f\n', ...
    metrics.load_mass_gain_kg);
fprintf(fid, 'CG forward shift [m]: %.9f\n', ...
    metrics.cg_forward_shift_m);
fprintf(fid, 'CG height shift [m]: %.9f\n', ...
    metrics.cg_height_shift_m);
fprintf(fid, 'Yaw-inertia gain [kg m^2]: %.9f\n', ...
    metrics.yaw_inertia_gain_kgm2);
fprintf(fid, 'Command-memory maximum gap [deg]: %.9f\n', ...
    metrics.max_command_memory_gap_deg);
fprintf(fid, 'Memory-actuator maximum gap [deg]: %.9f\n', ...
    metrics.max_memory_actuator_gap_deg);
fprintf(fid, 'Speed-integrator peak abs: %.9f\n', ...
    metrics.speed_integrator_peak_abs);
fprintf(fid, 'Torque saturation fraction: %.9f\n', ...
    metrics.torque_saturation_fraction);
clear cleanup;
end

function closeLoadedModel(model)
if bdIsLoaded(model)
    close_system(model, 0);
end
end
