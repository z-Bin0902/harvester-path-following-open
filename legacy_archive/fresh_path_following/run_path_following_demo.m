function metrics = run_path_following_demo()
%RUN_PATH_FOLLOWING_DEMO Build, simulate, analyze, and save smoke-test output.

root_dir = fileparts(mfilename('fullpath'));
src_dir = fullfile(root_dir, 'src');
result_dir = fullfile(root_dir, 'results');
addpath(root_dir, src_dir);
if ~exist(result_dir, 'dir')
    mkdir(result_dir);
end

PFCS = init_pfcs_params();
assignin('base', 'PFCS', PFCS);
model_path = build_path_following_model();
[~, model] = fileparts(model_path);
load_system(model_path);

sim_in = Simulink.SimulationInput(model);
sim_in = sim_in.setVariable('PFCS', PFCS);
sim_in = sim_in.setModelParameter( ...
    'StopTime', num2str(PFCS.sim.stop_time, '%.15g'));
sim_out = sim(sim_in);

truth = sim_out.get('truth_log');
measurement = sim_out.get('measurement_log');
path_data = sim_out.get('path_log');
mpc_data = sim_out.get('mpc_log');
speed_data = sim_out.get('speed_log');

t = truth.time;
truth_values = squeeze(truth.signals.values);
measurement_values = squeeze(measurement.signals.values);
path_values = squeeze(path_data.signals.values);
mpc_values = squeeze(mpc_data.signals.values);

if size(truth_values,1) ~= numel(t)
    truth_values = truth_values.';
end
if size(measurement_values,1) ~= numel(measurement.time)
    measurement_values = measurement_values.';
end
if size(path_values,1) ~= numel(path_data.time)
    path_values = path_values.';
end
if size(mpc_values,1) ~= numel(mpc_data.time)
    mpc_values = mpc_values.';
end
ey = path_values(:,1);
epsi = path_values(:,2);
delta_cmd = mpc_values(:,1);
mpc_ok = mpc_values(:,2) > 0.5;
valid = truth_values(:,31) > 0.5;
residual = truth_values(:,32);
vx = measurement_values(:,4);

metrics.status = PFCS.meta.status;
metrics.rmse_ey_m = sqrt(mean(ey.^2));
metrics.peak_abs_ey_m = max(abs(ey));
metrics.final_abs_ey_m = abs(ey(end));
metrics.rmse_epsi_deg = rad2deg(sqrt(mean(epsi.^2)));
metrics.peak_abs_delta_deg = rad2deg(max(abs(delta_cmd)));
metrics.rmse_speed_mps = sqrt(mean((vx - PFCS.mission.vx_ref).^2));
metrics.plant_valid_fraction = mean(valid);
metrics.mpc_success_fraction = mean(mpc_ok);
metrics.max_implicit_residual = max(residual);
metrics.pass = ...
    metrics.rmse_ey_m <= PFCS.acceptance.smoke_rmse_ey_max && ...
    metrics.peak_abs_ey_m <= PFCS.acceptance.smoke_peak_ey_max && ...
    metrics.plant_valid_fraction >= PFCS.acceptance.min_valid_fraction && ...
    metrics.mpc_success_fraction >= PFCS.acceptance.min_mpc_success_fraction;

x_plot = measurement_values(:,1) + PFCS.path.control_point_offset .* ...
    cos(measurement_values(:,3));
y_plot = measurement_values(:,2) + PFCS.path.control_point_offset .* ...
    sin(measurement_values(:,3));
y_ref_plot = PFCS.path.amplitude * ...
    sin(PFCS.path.wave_number * x_plot);

fig = figure('Visible','off', 'Color','w', 'Position',[100 100 1500 900]);
tiledlayout(fig, 2, 2, 'Padding','compact', 'TileSpacing','compact');

nexttile;
plot(x_plot, y_ref_plot, 'k--', 'LineWidth', 1.8); hold on;
plot(x_plot, y_plot, 'b-', 'LineWidth', 1.8);
axis equal; grid on;
xlabel('X [m]'); ylabel('Y [m]');
title('Spatial path following');
legend('Reference','Front-axle control point','Location','best');

nexttile;
plot(path_data.time, ey, 'b-', 'LineWidth', 1.5); hold on;
yline(0, 'k:');
grid on;
xlabel('Time [s]'); ylabel('e_y [m]');
title(sprintf('Cross-track error: RMSE %.3f m', metrics.rmse_ey_m));

nexttile;
plot(mpc_data.time, rad2deg(delta_cmd), 'r-', 'LineWidth', 1.5);
grid on;
xlabel('Time [s]'); ylabel('\delta_{r,cmd} [deg]');
title(sprintf('Fixed-MPC command: peak %.2f deg', ...
    metrics.peak_abs_delta_deg));

nexttile;
plot(measurement.time, vx, 'Color',[0.05 0.55 0.25], ...
    'LineWidth', 1.5); hold on;
yline(PFCS.mission.vx_ref, 'k--');
grid on;
xlabel('Time [s]'); ylabel('v_x [m/s]');
title(sprintf('Speed: RMSE %.3f m/s', metrics.rmse_speed_mps));

figure_title = sprintf( ...
    'Path Following Control System — %s — pass=%d', ...
    PFCS.meta.status, metrics.pass);
sgtitle(figure_title, 'Interpreter','none');

result_figure = fullfile(result_dir, 'path_following_result.png');
exportgraphics(fig, result_figure, 'Resolution', 180);
close(fig);

save(fullfile(result_dir, 'path_following_results.mat'), ...
    'PFCS', 'metrics', 'truth', 'measurement', 'path_data', ...
    'mpc_data', 'speed_data');

summary_file = fullfile(result_dir, 'metrics.txt');
fid = fopen(summary_file, 'w');
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, 'Status: %s\n', PFCS.meta.status);
fprintf(fid, 'Pass smoke-test thresholds: %d\n', metrics.pass);
fprintf(fid, 'Cross-track RMSE [m]: %.9f\n', metrics.rmse_ey_m);
fprintf(fid, 'Cross-track peak abs [m]: %.9f\n', metrics.peak_abs_ey_m);
fprintf(fid, 'Cross-track final abs [m]: %.9f\n', metrics.final_abs_ey_m);
fprintf(fid, 'Heading-error RMSE [deg]: %.9f\n', metrics.rmse_epsi_deg);
fprintf(fid, 'Steering-command peak abs [deg]: %.9f\n', ...
    metrics.peak_abs_delta_deg);
fprintf(fid, 'Speed RMSE [m/s]: %.9f\n', metrics.rmse_speed_mps);
fprintf(fid, 'Plant valid fraction: %.9f\n', metrics.plant_valid_fraction);
fprintf(fid, 'MPC solve success fraction: %.9f\n', metrics.mpc_success_fraction);
fprintf(fid, 'Maximum implicit residual: %.9e\n', ...
    metrics.max_implicit_residual);

try
    open_system(model);
    set_param(model, 'ZoomFactor', 'FitSystem');
    print(['-s' model], '-dpng', '-r150', ...
        fullfile(result_dir, 'simulink_model.png'));
catch diagram_error
    warning('PFCS:DiagramExport', ...
        'Model ran, but diagram export failed: %s', diagram_error.message);
end

close_system(model, 0);
disp(metrics);
end
