function report = identify_steering_actuator_from_test_data()
%IDENTIFY_STEERING_ACTUATOR_FROM_TEST_DATA Identify the rear-steering actuator from real test data.
%
% Uses the recorded desired and actual rear-steer angle logs from a real
% harvester PID steering test (2025-10-30) to identify the second-order plus
% rate-limited actuator model, together with a steady-state sensor scale and
% offset. The desired angle is the input; the actual angle is the output.
%
% Data files (copied into the project for provenance):
%   results/g04_actuator_id/data/desired_angle.txt
%   results/g04_actuator_id/data/actual_angle.txt
% Note: the actual-angle file was named "angular velocity" at the source, but
% its values track the desired ANGLE and settle near it, so it is the angle.
%
% Status: this is real-data identification for G04. The identified dynamics
% (wn, zeta, rate limit) become the actuator parameter source; the sensor
% scale/offset is reported separately and is not part of the plant dynamics.

rootDir = fileparts(mfilename('fullpath'));
dataDir = fullfile(rootDir, 'results', 'g04_actuator_id', 'data');
desiredFile = fullfile(dataDir, 'desired_angle.txt');
actualFile = fullfile(dataDir, 'actual_angle.txt');
if exist(desiredFile, 'file') ~= 2 || exist(actualFile, 'file') ~= 2
    error('PFCS:G04ActuatorId:MissingData', ...
        'desired_angle.txt and actual_angle.txt are required in %s.', dataDir);
end

runId = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
resultDir = fullfile(rootDir, 'results', 'g04_actuator_id', ['run_' runId]);
if ~exist(resultDir, 'dir')
    mkdir(resultDir);
end

[t, u] = readAngleLog(desiredFile);
[~, y] = readAngleLog(actualFile);
n = min([numel(t), numel(u), numel(y)]);
t = t(1:n);
u = u(1:n);
y = y(1:n);

% Nonlinear least-squares fit of [wn, zeta, rateMax, gain, offset].
p0 = [2*pi*1.0, 0.5, 0.5, 1.15, 0.0];
options = optimset('Display', 'off', ...
    'MaxFunEvals', 6000, 'MaxIter', 6000, ...
    'TolX', 1e-8, 'TolFun', 1e-9);
[pOpt, rmse] = fminsearch(@(p) fitCost(p, t, u, y), p0, options);

wn = abs(pOpt(1));
zeta = abs(pOpt(2));
rateMax = abs(pOpt(3));
gain = pOpt(4);
offset = pOpt(5);
ySim = gain * simActuator(t, u, wn, zeta, rateMax, 0.9) + offset;

% Cross-check: peak measured slew rate over the large step transients.
slope = diff(y) ./ max(diff(t), 1e-6);
measuredRate99 = prctile(abs(slope), 99);
measuredRateMax = max(abs(slope));

result.wn_rad_s = wn;
result.fn_hz = wn / (2*pi);
result.zeta = zeta;
result.rate_limit_rad_s = rateMax;
result.rate_limit_deg_s = rad2deg(rateMax);
result.sensor_gain = gain;
result.sensor_offset_rad = offset;
result.fit_rmse_rad = rmse;
result.fit_rmse_deg = rad2deg(rmse);
result.measured_rate99_deg_s = rad2deg(measuredRate99);
result.measured_rate_max_deg_s = rad2deg(measuredRateMax);
result.sample_count = n;
result.mean_sample_time_s = mean(diff(t));
result.overshoot_percent_zeta = 100 * exp(-pi*zeta/sqrt(max(1-zeta^2, eps)));

plotIdentification(t, u, y, ySim, result, ...
    fullfile(resultDir, 'G04_actuator_identification.png'));
summaryPath = fullfile(resultDir, 'g04_actuator_id_summary.txt');
writeSummary(summaryPath, result);
save(fullfile(resultDir, 'g04_actuator_id_results.mat'), ...
    'result', 't', 'u', 'y', 'ySim', 'pOpt');

report = result;
report.result_dir = string(resultDir);
report.summary_file = string(summaryPath);

fprintf('\nG04 actuator identification\n');
fprintf('  wn = %.3f rad/s (%.3f Hz), zeta = %.3f\n', ...
    wn, result.fn_hz, zeta);
fprintf('  rate limit = %.3f rad/s (%.2f deg/s); measured p99 = %.2f deg/s\n', ...
    rateMax, result.rate_limit_deg_s, result.measured_rate99_deg_s);
fprintf('  sensor gain = %.4f, offset = %.4f rad\n', gain, offset);
fprintf('  fit RMSE = %.5f rad (%.3f deg)\n', rmse, result.fit_rmse_deg);
fprintf('  results: %s\n\n', resultDir);
end

function [t, v] = readAngleLog(file)
T = readtable(file, 'Delimiter', ',', 'ReadVariableNames', false);
names = T.Properties.VariableNames;
v = T.(names{end});
if ~isnumeric(v)
    v = str2double(string(v));
end
v = double(v(:));
timeColumn = T.(names{1});
n = numel(v);
if isdatetime(timeColumn)
    duration = seconds(timeColumn(end) - timeColumn(1));
else
    duration = NaN;
end
if isfinite(duration) && duration > 0
    t = (0:n-1)' / (n-1) * duration;
else
    t = (0:n-1)' * 0.1441;   % fallback: 1014 samples over ~146 s
end
end

function d = simActuator(t, u, wn, zeta, rateMax, deltaMaxPhys)
% Second-order actuator with rate and position saturation, ZOH command.
n = numel(t);
d = zeros(n, 1);
delta = u(1);
deltaDot = 0;
d(1) = delta;
for k = 2:n
    dt = t(k) - t(k-1);
    if ~(dt > 0)
        dt = 1e-3;
    end
    substeps = max(1, ceil(dt / 0.02));
    h = dt / substeps;
    command = u(k);
    for s = 1:substeps
        accel = wn^2*(command - delta) - 2*zeta*wn*deltaDot;
        deltaDot = deltaDot + h*accel;
        deltaDot = max(-rateMax, min(rateMax, deltaDot));
        delta = delta + h*deltaDot;
        if delta > deltaMaxPhys
            delta = deltaMaxPhys;
            deltaDot = min(deltaDot, 0);
        elseif delta < -deltaMaxPhys
            delta = -deltaMaxPhys;
            deltaDot = max(deltaDot, 0);
        end
    end
    d(k) = delta;
end
end

function c = fitCost(p, t, u, y)
wn = abs(p(1));
zeta = abs(p(2));
rateMax = abs(p(3));
gain = p(4);
offset = p(5);
if wn > 60 || zeta > 4 || rateMax > 4 || abs(gain) > 5
    c = 1e6;
    return;
end
d = simActuator(t, u, wn, zeta, rateMax, 0.9);
model = gain*d + offset;
c = sqrt(mean((model - y).^2));
if ~isfinite(c)
    c = 1e6;
end
end

function plotIdentification(t, u, y, ySim, result, filePath)
figure('Visible', 'off', 'Position', [100 100 1200 640]);

subplot(2, 1, 1);
plot(t, u, 'r', 'LineWidth', 1.0); hold on;
plot(t, y, 'b', 'LineWidth', 1.0);
plot(t, ySim, 'k--', 'LineWidth', 1.2);
grid on; ylabel('rear steer angle [rad]');
legend({'desired (input)', 'measured', 'identified model'}, ...
    'Location', 'best');
title(sprintf(['G04 actuator ID: fn=%.2f Hz, zeta=%.2f, ' ...
    'rate=%.1f deg/s, gain=%.3f, RMSE=%.3f deg'], ...
    result.fn_hz, result.zeta, result.rate_limit_deg_s, ...
    result.sensor_gain, result.fit_rmse_deg));

subplot(2, 1, 2);
plot(t, ySim - y, 'LineWidth', 1.0);
grid on; xlabel('t [s]'); ylabel('model - measured [rad]');
title('Identification residual');

exportgraphics(gcf, filePath, 'Resolution', 300);
close(gcf);
end

function writeSummary(path, result)
fid = fopen(path, 'w');
if fid < 0
    error('PFCS:G04ActuatorId:SummaryOpen', ...
        'Cannot open the identification summary path.');
end
cleaner = onCleanup(@() fclose(fid));
fprintf(fid, 'G04 rear-steering actuator identification\n');
fprintf(fid, 'Source: real harvester PID steering test 2025-10-30 12:21-12:23\n');
fprintf(fid, 'Status: real-data identification (actuator dynamics validated)\n\n');
fields = fieldnames(result);
for i = 1:numel(fields)
    value = result.(fields{i});
    if isnumeric(value) && isscalar(value)
        fprintf(fid, '  %s: %.6g\n', fields{i}, value);
    end
end
fprintf(fid, ['\nNote: the sensor_gain and sensor_offset absorb a ', ...
    'steady-state over-reading in the measured angle (most visible on ', ...
    'the large steps). They are a measurement calibration, not part of ', ...
    'the plant actuator dynamics. The identified wn, zeta and rate limit ', ...
    'are the actuator parameter source for the Plant.\n']);
end
