function report = verify_plant_known_implementation()
%VERIFY_PLANT_KNOWN_IMPLEMENTATION Independent smoke validation for the 18-state Plant.
%
% This program intentionally builds an in-memory Simulink harness instead
% of modifying PathFollowingControlSystem.slx. All numerical values are
% fresh synthetic fixtures derived from the current smoke configuration.
% Passing this program verifies implementation consistency only; it does
% not validate the parameters against a real harvester.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
resultRoot = fullfile(rootDir, 'results', 'plant18_validation');
addpath(rootDir, srcDir);

if exist('plant_known_18state_sfun', 'file') ~= 2
    error('PFCS:Plant18Validation:MissingPlant', ...
        'src/plant_known_18state_sfun.m is required.');
end

runId = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
resultDir = fullfile(resultRoot, ['run_' runId]);
if ~exist(resultDir, 'dir')
    mkdir(resultDir);
end

PFCS = init_pfcs18_params();
[plant, fixture] = makeValidationPlant(PFCS);
model = buildHarness(plant, fixture);
modelCleanup = onCleanup(@() closeHarness(model));

meta.status = "UNVALIDATED_SMOKE_TEST_ONLY";
meta.conclusion_allowed = false;
meta.parameter_source = "FRESH_SYNTHETIC_VALIDATION_FIXTURE";
meta.plant_function = "plant_known_18state_sfun";
meta.state_count = 18;
meta.input_port_count = 2;
meta.input_channel_count = 9;
meta.output_count = 43;
meta.created = string(datetime('now', 'TimeZone', 'local'));

% S00 begins with static source/configuration checks. Its dynamic width
% check is completed after S01 produces the first compiled simulation.
s00 = auditStructure(rootDir, plant);

% S01: scheduled mass properties and same-RHS wheel-load closure.
s01Input = constantInput(0:0.01:10, fixture.v0, fixture.muX, fixture.muY);
s01 = simulateHarness(model, plant, s01Input);
s00.observed_output_count = size(s01.y, 2);
s00.output_width_ok = s00.observed_output_count == 43;
s00.pass = s00.pass && s00.output_width_ok;
s01Metrics = assessScheduleAndLoads(s01, plant);
plotScheduleAndLoads(s01, plant, s01Metrics, meta, ...
    fullfile(resultDir, 'S01_schedule_and_loads.png'));

% S02: the same longitudinal force at the contact plane and CG height.
plantConstant = freezeMassModel(plant, 1);
s02Time = (0:0.002:0.40).';
s02Props = pfcs_mass_properties(plantConstant.massModel, 0);
s02Force = 0.03 * s02Props.m * plantConstant.g;
s02GroundInput = constantInput(s02Time, fixture.v0, ...
    fixture.muX, fixture.muY);
s02GroundInput.u(:, 3) = s02Force;
s02CgInput = s02GroundInput;
s02CgInput.u(:, 6) = s02Props.hG;
s02Ground = simulateHarness(model, plantConstant, s02GroundInput);
s02Cg = simulateHarness(model, plantConstant, s02CgInput);
s02Metrics = assessForceHeight(s02Ground, s02Cg, ...
    plantConstant, s02Force);
plotForceHeight(s02Ground, s02Cg, s02Metrics, meta, ...
    fullfile(resultDir, 'S02_force_height.png'));

% S03: triangular steering command, hysteresis memory, and actuator.
[s03Input, s03Fixture] = hysteresisInput(plantConstant, fixture);
s03 = simulateHarness(model, plantConstant, s03Input);
s03Metrics = assessHysteresis(s03, plantConstant, s03Fixture);
plotHysteresis(s03, plantConstant, s03Fixture, s03Metrics, meta, ...
    fullfile(resultDir, 'S03_hysteresis_chain.png'));

% S04: internal continuous PI, saturation, anti-windup, and recovery.
[s04Input, s04Fixture] = speedPiInput(plantConstant, fixture);
s04 = simulateHarness(model, plantConstant, s04Input);
s04Metrics = assessSpeedPi(s04, plantConstant, s04Fixture);
plotSpeedPi(s04, plantConstant, s04Fixture, s04Metrics, meta, ...
    fullfile(resultDir, 'S04_internal_speed_pi.png'));

metrics.S00 = s00;
metrics.S01 = s01Metrics;
metrics.S02 = s02Metrics;
metrics.S03 = s03Metrics;
metrics.S04 = s04Metrics;
metrics.overall_pass = s00.pass && s01Metrics.pass && ...
    s02Metrics.pass && s03Metrics.pass && s04Metrics.pass;

summaryPath = fullfile(resultDir, 'plant18_validation_summary.txt');
writeSummary(summaryPath, meta, metrics);

matPath = fullfile(resultDir, 'plant18_validation_results.mat');
save(matPath, 'meta', 'metrics', 'plant', 'fixture', ...
    's01', 's02Ground', 's02Cg', 's03', 's04');

report.status = meta.status;
report.conclusion_allowed = meta.conclusion_allowed;
report.overall_pass = metrics.overall_pass;
report.result_dir = string(resultDir);
report.summary_file = string(summaryPath);
report.results_file = string(matPath);
report.metrics = metrics;

fprintf('\n18-state Plant validation: pass=%d\n', metrics.overall_pass);
fprintf('Status: %s; conclusion_allowed=false\n', meta.status);
fprintf('Results: %s\n\n', resultDir);
end

function [p, fixture] = makeValidationPlant(PFCS)
% Start exclusively from the dedicated 18-state fresh configuration. The
% validation copy only compresses its schedule in time so every scheduled
% point is exercised by a short smoke run.
p = PFCS.plant;
scheduleCount = numel(p.massModel.time);
p.massModel.time = linspace(0, 8, scheduleCount).';

fixture.v0 = PFCS.mission.vx_ref;
fixture.muX = PFCS.environment.mu_x;
fixture.muY = PFCS.environment.mu_y;
fixture.rho = p.massModel.payload ./ max(p.massModel.payload(end), 1);
fixture.note = "FRESH_SYNTHETIC_VALIDATION_FIXTURE";

p.x0(:) = 0;
p.x0(4) = fixture.v0;
p.x0(7:10) = fixture.v0 ./ p.wheelRadius;
end

function model = buildHarness(plant, fixture)
suffix = char(datetime('now', 'Format', 'HHmmssSSS'));
model = ['PFCS_Plant18Validation_' suffix];
if bdIsLoaded(model)
    close_system(model, 0);
end

new_system(model);
modelWorkspace = get_param(model, 'ModelWorkspace');
dummyInput = constantInput([0; 0.01], fixture.v0, ...
    fixture.muX, fixture.muY);
assignin(modelWorkspace, 'plant18_p', plant);
assignin(modelWorkspace, 'plant18_input', ...
    timeseries(dummyInput.u, dummyInput.t));
set_param(model, ...
    'SolverType', 'Variable-step', ...
    'Solver', 'ode23t', ...
    'MaxStep', '0.005', ...
    'RelTol', '1e-6', ...
    'AbsTol', '1e-8', ...
    'ReturnWorkspaceOutputs', 'on', ...
    'SignalLogging', 'off');

add_block('simulink/Sources/From Workspace', ...
    [model '/Validation Input'], ...
    'VariableName', 'plant18_input', ...
    'Interpolate', 'on', ...
    'Position', [80 105 220 145]);
add_block('simulink/Signal Routing/Demux', ...
    [model '/Plant Input Split'], ...
    'Outputs', '[1 8]', ...
    'Position', [255 95 260 155]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/Plant-Known 18-State'], ...
    'FunctionName', 'plant_known_18state_sfun', ...
    'Parameters', 'plant18_p', ...
    'Position', [335 85 535 165]);
add_block('simulink/Sinks/To Workspace', ...
    [model '/Validation Output'], ...
    'VariableName', 'plant18_y', ...
    'SaveFormat', 'Structure With Time', ...
    'MaxDataPoints', 'inf', ...
    'Position', [585 105 735 145]);

add_line(model, 'Validation Input/1', ...
    'Plant Input Split/1', 'autorouting', 'on');
add_line(model, 'Plant Input Split/1', ...
    'Plant-Known 18-State/1', 'autorouting', 'on');
add_line(model, 'Plant Input Split/2', ...
    'Plant-Known 18-State/2', 'autorouting', 'on');
add_line(model, 'Plant-Known 18-State/1', ...
    'Validation Output/1', 'autorouting', 'on');
end

function closeHarness(model)
if bdIsLoaded(model)
    bdclose(model);
end
end

function run = simulateHarness(model, plant, input)
modelWorkspace = get_param(model, 'ModelWorkspace');
assignin(modelWorkspace, 'plant18_p', plant);
assignin(modelWorkspace, 'plant18_input', ...
    timeseries(input.u, input.t));

simIn = Simulink.SimulationInput(model);
simIn = simIn.setModelParameter('StopTime', ...
    num2str(input.t(end), '%.15g'));
simOut = sim(simIn);

raw = simOut.get('plant18_y');
t = raw.time(:);
y = squeeze(raw.signals.values);
if size(y, 1) ~= numel(t)
    y = y.';
end
if size(y, 2) ~= 43
    error('PFCS:Plant18Validation:OutputWidth', ...
        'Expected 43 Plant outputs but observed %d.', size(y, 2));
end

u = interp1(input.t, input.u, t, 'linear', 'extrap');
run.t = t;
run.u = u;
run.y = y;
end

function input = constantInput(time, vxReference, muX, muY)
t = time(:);
u = zeros(numel(t), 9);
u(:, 2) = vxReference;
u(:, 8) = muX;
u(:, 9) = muY;
input.t = t;
input.u = u;
end

function p = freezeMassModel(p, index)
% Freeze the payload to a single scheduled value so the mass properties are
% constant; pfcs_mass_properties returns constants for a scalar schedule.
p.massModel.time = 0;
p.massModel.payload = p.massModel.payload(index);
end

function audit = auditStructure(rootDir, p)
sourcePath = fullfile(rootDir, 'src', ...
    'plant_known_18state_sfun.m');
source = fileread(sourcePath);

required = {'massModel', 'hysteresisHalfWidth', 'hysteresisRate', ...
    'speedKp', 'speedKi', 'speedAntiWindupTime', ...
    'driveTorqueMin', 'driveTorqueMax', ...
    'speedIntegratorMin', 'speedIntegratorMax', 'x0'};
requiredOk = all(isfield(p, required));
massFields = {'L', 'chassisMass', 'chassisX', 'chassisH', 'chassisIz', ...
    'loadX', 'loadH', 'loadIzPerMass', 'time', 'payload'};
scheduleFieldsOk = all(isfield(p.massModel, massFields));
scheduleLengthOk = ...
    numel(p.massModel.time) == numel(p.massModel.payload);
if numel(p.massModel.time) > 1
    timeOk = all(diff(p.massModel.time) > 0);
else
    timeOk = true;
end
% lf+lr equals L by construction; verify axle distances stay inside the
% wheelbase across the whole payload schedule.
massProps = pfcs_mass_properties(p.massModel, p.massModel.time);
wheelbaseOk = all(abs((massProps.lf + massProps.lr) - ...
    p.massModel.L) <= 1e-10 * max(1, p.massModel.L));
positiveOk = all(massProps.m > 0) && ...
    all(p.massModel.payload >= 0) && ...
    all(massProps.lf > 0) && all(massProps.lr > 0) && ...
    all(massProps.hG >= 0) && all(massProps.Iz > 0);
sourceInterfaceOk = contains(source, ...
    'block.NumInputPorts = 2') && ...
    contains(source, 'block.InputPort(1).Dimensions = 1') && ...
    contains(source, 'block.InputPort(1).DirectFeedthrough = false') && ...
    contains(source, 'block.InputPort(2).Dimensions = 8') && ...
    contains(source, 'block.InputPort(2).DirectFeedthrough = true') && ...
    contains(source, 'block.OutputPort(1).Dimensions = 43') && ...
    contains(source, 'block.NumContStates = 18');

audit.state_count = numel(p.x0);
audit.state_count_ok = audit.state_count == 18;
audit.required_fields_ok = requiredOk && scheduleFieldsOk;
audit.schedule_lengths_ok = scheduleLengthOk;
audit.schedule_time_ok = timeOk;
audit.constant_wheelbase_ok = wheelbaseOk;
audit.positive_schedule_ok = positiveOk;
audit.negative_cornering_slopes_ok = all(p.Calpha0 < 0);
audit.source_interface_ok = sourceInterfaceOk;
audit.output_width_ok = false;
audit.observed_output_count = NaN;
audit.pass = audit.state_count_ok && audit.required_fields_ok && ...
    audit.schedule_lengths_ok && audit.schedule_time_ok && ...
    audit.constant_wheelbase_ok && audit.positive_schedule_ok && ...
    audit.negative_cornering_slopes_ok && ...
    audit.source_interface_ok;
end

function metrics = assessScheduleAndLoads(run, p)
t = run.t;
y = run.y;
props = pfcs_mass_properties(p.massModel, t);

actual = y(:, 38:43);
expected = [props.m, props.lf, props.lr, ...
    props.hG, props.Iz, props.mg];
metrics.max_schedule_relative_error = ...
    maxRelativeError(actual, expected);

Fz = y(:, 17:20);
weight = y(:, 38) .* p.g;
metrics.max_weight_closure_relative_error = ...
    max(abs(sum(Fz, 2)-weight) ./ max(abs(weight), 1));

L = y(:, 39) + y(:, 40);
pitchMoment = y(:, 38) .* y(:, 29) .* y(:, 41) - ...
    run.u(:, 3) .* run.u(:, 6);
frontExpected = weight .* y(:, 40) ./ L - pitchMoment ./ L;
rearExpected = weight .* y(:, 39) ./ L + pitchMoment ./ L;
axleActual = [sum(Fz(:, 1:2), 2), sum(Fz(:, 3:4), 2)];
axleExpected = [frontExpected, rearExpected];
metrics.max_axle_closure_relative_error = ...
    maxRelativeError(axleActual, axleExpected);

dryMass = y(:, 38) - y(:, 43);
metrics.dry_mass_relative_spread = ...
    (max(dryMass)-min(dryMass)) / max(abs(dryMass(1)), 1);
metrics.valid_fraction = mean(y(:, 31) > 0.5);
metrics.max_implicit_residual = max(y(:, 32));
metrics.max_implicit_iterations = max(y(:, 33));
metrics.pass = ...
    metrics.max_schedule_relative_error <= 1e-10 && ...
    metrics.max_weight_closure_relative_error <= 1e-10 && ...
    metrics.max_axle_closure_relative_error <= 1e-9 && ...
    metrics.dry_mass_relative_spread <= 1e-10 && ...
    metrics.valid_fraction == 1 && ...
    metrics.max_implicit_residual <= 1.01*p.implicitTolerance && ...
    metrics.max_implicit_iterations <= p.implicitMaxIterations;
end

function errorValue = maxRelativeError(actual, expected)
scale = max(abs(expected), 1);
errorValue = max(abs(actual-expected) ./ scale, [], 'all');
end

function metrics = assessForceHeight(ground, cg, p, force)
frontGround = sum(ground.y(1, 17:18));
rearGround = sum(ground.y(1, 19:20));
frontCg = sum(cg.y(1, 17:18));
rearCg = sum(cg.y(1, 19:20));
props0 = pfcs_mass_properties(p.massModel, 0);
L = p.massModel.L;
expectedShift = force * props0.hG / L;

metrics.applied_force_N = force;
metrics.expected_axle_shift_N = expectedShift;
metrics.measured_front_shift_N = frontCg - frontGround;
metrics.measured_rear_shift_N = rearGround - rearCg;
metrics.front_shift_relative_error = abs( ...
    metrics.measured_front_shift_N-expectedShift) / ...
    max(abs(expectedShift), 1);
metrics.rear_shift_relative_error = abs( ...
    metrics.measured_rear_shift_N-expectedShift) / ...
    max(abs(expectedShift), 1);
metrics.initial_acceleration_difference = ...
    abs(ground.y(1, 29)-cg.y(1, 29));
metrics.ground_valid_fraction = mean(ground.y(:, 31) > 0.5);
metrics.cg_valid_fraction = mean(cg.y(:, 31) > 0.5);
metrics.max_implicit_residual = max([ground.y(:, 32); cg.y(:, 32)]);
metrics.pass = ...
    metrics.front_shift_relative_error <= 1e-7 && ...
    metrics.rear_shift_relative_error <= 1e-7 && ...
    metrics.initial_acceleration_difference <= 1e-9 && ...
    metrics.ground_valid_fraction == 1 && ...
    metrics.cg_valid_fraction == 1 && ...
    metrics.max_implicit_residual <= 1.01*p.implicitTolerance;
end

function [input, fixture] = hysteresisInput(p, baseFixture)
amplitude = 0.35 * p.deltaMax;
slope = 0.35 * p.deltaRateMax;
period = 4 * amplitude / slope;
cycles = 2;
holdTime = max(6/p.hysteresisRate, ...
    8/max(p.steerZeta*p.steerWn, eps));
endTime = cycles*period + holdTime;
t = (0:0.005:endTime).';
if t(end) < endTime
    t(end+1, 1) = endTime;
end

command = zeros(size(t));
active = t <= cycles*period;
command(active) = amplitude * (2/pi) .* ...
    asin(sin(2*pi*t(active)/period));

input = constantInput(t, baseFixture.v0, ...
    baseFixture.muX, baseFixture.muY);
input.u(:, 1) = command;
fixture.amplitude = amplitude;
fixture.slope = slope;
fixture.period = period;
fixture.cycles = cycles;
fixture.hold_time = holdTime;
end

function metrics = assessHysteresis(run, p, fixture)
t = run.t;
command = run.u(:, 1);
delta = run.y(:, 7);
deltaRate = run.y(:, 8);
zh = run.y(:, 34);
deltaRequired = min(max(command, -p.deltaMax), p.deltaMax);
bandError = deltaRequired - zh;
expectedZhDot = p.hysteresisRate .* sign(bandError) .* ...
    max(abs(bandError)-p.hysteresisHalfWidth, 0);
measuredZhDot = numericalDerivative(t, zh);

active = abs(expectedZhDot) > ...
    0.02*max(fixture.slope, eps);
active(1) = false;
active(end) = false;
if any(active)
    numerator = sqrt(mean((measuredZhDot(active)- ...
        expectedZhDot(active)).^2));
    denominator = max(sqrt(mean(expectedZhDot(active).^2)), eps);
    metrics.zh_dynamics_normalized_rmse = numerator/denominator;
else
    metrics.zh_dynamics_normalized_rmse = inf;
end

secondCycle = t >= fixture.period & ...
    t <= fixture.cycles*fixture.period;
metrics.hysteresis_loop_area_rad2 = abs(trapz( ...
    command(secondCycle), zh(secondCycle)));
metrics.final_band_excess_rad = max( ...
    abs(command(end)-zh(end))-p.hysteresisHalfWidth, 0);
metrics.final_actuator_tracking_error_rad = abs(delta(end)-zh(end));
metrics.peak_abs_delta_rad = max(abs(delta));
metrics.peak_abs_delta_rate_radps = max(abs(deltaRate));
metrics.peak_abs_zh_rad = max(abs(zh));
metrics.valid_fraction = mean(run.y(:, 31) > 0.5);
metrics.max_implicit_residual = max(run.y(:, 32));

limitTolerance = 1e-8;
minimumLoopArea = 0.1 * ...
    p.hysteresisHalfWidth * fixture.amplitude;
metrics.pass = ...
    metrics.zh_dynamics_normalized_rmse <= 0.10 && ...
    metrics.hysteresis_loop_area_rad2 >= minimumLoopArea && ...
    metrics.final_band_excess_rad <= 0.02*fixture.amplitude && ...
    metrics.final_actuator_tracking_error_rad <= ...
        0.02*fixture.amplitude && ...
    metrics.peak_abs_delta_rad <= p.deltaMax+limitTolerance && ...
    metrics.peak_abs_delta_rate_radps <= ...
        p.deltaRateMax+limitTolerance && ...
    metrics.peak_abs_zh_rad <= p.deltaMax+limitTolerance && ...
    metrics.valid_fraction == 1 && ...
    metrics.max_implicit_residual <= 1.01*p.implicitTolerance;
end

function [input, fixture] = speedPiInput(p, baseFixture)
t = (0:0.005:12).';
stepUpTime = 2.0;
returnTime = 6.0;
deltaSpeed = max(0.20*baseFixture.v0, ...
    1.25*p.driveTorqueMax/max(p.speedKp, eps));
reference = baseFixture.v0 * ones(size(t));
reference(t >= stepUpTime & t < returnTime) = ...
    baseFixture.v0 + deltaSpeed;

input = constantInput(t, baseFixture.v0, ...
    baseFixture.muX, baseFixture.muY);
input.u(:, 2) = reference;
fixture.base_speed = baseFixture.v0;
fixture.delta_speed = deltaSpeed;
fixture.step_up_time = stepUpTime;
fixture.return_time = returnTime;
end

function metrics = assessSpeedPi(run, p, fixture)
t = run.t;
vxReference = run.u(:, 2);
vx = run.y(:, 4);
xi = run.y(:, 35);
Tdrive = run.y(:, 36);
Traw = run.y(:, 37);
speedError = vxReference-vx;

expectedRaw = p.speedKp.*speedError + p.speedKi.*xi;
expectedDrive = min(max(expectedRaw, ...
    p.driveTorqueMin), p.driveTorqueMax);
metrics.max_raw_torque_relative_error = ...
    maxRelativeError(Traw, expectedRaw);
metrics.max_saturation_relative_error = ...
    maxRelativeError(Tdrive, expectedDrive);

expectedXiDot = speedError + ...
    (Tdrive-Traw)/(p.speedKi*p.speedAntiWindupTime);
projectionTolerance = max(p.projectionTolerance, 1e-8);
upperProjected = xi >= p.speedIntegratorMax-projectionTolerance & ...
    expectedXiDot > 0;
lowerProjected = xi <= p.speedIntegratorMin+projectionTolerance & ...
    expectedXiDot < 0;
expectedXiDot(upperProjected | lowerProjected) = 0;
measuredXiDot = numericalDerivative(t, xi);

exclude = abs(t-fixture.step_up_time) < 0.03 | ...
    abs(t-fixture.return_time) < 0.03;
active = ~exclude;
active([1 end]) = false;
numerator = sqrt(mean((measuredXiDot(active)- ...
    expectedXiDot(active)).^2));
denominator = max(sqrt(mean(expectedXiDot(active).^2)), eps);
metrics.xi_dynamics_normalized_rmse = numerator/denominator;

torqueTolerance = 1e-7 * max(abs( ...
    [p.driveTorqueMin, p.driveTorqueMax, 1]));
metrics.saturated_fraction = mean(abs(Tdrive-Traw) > torqueTolerance);
postReturn = t >= fixture.return_time+0.5;
metrics.unsaturated_after_return = any( ...
    abs(Tdrive(postReturn)-Traw(postReturn)) <= torqueTolerance);
returnWindow = t >= fixture.return_time & ...
    t <= fixture.return_time+0.20;
finalWindow = t >= t(end)-0.50;
returnError = sqrt(mean(speedError(returnWindow).^2));
metrics.final_speed_rmse_mps = ...
    sqrt(mean(speedError(finalWindow).^2));
metrics.recovery_ratio = metrics.final_speed_rmse_mps / ...
    max(returnError, eps);
metrics.xi_min = min(xi);
metrics.xi_max = max(xi);
metrics.valid_fraction = mean(run.y(:, 31) > 0.5);
metrics.max_implicit_residual = max(run.y(:, 32));

metrics.pass = ...
    metrics.max_raw_torque_relative_error <= 1e-10 && ...
    metrics.max_saturation_relative_error <= 1e-10 && ...
    metrics.xi_dynamics_normalized_rmse <= 0.10 && ...
    metrics.saturated_fraction > 0 && ...
    metrics.unsaturated_after_return && ...
    metrics.recovery_ratio < 1 && ...
    metrics.xi_min >= p.speedIntegratorMin-1e-8 && ...
    metrics.xi_max <= p.speedIntegratorMax+1e-8 && ...
    metrics.valid_fraction == 1 && ...
    metrics.max_implicit_residual <= 1.01*p.implicitTolerance;
end

function derivative = numericalDerivative(time, value)
derivative = gradient(value) ./ gradient(time);
end

function plotScheduleAndLoads(run, p, metrics, meta, filePath)
colors = lines(4);
labels = {'FL', 'FR', 'RL', 'RR'};
fig = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [100 100 1500 900]);
tiledlayout(fig, 2, 2, 'Padding', 'compact', ...
    'TileSpacing', 'compact');

nexttile;
plot(run.t, run.y(:, 38), 'k-', 'LineWidth', 1.7); hold on;
plot(run.t, run.y(:, 43), 'Color', [0.62 0.32 0.08], ...
    'LineWidth', 1.7);
grid on;
xlabel('Time [s]'); ylabel('Mass [kg]');
title('Scheduled total and grain mass');
legend('m', 'm_{grain}', 'Location', 'best');

nexttile;
plot(run.t, run.y(:, 39), 'LineWidth', 1.6); hold on;
plot(run.t, run.y(:, 40), 'LineWidth', 1.6);
plot(run.t, run.y(:, 41), 'LineWidth', 1.6);
grid on;
xlabel('Time [s]'); ylabel('Length [m]');
title('Scheduled CG geometry');
legend('l_f', 'l_r', 'h_G', 'Location', 'best');

nexttile;
hold on;
for i = 1:4
    plot(run.t, run.y(:, 16+i), ...
        'Color', colors(i, :), 'LineWidth', 1.35);
end
grid on;
xlabel('Time [s]'); ylabel('F_z [N]');
title('Four raw wheel loads');
legend(labels, 'Location', 'best');

nexttile;
weightError = abs(sum(run.y(:, 17:20), 2) - ...
    run.y(:, 38).*p.g);
semilogy(run.t, max(weightError, realmin), ...
    'k-', 'LineWidth', 1.4); hold on;
semilogy(run.t, max(run.y(:, 32), realmin), ...
    'r-', 'LineWidth', 1.4);
yline(p.implicitTolerance, 'r--');
grid on;
xlabel('Time [s]'); ylabel('Absolute residual');
title(sprintf('Closure %.2e; implicit %.2e', ...
    metrics.max_weight_closure_relative_error, ...
    metrics.max_implicit_residual));
legend('|\SigmaF_z-mg|', 'implicit', ...
    'implicit tolerance', 'Location', 'best');

sgtitle(validationTitle(meta, ['S01 schedule/load closure; pass=' ...
    num2str(metrics.pass)]), 'Interpreter', 'none');
exportgraphics(fig, filePath, 'Resolution', 180);
close(fig);
end

function plotForceHeight(ground, cg, metrics, meta, filePath)
frontGround = sum(ground.y(:, 17:18), 2);
rearGround = sum(ground.y(:, 19:20), 2);
frontCg = sum(cg.y(:, 17:18), 2);
rearCg = sum(cg.y(:, 19:20), 2);

fig = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [100 100 1500 850]);
tiledlayout(fig, 2, 2, 'Padding', 'compact', ...
    'TileSpacing', 'compact');

nexttile;
plot(ground.t, frontGround, 'b-', 'LineWidth', 1.6); hold on;
plot(cg.t, frontCg, 'b--', 'LineWidth', 1.6);
plot(ground.t, rearGround, 'r-', 'LineWidth', 1.6);
plot(cg.t, rearCg, 'r--', 'LineWidth', 1.6);
grid on;
xlabel('Time [s]'); ylabel('Axle load [N]');
title('Same F_{dx}, different application height');
legend('front h_D=0', 'front h_D=h_G', ...
    'rear h_D=0', 'rear h_D=h_G', 'Location', 'best');

nexttile;
bar([metrics.measured_front_shift_N, ...
    metrics.measured_rear_shift_N, ...
    metrics.expected_axle_shift_N]);
grid on;
ylabel('Load shift [N]');
set(gca, 'XTickLabel', {'front measured', ...
    'rear measured', 'expected'});
title('Initial quasi-static axle-load difference');

nexttile;
plot(ground.t, ground.y(:, 29), 'k-', 'LineWidth', 1.5); hold on;
plot(cg.t, cg.y(:, 29), 'm--', 'LineWidth', 1.5);
grid on;
xlabel('Time [s]'); ylabel('a_x [m/s^2]');
title('Longitudinal acceleration');
legend('h_D=0', 'h_D=h_G', 'Location', 'best');

nexttile;
semilogy(ground.t, max(ground.y(:, 32), realmin), ...
    'k-', 'LineWidth', 1.4); hold on;
semilogy(cg.t, max(cg.y(:, 32), realmin), ...
    'm--', 'LineWidth', 1.4);
grid on;
xlabel('Time [s]'); ylabel('Implicit residual');
title(sprintf('front err %.2e; rear err %.2e', ...
    metrics.front_shift_relative_error, ...
    metrics.rear_shift_relative_error));
legend('h_D=0', 'h_D=h_G', 'Location', 'best');

sgtitle(validationTitle(meta, ['S02 force-height effect; pass=' ...
    num2str(metrics.pass)]), 'Interpreter', 'none');
exportgraphics(fig, filePath, 'Resolution', 180);
close(fig);
end

function plotHysteresis(run, p, fixture, metrics, meta, filePath)
fig = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [100 100 1500 850]);
tiledlayout(fig, 2, 2, 'Padding', 'compact', ...
    'TileSpacing', 'compact');

nexttile;
plot(run.t, rad2deg(run.u(:, 1)), 'k-', 'LineWidth', 1.4); hold on;
plot(run.t, rad2deg(run.y(:, 34)), 'b-', 'LineWidth', 1.5);
plot(run.t, rad2deg(run.y(:, 7)), 'r-', 'LineWidth', 1.5);
grid on;
xlabel('Time [s]'); ylabel('Angle [deg]');
title('\delta_{cmd} \rightarrow z_h \rightarrow \delta');
legend('\delta_{cmd}', 'z_h', '\delta', 'Location', 'best');

nexttile;
secondCycle = run.t >= fixture.period & ...
    run.t <= fixture.cycles*fixture.period;
plot(rad2deg(run.u(secondCycle, 1)), ...
    rad2deg(run.y(secondCycle, 34)), ...
    'b-', 'LineWidth', 1.7);
grid on; axis equal;
xlabel('\delta_{cmd} [deg]'); ylabel('z_h [deg]');
title(sprintf('Play-like loop; area %.3g rad^2', ...
    metrics.hysteresis_loop_area_rad2));

nexttile;
plot(run.t, rad2deg(run.y(:, 8)), ...
    'Color', [0.50 0.10 0.70], 'LineWidth', 1.5); hold on;
yline(rad2deg(p.deltaRateMax), 'k--');
yline(-rad2deg(p.deltaRateMax), 'k--');
grid on;
xlabel('Time [s]'); ylabel('Rate [deg/s]');
title('Steering-rate limit');
legend('\dot{\delta}', 'limits', 'Location', 'best');

nexttile;
bandError = abs(run.u(:, 1)-run.y(:, 34));
plot(run.t, rad2deg(bandError), 'b-', 'LineWidth', 1.4); hold on;
yline(rad2deg(p.hysteresisHalfWidth), 'k--');
grid on;
xlabel('Time [s]'); ylabel('|\delta_{cmd}-z_h| [deg]');
title(sprintf('Dynamics NRMSE %.3f', ...
    metrics.zh_dynamics_normalized_rmse));
legend('memory gap', 'half-width', 'Location', 'best');

sgtitle(validationTitle(meta, ['S03 hysteresis chain; pass=' ...
    num2str(metrics.pass)]), 'Interpreter', 'none');
exportgraphics(fig, filePath, 'Resolution', 180);
close(fig);
end

function plotSpeedPi(run, p, fixture, metrics, meta, filePath)
colors = lines(4);
labels = {'FL', 'FR', 'RL', 'RR'};
fig = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [100 100 1500 850]);
tiledlayout(fig, 2, 2, 'Padding', 'compact', ...
    'TileSpacing', 'compact');

nexttile;
plot(run.t, run.u(:, 2), 'k--', 'LineWidth', 1.5); hold on;
plot(run.t, run.y(:, 4), 'b-', 'LineWidth', 1.6);
xline(fixture.return_time, 'k:');
grid on;
xlabel('Time [s]'); ylabel('Speed [m/s]');
title(sprintf('Speed recovery ratio %.3f', metrics.recovery_ratio));
legend('v_{x,ref}', 'v_x', 'return', 'Location', 'best');

nexttile;
plot(run.t, run.y(:, 37), 'Color', [0.75 0.20 0.10], ...
    'LineWidth', 1.4); hold on;
plot(run.t, run.y(:, 36), 'k-', 'LineWidth', 1.5);
yline(p.driveTorqueMax, 'k--');
yline(p.driveTorqueMin, 'k--');
grid on;
xlabel('Time [s]'); ylabel('Torque [N m]');
title(sprintf('Saturated fraction %.3f', ...
    metrics.saturated_fraction));
legend('T_{raw}', 'T_{drive}', 'limits', 'Location', 'best');

nexttile;
plot(run.t, run.y(:, 35), 'Color', [0.15 0.55 0.25], ...
    'LineWidth', 1.5); hold on;
yline(p.speedIntegratorMax, 'k--');
yline(p.speedIntegratorMin, 'k--');
grid on;
xlabel('Time [s]'); ylabel('\xi_v [m]');
title(sprintf('PI-state dynamics NRMSE %.3f', ...
    metrics.xi_dynamics_normalized_rmse));
legend('\xi_v', 'limits', 'Location', 'best');

nexttile;
hold on;
for i = 1:4
    plot(run.t, run.y(:, 20+i), ...
        'Color', colors(i, :), 'LineWidth', 1.25);
end
grid on;
xlabel('Time [s]'); ylabel('F_x [N]');
title('Four wheel-frame longitudinal forces');
legend(labels, 'Location', 'best');

sgtitle(validationTitle(meta, ['S04 internal speed PI; pass=' ...
    num2str(metrics.pass)]), 'Interpreter', 'none');
exportgraphics(fig, filePath, 'Resolution', 180);
close(fig);
end

function titleText = validationTitle(meta, detail)
titleText = sprintf('%s | conclusion_allowed=false | %s', ...
    meta.status, detail);
end

function writeSummary(path, meta, metrics)
fid = fopen(path, 'w');
if fid < 0
    error('PFCS:Plant18Validation:SummaryOpen', ...
        'Could not open validation summary for writing.');
end
cleanup = onCleanup(@() fclose(fid));

fprintf(fid, 'Status: %s\n', meta.status);
fprintf(fid, 'Conclusion allowed: %d\n', meta.conclusion_allowed);
fprintf(fid, 'Parameter source: %s\n', meta.parameter_source);
fprintf(fid, 'Overall pass: %d\n\n', metrics.overall_pass);

fprintf(fid, 'S00 structure/configuration pass: %d\n', metrics.S00.pass);
fprintf(fid, '  State/input-channel/output counts: %d/%d/%d\n', ...
    metrics.S00.state_count, meta.input_channel_count, ...
    metrics.S00.observed_output_count);
fprintf(fid, '  Input ports: %d (1 command + 8 exogenous channels)\n\n', ...
    meta.input_port_count);

fprintf(fid, 'S01 mass/CG/Iz/load closure pass: %d\n', ...
    metrics.S01.pass);
fprintf(fid, '  Max schedule relative error: %.9e\n', ...
    metrics.S01.max_schedule_relative_error);
fprintf(fid, '  Max weight closure relative error: %.9e\n', ...
    metrics.S01.max_weight_closure_relative_error);
fprintf(fid, '  Max axle closure relative error: %.9e\n', ...
    metrics.S01.max_axle_closure_relative_error);
fprintf(fid, '  Valid fraction: %.9f\n', metrics.S01.valid_fraction);
fprintf(fid, '  Max implicit residual: %.9e\n\n', ...
    metrics.S01.max_implicit_residual);

fprintf(fid, 'S02 external-force height pass: %d\n', ...
    metrics.S02.pass);
fprintf(fid, '  Expected axle shift [N]: %.9f\n', ...
    metrics.S02.expected_axle_shift_N);
fprintf(fid, '  Measured front/rear shift [N]: %.9f / %.9f\n', ...
    metrics.S02.measured_front_shift_N, ...
    metrics.S02.measured_rear_shift_N);
fprintf(fid, '  Front/rear relative error: %.9e / %.9e\n\n', ...
    metrics.S02.front_shift_relative_error, ...
    metrics.S02.rear_shift_relative_error);

fprintf(fid, 'S03 hysteresis/steering chain pass: %d\n', ...
    metrics.S03.pass);
fprintf(fid, '  Hysteresis dynamics normalized RMSE: %.9e\n', ...
    metrics.S03.zh_dynamics_normalized_rmse);
fprintf(fid, '  Loop area [rad^2]: %.9e\n', ...
    metrics.S03.hysteresis_loop_area_rad2);
fprintf(fid, '  Final band excess [rad]: %.9e\n', ...
    metrics.S03.final_band_excess_rad);
fprintf(fid, '  Final actuator tracking error [rad]: %.9e\n\n', ...
    metrics.S03.final_actuator_tracking_error_rad);

fprintf(fid, 'S04 internal speed-PI pass: %d\n', metrics.S04.pass);
fprintf(fid, '  Raw/saturation algebra relative error: %.9e / %.9e\n', ...
    metrics.S04.max_raw_torque_relative_error, ...
    metrics.S04.max_saturation_relative_error);
fprintf(fid, '  xi dynamics normalized RMSE: %.9e\n', ...
    metrics.S04.xi_dynamics_normalized_rmse);
fprintf(fid, '  Saturated fraction: %.9f\n', ...
    metrics.S04.saturated_fraction);
fprintf(fid, '  Recovery ratio: %.9f\n', metrics.S04.recovery_ratio);
fprintf(fid, '  Valid fraction: %.9f\n', metrics.S04.valid_fraction);
fprintf(fid, '  Max implicit residual: %.9e\n\n', ...
    metrics.S04.max_implicit_residual);

fprintf(fid, ['Interpretation: this is an UNVALIDATED implementation ', ...
    'smoke test only. Passing does not validate real-harvester ', ...
    'parameters, high fidelity, or controller performance.\n']);
end
