function report = verify_coordinate_and_force_signs()
%VERIFY_COORDINATE_AND_FORCE_SIGNS Read-only G01 sign and convention audit for Plant-Known.
%
% The expected signs were declared in G01 BEFORE this program was written.
% This program only measures the existing plant_known_18state_sfun through
% an in-memory Simulink harness and compares the measurement against those
% declarations. It modifies no existing model, source file or result.
%
% Scope: Plant-Known only. Plant-Unknown does not exist yet and shares no
% code with this audit.
%
% Declared G01 expectations:
%   TV1 straight       alpha=0, Fy=0, Fx=0, symmetric static loads, ax=ay=0
%   TV2 left turn      delta_cmd<0 -> r>0, vy<0, ay>0, right wheels loaded
%   TV3 right turn     delta_cmd>0 -> r<0, vy>0, ay<0, left wheels loaded
%                      and TV3 is the exact mirror of TV2
%   TV4 lateral slip   vy>0 -> alpha_e>0, Fy<0, ay<0, |vy| decays. Asserted
%                      over the FIRST CONTIGUOUS window in which the seeded
%                      lateral speed is still clearly positive. Revised
%                      2026-07-27: the previous non-contiguous mask also
%                      admitted the later oscillatory return of vy, which is
%                      no longer an "initial pure lateral slip" state, so
%                      the test was latently fragile and the G04-B tire
%                      parameters merely exposed it.
%   INV tire sign      Window-free strengthening added with that revision:
%                      across the FULL time span of TV2, TV3 and TV4, on
%                      every wheel, every sample whose |alpha_e| lies
%                      OUTSIDE a 0.05 deg deadband satisfies
%                      sign(Fy) = -sign(alpha_e). Deadband samples are
%                      excluded because a near-zero slip angle has no
%                      meaningful sign; the coverage fraction and the
%                      least-negative product are reported so the claim is
%                      not overstated as "all samples". Non-finite data
%                      fails the check explicitly rather than being dropped
%                      by the mask. This is the C_alpha<0 convention itself
%                      and is independent of any window choice, so narrowing
%                      TV4 cannot hide a genuine sign error.
%   TV5 pure drive     Tdrive>0 -> front Fx>0, ax>0, load shifts rearward
%
% Status: UNVALIDATED_SMOKE_TEST_ONLY. Passing confirms the implementation
% obeys the G01 sign conventions; it does not validate parameters against a
% real harvester.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
addpath(rootDir, srcDir);

if exist('plant_known_18state_sfun', 'file') ~= 2
    error('PFCS:G01SignAudit:MissingPlant', ...
        'src/plant_known_18state_sfun.m is required.');
end

runId = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
resultDir = fullfile(rootDir, 'results', 'g01_sign_audit', ...
    ['run_' runId]);
if ~exist(resultDir, 'dir')
    mkdir(resultDir);
end

PFCS = init_pfcs18_params();
[plant, fixture] = makeAuditPlant(PFCS);
model = buildHarness(plant, fixture);
modelCleanup = onCleanup(@() closeHarness(model));

idx = outputIndices();
meta = auditMeta(plant, fixture);

steerCommand = deg2rad(5);
lateralSeed = 0.20;
speedStep = 0.50;

% TV1: straight running from the matched-speed equilibrium.
tv1Input = constantInput((0:0.005:1).', fixture.v0, ...
    fixture.muX, fixture.muY);
tv1Run = simulateHarness(model, plant, tv1Input);
tv1 = assessStraight(tv1Run, plant, idx);

% TV2: negative rear steer must produce a left turn.
tv2Input = constantInput((0:0.005:3).', fixture.v0, ...
    fixture.muX, fixture.muY);
tv2Input.u(:, 1) = -steerCommand;
tv2Run = simulateHarness(model, plant, tv2Input);
tv2 = assessTurn(tv2Run, idx, +1);

% TV3: positive rear steer must produce a right turn.
tv3Input = tv2Input;
tv3Input.u(:, 1) = +steerCommand;
tv3Run = simulateHarness(model, plant, tv3Input);
tv3 = assessTurn(tv3Run, idx, -1);

% Mirror consistency between TV2 and TV3.
mirror = assessMirror(tv2Run, tv3Run, idx);

% TV4: pure lateral slip seeded through the initial condition.
plantLateral = plant;
plantLateral.x0(5) = lateralSeed;
tv4Input = constantInput((0:0.005:1).', fixture.v0, ...
    fixture.muX, fixture.muY);
tv4Run = simulateHarness(model, plantLateral, tv4Input);
tv4 = assessLateral(tv4Run, idx);

% TV5: pure drive through an internal speed-reference step.
tv5Input = constantInput((0:0.005:2).', fixture.v0 + speedStep, ...
    fixture.muX, fixture.muY);
tv5Run = simulateHarness(model, plant, tv5Input);
tv5 = assessDrive(tv5Run, plant, idx);

% Window-free sign invariant across every lateral manoeuvre.
invariant = assessTireSignInvariant({tv2Run, tv3Run, tv4Run}, idx);

checks.TV1 = tv1;
checks.TV2 = tv2;
checks.TV3 = tv3;
checks.MIRROR = mirror;
checks.TV4 = tv4;
checks.INVARIANT = invariant;
checks.TV5 = tv5;
checks.overall_pass = tv1.pass && tv2.pass && tv3.pass && ...
    mirror.pass && tv4.pass && invariant.pass && tv5.pass;

plotAudit(tv1Run, tv2Run, tv3Run, tv4Run, tv5Run, idx, meta, ...
    fullfile(resultDir, 'G01_sign_audit.png'));

summaryPath = fullfile(resultDir, 'g01_sign_audit_summary.txt');
writeSummary(summaryPath, meta, checks);

matPath = fullfile(resultDir, 'g01_sign_audit_results.mat');
save(matPath, 'meta', 'checks', 'plant', 'fixture', ...
    'tv1Run', 'tv2Run', 'tv3Run', 'tv4Run', 'tv5Run');

report.status = meta.status;
report.conclusion_allowed = meta.conclusion_allowed;
report.overall_pass = checks.overall_pass;
report.result_dir = string(resultDir);
report.summary_file = string(summaryPath);
report.results_file = string(matPath);
report.checks = checks;

fprintf('\nG01 sign audit: pass=%d\n', checks.overall_pass);
fprintf('Status: %s; conclusion_allowed=false\n', meta.status);
fprintf('Results: %s\n\n', resultDir);
end

function [p, fixture] = makeAuditPlant(PFCS)
% Freeze the mass schedule so the sign audit is not confounded by
% time-varying mass properties, then start from a matched-speed state.
p = PFCS.plant;
p = freezeMassModel(p, 1);

fixture.v0 = PFCS.mission.vx_ref;
fixture.muX = PFCS.environment.mu_x;
fixture.muY = PFCS.environment.mu_y;
fixture.note = "FRESH_SYNTHETIC_AUDIT_FIXTURE";

p.x0(:) = 0;
p.x0(4) = fixture.v0;
p.x0(7:10) = fixture.v0 ./ p.wheelRadius;
end

function meta = auditMeta(plant, fixture)
meta.status = "UNVALIDATED_SMOKE_TEST_ONLY";
meta.conclusion_allowed = false;
meta.gate = "G01";
meta.scope = "Plant-Known only";
meta.parameter_source = "FRESH_SYNTHETIC_AUDIT_FIXTURE";
meta.plant_function = "plant_known_18state_sfun";
meta.predictions_declared_before_run = true;
meta.reference_speed = fixture.v0;
meta.hysteresis_half_width_deg = rad2deg(plant.hysteresisHalfWidth);
meta.created = string(datetime('now', 'TimeZone', 'local'));
end

function idx = outputIndices()
idx.X = 1;
idx.Y = 2;
idx.psi = 3;
idx.vx = 4;
idx.vy = 5;
idx.r = 6;
idx.delta = 7;
idx.omega = 9:12;
idx.alphae = 13:16;
idx.Fz = 17:20;
idx.Fx = 21:24;
idx.Fy = 25:28;
idx.ax = 29;
idx.ay = 30;
idx.valid = 31;
idx.Tdrive = 36;
idx.m = 38;
idx.lf = 39;
idx.lr = 40;
idx.front = [1 2];
idx.rear = [3 4];
idx.left = [1 3];
idx.right = [2 4];
end

function metrics = assessStraight(run, p, idx)
% Instantaneous algebra at t=0 plus a one-second straight-running hold.
y0 = run.y(1, :);
Fz = y0(idx.Fz);
Fy = y0(idx.Fy);
Fx = y0(idx.Fx);

wheelbase = y0(idx.lf) + y0(idx.lr);
mass = y0(idx.m);
frontStatic = mass * p.g * y0(idx.lr) / (2 * wheelbase);
rearStatic = mass * p.g * y0(idx.lf) / (2 * wheelbase);

metrics.lateral_force_max = max(abs(Fy));
metrics.longitudinal_force_max = max(abs(Fx));
metrics.front_load_error = max(abs(Fz(idx.front) - frontStatic));
metrics.rear_load_error = max(abs(Fz(idx.rear) - rearStatic));
metrics.vertical_balance_error = abs(sum(Fz) - mass * p.g);
metrics.ax0 = y0(idx.ax);
metrics.ay0 = y0(idx.ay);
metrics.yaw_rate_max = max(abs(run.y(:, idx.r)));
metrics.lateral_speed_max = max(abs(run.y(:, idx.vy)));
metrics.valid_fraction = mean(run.y(:, idx.valid));

loadTolerance = 1e-6 * mass * p.g;
metrics.pass = metrics.lateral_force_max <= 1e-9 && ...
    metrics.longitudinal_force_max <= 1e-9 && ...
    metrics.front_load_error <= loadTolerance && ...
    metrics.rear_load_error <= loadTolerance && ...
    metrics.vertical_balance_error <= loadTolerance && ...
    abs(metrics.ax0) <= 1e-9 && abs(metrics.ay0) <= 1e-9 && ...
    metrics.yaw_rate_max <= 1e-6 && ...
    metrics.lateral_speed_max <= 1e-6 && ...
    metrics.valid_fraction == 1;
end

function metrics = assessTurn(run, idx, expectedYawSign)
% expectedYawSign is +1 for a left turn and -1 for a right turn.
final = run.y(end, :);
Fz = final(idx.Fz);

metrics.expected_yaw_sign = expectedYawSign;
metrics.steer_angle_deg = rad2deg(final(idx.delta));
metrics.yaw_rate = final(idx.r);
metrics.lateral_speed = final(idx.vy);
metrics.lateral_acceleration = final(idx.ay);
metrics.left_load = sum(Fz(idx.left));
metrics.right_load = sum(Fz(idx.right));
metrics.outer_minus_inner_load = expectedYawSign * ...
    (metrics.right_load - metrics.left_load);
metrics.valid_fraction = mean(run.y(:, idx.valid));

% A left turn (expectedYawSign=+1) must load the right-hand wheels.
metrics.pass = abs(final(idx.delta)) > deg2rad(0.5) && ...
    sign(metrics.yaw_rate) == expectedYawSign && ...
    sign(metrics.lateral_speed) == -expectedYawSign && ...
    sign(metrics.lateral_acceleration) == expectedYawSign && ...
    metrics.outer_minus_inner_load > 0 && ...
    metrics.valid_fraction == 1;
end

function metrics = assessMirror(leftRun, rightRun, idx)
% The two opposite steer commands must produce antisymmetric responses.
% Both runs use a variable-step solver, so they are first resampled onto a
% common uniform grid before the antisymmetry residuals are formed.
scale = @(v) max(max(abs(v(:))), eps);
commonTime = linspace(0, ...
    min(leftRun.t(end), rightRun.t(end)), 601).';

r2 = resampleRun(leftRun, commonTime, idx.r);
r3 = resampleRun(rightRun, commonTime, idx.r);
vy2 = resampleRun(leftRun, commonTime, idx.vy);
vy3 = resampleRun(rightRun, commonTime, idx.vy);
ay2 = resampleRun(leftRun, commonTime, idx.ay);
ay3 = resampleRun(rightRun, commonTime, idx.ay);
FzLeft = resampleRun(leftRun, commonTime, idx.Fz);
FzRight = resampleRun(rightRun, commonTime, idx.Fz);

metrics.sample_count = numel(commonTime);
metrics.yaw_rate_mirror_error = scale(r2 + r3) / scale(r2);
metrics.lateral_speed_mirror_error = scale(vy2 + vy3) / scale(vy2);
metrics.lateral_acceleration_mirror_error = ...
    scale(ay2 + ay3) / scale(ay2);

swap = [2 1 4 3];
metrics.wheel_load_mirror_error = ...
    scale(FzLeft - FzRight(:, swap)) / scale(FzLeft);

metrics.pass = metrics.yaw_rate_mirror_error <= 1e-6 && ...
    metrics.lateral_speed_mirror_error <= 1e-6 && ...
    metrics.lateral_acceleration_mirror_error <= 1e-6 && ...
    metrics.wheel_load_mirror_error <= 1e-6;
end

function values = resampleRun(run, queryTime, columns)
% Interpolate selected outputs onto a common grid. Duplicate solver time
% points are removed first so interp1 receives strictly increasing samples.
[uniqueTime, uniqueIndex] = unique(run.t, 'stable');
values = interp1(uniqueTime, run.y(uniqueIndex, columns), ...
    queryTime, 'linear', 'extrap');
end

function metrics = assessLateral(run, idx)
% Positive lateral speed must create positive slip angles and a restoring
% negative lateral force. The restoring transient crosses zero within a few
% relaxation lengths, so the sign relation is verified over the window in
% which the lateral speed is still clearly positive, instead of at one fixed
% instant. The declared G01 signs are unchanged.
%
% The window must be the FIRST CONTIGUOUS stretch (revised 2026-07-27). The
% earlier plain mask was non-contiguous: once the seeded slip has decayed,
% the coupled yaw/lateral modes bring vy back above the threshold, and those
% later samples are a different physical state (yaw-driven, not the seeded
% pure lateral slip) whose per-wheel slip signs need not match. Including
% them tested a premise the manoeuvre no longer satisfied. The window-free
% sign invariant in assessTireSignInvariant guarantees that this narrowing
% cannot mask a real sign error.
lateralSpeed = run.y(:, idx.vy);
initialLateralSpeed = lateralSpeed(1);
mask = run.t > 0 & lateralSpeed > 0.25*initialLateralSpeed;
window = firstContiguous(mask);

metrics.window_sample_count = sum(window);
metrics.mask_sample_count = sum(mask);
metrics.window_is_contiguous_subset = sum(window) <= sum(mask);
metrics.window_end_time = max(run.t(window));
metrics.initial_lateral_speed = initialLateralSpeed;
metrics.min_slip_angle = min(min(run.y(window, idx.alphae)));
metrics.max_lateral_force = max(max(run.y(window, idx.Fy)));
metrics.max_lateral_acceleration = max(run.y(window, idx.ay));
metrics.final_lateral_speed = lateralSpeed(end);
metrics.lateral_speed_decayed = ...
    abs(metrics.final_lateral_speed) < abs(initialLateralSpeed);
metrics.induced_yaw_rate = run.y(find(window, 1, 'last'), idx.r);
metrics.valid_fraction = mean(run.y(:, idx.valid));

metrics.pass = metrics.window_sample_count > 10 && ...
    metrics.min_slip_angle > 0 && ...
    metrics.max_lateral_force < 0 && ...
    metrics.max_lateral_acceleration < 0 && ...
    metrics.lateral_speed_decayed && ...
    metrics.valid_fraction == 1;
end

function window = firstContiguous(mask)
% First contiguous run of true values in a logical mask.
window = false(size(mask));
first = find(mask, 1, 'first');
if isempty(first)
    return;
end
stop = find(~mask(first:end), 1, 'first');
if isempty(stop)
    last = numel(mask);
else
    last = first + stop - 2;
end
window(first:last) = true;
end

function metrics = assessTireSignInvariant(runs, idx)
% Window-free invariant: the contract fixes C_alpha = dFy/dalpha < 0, so on
% every wheel and at every sample the lateral force must oppose the
% effective slip angle. Fiala saturation and the friction-ellipse scaling
% both preserve this sign, so no operating point is exempt.
%
% SCOPE, stated precisely: this covers every sample of every wheel in the
% supplied runs whose |alpha_e| lies OUTSIDE the deadband -- not "all
% samples". Inside the deadband the sign of a near-zero slip angle is
% numerically meaningless. The coverage fraction is reported so the claim
% can be read honestly, and a separate explicit finite guard is applied to
% the raw data first, because a NaN would otherwise be silently dropped by
% the deadband mask (NaN > x is false) and a NaN product would not compare
% as a violation either.
deadband = deg2rad(0.05);
violations = 0;
tested = 0;
totalWheelSamples = 0;
nonFinite = 0;
worstProduct = -inf;
perRunCoverage = zeros(1, numel(runs));
minWheelCoverage = 1;
for k = 1:numel(runs)
    run = runs{k};
    alphae = run.y(:, idx.alphae);
    Fy = run.y(:, idx.Fy);
    finiteMask = isfinite(alphae) & isfinite(Fy);
    nonFinite = nonFinite + sum(~finiteMask(:));
    totalWheelSamples = totalWheelSamples + numel(alphae);

    active = finiteMask & abs(alphae) > deadband;
    product = Fy .* alphae;
    tested = tested + sum(active(:));
    violations = violations + sum(product(active) >= 0);
    if any(active(:))
        worstProduct = max(worstProduct, max(product(active)));
    end
    perRunCoverage(k) = sum(active(:)) / numel(alphae);
    wheelCoverage = sum(active, 1) ./ size(active, 1);
    minWheelCoverage = min(minWheelCoverage, min(wheelCoverage));
end
if ~isfinite(worstProduct)
    worstProduct = NaN;
end
metrics.deadband_deg = rad2deg(deadband);
metrics.total_wheel_samples = totalWheelSamples;
metrics.samples_tested = tested;
metrics.samples_skipped_in_deadband = totalWheelSamples - tested - nonFinite;
metrics.coverage_fraction = tested / totalWheelSamples;
metrics.min_per_wheel_coverage = minWheelCoverage;
metrics.non_finite_samples = nonFinite;
metrics.sign_violations = violations;
% Least-negative valid product: the closest any tested sample came to
% violating the invariant. Initialized to -inf, never to 0, so an empty
% test set cannot masquerade as a perfect result.
metrics.worst_Fy_times_alpha = worstProduct;
metrics.pass = tested > 0 && violations == 0 && nonFinite == 0 && ...
    worstProduct < 0;
end

function metrics = assessDrive(run, p, idx)
% A speed-reference step must give positive drive torque, positive front
% longitudinal force, positive acceleration and a rearward load shift. The
% torque appears before the wheels have spun up, so the strongest-drive
% instant is used instead of the first torque sample. The declared G01
% signs are unchanged.
[~, sampleIndex] = max(run.y(:, idx.ax));
sample = run.y(sampleIndex, :);
Fz = sample(idx.Fz);
Fx = sample(idx.Fx);

wheelbase = sample(idx.lf) + sample(idx.lr);
mass = sample(idx.m);
frontStatic = mass * p.g * sample(idx.lr) / (2 * wheelbase);
rearStatic = mass * p.g * sample(idx.lf) / (2 * wheelbase);

metrics.sample_time = run.t(sampleIndex);
metrics.drive_torque = sample(idx.Tdrive);
metrics.min_front_longitudinal_force = min(Fx(idx.front));
metrics.max_rear_longitudinal_force = max(Fx(idx.rear));
metrics.longitudinal_acceleration = sample(idx.ax);
metrics.front_load_change = mean(Fz(idx.front)) - frontStatic;
metrics.rear_load_change = mean(Fz(idx.rear)) - rearStatic;
metrics.lateral_force_max = max(abs(sample(idx.Fy)));
metrics.yaw_rate_max = max(abs(run.y(:, idx.r)));
metrics.valid_fraction = mean(run.y(:, idx.valid));

metrics.pass = metrics.drive_torque > 0 && ...
    metrics.min_front_longitudinal_force > 0 && ...
    metrics.max_rear_longitudinal_force < 0 && ...
    metrics.longitudinal_acceleration > 0 && ...
    metrics.front_load_change < 0 && ...
    metrics.rear_load_change > 0 && ...
    metrics.lateral_force_max <= 1e-9 && ...
    metrics.yaw_rate_max <= 1e-6 && ...
    metrics.valid_fraction == 1;
end

function model = buildHarness(plant, fixture)
suffix = char(datetime('now', 'Format', 'HHmmssSSS'));
model = ['PFCS_G01SignAudit_' suffix];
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
    [model '/Audit Input'], ...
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
    [model '/Audit Output'], ...
    'VariableName', 'plant18_y', ...
    'SaveFormat', 'Structure With Time', ...
    'MaxDataPoints', 'inf', ...
    'Position', [585 105 735 145]);

add_line(model, 'Audit Input/1', ...
    'Plant Input Split/1', 'autorouting', 'on');
add_line(model, 'Plant Input Split/1', ...
    'Plant-Known 18-State/1', 'autorouting', 'on');
add_line(model, 'Plant Input Split/2', ...
    'Plant-Known 18-State/2', 'autorouting', 'on');
add_line(model, 'Plant-Known 18-State/1', ...
    'Audit Output/1', 'autorouting', 'on');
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
    error('PFCS:G01SignAudit:OutputWidth', ...
        'Expected 43 Plant outputs but observed %d.', size(y, 2));
end

run.t = t;
run.u = interp1(input.t, input.u, t, 'linear', 'extrap');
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

function plotAudit(tv1, tv2, tv3, tv4, tv5, idx, meta, filePath)
figure('Visible', 'off', 'Position', [100 100 1200 720]);

subplot(2, 3, 1);
plot(tv1.t, tv1.y(:, idx.Fz), 'LineWidth', 1.1);
grid on; xlabel('t [s]'); ylabel('F_z [N]');
title('TV1 straight: wheel loads');
legend({'FL', 'FR', 'RL', 'RR'}, 'Location', 'best');

subplot(2, 3, 2);
plot(tv2.t, rad2deg(tv2.y(:, idx.r)), 'LineWidth', 1.2); hold on;
plot(tv3.t, rad2deg(tv3.y(:, idx.r)), 'LineWidth', 1.2);
grid on; xlabel('t [s]'); ylabel('r [deg/s]');
title('TV2/TV3 yaw rate');
legend({'\delta_r<0 (left)', '\delta_r>0 (right)'}, 'Location', 'best');

subplot(2, 3, 3);
plot(tv2.t, tv2.y(:, idx.r) + tv3.y(:, idx.r), 'LineWidth', 1.2);
grid on; xlabel('t [s]'); ylabel('r_{TV2}+r_{TV3} [rad/s]');
title('Mirror residual');

subplot(2, 3, 4);
plot(tv4.t, tv4.y(:, idx.vy), 'LineWidth', 1.2); hold on;
plot(tv4.t, tv4.y(:, idx.ay), 'LineWidth', 1.2);
grid on; xlabel('t [s]');
title('TV4 lateral slip');
legend({'v_y [m/s]', 'a_y [m/s^2]'}, 'Location', 'best');

subplot(2, 3, 5);
plot(tv4.t, rad2deg(tv4.y(:, idx.alphae)), 'LineWidth', 1.1);
grid on; xlabel('t [s]'); ylabel('\alpha_e [deg]');
title('TV4 effective slip angles');
legend({'FL', 'FR', 'RL', 'RR'}, 'Location', 'best');

subplot(2, 3, 6);
plot(tv5.t, tv5.y(:, idx.Fx), 'LineWidth', 1.1);
grid on; xlabel('t [s]'); ylabel('F_x [N]');
title('TV5 drive: longitudinal forces');
legend({'FL', 'FR', 'RL', 'RR'}, 'Location', 'best');

sgtitle(sprintf('G01 sign audit (%s, conclusion_allowed=false)', ...
    meta.status), 'Interpreter', 'none');
exportgraphics(gcf, filePath, 'Resolution', 300);
close(gcf);
end

function writeSummary(path, meta, checks)
fid = fopen(path, 'w');
if fid < 0
    error('PFCS:G01SignAudit:SummaryOpen', ...
        'Cannot open the audit summary path.');
end
cleaner = onCleanup(@() fclose(fid));

fprintf(fid, 'Gate: %s\n', meta.gate);
fprintf(fid, 'Scope: %s\n', meta.scope);
fprintf(fid, 'Status: %s\n', meta.status);
fprintf(fid, 'Conclusion allowed: %d\n', meta.conclusion_allowed);
fprintf(fid, 'Predictions declared before run: %d\n', ...
    meta.predictions_declared_before_run);
fprintf(fid, 'Parameter source: %s\n', meta.parameter_source);
fprintf(fid, 'Reference speed [m/s]: %.6f\n', meta.reference_speed);
fprintf(fid, 'Hysteresis half width [deg]: %.6f\n', ...
    meta.hysteresis_half_width_deg);
fprintf(fid, 'Overall pass: %d\n\n', checks.overall_pass);

writeBlock(fid, 'TV1 straight', checks.TV1);
writeBlock(fid, 'TV2 left turn (delta_cmd<0)', checks.TV2);
writeBlock(fid, 'TV3 right turn (delta_cmd>0)', checks.TV3);
writeBlock(fid, 'TV2/TV3 mirror', checks.MIRROR);
writeBlock(fid, 'TV4 pure lateral slip (first contiguous window)', ...
    checks.TV4);
writeBlock(fid, 'INV tire sign invariant (window-free, TV2/TV3/TV4)', ...
    checks.INVARIANT);
writeBlock(fid, 'TV5 pure drive', checks.TV5);

fprintf(fid, ['\nInterpretation: this audit confirms only that the ' ...
    'implementation obeys the G01 sign conventions declared before ' ...
    'the run. It does not validate parameters, fidelity or control ' ...
    'performance.\n']);
end

function writeBlock(fid, name, metrics)
fprintf(fid, '%s pass: %d\n', name, metrics.pass);
fields = fieldnames(metrics);
for i = 1:numel(fields)
    field = fields{i};
    if strcmp(field, 'pass')
        continue;
    end
    value = metrics.(field);
    if isscalar(value) && isnumeric(value)
        fprintf(fid, '  %s: %.9g\n', field, value);
    elseif islogical(value)
        fprintf(fid, '  %s: %d\n', field, value);
    end
end
fprintf(fid, '\n');
end
