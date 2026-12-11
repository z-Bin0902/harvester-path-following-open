function report = verify_plant_known_tire_and_actuator()
%VERIFY_PLANT_KNOWN_TIRE_AND_ACTUATOR Read-only G03 audit for the 18-state Plant-Known.
%
% Expectations were declared in G03 BEFORE this program was written. It only
% measures the existing plant_known_18state_sfun through an in-memory
% Simulink harness and compares against those declarations. It modifies no
% existing model, source file or result. Scope: Plant-Known only.
%
% Declared G03 checks:
%   TG1 longitudinal slip / four-wheel rotation: kappa is bounded through the
%       zero-speed regularization, drive gives front Fx>0 and a rearward
%       shift, rolling resistance opposes motion, low speed stays finite.
%   TG2 relaxation: a seeded lateral slip makes the effective slip angle rise
%       toward the instantaneous slip with a first-order lag, non-singular.
%   TG3/TG4 tire law + friction ellipse: the per-wheel Fx and Fy reconstructed
%       offline from the reported alpha_e, kappa and Fz reproduce the Plant
%       forces, |(Fx,Fy)|<=mu*Fz, and the Fiala curve is C1 at the slide angle.
%   TG5 fault latch: a friction dropout makes valid latch to 0 and stay 0
%       after friction recovers (option A).
%   TG6 steering lag deadband: inside the half-width band the command does
%       not move z_h; outside it moves toward the command (rate limited).
%
% Status: UNVALIDATED_SMOKE_TEST_ONLY. Passing confirms only that the
% implementation obeys the declared G03 equations; it does not validate
% parameters or fidelity.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
addpath(rootDir, srcDir);

if exist('plant_known_18state_sfun', 'file') ~= 2
    error('PFCS:G03DynamicsAudit:MissingSource', ...
        'src/plant_known_18state_sfun.m is required.');
end

runId = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
resultDir = fullfile(rootDir, 'results', 'g03_dynamics_audit', ...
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

% TG1 mild drive; TG3/TG4 reuse this maneuvering run.
tg1Input = constantInput((0:0.005:2).', fixture.v0 + 0.30, ...
    fixture.muX, fixture.muY);
tg1Input.u(:, 1) = -deg2rad(2.0);
tg1Run = simulateHarness(model, plant, tg1Input);

% Low speed stays finite and valid.
lowSpeedInput = constantInput((0:0.005:1).', 0.30, ...
    fixture.muX, fixture.muY);
lowSpeedPlant = plant;
lowSpeedPlant.x0(4) = 0.30;
lowSpeedPlant.x0(7:10) = 0.30 ./ plant.wheelRadius;
lowSpeedRun = simulateHarness(model, lowSpeedPlant, lowSpeedInput);

% TG2 seeded lateral slip.
tg2Plant = plant;
tg2Plant.x0(5) = 0.20;
tg2Input = constantInput((0:0.002:0.6).', fixture.v0, ...
    fixture.muX, fixture.muY);
tg2Run = simulateHarness(model, tg2Plant, tg2Input);

% TG5 friction dropout to exercise the latch.
tg5Time = (0:0.005:1).';
tg5Input = constantInput(tg5Time, fixture.v0, fixture.muX, fixture.muY);
dropout = tg5Time >= 0.5 & tg5Time < 0.6;
tg5Input.u(dropout, 8) = 1.0e-6;
tg5Input.u(dropout, 9) = 1.0e-6;
tg5Run = simulateHarness(model, plant, tg5Input);

% TG6 slow steering ramp from inside to outside the deadband.
tg6Time = (0:0.01:3).';
tg6Input = constantInput(tg6Time, fixture.v0, fixture.muX, fixture.muY);
tg6Input.u(:, 1) = -deg2rad(1.5) * (tg6Time / tg6Time(end));
tg6Run = simulateHarness(model, plant, tg6Input);

checks.TG1 = assessLongitudinal(tg1Run, lowSpeedRun, plant, idx);
checks.TG2 = assessRelaxation(tg2Run, plant, idx);
checks.TG34 = assessTireLaw(tg1Run, plant, idx);
checks.TG5 = assessFaultLatch(tg5Run, idx);
checks.TG6 = assessSteeringDeadband(tg6Run, plant, idx);
checks.overall_pass = checks.TG1.pass && checks.TG2.pass && ...
    checks.TG34.pass && checks.TG5.pass && checks.TG6.pass;

plotAudit(tg1Run, tg2Run, tg5Run, tg6Run, checks, idx, meta, ...
    fullfile(resultDir, 'G03_dynamics_audit.png'));

summaryPath = fullfile(resultDir, 'g03_dynamics_audit_summary.txt');
writeSummary(summaryPath, meta, checks);

matPath = fullfile(resultDir, 'g03_dynamics_audit_results.mat');
save(matPath, 'meta', 'checks', 'plant', 'fixture', ...
    'tg1Run', 'tg2Run', 'tg5Run', 'tg6Run', 'lowSpeedRun');

report.status = meta.status;
report.conclusion_allowed = meta.conclusion_allowed;
report.overall_pass = checks.overall_pass;
report.result_dir = string(resultDir);
report.summary_file = string(summaryPath);
report.results_file = string(matPath);
report.checks = checks;

fprintf('\nG03 dynamics audit: pass=%d\n', checks.overall_pass);
fprintf('Status: %s; conclusion_allowed=false\n', meta.status);
fprintf('Results: %s\n\n', resultDir);
end

function [p, fixture] = makeAuditPlant(PFCS)
p = PFCS.plant;
p.massModel.time = 0;
p.massModel.payload = p.massModel.payload(1);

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
meta.gate = "G03";
meta.scope = "Plant-Known only";
meta.parameter_source = "FRESH_SYNTHETIC_AUDIT_FIXTURE";
meta.plant_function = "plant_known_18state_sfun";
meta.failure_policy = "latched valid flag + frozen derivatives (option A)";
meta.steering_lag = "rate-limited command-shaping deadband (not backlash)";
meta.predictions_declared_before_run = true;
meta.reference_speed = fixture.v0;
meta.hysteresis_half_width_deg = rad2deg(plant.hysteresisHalfWidth);
meta.created = string(datetime('now', 'TimeZone', 'local'));
end

function idx = outputIndices()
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
idx.zh = 34;
idx.Tdrive = 36;
idx.lf = 39;
idx.lr = 40;
idx.front = [1 2];
idx.rear = [3 4];
end

function kappa = reconstructSlip(y, p, idx)
% Per-wheel longitudinal slip from the reported states and geometry.
n = size(y, 1);
kappa = zeros(n, 4);
tr = p.tr;
for k = 1:n
    lf = y(k, idx.lf);
    lr = y(k, idx.lr);
    delta = y(k, idx.delta);
    L = lf + lr;
    dRL = atan2(L*sin(delta), L*cos(delta) + 0.5*tr*sin(delta));
    dRR = atan2(L*sin(delta), L*cos(delta) - 0.5*tr*sin(delta));
    wheelAngle = [0; 0; dRL; dRR];
    wheelX = [lf; lf; -lr; -lr];
    wheelY = [p.tf/2; -p.tf/2; tr/2; -tr/2];
    vx = y(k, idx.vx);
    vy = y(k, idx.vy);
    r = y(k, idx.r);
    vix = vx - r*wheelY;
    viy = vy + r*wheelX;
    Vx = vix.*cos(wheelAngle) + viy.*sin(wheelAngle);
    omega = y(k, idx.omega).';
    denom = max([abs(Vx), abs(p.wheelRadius.*omega), ...
        p.vEps*ones(4, 1)], [], 2);
    kappa(k, :) = ((p.wheelRadius.*omega - Vx) ./ denom).';
end
end

function metrics = assessLongitudinal(driveRun, lowSpeedRun, p, idx)
kappa = reconstructSlip(driveRun.y, p, idx);
Fx = driveRun.y(:, idx.Fx);

metrics.max_abs_slip = max(abs(kappa), [], 'all');
metrics.slip_finite = all(isfinite(kappa), 'all');
metrics.max_front_longitudinal_force = max(max(Fx(:, idx.front)));
metrics.min_front_longitudinal_force = min(min(Fx(:, idx.front)));
metrics.max_rear_longitudinal_force = max(max(Fx(:, idx.rear)));
metrics.max_longitudinal_acceleration = max(driveRun.y(:, idx.ax));
metrics.drive_valid_fraction = mean(driveRun.y(:, idx.valid));
metrics.low_speed_valid_fraction = mean(lowSpeedRun.y(:, idx.valid));
metrics.low_speed_finite = all(isfinite(lowSpeedRun.y), 'all');

% The front axle is driven, so it produces positive traction while the
% target speed is above the initial speed; the front force starts at zero
% (matched wheel speed), so the peak drive force is checked, and the front
% force never meaningfully brakes. The non-driven rear force stays <=0
% (rolling resistance drag).
metrics.pass = metrics.slip_finite && ...
    metrics.max_abs_slip < 1.0 && ...
    metrics.max_front_longitudinal_force > 0 && ...
    metrics.min_front_longitudinal_force >= -1e-6 && ...
    metrics.max_rear_longitudinal_force <= 1e-6 && ...
    metrics.max_longitudinal_acceleration > 0 && ...
    metrics.drive_valid_fraction == 1 && ...
    metrics.low_speed_valid_fraction == 1 && ...
    metrics.low_speed_finite;
end

function metrics = assessRelaxation(run, ~, idx)
% Instantaneous front slip from the reported states; the effective slip must
% rise toward it with a lag, and stay finite.
vx = run.y(:, idx.vx);
vy = run.y(:, idx.vy);
r = run.y(:, idx.r);
lf = run.y(:, idx.lf);
alphaInstantFront = atan2(vy + lf.*r, vx);
alphaeFront = run.y(:, idx.alphae(1));

early = find(run.t >= 0.05, 1, 'first');
metrics.sample_time = run.t(early);
metrics.initial_effective_slip = alphaeFront(1);
metrics.early_effective_slip = alphaeFront(early);
metrics.early_instantaneous_slip = alphaInstantFront(early);
metrics.lag_positive = alphaeFront(early) > 0 && ...
    alphaeFront(early) < alphaInstantFront(early);
metrics.effective_slip_finite = all(isfinite(run.y(:, idx.alphae)), 'all');
metrics.valid_fraction = mean(run.y(:, idx.valid));

metrics.pass = abs(alphaeFront(1)) <= 1e-9 && ...
    alphaInstantFront(early) > 0 && ...
    metrics.lag_positive && ...
    metrics.effective_slip_finite && ...
    metrics.valid_fraction == 1;
end

function metrics = assessTireLaw(run, p, idx)
% Reconstruct Fx, Fy from alpha_e, kappa and Fz and compare to the Plant.
kappa = reconstructSlip(run.y, p, idx);
n = size(run.y, 1);
FxErr = zeros(n, 4);
FyErr = zeros(n, 4);
ellipseMax = 0;
for k = 1:n
    Fz = run.y(k, idx.Fz).';
    alphae = run.y(k, idx.alphae).';
    muX = run.u(k, 8);
    muY = run.u(k, 9);
    [FxRecon, FyRecon] = tireForces(alphae, kappa(k, :).', Fz, ...
        muX, muY, p);
    FxErr(k, :) = (FxRecon - run.y(k, idx.Fx).').';
    FyErr(k, :) = (FyRecon - run.y(k, idx.Fy).').';
    demand = sqrt((run.y(k, idx.Fx).'./(muX*Fz)).^2 + ...
        (run.y(k, idx.Fy).'./(muY*Fz)).^2);
    ellipseMax = max(ellipseMax, max(demand));
end
metrics.max_fx_reconstruction_error = max(abs(FxErr), [], 'all');
metrics.max_fy_reconstruction_error = max(abs(FyErr), [], 'all');
metrics.max_friction_utilization = ellipseMax;

% Fiala C1 continuity at the slide angle for a representative wheel/load.
Fz1 = run.y(1, idx.Fz(1));
K = -p.Calpha0(1) * (Fz1 / p.Fz0(1))^p.loadExponent;
cap = run.u(1, 9) * Fz1;
alphaSlide = atan(3*cap / K);
eps0 = 1e-6;
[fyLo] = fialaLateral(alphaSlide - eps0, K, cap);
[fyHi] = fialaLateral(alphaSlide + eps0, K, cap);
slopeLo = (fialaLateral(alphaSlide, K, cap) - ...
    fialaLateral(alphaSlide - eps0, K, cap)) / eps0;
metrics.slide_angle_deg = rad2deg(alphaSlide);
metrics.value_jump_at_slide = abs(fyHi - fyLo);
metrics.slope_at_slide = abs(slopeLo);
metrics.saturation_value_error = abs(fialaLateral(alphaSlide, K, cap) + cap);

metrics.pass = metrics.max_fx_reconstruction_error <= 1e-9 && ...
    metrics.max_fy_reconstruction_error <= 1e-9 && ...
    metrics.max_friction_utilization <= 1 + 1e-9 && ...
    metrics.value_jump_at_slide <= 1e-6 && ...
    metrics.slope_at_slide <= 1e-3 && ...
    metrics.saturation_value_error <= 1e-6;
end

function [Fx, Fy] = tireForces(alphae, kappa, Fz, muX, muY, p)
Fx = zeros(4, 1);
Fy = zeros(4, 1);
for i = 1:4
    K = -p.Calpha0(i) * (Fz(i) / p.Fz0(i))^p.loadExponent;
    aClamped = min(max(alphae(i), -p.alphaValidMax), p.alphaValidMax);
    cap = muY * Fz(i);
    Fy0 = fialaLateral(aClamped, K, cap);
    Fx0 = p.Ckappa(i) * kappa(i);
    demand = sqrt((Fx0 / (muX*Fz(i)))^2 + (Fy0 / (muY*Fz(i)))^2);
    scale = 1 / max(1, demand);
    Fx(i) = scale * Fx0;
    Fy(i) = scale * Fy0;
end
end

function Fy0 = fialaLateral(alpha, K, cap)
alphaSlide = atan(3*cap / K);
if abs(alpha) < alphaSlide
    t = tan(alpha);
    Fy0 = -K*t + K^2/(3*cap)*abs(t)*t - K^3/(27*cap^2)*t^3;
else
    Fy0 = -cap*sign(alpha);
end
end

function metrics = assessFaultLatch(run, idx)
valid = run.y(:, idx.valid);
beforeDropout = run.t < 0.49;
afterRecovery = run.t > 0.61;

metrics.valid_fraction_before = mean(valid(beforeDropout));
metrics.valid_fraction_after = mean(valid(afterRecovery));
metrics.min_friction_input = min(min(run.u(:, 8:9)));
metrics.latched_after_recovery = all(valid(afterRecovery) < 0.5);
metrics.never_recovers = ~any(diff(valid) > 0.5);

metrics.pass = metrics.valid_fraction_before == 1 && ...
    any(afterRecovery) && ...
    metrics.latched_after_recovery && ...
    metrics.never_recovers;
end

function metrics = assessSteeringDeadband(run, p, idx)
deltaCommand = run.u(:, 1);
zh = run.y(:, idx.zh);
band = p.hysteresisHalfWidth;
insideBand = abs(deltaCommand - zh) <= band + 1e-9;

metrics.half_width_deg = rad2deg(band);
metrics.max_zh_inside_band = max(abs(zh(insideBand)));
metrics.final_command_deg = rad2deg(deltaCommand(end));
metrics.final_zh_deg = rad2deg(zh(end));
metrics.zh_follows_outside = abs(zh(end)) > 0.5 * abs(deltaCommand(end));
metrics.valid_fraction = mean(run.y(:, idx.valid));

% While the command stays within the band of z_h the memory must not move,
% so z_h remains at its initial zero over that early phase.
earlyInside = insideBand & run.t < 0.5;
metrics.max_zh_early_inside = max(abs(zh(earlyInside)));

metrics.pass = metrics.max_zh_early_inside <= 1e-6 && ...
    metrics.zh_follows_outside && ...
    metrics.valid_fraction == 1;
end

function model = buildHarness(plant, fixture)
suffix = char(datetime('now', 'Format', 'HHmmssSSS'));
model = ['PFCS_G03DynamicsAudit_' suffix];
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
    error('PFCS:G03DynamicsAudit:OutputWidth', ...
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

function plotAudit(tg1, tg2, tg5, tg6, checks, idx, meta, filePath)
figure('Visible', 'off', 'Position', [100 100 1200 720]);

subplot(2, 3, 1);
plot(tg1.t, tg1.y(:, idx.Fx), 'LineWidth', 1.0);
grid on; xlabel('t [s]'); ylabel('F_x [N]');
title('TG1 drive longitudinal force');
legend({'FL', 'FR', 'RL', 'RR'}, 'Location', 'best');

subplot(2, 3, 2);
plot(tg2.t, rad2deg(tg2.y(:, idx.alphae)), 'LineWidth', 1.0);
grid on; xlabel('t [s]'); ylabel('\alpha_e [deg]');
title('TG2 effective slip relaxation');
legend({'FL', 'FR', 'RL', 'RR'}, 'Location', 'best');

subplot(2, 3, 3);
bar([checks.TG34.max_fx_reconstruction_error, ...
    checks.TG34.max_fy_reconstruction_error]);
set(gca, 'XTickLabel', {'F_x err', 'F_y err'});
grid on; ylabel('max abs error [N]');
title('TG3/4 tire-law reconstruction');

subplot(2, 3, 4);
plot(tg5.t, tg5.y(:, idx.valid), 'LineWidth', 1.4); hold on;
plot(tg5.t, min(tg5.u(:, 8), tg5.u(:, 9)), 'LineWidth', 1.0);
grid on; xlabel('t [s]'); ylim([-0.1 1.1]);
title('TG5 fault latch');
legend({'valid', '\mu input'}, 'Location', 'best');

subplot(2, 3, 5);
plot(tg6.t, rad2deg(tg6.u(:, 1)), 'LineWidth', 1.2); hold on;
plot(tg6.t, rad2deg(tg6.y(:, idx.zh)), 'LineWidth', 1.2);
grid on; xlabel('t [s]'); ylabel('[deg]');
title('TG6 steering lag deadband');
legend({'\delta_{cmd}', 'z_h'}, 'Location', 'best');

subplot(2, 3, 6);
plot(tg1.t, tg1.y(:, idx.Fy), 'LineWidth', 1.0);
grid on; xlabel('t [s]'); ylabel('F_y [N]');
title('TG1/3 lateral force');
legend({'FL', 'FR', 'RL', 'RR'}, 'Location', 'best');

sgtitle(sprintf('G03 dynamics audit (%s, conclusion_allowed=false)', ...
    meta.status), 'Interpreter', 'none');
exportgraphics(gcf, filePath, 'Resolution', 300);
close(gcf);
end

function writeSummary(path, meta, checks)
fid = fopen(path, 'w');
if fid < 0
    error('PFCS:G03DynamicsAudit:SummaryOpen', ...
        'Cannot open the audit summary path.');
end
cleaner = onCleanup(@() fclose(fid));

fprintf(fid, 'Gate: %s\n', meta.gate);
fprintf(fid, 'Scope: %s\n', meta.scope);
fprintf(fid, 'Status: %s\n', meta.status);
fprintf(fid, 'Conclusion allowed: %d\n', meta.conclusion_allowed);
fprintf(fid, 'Failure policy: %s\n', meta.failure_policy);
fprintf(fid, 'Steering lag: %s\n', meta.steering_lag);
fprintf(fid, 'Predictions declared before run: %d\n', ...
    meta.predictions_declared_before_run);
fprintf(fid, 'Overall pass: %d\n\n', checks.overall_pass);

writeBlock(fid, 'TG1 longitudinal slip / rotation', checks.TG1);
writeBlock(fid, 'TG2 relaxation', checks.TG2);
writeBlock(fid, 'TG3/TG4 tire law + friction ellipse', checks.TG34);
writeBlock(fid, 'TG5 fault latch', checks.TG5);
writeBlock(fid, 'TG6 steering lag deadband', checks.TG6);

fprintf(fid, ['\nInterpretation: this audit confirms only that the ' ...
    'implementation obeys the G03 equations declared before the run. It ' ...
    'does not validate parameters, fidelity or control performance.\n']);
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
