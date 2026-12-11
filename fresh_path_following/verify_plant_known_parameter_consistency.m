function report = verify_plant_known_parameter_consistency()
%VERIFY_PLANT_KNOWN_PARAMETER_CONSISTENCY Read-only consistency check of the derived parameters.
%
% Expectations were declared in the G04-B submission BEFORE this program was
% written. It reads init_pfcs18_params, recomputes in closed form the
% physical cross-checks that justify the PHYSICS_DERIVED_UNVALIDATED tire
% group, lambdaF, inertia and speed-loop values, and runs a step-refinement
% convergence test on an in-memory harness. It modifies no existing model,
% source file or result.
%
% Declared G04-B checks (revised 2026-07-27 after the first run exposed
% three false-green defects in this program; the parameters themselves were
% not changed):
%   PC1 normalized stiffness: |C_alpha|/Fz recovers the declared 4.0 (front)
%       and 3.2 (rear) 1/rad, every C_alpha is strictly negative, and
%       C_kappa/Fz recovers 5.0.
%   PC2 directional stability: the understeer gradient is mildly negative
%       (oversteer, as expected for a rear-steered harvester) and the
%       critical speed exceeds the 2 m/s working envelope by more than a
%       factor of 10, both empty and fully loaded. The loaded state is built
%       from an EXPLICIT full-payload mass model, never by indexing the
%       smoke fill schedule with a payload value used as a time.
%   PC3 Fiala consistency: the slide angle atan(3*mu_y*Fz/K) stays inside
%       the declared alphaValidMax on every wheel, empty and loaded (the
%       superseded placeholders violated this on the front axle). The
%       remaining margin is reported, and the friction level at which the
%       loaded rear wheel would reach the envelope is reported for G11.
%   PC4 longitudinal: peak slip mu_x/(C_kappa/Fz) lands inside the DECLARED
%       10-20% band for driven tires on soil (the band is not widened), and
%       rolling resistance consumes a plausible fraction of the available
%       tractive force. The longitudinal check uses mu_x, not mu_y.
%   PC5 inertia, load transfer and loop: the yaw radius of gyration and
%       dynamic index are in the plausible band; the loaded yaw inertia
%       matches an independent parallel-axis recomputation; the lambdaF
%       split reproduces the roll moment and keeps the minimum wheel load
%       above FzMin across the declared lateral-acceleration envelope; and
%       the speed-loop time constant is reported against the equivalent
%       translational mass INCLUDING the rotating wheel inertia.
%   PC6 numerical adequacy: the FULL trajectory of [X Y psi vx vy r delta
%       omega(4) alpha_e(4)], resampled onto a common grid, changes by less
%       than the declared tolerance between the nominal 0.01 s maximum step
%       and the 4x finer 0.0025 s run (compared directly, not transitively),
%       refinement is monotone, and every run stays valid with a bounded
%       implicit residual. This replaces the superseded and incorrect "time
%       constant exceeds the step by an order of magnitude" argument: with a
%       variable-step stiff solver the maximum step is only an upper bound,
%       so a ratio proves nothing.
%
% Status: UNVALIDATED. Passing confirms only that the derived parameters are
% mutually consistent, obey the declared physics and are numerically
% resolved; it is NOT a calibration against this machine and permits no
% fidelity claim.

rootDir = fileparts(mfilename('fullpath'));
addpath(rootDir, fullfile(rootDir, 'src'));

PFCS = init_pfcs18_params();
p = PFCS.plant;
mm = p.massModel;

% Empty and fully loaded mass states. The loaded state is defined by an
% explicit constant-payload model so it does not depend on the smoke fill
% schedule in any way.
empty = pfcs_mass_properties(mm, 0.0);
mmLoaded = mm;
mmLoaded.time = 0;
mmLoaded.payload = max(mm.payload);
loaded = pfcs_mass_properties(mmLoaded, 0.0);

muX = PFCS.environment.mu_x;
muY = PFCS.environment.mu_y;

checks.PC1 = assessNormalized(p);
checks.PC2 = assessStability(p, empty, loaded);
checks.PC3 = assessFiala(p, empty, loaded, muY);
checks.PC4 = assessLongitudinal(p, empty, muX);
checks.PC5 = assessInertiaAndLoop(p, mmLoaded, empty, loaded);
checks.PC6 = assessStepConvergence(PFCS);
checks.overall_pass = checks.PC1.pass && checks.PC2.pass && ...
    checks.PC3.pass && checks.PC4.pass && checks.PC5.pass && ...
    checks.PC6.pass;

report.status = "UNVALIDATED";
report.conclusion_allowed = false;
report.parameter_class = "PHYSICS_DERIVED_UNVALIDATED";
report.overall_pass = checks.overall_pass;
report.checks = checks;

printBlock('PC1 normalized stiffness', checks.PC1);
printBlock('PC2 stability / critical speed', checks.PC2);
printBlock('PC3 Fiala slide angle vs envelope', checks.PC3);
printBlock('PC4 longitudinal / rolling resistance', checks.PC4);
printBlock('PC5 inertia, load transfer and speed loop', checks.PC5);
printBlock('PC6 solver step convergence', checks.PC6);
fprintf('\nG04-B parameter check: pass=%d\n', checks.overall_pass);
fprintf(['Status: UNVALIDATED (PHYSICS_DERIVED); consistency only, ' ...
    'not a calibration.\n\n']);
end

function m = assessNormalized(p)
m.kappa_alpha_front = -p.Calpha0(1) / p.Fz0(1);
m.kappa_alpha_rear = -p.Calpha0(3) / p.Fz0(3);
m.kappa_longitudinal_front = p.Ckappa(1) / p.Fz0(1);
m.kappa_longitudinal_rear = p.Ckappa(3) / p.Fz0(3);
m.all_calpha_negative = all(p.Calpha0 < 0);
m.pass = m.all_calpha_negative && ...
    abs(m.kappa_alpha_front - 4.0) < 1e-9 && ...
    abs(m.kappa_alpha_rear - 3.2) < 1e-9 && ...
    abs(m.kappa_longitudinal_front - 5.0) < 1e-9 && ...
    abs(m.kappa_longitudinal_rear - 5.0) < 1e-9;
end

function m = assessStability(p, empty, loaded)
[m.critical_speed_empty, m.understeer_empty] = criticalSpeed(p, empty);
[m.critical_speed_loaded, m.understeer_loaded] = criticalSpeed(p, loaded);
m.loaded_mass_kg = loaded.m;
m.loaded_cg_from_rear_m = loaded.lr;
m.working_speed_max = 2.0;
m.margin_factor_empty = m.critical_speed_empty / m.working_speed_max;
m.margin_factor_loaded = m.critical_speed_loaded / m.working_speed_max;
% Oversteer is the expected, honest outcome for a rear-steered harvester
% with small heavily loaded steer wheels; what must hold is a large speed
% margin over the working envelope.
m.pass = m.understeer_empty < 0 && m.understeer_loaded < 0 && ...
    m.margin_factor_empty > 10 && m.margin_factor_loaded > 10;
end

function [vCrit, kUs] = criticalSpeed(p, props)
Wf = props.m * p.g * props.lr / (props.lf + props.lr);
Wr = props.m * p.g * props.lf / (props.lf + props.lr);
Cf = 2 * axleStiffness(p, 1, Wf / 2);
Cr = 2 * axleStiffness(p, 3, Wr / 2);
kUs = Wf / Cf - Wr / Cr;
if kUs < 0
    vCrit = sqrt(p.g * (props.lf + props.lr) / (-kUs));
else
    vCrit = inf;
end
end

function C = axleStiffness(p, idx, Fz)
C = -p.Calpha0(idx) * (Fz / p.Fz0(idx))^p.loadExponent;
end

function m = assessFiala(p, empty, loaded, muY)
m.slide_angle_front_empty_deg = slideAngle(p, 1, ...
    wheelLoad(p, empty, 'front'), muY);
m.slide_angle_rear_empty_deg = slideAngle(p, 3, ...
    wheelLoad(p, empty, 'rear'), muY);
m.slide_angle_front_loaded_deg = slideAngle(p, 1, ...
    wheelLoad(p, loaded, 'front'), muY);
m.slide_angle_rear_loaded_deg = slideAngle(p, 3, ...
    wheelLoad(p, loaded, 'rear'), muY);
m.alpha_valid_max_deg = rad2deg(p.alphaValidMax);
angles = [m.slide_angle_front_empty_deg, m.slide_angle_rear_empty_deg, ...
    m.slide_angle_front_loaded_deg, m.slide_angle_rear_loaded_deg];
m.max_slide_angle_deg = max(angles);
m.margin_deg = m.alpha_valid_max_deg - m.max_slide_angle_deg;
% The slide angle grows with friction, so report the mu at which the worst
% wheel would reach the declared envelope. G11 must not silently pick a
% friction scenario above this without deciding how the truncation is
% handled (see the G04-B note in THEORY_GATES).
FzLoadedRear = wheelLoad(p, loaded, 'rear');
KLoadedRear = axleStiffness(p, 3, FzLoadedRear);
m.mu_at_envelope_loaded_rear = tan(p.alphaValidMax) * KLoadedRear / ...
    (3 * FzLoadedRear);
m.pass = m.max_slide_angle_deg <= m.alpha_valid_max_deg;
end

function Fz = wheelLoad(p, props, axle)
L = props.lf + props.lr;
if strcmp(axle, 'front')
    Fz = props.m * p.g * props.lr / L / 2;
else
    Fz = props.m * p.g * props.lf / L / 2;
end
end

function deg = slideAngle(p, idx, Fz, muY)
K = axleStiffness(p, idx, Fz);
deg = rad2deg(atan(3 * muY * Fz / K));
end

function m = assessLongitudinal(p, empty, muX)
% Longitudinal peak slip is set by the LONGITUDINAL friction coefficient.
m.mu_x_used = muX;
m.peak_slip_front = muX / (p.Ckappa(1) / p.Fz0(1));
m.peak_slip_rear = muX / (p.Ckappa(3) / p.Fz0(3));
m.rolling_resistance_N = p.cRr * empty.m * p.g;
% The usable tractive force is the SMALLER of the torque limit and what the
% driven axle can transmit through friction; the torque limit alone
% overstates it (25.33 kN vs 23.23 kN here) and flatters the fraction.
m.torque_limited_force_N = p.driveTorqueMax / p.wheelRadius(1);
m.friction_limited_force_N = muX * 2 * p.Fz0(1);
m.max_tractive_force_N = min(m.torque_limited_force_N, ...
    m.friction_limited_force_N);
m.resistance_fraction = m.rolling_resistance_N / m.max_tractive_force_N;
m.rolling_power_kW_at_1p25 = m.rolling_resistance_N * 1.25 / 1000;
% The declared band is 10-20%; it is applied as declared and not widened.
m.declared_peak_slip_band = [0.10, 0.20];
inBand = @(s) s >= 0.10 && s <= 0.20;
m.pass = inBand(m.peak_slip_front) && inBand(m.peak_slip_rear) && ...
    m.resistance_fraction > 0.05 && m.resistance_fraction < 0.45;
end

function m = assessInertiaAndLoop(p, mmLoaded, empty, loaded)
m.yaw_radius_of_gyration = sqrt(empty.Iz / empty.m);
m.dynamic_index = empty.Iz / (empty.m * empty.lf * empty.lr);
m.dynamic_index_loaded = loaded.Iz / (loaded.m * loaded.lf * loaded.lr);

% Independent parallel-axis recomputation of the loaded yaw inertia from
% the primitive mass model, so loadIzPerMass is actually exercised.
mc = mmLoaded.chassisMass;
mp = mmLoaded.payload;
xc = mmLoaded.chassisX;
xp = mmLoaded.loadX;
xCg = (mc * xc + mp * xp) / (mc + mp);
IzIndependent = mmLoaded.chassisIz + mc * (xc - xCg)^2 + ...
    mmLoaded.loadIzPerMass * mp + mp * (xp - xCg)^2;
m.loaded_Iz_model = loaded.Iz;
m.loaded_Iz_independent = IzIndependent;
m.loaded_Iz_rel_error = abs(loaded.Iz - IzIndependent) / IzIndependent;

% lambdaF consequence: the split must reproduce the roll moment exactly and
% must not drive any wheel load below FzMin across the declared lateral
% acceleration envelope. lambdaF itself is an assumption and cannot be
% verified here; only its consequences are checked.
ayMax = p.ayValidMax;
rollMoment = loaded.m * ayMax * loaded.hG;
frontTransfer = p.lambdaF * rollMoment / p.tf;
rearTransfer = (1 - p.lambdaF) * rollMoment / p.tr;
m.lambda_f = p.lambdaF;
m.roll_moment_closure_error = abs(frontTransfer * p.tf + ...
    rearTransfer * p.tr - rollMoment) / rollMoment;
frontStatic = loaded.m * p.g * loaded.lr / (loaded.lf + loaded.lr) / 2;
rearStatic = loaded.m * p.g * loaded.lf / (loaded.lf + loaded.lr) / 2;
m.min_wheel_load_at_ay_max_N = min(frontStatic - frontTransfer, ...
    rearStatic - rearTransfer);
m.FzMin_N = p.FzMin;

% Speed-loop time constant against the EQUIVALENT translational mass, which
% includes the rotating wheel inertia reflected through the rolling radii.
% The G04-B design target of 1.0 s used the translational mass only; the
% honest value is ~10% slower and is reported as such.
designMass = 9000;
m.equivalent_rotating_mass_kg = sum(p.wheelInertia ./ p.wheelRadius.^2);
m.equivalent_mass_kg = designMass + m.equivalent_rotating_mass_kg;
m.speed_loop_tau_translational_s = designMass * p.wheelRadius(1) / ...
    p.speedKp;
m.speed_loop_tau_s = m.equivalent_mass_kg * p.wheelRadius(1) / p.speedKp;
m.speed_loop_Ti_s = p.speedKp / p.speedKi;

% Wheel-spin time constants are reported for information only. Numerical
% adequacy is established by the PC6 refinement test, NOT by comparing
% these against the maximum solver step.
vx = 1.25;
m.wheel_tau_front_ms = 1e3 * p.wheelInertia(1) * vx / ...
    (p.wheelRadius(1)^2 * p.Ckappa(1));
m.wheel_tau_rear_ms = 1e3 * p.wheelInertia(3) * vx / ...
    (p.wheelRadius(3)^2 * p.Ckappa(3));

m.pass = m.dynamic_index > 1.0 && m.dynamic_index < 1.8 && ...
    m.dynamic_index_loaded > 1.0 && m.dynamic_index_loaded < 1.8 && ...
    m.loaded_Iz_rel_error < 1e-9 && ...
    m.roll_moment_closure_error < 1e-12 && ...
    m.min_wheel_load_at_ay_max_N > p.FzMin && ...
    m.speed_loop_tau_s > 1.0 && m.speed_loop_tau_s < 1.2 && ...
    abs(m.speed_loop_Ti_s - 3.0) < 0.05;
end

function m = assessStepConvergence(PFCS)
% Refine the maximum solver step and confirm the trajectory is converged at
% the nominal setting. This is the numerical-adequacy argument; a ratio of
% time constant to maximum step proves nothing for a variable-step solver.
%
% The comparison is over the FULL trajectory of every state that the stiff
% wheel/relaxation dynamics act on, not the final value of a subset: final
% values alone can agree while the transient differs. The declared signal
% set is [X Y psi vx vy r delta omega(4) alpha_e(4)], resampled onto a
% common grid, and the nominal step is compared DIRECTLY against the finest
% one. The Plant validity flag and implicit residual are checked on every
% run as well, so a "converged" verdict cannot come from runs that were
% quietly invalid.
plant = PFCS.plant;
plant.massModel.time = 0;
plant.massModel.payload = plant.massModel.payload(1);
v0 = PFCS.mission.vx_ref;
plant.x0(:) = 0;
plant.x0(4) = v0;
plant.x0(7:10) = v0 ./ plant.wheelRadius;

tEnd = 3.0;
maxSteps = [0.01, 0.005, 0.0025];
sigIdx = [1 2 3 4 5 6 7 9 10 11 12 13 14 15 16];
validIdx = 31;
residIdx = 32;

model = buildHarness(plant, PFCS);
cleaner = onCleanup(@() closeHarness(model));

tGrid = (0:0.005:tEnd).';
resampled = cell(1, numel(maxSteps));
minValid = zeros(1, numel(maxSteps));
maxResidual = zeros(1, numel(maxSteps));
for k = 1:numel(maxSteps)
    [t, y] = simulateHarness(model, tEnd, maxSteps(k));
    [tu, iu] = unique(t, 'stable');
    resampled{k} = interp1(tu, y(iu, sigIdx), tGrid, 'linear');
    minValid(k) = min(y(:, validIdx));
    maxResidual(k) = max(abs(y(:, residIdx)));
end

reference = resampled{end};
% Per-signal normalization, floored so that signals which stay near zero are
% compared on an absolute 1e-3 basis instead of amplifying noise.
scale = max(max(abs(reference), [], 1), 1e-3);
deviation = @(A) max(max(abs(A - reference) ./ scale));

m.max_step_nominal_s = maxSteps(1);
m.max_step_finest_s = maxSteps(end);
m.signals_compared = numel(sigIdx);
m.grid_samples = numel(tGrid);
m.rel_dev_nominal_vs_finest = deviation(resampled{1});
m.rel_dev_half_vs_finest = deviation(resampled{2});
m.declared_tolerance = 1e-3;
m.min_valid_flag = min(minValid);
m.max_implicit_residual = max(maxResidual);
m.implicit_tolerance = plant.implicitTolerance;
m.all_finite = all(isfinite([resampled{1}(:); resampled{2}(:); ...
    resampled{3}(:)]));

% Converged means: the nominal step already agrees with the finest one
% inside the declared tolerance over the whole trajectory, refinement is
% monotone, and every run stayed valid with a bounded implicit residual.
m.pass = m.rel_dev_nominal_vs_finest < m.declared_tolerance && ...
    m.rel_dev_half_vs_finest <= m.rel_dev_nominal_vs_finest + 1e-12 && ...
    m.min_valid_flag == 1 && ...
    m.max_implicit_residual <= m.implicit_tolerance && ...
    m.all_finite;
end

function model = buildHarness(plant, PFCS)
suffix = char(datetime('now', 'Format', 'HHmmssSSS'));
model = ['PFCS_G04BStepCheck_' suffix];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);

% Every variable the blocks reference must exist in the model workspace
% BEFORE the referencing block is added: add_block evaluates the parameter
% immediately, so assigning them later aborts the build.
mw = get_param(model, 'ModelWorkspace');
assignin(mw, 'g04b_plant', plant);
% A small constant steer plus the nominal speed request exercises the
% lateral, tire-relaxation and wheel-spin dynamics together.
assignin(mw, 'g04b_steer', -deg2rad(2.0));
assignin(mw, 'g04b_exog', [PFCS.mission.vx_ref; 0; 0; 0; 0; 0; ...
    PFCS.environment.mu_x; PFCS.environment.mu_y]);

set_param(model, 'SolverType', 'Variable-step', 'Solver', 'ode23t', ...
    'RelTol', '1e-6', 'AbsTol', '1e-8', ...
    'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'off');

add_block('simulink/Sources/Constant', [model '/Steer'], ...
    'Value', 'g04b_steer', 'Position', [80 100 200 130]);
add_block('simulink/Sources/Constant', [model '/Exog'], ...
    'Value', 'g04b_exog', 'Position', [80 180 200 210]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/Plant'], 'FunctionName', 'plant_known_18state_sfun', ...
    'Parameters', 'g04b_plant', 'Position', [300 100 500 210]);
add_block('simulink/Sinks/To Workspace', [model '/Out'], ...
    'VariableName', 'g04b_y', 'SaveFormat', 'Structure With Time', ...
    'MaxDataPoints', 'inf', 'Position', [580 130 720 170]);

add_line(model, 'Steer/1', 'Plant/1', 'autorouting', 'on');
add_line(model, 'Exog/1', 'Plant/2', 'autorouting', 'on');
add_line(model, 'Plant/1', 'Out/1', 'autorouting', 'on');
end

function closeHarness(model)
% The temporary model is always dirty by construction, so clear the flag
% before closing; otherwise the close is refused and the model leaks into
% the next run under a stale name.
if bdIsLoaded(model)
    try
        set_param(model, 'Dirty', 'off');
    catch
        % Clearing the flag is best-effort; the discard below still runs.
    end
    close_system(model, 0);
end
end

function [t, y] = simulateHarness(model, tEnd, maxStep)
simIn = Simulink.SimulationInput(model);
simIn = simIn.setModelParameter('StopTime', num2str(tEnd, '%.15g'));
simIn = simIn.setModelParameter('MaxStep', num2str(maxStep, '%.15g'));
simOut = sim(simIn);

raw = simOut.get('g04b_y');
t = raw.time(:);
y = squeeze(raw.signals.values);
if size(y, 1) ~= numel(t)
    y = y.';
end
end

function printBlock(name, metrics)
fprintf('\n%s: pass=%d\n', name, metrics.pass);
fields = fieldnames(metrics);
for i = 1:numel(fields)
    if strcmp(fields{i}, 'pass')
        continue;
    end
    value = metrics.(fields{i});
    if isscalar(value) && isnumeric(value)
        fprintf('  %s: %.6g\n', fields{i}, value);
    elseif isscalar(value) && islogical(value)
        fprintf('  %s: %d\n', fields{i}, value);
    elseif isnumeric(value) && numel(value) <= 4
        fprintf('  %s: [%s]\n', fields{i}, ...
            strjoin(compose('%.6g', value), ' '));
    end
end
end
