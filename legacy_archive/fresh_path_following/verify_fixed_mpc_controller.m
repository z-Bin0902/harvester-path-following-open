function report = verify_fixed_mpc_controller()
%VERIFY_FIXED_MPC_CONTROLLER Audit for the shared controller core.
%
% Expectations were declared in the G08 theory submission BEFORE this
% program and the controller_* / *_sfun sources were written. It exercises
% the controller core, its prediction model and the rebuilt closed loop,
% and compares against those declarations. It modifies no existing model,
% source file or result. Scope: controller_core + Plant-Known closed loop.
%
% Declared G08 checks:
%   CV1 model signs / steady state: the continuous controller model obeys
%       the G01 anchor (delta > 0 -> r < 0), the theta0 components are all
%       negative (C_alpha < 0), and the affine model reproduced by
%       controller_linearize matches controller_nl_dynamics at the
%       operating point to central-difference precision; on a constant
%       curvature the equilibrium steer sign is right for a right turn.
%   CV2 discretization: the exact ZOH controller_discretize matches a dense
%       ODE rollout of the affine model over one tick to < 1e-8, and the
%       augmented-exponential affine term matches the analytic integral.
%   CV3 QP construction: the condensed prediction (Phi, Gu, c0) reproduces a
%       direct time-varying rollout to machine precision; the returned QP
%       solution satisfies the complete KKT conditions (stationarity,
%       primal/dual feasibility and complementarity);
%       and the continuous controller RHS is exactly affine in theta at a
%       fixed operating point (midpoint test), the property G10 reuses to
%       build its parameter-affine prediction by per-step linearization
%       (the exact-ZOH condensed form itself is NOT affine in theta because
%       the matrix exponential is nonlinear -- affinity lives at the RHS).
%   CV4 hard switch: the mode flag depends only on the reference-curvature
%       preview through kappaSwitch/lookahead, is identical for two
%       different feedback/theta arguments on the same path window, and the
%       warm-started plan stays finite across a switch.
%   CV5 closed loop: the rebuilt Plant-Known + G07 sensor + G06 reference +
%       Fixed controller loop runs on a straight line, a right turn
%       R = 5.2 m and an S-bend under SENS-IDEAL-SYNC and SENS-NOISY-SYNC
%       with no constraint violation, 100% solve success, the MPC share of
%       the real-time budget met (70 ms under runtime profile
%       E2E100_MHE20_MPC70_OH10, NOT the earlier single 100 ms limit),
%       the declared smoke tolerances met on the straight line,
%       and a structural Truth-leakage check: no Plant/Truth signal reaches
%       any controller input port (the controller sees only the SensorBus).
%
% Passing CV1-CV5 upgrades the G08 implementation to VERIFIED under the
% user-approved solver profile. The audit reports whatever weight status
% controller_config declares (PROPOSED_INITIAL before the tuning protocol,
% FROZEN_AFTER_TUNING_SET after it); no controller-performance comparison
% conclusion is permitted from this audit under either status.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
addpath(rootDir, srcDir);

required = {'controller_config', 'fixed_baseline_nominal_model', ...
    'controller_nl_dynamics', 'controller_linearize', ...
    'controller_discretize', 'controller_qp', 'controller_core_step', ...
    'controller_terminal_weight', 'controller_warm_start', ...
    'controller_qp_snapshot_log', ...
    'controller_preprocess', 'sensor_sfun', 'controller_sfun', ...
    'plant_known_18state_sfun', 'reference_path_library', ...
    'sensor_config'};
for i = 1:numel(required)
    if exist(required{i}, 'file') ~= 2
        error('PFCS:G08ControllerAudit:MissingSource', ...
            'src/%s.m is required.', required{i});
    end
end

runId = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
resultDir = fullfile(rootDir, 'results', 'g08_controller_audit', ...
    ['run_' runId]);
if ~exist(resultDir, 'dir')
    mkdir(resultDir);
end

PFCS = init_pfcs18_params();
ccfg = controller_config();
ccfg.captureQpSnapshots = true;
nom = fixed_baseline_nominal_model(PFCS);
meta = auditMeta(ccfg, nom);

checks.CV1 = assessModelSigns(nom, ccfg);
checks.CV2 = assessDiscretization(nom, ccfg);
checks.CV3 = assessQpConstruction(nom, ccfg);
checks.CV4 = assessHardSwitch(nom, ccfg);
[checks.CV5, cv5Data] = assessClosedLoop(PFCS, ccfg, nom);
checks.overall_pass = checks.CV1.pass && checks.CV2.pass && ...
    checks.CV3.pass && checks.CV4.pass && checks.CV5.pass;
if checks.overall_pass
    meta.status = "VERIFIED";
else
    meta.status = "IMPLEMENTED_UNVERIFIED";
end

plotAudit(cv5Data, meta, fullfile(resultDir, 'G08_controller_audit.png'));

summaryPath = fullfile(resultDir, 'g08_controller_audit_summary.txt');
writeSummary(summaryPath, meta, checks, cv5Data);
matPath = fullfile(resultDir, 'g08_controller_audit_results.mat');
save(matPath, 'meta', 'checks', 'cv5Data', 'ccfg', 'nom');

report.status = meta.status;
report.conclusion_allowed = meta.conclusion_allowed;
report.overall_pass = checks.overall_pass;
report.result_dir = string(resultDir);
report.summary_file = string(summaryPath);
report.results_file = string(matPath);
report.checks = checks;

fprintf('\nG08 controller audit: pass=%d\n', checks.overall_pass);
fprintf('Status: %s; conclusion_allowed=false\n', meta.status);
fprintf('Results: %s\n\n', resultDir);
end

function meta = auditMeta(ccfg, nom)
meta.status = "IMPLEMENTED_UNVERIFIED";
meta.conclusion_allowed = false;
meta.gate = "G08";
meta.scope = "controller_core + Plant-Known closed loop";
meta.parameter_source = ccfg.meta.parameter_source;
meta.weight_status = ccfg.meta.weight_status;
meta.theta0 = nom.modelGain(:).';
meta.command_limit_deg = rad2deg(ccfg.uMax);
meta.rate_limit_deg_s = rad2deg(ccfg.rateMax);
meta.physical_delta_limit_deg = rad2deg(ccfg.deltaSoftMax);
meta.Np = ccfg.Np;
meta.budget_s = ccfg.budgetSeconds;
meta.solver_profile_id = ccfg.solverProfileId;
% Runtime budget profile is versioned separately from the solver profile so
% that evidence from the earlier single 100 ms MPC limit cannot be confused
% with evidence from the MHE/MPC/overhead split.
meta.runtime_profile_id = ccfg.runtimeProfileId;
meta.budget_end_to_end_s = ccfg.budgetSplit.endToEnd;
meta.budget_mhe_s = ccfg.budgetSplit.mhe;
meta.budget_mpc_s = ccfg.budgetSplit.mpc;
meta.budget_overhead_s = ccfg.budgetSplit.overhead;
meta.solver_algorithm = ccfg.solverAlgorithm;
meta.solver_max_iterations = ccfg.solverMaxIterations;
meta.solver_optimality_tolerance = ccfg.solverOptimalityTolerance;
meta.solver_constraint_tolerance = ccfg.solverConstraintTolerance;
meta.solver_step_tolerance = ccfg.solverStepTolerance;
meta.solver_objective_limit = ccfg.solverObjectiveLimit;
meta.warm_start_rule_id = ccfg.warmStartRuleId;
meta.cold_start_rule_id = ccfg.coldStartRuleId;
meta.iteration_limit_policy_id = ccfg.iterationLimitPolicyId;
meta.full_constraint_row_count = 2 * ccfg.Nc + 6 * ccfg.Np;
meta.fallback_rule = ccfg.fallbackRuleId;
meta.matlab_version = string(version);
optimVersion = ver('optim');
if isempty(optimVersion)
    meta.optimization_toolbox_version = "";
else
    meta.optimization_toolbox_version = string(optimVersion.Version);
end
meta.expected_trajectory_change = ...
    "ACTIVE_SET_TRUE_SOLVES_REPLACE_10_PRIOR_IP_FALLBACK_TICKS";
meta.predictions_declared_before_run = true;
meta.created = string(datetime('now', 'TimeZone', 'local'));
end

function metrics = assessModelSigns(nom, ccfg)
vx = 1.25;
theta = nom.modelGain;

% Right-steer anchor: delta > 0 yaws right (r_dot < 0) from rest.
x = [0; 0; 0; 0; deg2rad(10); 0];
f = controller_nl_dynamics(x, deg2rad(10), 0, theta, vx, nom, ccfg);
metrics.rdot_at_right_steer = f(4);
metrics.right_turn_sign_ok = f(4) < 0;
metrics.theta_all_negative = all(theta < 0);

% Affine reconstruction accuracy at a nonzero operating point.
xOp = [0.2; deg2rad(3); 0.05; 0.08; deg2rad(6); deg2rad(2)];
uOp = deg2rad(5);
kappa = 0.05;
[A, B, w] = controller_linearize(xOp, uOp, kappa, theta, vx, nom, ccfg);
recon = A * xOp + B * uOp + w;
fOp = controller_nl_dynamics(xOp, uOp, kappa, theta, vx, nom, ccfg);
metrics.affine_reconstruction_error = max(abs(recon - fOp));

% Perturbed affine model vs nonlinear (central-difference consistency).
dx = [0.01; deg2rad(0.5); 0.01; 0.01; deg2rad(0.5); deg2rad(0.2)];
fLin = fOp + A * dx + B * 0;
fNl = controller_nl_dynamics(xOp + dx, uOp, kappa, theta, vx, nom, ccfg);
metrics.linearization_consistency = max(abs(fLin - fNl));

% Steady cornering on the tightest formal curve (right turn -> kappa < 0),
% cross-checked against the low-speed kinematic steer. Per the user
% decision A (2026-07-25) the formal radius is the REFERENCE PATH radius,
% i.e. the trajectory of the header control point, so the instantaneous
% centre sits at dICR = sqrt(R^2 - lcp^2) from the front axle (lcp is the
% control point's offset ahead of the front axle) and the kinematic steer
% is atan(L/dICR) ~ 30.1 deg at the 5.2 m limit -- NOT atan(L/R), which
% would be the front-axle-radius reading.
kappaR = -1 / 5.2;
[deltaEq, ~, residEq] = solveCorneringEquilibrium(theta, vx, kappaR, ...
    nom, ccfg);
L = nom.lf + nom.lr;
lcp = nom.lc - nom.lf;
dICR = sqrt((1 / abs(kappaR))^2 - lcp^2);
deltaKin = atan(L / dICR);
metrics.equilibrium_steer_deg = rad2deg(deltaEq);
metrics.kinematic_steer_deg = rad2deg(deltaKin);
metrics.equilibrium_residual = residEq;
metrics.equilibrium_right_turn_ok = deltaEq > 0;
metrics.equilibrium_near_kinematic = ...
    abs(deltaEq - deltaKin) <= deg2rad(5);

metrics.pass = metrics.right_turn_sign_ok && metrics.theta_all_negative ...
    && metrics.affine_reconstruction_error <= 1e-6 && ...
    metrics.linearization_consistency <= 1e-3 && ...
    metrics.equilibrium_right_turn_ok && ...
    metrics.equilibrium_near_kinematic && ...
    residEq <= 1e-10;
end

function [delta, vy, resid] = solveCorneringEquilibrium(theta, vx, ...
    kappa, nom, ccfg)
% Damped Newton on the two steady-state lateral equations with the yaw
% rate pinned at r = vx*kappa and the actuator at rest (u = delta, so the
% actuator states are self-consistently in equilibrium). Unknowns are
% (vy, delta). This is the cornering equilibrium that sets delta_ss; it is
% not the full path-following equilibrium (a curved path holds a small
% steady e_y offset, which is the controller's job, not this check's).
r = vx * kappa;
z = [0; 0];
resid = inf;
for iter = 1:100
    F = corneringResidual(z, r, theta, vx, kappa, nom, ccfg);
    resid = max(abs(F));
    if resid < 1e-12
        break;
    end
    J = zeros(2, 2);
    h = 1e-7;
    for j = 1:2
        e = zeros(2, 1);
        e(j) = h;
        Fp = corneringResidual(z + e, r, theta, vx, kappa, nom, ccfg);
        Fm = corneringResidual(z - e, r, theta, vx, kappa, nom, ccfg);
        J(:, j) = (Fp - Fm) / (2 * h);
    end
    if rcond(J) < eps
        break;
    end
    z = z + J \ (-F);
end
vy = z(1);
delta = z(2);
end

function F = corneringResidual(z, r, theta, vx, kappa, nom, ccfg)
x = [0; 0; z(1); r; z(2); 0];
f = controller_nl_dynamics(x, z(2), kappa, theta, vx, nom, ccfg);
F = f(3:4);
end

function metrics = assessDiscretization(nom, ccfg)
vx = 1.25;
theta = nom.modelGain;
[A, B, w] = controller_linearize(zeros(6, 1), 0, -1/5.2, theta, vx, ...
    nom, ccfg);
[Ad, Bd, wd] = controller_discretize(A, B, w, ccfg.Ts);

x0 = [0.1; deg2rad(2); 0.03; -0.1; deg2rad(4); 0];
u = deg2rad(8);
xNext = Ad * x0 + Bd * u + wd;

odeFun = @(~, x) A * x + B * u + w;
opts = odeset('RelTol', 1e-11, 'AbsTol', 1e-12);
[~, xd] = ode45(odeFun, [0 ccfg.Ts], x0, opts);
metrics.zoh_vs_ode_error = max(abs(xNext - xd(end, :).'));

% Affine term against the analytic integral for the pure drift (u=0,x0=0).
xDrift = Ad * zeros(6, 1) + Bd * 0 + wd;
odeDrift = @(~, x) A * x + w;
[~, xdd] = ode45(odeDrift, [0 ccfg.Ts], zeros(6, 1), opts);
metrics.affine_term_error = max(abs(xDrift - xdd(end, :).'));

metrics.pass = metrics.zoh_vs_ode_error <= 1e-8 && ...
    metrics.affine_term_error <= 1e-8;
end

function metrics = assessQpConstruction(nom, ccfg)
vx = 1.25;
theta = nom.modelGain;
Np = ccfg.Np;

kap = -1/5.2 * ones(1, Np + 1);
Ad = zeros(6, 6, Np); Bd = zeros(6, Np); wd = zeros(6, Np);
for k = 1:Np
    [A, B, w] = controller_linearize(zeros(6, 1), 0, kap(k), theta, ...
        vx, nom, ccfg);
    [Ad(:, :, k), Bd(:, k), wd(:, k)] = ...
        controller_discretize(A, B, w, ccfg.Ts);
end
x0 = [0.3; deg2rad(4); 0.05; -0.15; deg2rad(6); 0];
xref = zeros(6, Np); xref(4, :) = vx * kap(1:Np);
P = controller_terminal_weight(Ad(:, :, 1), Bd(:, 1), ...
    diag([ccfg.qEy, ccfg.qEpsi, ccfg.qVy, ccfg.qR, ccfg.qDelta, ...
    ccfg.qDeltaDot]), ccfg.rTerminalInput);

% Solver-profile round trip and warning audit. This is outside CV5 timing:
% active-set must actually use the declared tolerances/iteration ceiling,
% and no "ignored/unsupported option" warning is permitted.
lastwarn('');
sol = controller_qp(x0, Ad, Bd, wd, xref, P, 0, [], ccfg);
[solverWarningMessage, solverWarningId] = lastwarn;
metrics.solver_algorithm_active_set = ...
    strcmp(ccfg.solverOptions.Algorithm, 'active-set');
metrics.solver_output_algorithm_active_set = ...
    isfield(sol.solverOutput, 'algorithm') && ...
    strcmp(sol.solverOutput.algorithm, 'active-set');
metrics.solver_max_iterations_exact = ...
    ccfg.solverOptions.MaxIterations == ccfg.solverMaxIterations && ...
    ccfg.solverMaxIterations == 200;
metrics.solver_optimality_tolerance_exact = ...
    ccfg.solverOptions.OptimalityTolerance == ...
    ccfg.solverOptimalityTolerance && ...
    ccfg.solverOptimalityTolerance == 1e-8;
metrics.solver_constraint_tolerance_exact = ...
    ccfg.solverOptions.ConstraintTolerance == ...
    ccfg.solverConstraintTolerance && ...
    ccfg.solverConstraintTolerance == 1e-8;
metrics.solver_option_warning_empty = isempty(solverWarningMessage) && ...
    isempty(solverWarningId);
metrics.full_constraint_row_count = size(sol.Aineq, 1);
% 完整约束行数按声明的 2*Nc + 6*Np 校验（5 Hz 重定范围后为 104 行；
% 旧的 200 行常量对应 0.1 s 拍长 Np=Nc=25 时代）。
metrics.full_200_rows_retained = ...
    metrics.full_constraint_row_count == ccfg.solverFullConstraintRows && ...
    ccfg.solverFullConstraintRows == 2*ccfg.Nc + 6*ccfg.Np;

% Shared warm-start contract: cold U is exactly zero, the complete seed is
% feasible, and a subsequent call shifts the prior solution and rebuilds
% the three minimum shared slacks using the current QP.
metrics.cold_start_flag = sol.warmStartInfo.coldStart;
metrics.cold_start_zero_command_error = ...
    norm(sol.initialGuess(1:Np), inf);
metrics.cold_start_seed_max_violation = ...
    sol.warmStartInfo.maxViolation;
metrics.cold_start_seed_feasible = sol.warmStartInfo.feasible;
solWarm = controller_qp(x0, Ad, Bd, wd, xref, P, ...
    sol.u0, sol.z, ccfg);
metrics.shifted_start_flag = solWarm.warmStartInfo.shiftApplied;
metrics.shifted_seed_max_violation = ...
    solWarm.warmStartInfo.maxViolation;
metrics.shifted_seed_feasible = solWarm.warmStartInfo.feasible;
expectedCandidate = [sol.z(2:Np); sol.z(Np)];
expectedFirst = min(max(expectedCandidate(1), ...
    sol.u0 - ccfg.rateMax*ccfg.Ts), ...
    sol.u0 + ccfg.rateMax*ccfg.Ts);
expectedFirst = min(max(expectedFirst, -ccfg.uMax), ccfg.uMax);
metrics.shift_projection_first_command_error = ...
    abs(solWarm.initialGuess(1) - expectedFirst);

% Forced iteration-limit injection proves the live acceptance/fallback
% semantics without weakening the formal profile or counting the injected
% solve in CV5 performance data.
ccfgCap = ccfg;
ccfgCap.solverMaxIterations = 1;
ccfgCap.solverOptions = optimoptions(ccfg.solverOptions, ...
    'MaxIterations', ccfgCap.solverMaxIterations);
solCap = controller_qp(x0, Ad, Bd, wd, xref, P, 0, [], ccfgCap);
metrics.injected_limit_raw_exitflag = solCap.rawExitflag;
metrics.injected_limit_effective_exitflag = solCap.exitflag;
metrics.injected_limit_iterations = solCap.iterations;
metrics.iteration_limit_detected = solCap.iterationLimitHit;
metrics.iteration_limit_rejected = ...
    solCap.iterationLimitHit && ~solCap.success && solCap.exitflag == 0;

fbFail = struct('vx', vx, 'enable', true, ...
    'e_y', x0(1), 'e_psi', x0(2), 'vy', x0(3), 'r', x0(4), ...
    'delta', x0(5), 'deltaDot', x0(6), 'kappaPrev', kap);
[uFallbackShift, outFallbackShift, memFallbackShift] = ...
    controller_core_step(fbFail, theta, [], nom, ccfgCap);
metrics.limit_enters_fallback_shift = ...
    outFallbackShift.iterationLimitHit && ...
    outFallbackShift.fallbackCode == 1 && ...
    outFallbackShift.status == "fallback_shift" && ...
    memFallbackShift.failCount == 1 && ~memFallbackShift.fault && ...
    isfinite(uFallbackShift);

initialRampCommand = deg2rad(8);
memRamp = struct('plan', initialRampCommand * ones(Np, 1), ...
    'lastU', initialRampCommand, 'failCount', ccfg.failMax, ...
    'z0', [], 'fault', false);
[uFallbackRamp, outFallbackRamp, memFallbackRamp] = ...
    controller_core_step(fbFail, theta, memRamp, nom, ccfgCap);
expectedRamp = initialRampCommand - ...
    min(initialRampCommand, ccfg.rateMax * ccfg.Ts);
metrics.limit_enters_fallback_ramp = ...
    outFallbackRamp.iterationLimitHit && ...
    outFallbackRamp.fallbackCode == 2 && ...
    outFallbackRamp.status == "fallback_ramp" && ...
    memFallbackRamp.fault && ...
    abs(uFallbackRamp - expectedRamp) <= 1e-14;

% Direct rollout of the applied uSeq compared with Gu*U + c0. A failed
% solve is an audit failure, not an indexing exception.
if sol.success
    Mmap = sol.Mmap;
    uSeq = Mmap * sol.U;
    xRoll = zeros(6, Np); xk = x0;
    for k = 1:Np
        xk = Ad(:, :, k) * xk + Bd(:, k) * uSeq(k) + wd(:, k);
        xRoll(:, k) = xk;
    end
    predicted = reshape(sol.Gu * sol.U + sol.c0, 6, Np);
    metrics.condensed_vs_rollout_error = ...
        max(abs(xRoll(:) - predicted(:)));
    metrics.stacked_finite = all(isfinite(predicted(:)));
else
    metrics.condensed_vs_rollout_error = inf;
    metrics.stacked_finite = false;
end

% The user-confirmed strict slew contract requires one free command per
% physical 0.1 s interval. These direct structural checks prevent CV3 from
% accidentally passing if move blocking or duration-scaled rate bounds are
% reintroduced later.
metrics.no_move_blocking = ccfg.Nc == ccfg.Np && ...
    numel(ccfg.moveBlocks) == ccfg.Np && ...
    all(ccfg.moveBlocks(:) == 1);
metrics.identity_move_map = isequal(sol.Mmap, eye(Np));
metrics.rate_bound_error = max(abs( ...
    sol.rateBound - ccfg.rateMax * ccfg.Ts));
metrics.strict_per_tick_rate_bound = metrics.rate_bound_error <= 1e-14;
L = nom.lf + nom.lr;
lcp = nom.lc - nom.lf;
requiredSteer = atan(L / sqrt(5.2^2 - lcp^2));
metrics.horizon_command_travel_deg = ...
    rad2deg(ccfg.Np * ccfg.rateMax * ccfg.Ts);
metrics.required_limit_turn_steer_deg = rad2deg(requiredSteer);
metrics.horizon_travel_sufficient = ...
    ccfg.Np * ccfg.rateMax * ccfg.Ts >= requiredSteer;

% Complete KKT residual with the solver's multipliers. A free-gradient
% test alone would be wrong here: the rate and soft-envelope rows are
% routinely active on a 5.2 m curve, and their multipliers must enter.
% Stationarity alone is also insufficient, so CV3 checks primal/dual
% feasibility and complementarity for inequalities and finite bounds.
if sol.success
    kkt = assessKktResidual(sol);
else
    kkt = struct('stationarity', inf, 'primal_feasibility', inf, ...
        'dual_feasibility', inf, 'complementarity', inf, 'maximum', inf, ...
        'scaled_stationarity', inf, 'scaled_primal_feasibility', inf, ...
        'scaled_dual_feasibility', inf, ...
        'scaled_complementarity', inf, 'scaled_maximum', inf);
end
metrics.kkt_stationarity_residual = kkt.stationarity;
metrics.kkt_primal_residual = kkt.primal_feasibility;
metrics.kkt_dual_residual = kkt.dual_feasibility;
metrics.kkt_complementarity_residual = kkt.complementarity;
metrics.max_kkt_residual = kkt.maximum;
metrics.scaled_kkt_stationarity = kkt.scaled_stationarity;
metrics.scaled_kkt_primal = kkt.scaled_primal_feasibility;
metrics.scaled_kkt_dual = kkt.scaled_dual_feasibility;
metrics.scaled_kkt_complementarity = kkt.scaled_complementarity;
metrics.max_scaled_kkt_residual = kkt.scaled_maximum;
metrics.kkt_tolerance = 10 * max( ...
    ccfg.solverOptions.OptimalityTolerance, ...
    ccfg.solverOptions.ConstraintTolerance);

% KKT is sufficient for this convex QP only when H is symmetric positive
% semidefinite. The three linear classwise shared epigraph slacks
% legitimately contribute zero eigenvalues, so semidefinite (not positive
% definite) is the requirement.
Hsym = (sol.H + sol.H.') / 2;
metrics.hessian_symmetry_residual = norm(sol.H - sol.H.', inf);
metrics.hessian_min_eigenvalue = min(eig(Hsym));
metrics.hessian_psd_tolerance = ...
    1e-10 * max(1, norm(Hsym, 2));
metrics.hessian_psd = metrics.hessian_symmetry_residual <= 1e-12 && ...
    metrics.hessian_min_eigenvalue >= -metrics.hessian_psd_tolerance;

% Affinity of the continuous RHS in theta at a fixed operating point:
% f((tha+thb)/2) == (f(tha)+f(thb))/2 to machine precision. This is the
% property G10 reuses (per-step linearization then builds an affine-in-
% theta prediction); the exact-ZOH condensed form is not itself affine.
xOp = [0.2; deg2rad(3); 0.05; -0.1; deg2rad(8); deg2rad(1)];
uOp = deg2rad(6); kappaOp = -1/5.2;
thA = theta; thB = 0.3 * theta;
fA = controller_nl_dynamics(xOp, uOp, kappaOp, thA, vx, nom, ccfg);
fB = controller_nl_dynamics(xOp, uOp, kappaOp, thB, vx, nom, ccfg);
fMid = controller_nl_dynamics(xOp, uOp, kappaOp, (thA + thB)/2, vx, ...
    nom, ccfg);
metrics.theta_affinity_residual = max(abs(fMid - (fA + fB)/2));

metrics.solve_success = sol.success;
metrics.pass = sol.success && ...
    metrics.condensed_vs_rollout_error <= 1e-9 && ...
    metrics.max_scaled_kkt_residual <= metrics.kkt_tolerance && ...
    metrics.hessian_psd && ...
    metrics.theta_affinity_residual <= 1e-12 && ...
    metrics.stacked_finite && metrics.no_move_blocking && ...
    metrics.identity_move_map && metrics.strict_per_tick_rate_bound && ...
    metrics.horizon_travel_sufficient && ...
    metrics.solver_algorithm_active_set && ...
    metrics.solver_output_algorithm_active_set && ...
    metrics.solver_max_iterations_exact && ...
    metrics.solver_optimality_tolerance_exact && ...
    metrics.solver_constraint_tolerance_exact && ...
    metrics.solver_option_warning_empty && ...
    metrics.full_200_rows_retained && ...
    metrics.cold_start_flag && metrics.cold_start_seed_feasible && ...
    metrics.cold_start_zero_command_error <= 1e-14 && ...
    metrics.cold_start_seed_max_violation <= 1e-10 && ...
    solWarm.success && metrics.shifted_start_flag && ...
    metrics.shifted_seed_feasible && ...
    metrics.shifted_seed_max_violation <= 1e-10 && ...
    metrics.shift_projection_first_command_error <= 1e-14 && ...
    metrics.iteration_limit_rejected && ...
    metrics.limit_enters_fallback_shift && ...
    metrics.limit_enters_fallback_ramp;
end

function residual = assessKktResidual(sol)
% Quadprog uses
%   L = .5*z'*H*z + f'*z + lambda_i'*(A*z-b)
%       + lambda_l'*(lb-z) + lambda_u'*(z-ub).
% Therefore stationarity contains +A'*lambda_i-lambda_l+lambda_u.
z = sol.z;
lambda = sol.lambda;

stationarity = sol.H*z + sol.f + sol.Aineq.'*lambda.ineqlin ...
    - lambda.lower + lambda.upper;
ineqSlack = sol.bineq - sol.Aineq*z;
lowerFinite = isfinite(sol.lb);
upperFinite = isfinite(sol.ub);
lowerSlack = z(lowerFinite) - sol.lb(lowerFinite);
upperSlack = sol.ub(upperFinite) - z(upperFinite);

residual.stationarity = norm(stationarity, inf);
residual.primal_feasibility = max([0; -ineqSlack; ...
    -lowerSlack; -upperSlack]);
residual.dual_feasibility = max([0; -lambda.ineqlin; ...
    -lambda.lower(lowerFinite); -lambda.upper(upperFinite)]);
residual.complementarity = max([0; ...
    abs(lambda.ineqlin .* ineqSlack); ...
    abs(lambda.lower(lowerFinite) .* lowerSlack); ...
    abs(lambda.upper(upperFinite) .* upperSlack)]);
residual.maximum = max([residual.stationarity, ...
    residual.primal_feasibility, residual.dual_feasibility, ...
    residual.complementarity]);

stationarityScale = max([1; abs(sol.H*z); abs(sol.f); ...
    abs(sol.Aineq.'*lambda.ineqlin); abs(lambda.lower); ...
    abs(lambda.upper)]);
primalScale = max([1; abs(sol.Aineq*z); abs(sol.bineq); abs(z); ...
    abs(sol.lb(lowerFinite)); abs(sol.ub(upperFinite))]);
dualScale = max([1; lambda.ineqlin; lambda.lower(lowerFinite); ...
    lambda.upper(upperFinite)]);

ineqMagnitude = max(abs(sol.Aineq*z), abs(sol.bineq));
ineqCompScale = max(1, abs(lambda.ineqlin) .* max(1, ineqMagnitude));
lowerMagnitude = max(abs(z(lowerFinite)), abs(sol.lb(lowerFinite)));
lowerCompScale = max(1, ...
    abs(lambda.lower(lowerFinite)) .* max(1, lowerMagnitude));
upperMagnitude = max(abs(z(upperFinite)), abs(sol.ub(upperFinite)));
upperCompScale = max(1, ...
    abs(lambda.upper(upperFinite)) .* max(1, upperMagnitude));

residual.scaled_stationarity = residual.stationarity / stationarityScale;
residual.scaled_primal_feasibility = ...
    residual.primal_feasibility / primalScale;
residual.scaled_dual_feasibility = ...
    residual.dual_feasibility / dualScale;
residual.scaled_complementarity = max([0; ...
    abs(lambda.ineqlin .* ineqSlack) ./ ineqCompScale; ...
    abs(lambda.lower(lowerFinite) .* lowerSlack) ./ lowerCompScale; ...
    abs(lambda.upper(upperFinite) .* upperSlack) ./ upperCompScale]);
residual.scaled_maximum = max([residual.scaled_stationarity, ...
    residual.scaled_primal_feasibility, ...
    residual.scaled_dual_feasibility, ...
    residual.scaled_complementarity]);
end

function metrics = assessHardSwitch(nom, ccfg)
vx = 1.25;
Np = ccfg.Np;
base = struct('vx', vx, 'enable', true, ...
    'e_y', 0.1, 'e_psi', deg2rad(1), 'vy', 0, 'r', 0, ...
    'delta', 0, 'deltaDot', 0);

% Straight preview -> LTV; tight-curve preview -> NL.
fbL = base; fbL.kappaPrev = zeros(1, Np + 1);
fbN = base; fbN.kappaPrev = -1/5.2 * ones(1, Np + 1);
[~, outL] = controller_core_step(fbL, nom.modelGain, [], nom, ccfg);
[~, outN] = controller_core_step(fbN, nom.modelGain, [], nom, ccfg);
metrics.ltv_mode_flag = outL.nlMode;
metrics.nl_mode_flag = outN.nlMode;

% Trigger depends only on the preview, not on feedback state or theta.
fbN2 = fbN; fbN2.e_y = -0.4; fbN2.r = 0.2; fbN2.vy = 0.1;
[~, outN2] = controller_core_step(fbN2, 0.5 * nom.modelGain, [], nom, ccfg);
metrics.trigger_independent_of_state = outN2.nlMode == outN.nlMode;

% A curvature just below / above the threshold flips the mode.
fbBelow = base; fbBelow.kappaPrev = ...
    (ccfg.kappaSwitch - 0.01) * ones(1, Np + 1);
fbAbove = base; fbAbove.kappaPrev = ...
    (ccfg.kappaSwitch + 0.01) * ones(1, Np + 1);
[~, oB] = controller_core_step(fbBelow, nom.modelGain, [], nom, ccfg);
[~, oA] = controller_core_step(fbAbove, nom.modelGain, [], nom, ccfg);
metrics.below_threshold_ltv = oB.nlMode == 0;
metrics.above_threshold_nl = oA.nlMode == 1;

% Warm-started plan stays finite through a switch.
mem = [];
finite = true;
seq = [zeros(1, 5), -1/5.2 * ones(1, 5), zeros(1, 5)];
for i = 1:numel(seq)
    fb = base; fb.kappaPrev = seq(i) * ones(1, Np + 1);
    [u0, ~, mem] = controller_core_step(fb, nom.modelGain, mem, nom, ccfg);
    finite = finite && isfinite(u0);
end
metrics.switch_plan_finite = finite;

metrics.pass = outL.nlMode == 0 && outN.nlMode == 1 && ...
    metrics.trigger_independent_of_state && ...
    metrics.below_threshold_ltv && metrics.above_threshold_nl && ...
    metrics.switch_plan_finite;
end

function [metrics, data] = assessClosedLoop(PFCS, ccfg, nom)
refCfg = reference_config();
cases = { ...
    struct('name', "straight_ideal", 'path', ...
    reference_path_library('straight', struct('length', 30)), ...
    'profile', "SENS-IDEAL-SYNC", 'ey0', 0.4, 'tEnd', 20, 'tol', 0.05), ...
    struct('name', "straight_noisy", 'path', ...
    reference_path_library('straight', struct('length', 30)), ...
    'profile', "SENS-NOISY-SYNC", 'ey0', 0.4, 'tEnd', 20, 'tol', 0.15), ...
    struct('name', "turn_right_52", 'path', ...
    reference_path_library('turn_right', struct('radius', 5.2)), ...
    'profile', "SENS-NOISY-SYNC", 'ey0', 0.1, 'tEnd', 30, 'tol', inf), ...
    struct('name', "s_bend", 'path', ...
    reference_path_library('s_bend', struct('radius', 5.2)), ...
    'profile', "SENS-NOISY-SYNC", 'ey0', 0.1, 'tEnd', 40, 'tol', inf)};

[model, leakOk] = buildClosedLoop(PFCS, ccfg, nom, refCfg);
cleanup = onCleanup(@() closeClosedLoop(model));

data.cases = cell(1, numel(cases));
allViolationFree = true;
allSolved = true;
budgetOk = true;
tolOk = true;
sensorOk = true;
referenceOk = true;
maxCommandRate = 0;
cacheTraceOk = true;
coldStartOk = true;
optimizerColdStartOk = true;
optimizerSeedOk = true;
failureFallbackBijectionOk = true;
warmBudgetOk = true;
missBudgetOk = true;
cacheQueries = 0;
cacheHits = 0;
cacheMisses = 0;
deadlineMisses = 0;
maxCoreTime = 0;
maxCoreP95 = 0;
maxPredictionTime = 0;
maxTerminalPairTime = 0;
maxTerminalWeightTime = 0;
maxDareMissTime = 0;
maxQpAssemblyTime = 0;
maxQuadprogTime = 0;
maxQpTotalTime = 0;
maxQpIterations = 0;
minimumIterationHeadroom = inf;
iterationLimitHits = 0;
fallbackShiftCount = 0;
fallbackRampCount = 0;

for c = 1:numel(cases)
    run = simulateCase(model, PFCS, ccfg, refCfg, nom, cases{c});
    data.cases{c} = run;
    allViolationFree = allViolationFree && run.constraint_ok;
    allSolved = allSolved && run.solve_success == 1;
    budgetOk = budgetOk && run.max_solve_time <= ccfg.budgetSeconds;
    sensorOk = sensorOk && run.sensor_contiguous;
    referenceOk = referenceOk && run.reference_contiguous;
    maxCommandRate = max(maxCommandRate, run.max_abs_delta_cmd_rate);
    cacheTraceOk = cacheTraceOk && run.cache.function_trace_matches_log;
    coldStartOk = coldStartOk && run.cache.first_status == 0;
    optimizerColdStartOk = optimizerColdStartOk && ...
        run.optimizer_cold_trace_ok;
    optimizerSeedOk = optimizerSeedOk && ...
        run.optimizer_all_seeds_feasible && ...
        run.optimizer_max_seed_violation <= 1e-10;
    failureFallbackBijectionOk = failureFallbackBijectionOk && ...
        run.solver_failure_fallback_bijection;
    cacheQueries = cacheQueries + run.cache.function.queries;
    cacheHits = cacheHits + run.cache.function.hits;
    cacheMisses = cacheMisses + run.cache.function.misses;
    deadlineMisses = deadlineMisses + run.deadline_miss_count;
    maxCoreTime = finiteRunningMax(maxCoreTime, run.timing.core.max);
    maxCoreP95 = finiteRunningMax(maxCoreP95, run.timing.core.p95);
    maxPredictionTime = finiteRunningMax( ...
        maxPredictionTime, run.timing.prediction_build.max);
    maxTerminalPairTime = finiteRunningMax( ...
        maxTerminalPairTime, run.timing.terminal_pair.max);
    maxTerminalWeightTime = finiteRunningMax( ...
        maxTerminalWeightTime, run.timing.terminal_weight.max);
    maxDareMissTime = finiteRunningMax( ...
        maxDareMissTime, run.cache.miss_dare_time.max);
    maxQpAssemblyTime = finiteRunningMax( ...
        maxQpAssemblyTime, run.timing.qp_assembly.max);
    maxQuadprogTime = finiteRunningMax( ...
        maxQuadprogTime, run.timing.quadprog.max);
    maxQpTotalTime = finiteRunningMax( ...
        maxQpTotalTime, run.timing.qp_total.max);
    maxQpIterations = finiteRunningMax( ...
        maxQpIterations, run.max_qp_iterations);
    minimumIterationHeadroom = min( ...
        minimumIterationHeadroom, run.iteration_headroom);
    iterationLimitHits = iterationLimitHits + ...
        run.iteration_limit_hit_count;
    fallbackShiftCount = fallbackShiftCount + run.fallback_shift_count;
    fallbackRampCount = fallbackRampCount + run.fallback_ramp_count;
    if run.timing.core_hit.n > 0
        warmBudgetOk = warmBudgetOk && ...
            run.timing.core_hit.max <= ccfg.budgetSeconds;
    end
    if run.timing.core_miss.n > 0
        missBudgetOk = missBudgetOk && ...
            run.timing.core_miss.max <= ccfg.budgetSeconds;
    end
    if isfinite(cases{c}.tol)
        tolOk = tolOk && run.final_abs_ey <= cases{c}.tol;
    end
end

metrics.all_violation_free = allViolationFree;
metrics.all_solved = allSolved;
metrics.budget_ok = budgetOk;
metrics.straight_tolerance_ok = tolOk;
metrics.sensor_contiguous = sensorOk;
metrics.reference_contiguous = referenceOk;
metrics.max_command_rate_deg_s = rad2deg(maxCommandRate);
metrics.truth_leakage_ok = leakOk;
metrics.cache_query_count = cacheQueries;
metrics.cache_hit_count = cacheHits;
metrics.cache_miss_count = cacheMisses;
metrics.cache_hit_ratio = safeRatio(cacheHits, cacheQueries);
metrics.cache_trace_complete = cacheTraceOk;
metrics.terminal_cache_each_case_cold = coldStartOk;
metrics.optimizer_each_case_cold = optimizerColdStartOk;
metrics.optimizer_all_seeds_feasible = optimizerSeedOk;
metrics.solver_failure_fallback_bijection = ...
    failureFallbackBijectionOk;
metrics.warm_budget_ok = warmBudgetOk;
metrics.cache_miss_budget_ok = missBudgetOk;
metrics.deadline_miss_count = deadlineMisses;
metrics.max_core_time_s = maxCoreTime;
metrics.max_case_core_p95_s = maxCoreP95;
metrics.max_prediction_build_time_s = maxPredictionTime;
metrics.max_terminal_pair_time_s = maxTerminalPairTime;
metrics.max_terminal_weight_time_s = maxTerminalWeightTime;
metrics.max_dare_miss_time_s = maxDareMissTime;
metrics.max_qp_assembly_time_s = maxQpAssemblyTime;
metrics.max_quadprog_time_s = maxQuadprogTime;
metrics.max_qp_total_time_s = maxQpTotalTime;
metrics.max_qp_iterations = maxQpIterations;
metrics.minimum_iteration_headroom = minimumIterationHeadroom;
metrics.iteration_limit_hit_count = iterationLimitHits;
metrics.fallback_shift_count = fallbackShiftCount;
metrics.fallback_ramp_count = fallbackRampCount;
metrics.solver_profile_configured = ...
    strcmp(ccfg.solverOptions.Algorithm, 'active-set') && ...
    ccfg.solverOptions.MaxIterations == 200 && ...
    ccfg.solverOptions.OptimalityTolerance == 1e-8 && ...
    ccfg.solverOptions.ConstraintTolerance == 1e-8 && ...
    ccfg.solverFullConstraintRows == 2*ccfg.Nc + 6*ccfg.Np && ...
    contains(ccfg.solverProfileId, "G08_AS_FULL") && ...
    contains(ccfg.solverProfileId, "WS_SHIFT_PROJECT_SLACK");
metrics.pass = allViolationFree && allSolved && budgetOk && ...
    tolOk && sensorOk && referenceOk && leakOk && cacheTraceOk && ...
    coldStartOk && optimizerColdStartOk && optimizerSeedOk && ...
    failureFallbackBijectionOk && iterationLimitHits == 0 && ...
    fallbackShiftCount == 0 && fallbackRampCount == 0 && ...
    minimumIterationHeadroom > 0 && metrics.solver_profile_configured;
end

function running = finiteRunningMax(running, candidate)
if isfinite(candidate)
    running = max(running, candidate);
end
end

function [model, leakOk] = buildClosedLoop(PFCS, ccfg, nom, refCfg)
% Rebuild the real closed loop as a Simulink model: Plant-Known (continuous
% S-function) -> sensor_sfun (0.01 s) -> controller_sfun (0.1 s). The
% controller command enters Plant port 1, whose output has no direct
% feedthrough from that command; the other eight Plant inputs enter the
% direct-feedthrough port 2. Therefore the discrete command takes effect on
% the current controller tick without an artificial Memory delay and
% without an algebraic loop. The Truth-leakage audit is structural on this
% wiring (the controller input traces only to the Sensor output).
suffix = char(datetime('now', 'Format', 'HHmmssSSS'));
model = ['PFCS_G08ClosedLoop_' suffix];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);

mw = get_param(model, 'ModelWorkspace');
plant0 = PFCS.plant;
plant0.massModel.time = 0;
plant0.massModel.payload = plant0.massModel.payload(1);
assignin(mw, 'g08_plant', plant0);
assignin(mw, 'g08_scfg', sensor_config("SENS-NOISY-SYNC"));
assignin(mw, 'g08_seed', 20260725);
assignin(mw, 'g08_tEnd', 40);
assignin(mw, 'g08_path', reference_path_library('straight'));
assignin(mw, 'g08_ccfg', ccfg);
assignin(mw, 'g08_refCfg', refCfg);
assignin(mw, 'g08_nom', nom);
assignin(mw, 'g08_vxref', PFCS.mission.vx_ref);
assignin(mw, 'g08_mux', PFCS.environment.mu_x);
assignin(mw, 'g08_muy', PFCS.environment.mu_y);

set_param(model, 'SolverType', 'Variable-step', 'Solver', 'ode23t', ...
    'MaxStep', '0.01', 'RelTol', '1e-6', 'AbsTol', '1e-8', ...
    'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'off');

add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/Plant'], 'FunctionName', 'plant_known_18state_sfun', ...
    'Parameters', 'g08_plant', 'Position', [700 200 880 300]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/Sensor'], 'FunctionName', 'sensor_sfun', ...
    'Parameters', 'g08_scfg,g08_seed,g08_tEnd', ...
    'Position', [700 360 880 440]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/Controller'], 'FunctionName', 'controller_sfun', ...
    'Parameters', 'g08_path,g08_ccfg,g08_refCfg,g08_scfg,g08_nom', ...
    'Position', [380 360 560 460]);

add_block('simulink/Sources/Constant', [model '/vxRef'], ...
    'Value', 'g08_vxref', 'Position', [460 320 520 340]);
distNames = {'Fdx', 'Fdy', 'Md', 'hDx', 'hDy'};
for i = 1:5
    add_block('simulink/Sources/Constant', [model '/' distNames{i}], ...
        'Value', '0', 'Position', [460 340+20*i 520 356+20*i]);
end
add_block('simulink/Sources/Constant', [model '/muX'], ...
    'Value', 'g08_mux', 'Position', [460 470 520 490]);
add_block('simulink/Sources/Constant', [model '/muY'], ...
    'Value', 'g08_muy', 'Position', [460 500 520 520]);

add_block('simulink/Signal Routing/Mux', [model '/Plant In'], ...
    'Inputs', '8', 'Position', [600 200 605 520]);
add_block('simulink/Sinks/To Workspace', [model '/Truth Log'], ...
    'VariableName', 'g08_truth', 'SaveFormat', 'Structure With Time', ...
    'MaxDataPoints', 'inf', 'Position', [940 200 1080 240]);
add_block('simulink/Sinks/To Workspace', [model '/Diag Log'], ...
    'VariableName', 'g08_diag', 'SaveFormat', 'Structure With Time', ...
    'MaxDataPoints', 'inf', 'Position', [700 500 840 540]);
add_block('simulink/Sinks/To Workspace', [model '/Applied Cmd Log'], ...
    'VariableName', 'g08_applied_cmd', ...
    'SaveFormat', 'Structure With Time', 'MaxDataPoints', 'inf', ...
    'Position', [460 160 600 190]);

add_line(model, 'Controller/1', 'Plant/1', 'autorouting', 'on');
add_line(model, 'Controller/2', 'Diag Log/1', 'autorouting', 'on');
add_line(model, 'Controller/1', 'Applied Cmd Log/1', 'autorouting', 'on');
add_line(model, 'vxRef/1', 'Plant In/1', 'autorouting', 'on');
for i = 1:5
    add_line(model, [distNames{i} '/1'], ...
        sprintf('Plant In/%d', i + 1), 'autorouting', 'on');
end
add_line(model, 'muX/1', 'Plant In/7', 'autorouting', 'on');
add_line(model, 'muY/1', 'Plant In/8', 'autorouting', 'on');
add_line(model, 'Plant In/1', 'Plant/2', 'autorouting', 'on');
add_line(model, 'Plant/1', 'Sensor/1', 'autorouting', 'on');
add_line(model, 'Plant/1', 'Truth Log/1', 'autorouting', 'on');
add_line(model, 'Sensor/1', 'Controller/1', 'autorouting', 'on');

leakOk = checkNoLeak(model);
end

function leakOk = checkNoLeak(model)
% Structural Truth-isolation audit on the real wiring: the Controller's
% only input must trace to the Sensor block output, never to the Plant or
% the Truth log. A controller input sourced by any block other than the
% Sensor is a leak.
ph = get_param([model '/Controller'], 'PortHandles');
leakOk = true;
for p = 1:numel(ph.Inport)
    line = get_param(ph.Inport(p), 'Line');
    if line == -1
        leakOk = false;
        continue;
    end
    srcPort = get_param(line, 'SrcPortHandle');
    srcBlk = get_param(srcPort, 'Parent');
    leakOk = leakOk && strcmp(srcBlk, [model '/Sensor']);
end
end

function closeClosedLoop(model)
if bdIsLoaded(model)
    bdclose(model);
end
end

function run = simulateCase(model, PFCS, ccfg, refCfg, nom, cc)
mw = get_param(model, 'ModelWorkspace');
scfg = sensor_config(cc.profile);
path = cc.path;

% Initial condition: place the control point ey0 off the path start.
q0 = reference_path_eval(path, 2.0);
psi0 = q0.psi;
vx0 = PFCS.mission.vx_ref;
Xc0 = q0.X - cc.ey0 * sin(psi0);
Yc0 = q0.Y + cc.ey0 * cos(psi0);
plant = PFCS.plant;
plant.massModel.time = 0;
plant.massModel.payload = plant.massModel.payload(1);
x0 = plant.x0;
x0(:) = 0;
% The control point sits nom.lc ahead of the CG (x_c minus the empty-load
% CG station). controlPointX is measured from the REAR AXLE and must not
% be used as a CG lever arm.
x0(1) = Xc0 - nom.lc * cos(psi0);
x0(2) = Yc0 - nom.lc * sin(psi0);
x0(3) = psi0;
x0(4) = vx0;
x0(7:10) = vx0 ./ plant.wheelRadius;
plant.x0 = x0;

assignin(mw, 'g08_plant', plant);
assignin(mw, 'g08_scfg', scfg);
assignin(mw, 'g08_tEnd', cc.tEnd);
assignin(mw, 'g08_path', path);

simIn = Simulink.SimulationInput(model);
simIn = simIn.setModelParameter('StopTime', num2str(cc.tEnd, '%.15g'));
% Every CV5 case starts cold. This prevents CV4 or an earlier case from
% pre-warming the terminal-weight cache and hiding its first-use cost.
controller_terminal_weight("reset");
snapshotContext.runId = char(datetime('now', ...
    'Format', 'yyyyMMdd_HHmmss_SSS'));
snapshotContext.caseName = char(cc.name);
snapshotContext.matlabVersion = version;
optimVersion = ver('optim');
if isempty(optimVersion)
    snapshotContext.optimizationToolboxVersion = '';
else
    snapshotContext.optimizationToolboxVersion = optimVersion.Version;
end
controller_qp_snapshot_log("reset", snapshotContext);
simOut = sim(simIn);
[~, cacheFunctionStats] = controller_terminal_weight("stats");
[qpSnapshots, qpSnapshotStats] = controller_qp_snapshot_log("get");

diag = simOut.get('g08_diag');
t = diag.time(:);
D = squeeze(diag.signals.values);
if size(D, 1) ~= numel(t)
    D = D.';
end
if size(D, 2) ~= 30
    error('PFCS:G08ControllerAudit:DiagnosticWidth', ...
        'Expected 30 controller diagnostics but observed %d.', size(D, 2));
end
truth = simOut.get('g08_truth');
Y = squeeze(truth.signals.values);
if size(Y, 1) ~= numel(truth.time)
    Y = Y.';
end
applied = simOut.get('g08_applied_cmd');
appliedValues = squeeze(applied.signals.values);
appliedValues = appliedValues(:);

log.t = t;
log.ey = D(:, 1);
log.epsi = D(:, 2);
log.kappaRef = D(:, 4);
log.refValid = D(:, 5);
log.nlMode = D(:, 6);
log.exitflag = D(:, 7);
log.solveTime = D(:, 8);
log.failCount = D(:, 9);
log.fault = D(:, 10);
log.sensorEnable = D(:, 11);
log.deltaCmd = D(:, 13);
log.predictionBuildTime = D(:, 14);
log.terminalPairTime = D(:, 15);
log.terminalWeightTime = D(:, 16);
log.terminalCacheStatus = D(:, 17);
log.terminalIterations = D(:, 18);
log.qpAssemblyTime = D(:, 19);
log.quadprogTime = D(:, 20);
log.qpTotalTime = D(:, 21);
log.qpIterations = D(:, 22);
log.terminalVxKey = D(:, 23);
log.warmStartBuildTime = D(:, 24);
log.warmStartCold = D(:, 25);
log.warmStartFeasible = D(:, 26);
log.warmStartMaxViolation = D(:, 27);
log.warmStartCommandInfNorm = D(:, 28);
log.iterationLimitHit = D(:, 29);
log.fallbackCode = D(:, 30);
log.deltaTruth = interp1(truth.time(:), Y(:, 7), t, 'previous', 'extrap');
log.deltaApplied = interp1(applied.time(:), appliedValues, t, ...
    'previous', 'extrap');

active = log.sensorEnable > 0.5;
timed = active & log.refValid > 0.5 & log.terminalCacheStatus >= 0;
run.name = cc.name;
run.log = log;
run.max_abs_delta_cmd = max(abs(log.deltaCmd));
[run.max_abs_delta_cmd_rate, run.command_rate_ok] = ...
    commandRateAudit(t, log.deltaCmd, active, ccfg);

firstActive = find(active, 1, 'first');
if isempty(firstActive)
    monitor = false(size(active));
    run.sensor_contiguous = false;
    run.reference_contiguous = false;
    run.final_abs_ey = inf;
    run.max_abs_ey = inf;
    run.max_solve_time = inf;
    run.solve_success = 0;
else
    monitor = false(size(active));
    monitor(firstActive:end) = true;
    run.sensor_contiguous = all(active(monitor));
    run.reference_contiguous = all(log.refValid(monitor) > 0.5);
    run.max_abs_ey = max(abs(log.ey(monitor)));
    if run.sensor_contiguous && run.reference_contiguous
        run.final_abs_ey = abs(log.ey(end));
    else
        run.final_abs_ey = inf;
    end
    if any(timed)
        run.max_solve_time = max(log.solveTime(timed));
    else
        run.max_solve_time = inf;
    end
    % "100% solve success" means every sensor-enabled tick exits through
    % quadprog's converged-optimum flag, with no fallback or fault.
    run.solve_success = double(all(log.exitflag(active) == 1) && ...
        ~any(log.fault(active)) && ~any(log.failCount(active) > 0) && ...
        run.sensor_contiguous && run.reference_contiguous);
end
% The hard input constraint the QP owns is |u| <= uMax; the plant clamps
% delta at its own physical limit, so checking the plant angle against
% that limit would be vacuous. Check command amplitude and applied
% tick-to-tick rate, plus the Reference validity/error envelope.
run.constraint_ok = run.max_abs_delta_cmd <= ccfg.uMax + 1e-9 && ...
    all(isfinite(log.deltaCmd)) && run.command_rate_ok && ...
    run.sensor_contiguous && run.reference_contiguous && ...
    all(isfinite(log.ey(monitor))) && ...
    run.max_abs_ey <= refCfg.eyMax;

run.timing.core = timingDistribution(log.solveTime(timed));
run.timing.prediction_build = ...
    timingDistribution(log.predictionBuildTime(timed));
run.timing.terminal_pair = ...
    timingDistribution(log.terminalPairTime(timed));
run.timing.terminal_weight = ...
    timingDistribution(log.terminalWeightTime(timed));
run.timing.qp_assembly = ...
    timingDistribution(log.qpAssemblyTime(timed));
run.timing.quadprog = timingDistribution(log.quadprogTime(timed));
run.timing.qp_total = timingDistribution(log.qpTotalTime(timed));
run.timing.warm_start_build = ...
    timingDistribution(log.warmStartBuildTime(timed));
run.iterations = timingDistribution(log.qpIterations(timed));
if any(timed)
    run.max_qp_iterations = max(log.qpIterations(timed));
else
    run.max_qp_iterations = inf;
end
run.iteration_headroom = ...
    ccfg.solverMaxIterations - run.max_qp_iterations;
run.iteration_limit_hit_count = ...
    sum(log.iterationLimitHit(timed) > 0.5);
run.fallback_shift_count = sum(log.fallbackCode(timed) == 1);
run.fallback_ramp_count = sum(log.fallbackCode(timed) == 2);
solverFailure = timed & log.exitflag ~= 1;
fallbackActive = timed & log.fallbackCode > 0;
run.solver_failure_fallback_bijection = ...
    isequal(solverFailure, fallbackActive);

firstTimed = find(timed, 1, 'first');
run.optimizer_cold_start_count = ...
    sum(log.warmStartCold(timed) > 0.5);
run.optimizer_all_seeds_feasible = ...
    all(log.warmStartFeasible(timed) > 0.5);
if any(timed)
    run.optimizer_max_seed_violation = ...
        max(log.warmStartMaxViolation(timed));
else
    run.optimizer_max_seed_violation = inf;
end
if isempty(firstTimed)
    run.optimizer_first_tick_cold = false;
    run.optimizer_first_seed_zero_error = inf;
    run.optimizer_first_qp_iterations = inf;
    run.optimizer_first_qp_time = inf;
    run.optimizer_first_core_time = inf;
else
    run.optimizer_first_tick_cold = ...
        log.warmStartCold(firstTimed) > 0.5;
    run.optimizer_first_seed_zero_error = ...
        log.warmStartCommandInfNorm(firstTimed);
    run.optimizer_first_qp_iterations = log.qpIterations(firstTimed);
    run.optimizer_first_qp_time = log.quadprogTime(firstTimed);
    run.optimizer_first_core_time = log.solveTime(firstTimed);
end
run.optimizer_cold_trace_ok = run.optimizer_first_tick_cold && ...
    run.optimizer_cold_start_count == 1 && ...
    run.optimizer_first_seed_zero_error <= 1e-14;
run.timing.core_hit = timingDistribution( ...
    log.solveTime(timed & log.terminalCacheStatus == 1));
run.timing.core_miss = timingDistribution( ...
    log.solveTime(timed & log.terminalCacheStatus == 0));
run.timing.core_ltv = timingDistribution( ...
    log.solveTime(timed & log.nlMode < 0.5));
run.timing.core_nl = timingDistribution( ...
    log.solveTime(timed & log.nlMode > 0.5));
run.deadline_miss_count = sum( ...
    log.solveTime(timed) > ccfg.budgetSeconds);

run.cache.function = cacheFunctionStats;
run.cache.logged_queries = sum(timed);
run.cache.logged_hits = sum(timed & log.terminalCacheStatus == 1);
run.cache.logged_misses = sum(timed & log.terminalCacheStatus == 0);
run.cache.logged_hit_ratio = ...
    safeRatio(run.cache.logged_hits, run.cache.logged_queries);
run.cache.function_trace_matches_log = ...
    cacheFunctionStats.queries == run.cache.logged_queries && ...
    cacheFunctionStats.hits == run.cache.logged_hits && ...
    cacheFunctionStats.misses == run.cache.logged_misses;
run.cache.miss_dare_time = ...
    timingDistribution(cacheFunctionStats.missSeconds);
run.cache.hit_lookup_time = ...
    timingDistribution(cacheFunctionStats.hitSeconds);
run.cache.miss_iterations = ...
    timingDistribution(cacheFunctionStats.missIterations);
run.qpSnapshots = qpSnapshots;
run.qp_snapshot_count = numel(qpSnapshots);
run.qp_snapshot_stats = qpSnapshotStats;
expectedSnapshot = timed & (log.exitflag <= 0 | ...
    log.quadprogTime > ccfg.qpSnapshotSlowSeconds | ...
    log.solveTime > ccfg.budgetSeconds);
run.qp_snapshot_expected_count = sum(expectedSnapshot);
run.qp_snapshot_trace_matches_log = ...
    run.qp_snapshot_count == run.qp_snapshot_expected_count;
if isempty(firstTimed)
    run.cache.first_status = -1;
    run.cache.first_core_time = inf;
else
    run.cache.first_status = log.terminalCacheStatus(firstTimed);
    run.cache.first_core_time = log.solveTime(firstTimed);
end
end

function stats = timingDistribution(values)
values = values(isfinite(values));
stats.n = numel(values);
if isempty(values)
    stats.median = NaN;
    stats.p95 = NaN;
    stats.max = NaN;
else
    stats.median = median(values);
    stats.p95 = prctile(values, 95);
    stats.max = max(values);
end
end

function ratio = safeRatio(numerator, denominator)
if denominator > 0
    ratio = numerator / denominator;
else
    ratio = NaN;
end
end

function [maxRate, rateOk] = commandRateAudit(t, command, enabled, ccfg)
rates = zeros(size(command));
for k = 1:numel(command)
    if ~enabled(k)
        continue;
    end
    if k == 1 || ~enabled(k - 1)
        previous = 0;
        dt = ccfg.Ts;
    else
        previous = command(k - 1);
        dt = t(k) - t(k - 1);
    end
    if ~isfinite(dt) || dt <= 0
        maxRate = inf;
        rateOk = false;
        return;
    end
    rates(k) = abs(command(k) - previous) / dt;
end
maxRate = max(rates);
rateOk = maxRate <= ccfg.rateMax + 1e-9;
end

function plotAudit(cv5Data, meta, filePath)
figure('Visible', 'off', 'Position', [100 100 1200 760]);
n = numel(cv5Data.cases);
for c = 1:n
    run = cv5Data.cases{c};
    subplot(n, 2, 2 * c - 1);
    plot(run.log.t, run.log.ey, 'LineWidth', 1.1); grid on;
    ylabel('e_y [m]'); title(run.name, 'Interpreter', 'none');
    if c == n; xlabel('t [s]'); end
    subplot(n, 2, 2 * c);
    hCmd = plot(run.log.t, rad2deg(run.log.deltaCmd), 'LineWidth', 1.1);
    hold on;
    hApplied = plot(run.log.t, rad2deg(run.log.deltaApplied), '-.', ...
        'LineWidth', 0.9);
    hTruth = plot(run.log.t, rad2deg(run.log.deltaTruth), '--', ...
        'LineWidth', 1.0);
    hMode = plot(run.log.t, run.log.nlMode * 5, ':', 'LineWidth', 1.0);
    yline(meta.command_limit_deg, 'k:', 'HandleVisibility', 'off');
    yline(-meta.command_limit_deg, 'k:', 'HandleVisibility', 'off');
    yline(meta.physical_delta_limit_deg, 'r:', 'HandleVisibility', 'off');
    yline(-meta.physical_delta_limit_deg, 'r:', 'HandleVisibility', 'off');
    grid on; ylabel('[deg] / mode');
    legend([hCmd, hApplied, hTruth, hMode], ...
        {'\delta_{cmd}', '\delta_{applied}', '\delta (plant)', ...
        'nlMode x5'}, ...
        'Location', 'best');
    if c == n; xlabel('t [s]'); end
end
sgtitle(sprintf('G08 controller audit (%s, conclusion_allowed=false)', ...
    meta.status), 'Interpreter', 'none');
exportgraphics(gcf, filePath, 'Resolution', 300);
close(gcf);
end

function writeSummary(path, meta, checks, cv5Data)
fid = fopen(path, 'w');
if fid < 0
    error('PFCS:G08ControllerAudit:SummaryOpen', ...
        'Cannot open the audit summary path.');
end
cleaner = onCleanup(@() fclose(fid));
fprintf(fid, 'Gate: %s\n', meta.gate);
fprintf(fid, 'Scope: %s\n', meta.scope);
fprintf(fid, 'Status: %s\n', meta.status);
fprintf(fid, 'Conclusion allowed: %d\n', meta.conclusion_allowed);
fprintf(fid, 'Weight status: %s\n', meta.weight_status);
fprintf(fid, 'Solver profile ID: %s\n', meta.solver_profile_id);
fprintf(fid, ['Solver: quadprog/%s; MaxIterations=%d ' ...
    '(active-set working-set changes)\n'], ...
    meta.solver_algorithm, meta.solver_max_iterations);
fprintf(fid, 'Solver tolerances: Optimality=%.9g Constraint=%.9g\n', ...
    meta.solver_optimality_tolerance, ...
    meta.solver_constraint_tolerance);
fprintf(fid, 'Effective StepTolerance=%.9g ObjectiveLimit=%.9g\n', ...
    meta.solver_step_tolerance, meta.solver_objective_limit);
fprintf(fid, 'Warm-start rule: %s\n', meta.warm_start_rule_id);
fprintf(fid, 'Cold-start rule: %s\n', meta.cold_start_rule_id);
fprintf(fid, 'Iteration-limit policy: %s\n', ...
    meta.iteration_limit_policy_id);
fprintf(fid, 'Full inequality rows: %d; fallback: %s\n', ...
    meta.full_constraint_row_count, meta.fallback_rule);
fprintf(fid, 'MATLAB: %s; Optimization Toolbox: %s\n', ...
    meta.matlab_version, meta.optimization_toolbox_version);
fprintf(fid, 'theta0: [%.6g %.6g %.6g %.6g]\n', meta.theta0);
fprintf(fid, 'Command limit: %.2f deg; rate limit: %.2f deg/s\n', ...
    meta.command_limit_deg, meta.rate_limit_deg_s);
fprintf(fid, 'Np: %d; MPC budget checked here: %.3f s\n', ...
    meta.Np, meta.budget_s);
fprintf(fid, 'Runtime profile ID: %s\n', meta.runtime_profile_id);
fprintf(fid, ['Budget split: end-to-end %.3f s = MHE %.3f + ' ...
    'MPC/ANMPC %.3f + overhead %.3f (PROPOSED_INITIAL)\n'], ...
    meta.budget_end_to_end_s, meta.budget_mhe_s, meta.budget_mpc_s, ...
    meta.budget_overhead_s);
fprintf(fid, 'Predictions declared before run: %d\n', ...
    meta.predictions_declared_before_run);
fprintf(fid, 'Overall pass: %d\n\n', checks.overall_pass);
writeBlock(fid, 'CV1 model signs / steady state', checks.CV1);
writeBlock(fid, 'CV2 discretization', checks.CV2);
writeBlock(fid, 'CV3 QP construction', checks.CV3);
writeBlock(fid, 'CV4 hard switch', checks.CV4);
writeBlock(fid, 'CV5 closed loop + Truth isolation', checks.CV5);
writeTimingCases(fid, cv5Data);
fprintf(fid, ['\nInterpretation: this audit confirms only that the ' ...
    'controller implementation obeys the G08 model, QP, switching and ' ...
    'wiring semantics declared before the run. The active weight status ' ...
    'is %s and no performance-comparison conclusion is permitted here ' ...
    'regardless of that status. The active-set trajectory is expected to ' ...
    'differ from the superseded interior-point run because ten former ' ...
    'iteration-limit fallback ticks are now converged QP solutions; that ' ...
    'divergence is an expected solver correction, not a trajectory ' ...
    'regression.\n'], meta.weight_status);
end

function writeTimingCases(fid, cv5Data)
fprintf(fid, '\nCV5 per-case timing and cache evidence (seconds)\n');
for c = 1:numel(cv5Data.cases)
    run = cv5Data.cases{c};
    fprintf(fid, '\nCase: %s\n', char(run.name));
    writeDistribution(fid, 'core_total', run.timing.core);
    writeDistribution(fid, 'core_cache_hit', run.timing.core_hit);
    writeDistribution(fid, 'core_cache_miss', run.timing.core_miss);
    writeDistribution(fid, 'core_ltv', run.timing.core_ltv);
    writeDistribution(fid, 'core_nl', run.timing.core_nl);
    writeDistribution(fid, 'prediction_build', ...
        run.timing.prediction_build);
    writeDistribution(fid, 'terminal_pair', run.timing.terminal_pair);
    writeDistribution(fid, 'terminal_weight', ...
        run.timing.terminal_weight);
    writeDistribution(fid, 'qp_assembly', run.timing.qp_assembly);
    writeDistribution(fid, 'quadprog', run.timing.quadprog);
    writeDistribution(fid, 'qp_total', run.timing.qp_total);
    writeDistribution(fid, 'warm_start_build', ...
        run.timing.warm_start_build);
    writeDistribution(fid, 'qp_iterations', run.iterations);
    writeDistribution(fid, 'dare_miss_solve', ...
        run.cache.miss_dare_time);
    fprintf(fid, ['  cache: queries=%d hits=%d misses=%d ' ...
        'hit_ratio=%.6g trace_matches=%d\n'], ...
        run.cache.function.queries, run.cache.function.hits, ...
        run.cache.function.misses, run.cache.function.hitRatio, ...
        run.cache.function_trace_matches_log);
    fprintf(fid, '  first: cache_status=%d core_total=%.9g\n', ...
        run.cache.first_status, run.cache.first_core_time);
    fprintf(fid, '  deadline_misses=%d\n', run.deadline_miss_count);
    fprintf(fid, ['  iterations: max=%g headroom=%g limit_hits=%d ' ...
        'fallback_shift=%d fallback_ramp=%d bijection=%d\n'], ...
        run.max_qp_iterations, run.iteration_headroom, ...
        run.iteration_limit_hit_count, run.fallback_shift_count, ...
        run.fallback_ramp_count, ...
        run.solver_failure_fallback_bijection);
    fprintf(fid, ['  optimizer_cold: count=%d first_cold=%d ' ...
        'first_seed_zero_error=%.9g first_iter=%g first_qp=%.9g ' ...
        'first_core=%.9g\n'], ...
        run.optimizer_cold_start_count, ...
        run.optimizer_first_tick_cold, ...
        run.optimizer_first_seed_zero_error, ...
        run.optimizer_first_qp_iterations, ...
        run.optimizer_first_qp_time, ...
        run.optimizer_first_core_time);
    fprintf(fid, ['  optimizer_seed: all_feasible=%d ' ...
        'max_violation=%.9g\n'], ...
        run.optimizer_all_seeds_feasible, ...
        run.optimizer_max_seed_violation);
    fprintf(fid, '  qp_snapshots=%d\n', run.qp_snapshot_count);
    fprintf(fid, ['  qp_snapshot_expected=%d trace_matches=%d ' ...
        'outputs=%d overwrites=%d rollovers=%d\n'], ...
        run.qp_snapshot_expected_count, ...
        run.qp_snapshot_trace_matches_log, ...
        run.qp_snapshot_stats.outputCallCount, ...
        run.qp_snapshot_stats.overwriteCount, ...
        run.qp_snapshot_stats.rolloverCount);
end
end

function writeDistribution(fid, name, stats)
fprintf(fid, '  %-22s n=%d median=%.9g p95=%.9g max=%.9g\n', ...
    name, stats.n, stats.median, stats.p95, stats.max);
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
    if isempty(value)
        fprintf(fid, '  %s: []\n', field);
    elseif isscalar(value) && isnumeric(value)
        fprintf(fid, '  %s: %.9g\n', field, value);
    elseif isscalar(value) && islogical(value)
        fprintf(fid, '  %s: %d\n', field, value);
    end
end
fprintf(fid, '\n');
end
