function report = analyze_parameter_identifiability()
%ANALYZE_PARAMETER_IDENTIFIABILITY Read-only G09-A observability/identifiability study.
%
% Expectations were declared in the G09-A submission BEFORE this program was
% written. The study answers ONE question: which lumped parameter directions
% the causal G07 measurements can actually resolve, and over what window.
% It designs no estimator and it may not be used to justify one; the MHE
% design is G09-B and follows only after these numbers exist.
%
% Declared G09-A checks:
%   IV1a analytic oracle. With the regression structure assembled directly
%        from prescribed slip sequences, zero slip gives rank 0, collinear
%        front/rear slip gives rank 2, and independent transients give
%        rank 4. This validates the rank machinery itself, separately from
%        the vehicle model.
%   IV1b four-dimensional effective theta perturbed independently at FIXED
%        load through the full causal pipeline. THE RESULT IS NOT
%        PREDETERMINED: rank 4 at fixed load is permitted, because the
%        physical two-manifold constrains the TRUE parameter, not the
%        estimator's parameter space.
%   IV1c two-dimensional physical map (kappa_f, kappa_r at fixed m, Iz, lf,
%        lr). Verifies S2 = S4*T2 and I2 = T2'*I4*T2 to numerical precision,
%        and that this MODEL cannot exceed rank 2.
%   IV1d empty and full load analysed as SEPARATE quasi-static windows,
%        never mixed, with the measured in-window CG drift delta-e and
%        e-dot reported as the evidence for the mass-freeze assumption.
%   IV2  noise coordinates. The synchronized derived pair carries
%        cov(vy_m, r_m) = (xRef - xa)*sigma_r^2, confirmed against a Monte
%        Carlo of the same raw draws, which is why raw and derived residuals
%        may not both be used: they are two views of one noise realization.
%   IV3  linear-Gaussian small case. WLS covariance equals inv(H'R^-1 H)
%        equals the empirical Monte Carlo covariance within sampling error.
%        The CRLB is a BOUND, so no equality is demanded of the nonlinear
%        estimator; bias, efficiency and coverage are G09-B reporting.
%   IV4  per-scenario rank and eigen-directions of the data-only effective
%        information, reported at relative thresholds 1e-5, 1e-6 and 1e-7,
%        with 1e-6 the formal criterion. Singular directions carry CRLB Inf.
%   IV5  window sweep for the full M4 model. Effect sizes are reported in
%        rho (MES 0.075 for rho1/rho3, 0.09375 for rho2/rho4, from a 10%
%        band resolution at 5% significance and 80% power) and the
%        acceptance gate is the corresponding CRLB in rho^2 (7.165e-4 and
%        1.119e-3). Whether any window meets the gate is REPORTED, not
%        required. Wall-clock is an offline finite-difference profiling
%        proxy against a 20 ms reference line only; it is not a real-time
%        measurement and cannot open or close the runtime budget, which is
%        deferred to G09-B. Provenance of the estimation path is asserted
%        by static dependency closure, not by a call-stack snapshot.
%   IV7  the same sweep for the nested reduced models M2 (per-axle scales)
%        and M1 (one common scale), obtained as I_k = T_k' I4 T_k. Declared
%        before running because the M4 result alone cannot tell whether a
%        smaller model would be resolvable; the outcome is reported, and a
%        failure to meet the gate at every reduction is an admissible and
%        publishable finding.
%   IV6  fail-loud contract regressions, including the two prior-mode
%        counterexamples: a disturbance prior supplied with nuisance "free"
%        must be rejected outright, with and without a theta prior. Before
%        that guard existed the first case was silently ignored and the
%        second silently APPLIED the prior while still reporting the
%        theta-prior-only identity.
%
% Status: UNVALIDATED_SMOKE_TEST_ONLY. Passing confirms only that the
% declared analysis was carried out as specified. The parameters it studies
% are PHYSICS_DERIVED_UNVALIDATED, so the CRLBs are conditional on them.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
addpath(rootDir, srcDir);

required = {'mhe_config', 'mhe_model_rhs', 'mhe_window_build', ...
    'mhe_window_measurements', 'mhe_window_fim', 'mhe_reduction_maps', ...
    'sensor_config', 'sensor_stream_generate', 'reference_path_library'};
for i = 1:numel(required)
    if exist(required{i}, 'file') ~= 2
        error('PFCS:G09AStudy:MissingSource', ...
            'src/%s.m is required.', required{i});
    end
end

runId = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
resultDir = fullfile(rootDir, 'results', 'g09a_identifiability', ...
    ['run_' runId]);
if ~exist(resultDir, 'dir')
    mkdir(resultDir);
end

PFCS = init_pfcs18_params();
% G09-A declared-model pin (2026-08-15): this entry's identification model
% is the legacy second-order actuator driven by the applied command.  The
% runtime measured-steer input revision must never silently change the
% model behind this already-accepted conditional analysis, so the
% constructor pins the actuator model and its forward-difference Jacobian.
mcfg = mhe_config(PFCS, "ACTUATOR_CMDLINE");
meta = studyMeta(mcfg);

checks.IV1a = assessAnalyticOracle();
[checks.IV1b, dataB] = assessFixedLoadRank(mcfg);
checks.IV1c = assessPhysicalMap(mcfg, dataB);
checks.IV1d = assessLoadSeparation(PFCS, mcfg);
checks.IV2 = assessNoiseCoordinates(mcfg);
checks.IV3 = assessLinearGaussian();
[checks.IV4, dataD] = assessScenarioRank(mcfg);
[checks.IV5, dataE] = assessWindowSweep(mcfg);
checks.IV6 = assessFailLoudContracts(mcfg);
[checks.IV7, dataF] = assessReducedModelSweep(mcfg);

checks.overall_pass = checks.IV1a.pass && checks.IV1b.pass && ...
    checks.IV1c.pass && checks.IV1d.pass && checks.IV2.pass && ...
    checks.IV3.pass && checks.IV4.pass && checks.IV5.pass && ...
    checks.IV6.pass && checks.IV7.pass;

% Numerical evidence is persisted BEFORE any plotting: a figure-layer
% failure must never destroy a completed analysis, as it did on the first
% run of this study.
summaryPath = fullfile(resultDir, 'g09a_identifiability_summary.txt');
writeSummary(summaryPath, meta, checks);
matPath = fullfile(resultDir, 'g09a_identifiability_results.mat');
save(matPath, 'meta', 'checks', 'dataB', 'dataD', 'dataE', 'dataF', ...
    'mcfg');

plotStudy(dataD, dataE, meta, ...
    fullfile(resultDir, 'G09A_identifiability.png'));

report.status = meta.status;
report.conclusion_allowed = meta.conclusion_allowed;
report.overall_pass = checks.overall_pass;
report.result_dir = string(resultDir);
report.summary_file = string(summaryPath);
report.results_file = string(matPath);
report.checks = checks;

fprintf('\nG09-A identifiability study: pass=%d\n', checks.overall_pass);
fprintf('Status: %s; conclusion_allowed=false\n', meta.status);
fprintf('Results: %s\n\n', resultDir);
end

% ---------------------------------------------------------------- meta ---

function meta = studyMeta(mcfg)
meta.status = "UNVALIDATED_SMOKE_TEST_ONLY";
meta.conclusion_allowed = false;
meta.gate = "G09-A";
meta.scope = "identifiability analysis only; designs no estimator";
meta.formal_data_case = mcfg.formalDataCaseId;
meta.nuisance_count = mcfg.nuisanceCount;
meta.rank_tolerance_formal = 1e-6;
meta.rank_tolerance_robustness = [1e-5, 1e-6, 1e-7];
% Absolute MES gate. The physical support is kappa in [3, 6] 1/rad, the
% engineering resolution is 10% of that band, and the detectable-effect
% factor is z_0.975 + z_0.80 = 2.802. In normalized coordinates the support
% width is 3/kappa_nominal, so the gate differs between the front-derived
% and rear-derived coordinates.
meta.mes_z_factor = 2.80158;
% Effect sizes live in rho; the CRLB gate lives in rho^2. They are recorded
% as separate fields with their units in the names so a standard deviation
% can never be compared against a variance.
meta.mes_effect_rho13 = 0.075;
meta.mes_effect_rho24 = 0.09375;
% Derived here exactly as in IV5 and IV7, never transcribed: the published
% 7.165e-4 / 1.119e-3 are four-significant-figure roundings, and storing
% them in meta while the checks used the exact values left the summary
% header disagreeing with the verdicts printed below it.
meta.crlb_gate_rho13_sq = (meta.mes_effect_rho13 / meta.mes_z_factor)^2;
meta.crlb_gate_rho24_sq = (meta.mes_effect_rho24 / meta.mes_z_factor)^2;
meta.crlb_gate_declared_literal = [7.165e-4, 1.119e-3];
% 20 ms is the G09-A REFERENCE LINE for the offline profiling proxy only.
% The formal MHE real-time budget is not gated in this study.
meta.reference_line_s = 0.020;
meta.realtime_gate_deferred_to = "G09-B";
meta.parameter_status = mcfg.parameter_status;
meta.predictions_declared_before_run = true;
meta.created = string(datetime('now', 'TimeZone', 'local'));
end

% -------------------------------------------------------------- IV1a -----

function m = assessAnalyticOracle()
% Assemble the regression structure directly from prescribed slip
% sequences, bypassing the vehicle model, so the rank machinery is tested on
% its own. Phi_k = [af, ar*cd, 0, 0; 0, 0, af, -ar*cd].
tol = 1e-6;
n = 40;

zero = buildOracleInformation(zeros(n, 1), zeros(n, 1), zeros(n, 1));
collinear = buildOracleInformation(linspace(0.01, 0.05, n).', ...
    linspace(0.01, 0.05, n).', zeros(n, 1));
independent = buildOracleInformation( ...
    0.02 * sin(linspace(0, 3*pi, n)).', ...
    0.03 * cos(linspace(0, 2*pi, n)).', ...
    0.2 * ones(n, 1));

m.rank_zero_slip = numericalRank(zero, tol);
m.rank_collinear_slip = numericalRank(collinear, tol);
m.rank_independent = numericalRank(independent, tol);
m.pass = m.rank_zero_slip == 0 && m.rank_collinear_slip == 2 && ...
    m.rank_independent == 4;
end

function I = buildOracleInformation(alphaFront, alphaRear, delta)
I = zeros(4);
for k = 1:numel(alphaFront)
    cd = cos(delta(k));
    Phi = [alphaFront(k), alphaRear(k)*cd, 0, 0; ...
        0, 0, alphaFront(k), -alphaRear(k)*cd];
    I = I + Phi.' * Phi;
end
I = (I + I.') / 2;
end

function r = numericalRank(I, tol)
s = svd(I);
if max(s) <= 0
    r = 0;
else
    r = sum(s > tol * max(s));
end
end

% -------------------------------------------------------------- IV1b -----

function [m, data] = assessFixedLoadRank(mcfg)
% Full causal pipeline at a FIXED load. The outcome is reported, not
% asserted: the physical two-manifold constrains the true parameter, not the
% estimator's parameter space, so rank 4 here is legitimate.
tWindow = 3.0;
scenario = buildScenario("turn_R52", mcfg, 1.25, "empty");
[out, z0] = scenarioInformation(scenario, mcfg, tWindow, "free", 1e-6);

data.scenario = scenario;
data.out = out;
data.tWindow = tWindow;
data.z0 = z0;
m.data_case_id = out.data_case_id;
m.rank_reported = out.rank;
m.eigenvalues = out.eigenvalues(:).';
m.condition_number = out.condition_number;
m.is_psd = out.is_psd;
m.min_eigenvalue_raw = out.min_eigenvalue_raw;
% The check is that the computation is well posed and honestly labelled,
% NOT that the rank takes a particular value.
m.pass = out.is_psd && out.data_case_id == mcfg.formalDataCaseId && ...
    all(isfinite(out.eigenvalues));
end

% -------------------------------------------------------------- IV1c -----

function m = assessPhysicalMap(mcfg, dataB)
% The two-parameter physical model at fixed m, Iz, lf, lr maps into the four
% effective coefficients through T2: each theta_i is LINEAR in its own
% kappa, so in normalized coordinates the map is exactly the M2 structure.
%
% S2 is obtained by finite-differencing the measurement prediction with
% respect to the TWO-parameter coordinate sigma directly, then applying the
% same nuisance projection. It is NOT formed as S4*T2 -- comparing
% T2'*I4*T2 against itself would be a tautology that can never fail, which
% is what the first revision of this check did.
maps = mhe_reduction_maps();
T2 = maps.M2.T;
scenario = dataB.scenario;

% Both sides of the comparison must be differentiated with the SAME step.
% Sweeping only the S2 step while S4, Qn and I4 stayed at the FIM default
% compared a 1e-4 derivative against a 1e-6 one, so the residual floor that
% produced was a property of the mismatch, not of the map under test.
% The audit step is 1e-4; the acceptance criterion stays 1e-6, and the sweep
% is recorded so the choice is visible rather than tuned to pass.
step = 1e-4;
stepSweep = [3e-4, 1e-4, 1e-6];
sweepSensitivity = zeros(size(stepSweep));
sweepCongruence = zeros(size(stepSweep));
for s = 1:numel(stepSweep)
    trial = compareReduction(scenario, mcfg, dataB.tWindow, T2, ...
        stepSweep(s));
    sweepSensitivity(s) = trial.sensitivity_relative_residual;
    sweepCongruence(s) = trial.congruence_relative_residual;
end
formal = compareReduction(scenario, mcfg, dataB.tWindow, T2, step);
I4 = formal.I4;
I2direct = formal.I2;

% T2 derived INDEPENDENTLY from the kappa -> theta physical formulas by
% finite difference, so the two sides of this check no longer share the one
% matrix they are supposed to be validating.
T2phys = physicalReductionMap(mcfg);
m.T2 = T2;
m.T2_phys_normalized = T2phys;
m.T2_map_residual = max(abs(T2phys - T2), [], 'all');
m.fd_step_used = step;
m.fd_step_sweep = stepSweep;
m.fd_step_sweep_sensitivity_residual = sweepSensitivity;
m.fd_step_sweep_congruence_residual = sweepCongruence;
m.rank_I4 = numericalRank(I4, 1e-6);
m.rank_I2 = numericalRank(I2direct, 1e-6);
m.sensitivity_scale = formal.sensitivity_scale;
m.sensitivity_relative_residual = formal.sensitivity_relative_residual;
m.congruence_relative_residual = formal.congruence_relative_residual;
% Guard against the degenerate agreement S2 = S4 = 0, which would satisfy
% every residual test above while proving nothing at all.
m.sensitivity_nonzero = m.sensitivity_scale > 1e-9;
% Rank <= 2 is a property of the reduced MODEL, by construction, and says
% nothing about whether the load was held fixed.
m.pass = m.rank_I2 <= 2 && ...
    m.sensitivity_nonzero && ...
    m.sensitivity_relative_residual <= 1e-6 && ...
    m.congruence_relative_residual <= 1e-6 && ...
    m.T2_map_residual <= 1e-6;
end

function T2 = physicalReductionMap(mcfg)
% Numerically differentiate the effective coefficients with respect to the
% normalized cornering-stiffness coefficients (kappa_f, kappa_r) through the
% physical formula chain, then express the result in normalized rho
% coordinates and scale each column to unit leading entry. This must
% reproduce the declared M2 structure without ever referencing it.
PFCS = init_pfcs18_params();
kappaF0 = abs(PFCS.plant.Calpha0(1)) / PFCS.plant.Fz0(1);
kappaR0 = abs(PFCS.plant.Calpha0(3)) / PFCS.plant.Fz0(3);
step = 1e-6;
base = [kappaF0; kappaR0];

T2 = zeros(4, 2);
for j = 1:2
    e = zeros(2, 1);
    e(j) = step;
    thetaPlus = thetaFromKappa(PFCS, base + e, mcfg.xRef);
    thetaMinus = thetaFromKappa(PFCS, base - e, mcfg.xRef);
    dTheta = (thetaPlus - thetaMinus) / (2 * step);
    T2(:, j) = dTheta ./ abs(mcfg.theta0);
end
for j = 1:2
    idx = find(abs(T2(:, j)) > 1e-12, 1, 'first');
    if isempty(idx)
        error('PFCS:G09AStudy:DegenerateMap', ...
            'The physical reduction map has a null column.');
    end
    T2(:, j) = T2(:, j) / T2(idx, j);
end
T2(abs(T2) < 1e-12) = 0;
end

function theta = thetaFromKappa(PFCS, kappa, xRef)
p = PFCS.plant;
p.Calpha0 = -[kappa(1) * p.Fz0(1); kappa(1) * p.Fz0(2); ...
    kappa(2) * p.Fz0(3); kappa(2) * p.Fz0(4)];
PFCS.plant = p;
theta = effectiveThetaAtLoad(PFCS, 0.0, xRef);
end

function trial = compareReduction(scenario, mcfg, tWindow, T2, fdStep)
% One consistent comparison at a single finite-difference step: the FIM (and
% therefore S4, Qn and I4) is recomputed with the SAME step used for the
% direct two-parameter difference, so the two derivatives being compared are
% differentiated identically.
[out, z0] = scenarioInformation(scenario, mcfg, tWindow, "free", 1e-6, ...
    fdStep);
win = scenario.windowFactory(tWindow);
sigmaRows = whitenedSigmaVector(win, mcfg, scenario.scfg);
S4 = out.S_data;
Qn = out.nuisance_basis;

S2 = zeros(numel(sigmaRows), 2);
for j = 1:2
    e = zeros(2, 1);
    e(j) = fdStep;
    zp = z0; zp(9:12) = z0(9:12) + T2 * e;
    zm = z0; zm(9:12) = z0(9:12) - T2 * e;
    dz = (mhe_window_measurements(zp, win, mcfg, scenario.scfg) - ...
        mhe_window_measurements(zm, win, mcfg, scenario.scfg)) / ...
        (2 * fdStep);
    S2(:, j) = dz ./ sigmaRows;
end
if ~isempty(Qn)
    S2 = S2 - Qn * (Qn.' * S2);
end

I2 = S2.' * S2;
I2 = (I2 + I2.') / 2;
reference = T2.' * out.I_data * T2;

trial.fd_step = fdStep;
trial.S2 = S2;
trial.I2 = I2;
trial.I4 = out.I_data;
trial.sensitivity_scale = max(abs(S4 * T2), [], 'all');
trial.sensitivity_relative_residual = ...
    max(abs(S2 - S4 * T2), [], 'all') / ...
    max(trial.sensitivity_scale, realmin);
trial.congruence_relative_residual = max(abs(I2 - reference), [], 'all') / ...
    max(max(abs(reference), [], 'all'), realmin);
end

function sigmaRows = whitenedSigmaVector(win, mcfg, scfg)
% Per-row measurement standard deviation for the window, matching the
% whitening mhe_window_fim applies (noise plus quantization variance).
sigmaRows = zeros(win.totalComponents, 1);
row = 0;
for k = 1:numel(win.events)
    name = win.events(k).name;
    idx = find([scfg.channels.name] == name, 1);
    comp = win.events(k).components(:);
    s = scfg.channels(idx).sigma(comp);
    q = scfg.channels(idx).quant(comp);
    n = numel(comp);
    sigmaRows(row + 1:row + n) = sqrt(s(:).^2 + (q(:).^2) / 12);
    row = row + n;
end
if row ~= win.totalComponents || ~isfield(mcfg, 'theta0')
    error('PFCS:G09AStudy:SigmaRows', ...
        'Whitening vector does not match the declared window rows.');
end
end

% -------------------------------------------------------------- IV1d -----

function theta = effectiveThetaAtLoad(PFCS, payload, xRef)
% Effective coefficients at the structural station for a given payload.
% thetabar_1 = theta_1 + e*theta_3 and thetabar_2 = theta_2 - e*theta_4 with
% e = xRef - x_CG; theta_3, theta_4 keep their physical form. At the empty
% load e = 0 and this reproduces controller_theta_nominal exactly.
p = PFCS.plant;
model = p.massModel;
model.time = 0;
model.payload = payload;
props = pfcs_mass_properties(model, 0.0);

L = props.lf + props.lr;
FzF = props.m * p.g * props.lr / (2 * L);
FzR = props.m * p.g * props.lf / (2 * L);
CwF = p.Calpha0(1) * (FzF / p.Fz0(1))^p.loadExponent;
CwR = p.Calpha0(3) * (FzR / p.Fz0(3))^p.loadExponent;
Cf = 2 * CwF;
Cr = 2 * CwR;

t1 = Cf / props.m;
t2 = Cr / props.m;
t3 = props.lf * Cf / props.Iz;
t4 = props.lr * Cr / props.Iz;
e = xRef - props.lr;
theta = [t1 + e * t3; t2 - e * t4; t3; t4];
end

function m = assessLoadSeparation(PFCS, mcfg)
% Empty and full load are analysed as separate quasi-static windows. Mixing
% them would raise the apparent rank only by violating the constant-parameter
% assumption the window rests on, so the in-window CG drift is measured and
% reported as the evidence for freezing e.
massModel = PFCS.plant.massModel;
vx = 1.25;
windowSeconds = 3.0;
mdotPerMetre = 7.0;

emptyProps = pfcs_mass_properties(massModel, 0.0);
fullModel = massModel;
fullModel.time = 0;
fullModel.payload = max(massModel.payload);
fullProps = pfcs_mass_properties(fullModel, 0.0);

eEmpty = mcfg.xRef - emptyProps.lr;
eFull = mcfg.xRef - fullProps.lr;

% In-window CG drift: the payload grows by mdot * vx * T over the window.
payloadRate = mdotPerMetre * vx;
deltaPayload = payloadRate * windowSeconds;
driftModel = massModel;
driftModel.time = 0;
driftModel.payload = deltaPayload;
driftProps = pfcs_mass_properties(driftModel, 0.0);
deltaE = abs((mcfg.xRef - driftProps.lr) - eEmpty);
eDot = deltaE / windowSeconds;

m.e_empty = eEmpty;
m.e_full = eFull;
m.e_range = abs(eFull - eEmpty);
m.window_seconds = windowSeconds;
% The 7 kg per metre fill rate is a DECLARED UNVALIDATED working assumption
% (no measured mass-flow record exists); the drift evidence below is
% conditional on it.
m.fill_rate_kg_per_m = mdotPerMetre;
m.fill_rate_status = "UNVALIDATED_DECLARED_ASSUMPTION";
m.payload_added_kg = deltaPayload;
m.delta_e_in_window = deltaE;
m.e_dot = eDot;
m.drift_fraction_of_range = deltaE / max(abs(eFull - eEmpty), realmin);
m.freeze_threshold = 0.05;

% Empty and full load are analysed as SEPARATE quasi-static windows, each
% with its own true effective theta actually driving the trajectory. They
% are never pooled: pooling could only raise the apparent rank by breaking
% the constant-parameter assumption the window rests on.
thetaEmpty = effectiveThetaAtLoad(PFCS, 0.0, mcfg.xRef);
thetaFull = effectiveThetaAtLoad(PFCS, max(massModel.payload), mcfg.xRef);
m.theta_empty = thetaEmpty(:).';
m.theta_full = thetaFull(:).';
m.theta_relative_shift = max(abs(thetaFull - thetaEmpty) ./ abs(thetaEmpty));

emptyScenario = buildScenario("turn_R52", mcfg, vx, "empty");
fullScenario = buildScenario("turn_R52", mcfg, vx, "full");
outEmpty = scenarioInformation(emptyScenario, mcfg, windowSeconds, ...
    "free", 1e-6);
outFull = scenarioInformation(fullScenario, mcfg, windowSeconds, ...
    "free", 1e-6);
m.rank_empty = outEmpty.rank;
m.rank_full = outFull.rank;
m.crlb_empty = outEmpty.crlb_marginal(:).';
m.crlb_full = outFull.crlb_marginal(:).';
m.both_psd = outEmpty.is_psd && outFull.is_psd;
m.analysed_separately = true;
% The two load cases must actually differ, both must carry the formal data
% identity, and neither may return NaN: without these the "separate loads"
% claim could be satisfied by running the same case twice.
m.loads_actually_differ = m.theta_relative_shift > 1e-3;
m.both_formally_labelled = ...
    outEmpty.data_case_id == mcfg.formalDataCaseId && ...
    outFull.data_case_id == mcfg.formalDataCaseId;
m.no_nan_outputs = ~any(isnan([outEmpty.crlb_marginal(:); ...
    outFull.crlb_marginal(:); outEmpty.eigenvalues(:); ...
    outFull.eigenvalues(:)]));

% The freeze is defensible when the in-window drift is a small fraction of
% the full-load excursion it is being frozen against.
m.pass = m.drift_fraction_of_range < m.freeze_threshold && ...
    abs(eEmpty) <= 1e-12 && m.both_psd && m.loads_actually_differ && ...
    m.both_formally_labelled && m.no_nan_outputs;
end

% --------------------------------------------------------------- IV2 -----

function m = assessNoiseCoordinates(mcfg)
% The synchronized derived pair is a linear function of the SAME raw draws,
% so its covariance is G*R_raw*G'. The lever-arm term makes vy_m depend on
% the gyro sample, which correlates it with r_m. Using raw and derived
% residuals together would count one noise realization twice.
scfg = sensor_config("SENS-NOISY-SYNC");
iGnss = find([scfg.channels.name] == "gnss", 1);
iImu = find([scfg.channels.name] == "imu", 1);
sigmaGnss = scfg.channels(iGnss).sigma;
sigmaR = scfg.channels(iImu).sigma(1);
lever = scfg.xRef - scfg.antennaX;

nDraw = 200000;
rs = RandStream('threefry', 'Seed', 909);
psi = 0.3;
vxOp = 1.25;
vyOp = 0.05;
VXop = vxOp * cos(psi) - vyOp * sin(psi);
VYop = vxOp * sin(psi) + vyOp * cos(psi);

nVX = sigmaGnss(4) * randn(rs, nDraw, 1);
nVY = sigmaGnss(5) * randn(rs, nDraw, 1);
nPsi = sigmaGnss(3) * randn(rs, nDraw, 1);
nR = sigmaR * randn(rs, nDraw, 1);

% Linearized derived quantities about the operating point. The heading term
% matters: vy_m = -VX sin(psi) + VY cos(psi) + lever*r, so a heading error
% rotates the whole ground-velocity vector into the lateral channel with
% gain -(VX cos psi + VY sin psi).
headingGain = -(VXop * cos(psi) + VYop * sin(psi));
vyErr = -nVX * sin(psi) + nVY * cos(psi) + headingGain * nPsi + lever * nR;
rErr = nR;
empirical = cov([vyErr, rErr]);

analyticCov = lever * sigmaR^2;
analyticVar = (sigmaGnss(4) * sin(psi))^2 + ...
    (sigmaGnss(5) * cos(psi))^2 + (headingGain * sigmaGnss(3))^2 + ...
    (lever * sigmaR)^2;

m.lever_arm_m = lever;
m.analytic_cov_vy_r = analyticCov;
m.empirical_cov_vy_r = empirical(1, 2);
m.cov_relative_error = abs(empirical(1, 2) - analyticCov) / abs(analyticCov);
m.analytic_var_vy = analyticVar;
m.empirical_var_vy = empirical(1, 1);
m.var_relative_error = abs(empirical(1, 1) - analyticVar) / analyticVar;
m.correlation = empirical(1, 2) / sqrt(empirical(1, 1) * empirical(2, 2));
m.heading_gain = headingGain;
m.heading_variance_share = (headingGain * sigmaGnss(3))^2 / analyticVar;
% Correlation is non-zero and matches the analytic value: the derived pair
% cannot be treated as independent, and it cannot be stacked with the raw
% residuals it is built from.
m.pass = m.cov_relative_error < 0.05 && m.var_relative_error < 0.05 && ...
    abs(m.correlation) > 0.05 && abs(mcfg.antennaLeverArm + lever) < 1e-12;
end

% --------------------------------------------------------------- IV3 -----

function m = assessLinearGaussian()
% In the linear-Gaussian case the WLS covariance, the inverse information
% and the empirical Monte Carlo covariance must agree. The CRLB is a bound,
% so the nonlinear estimator is NOT required to attain it; bias, efficiency
% and coverage are reported at G09-B instead.
rs = RandStream('threefry', 'Seed', 4242);
H = [1 0; 1 1; 0 1; 2 -1];
sigma = [0.10; 0.20; 0.15; 0.30];
Rinv = diag(1 ./ sigma.^2);
xTrue = [0.4; -0.7];

I = H.' * Rinv * H;
crlb = I \ eye(2);

nTrial = 20000;
estimates = zeros(nTrial, 2);
for k = 1:nTrial
    y = H * xTrue + sigma .* randn(rs, 4, 1);
    estimates(k, :) = ((H.' * Rinv * H) \ (H.' * Rinv * y)).';
end
empirical = cov(estimates);

m.crlb_diag = diag(crlb).';
m.empirical_diag = diag(empirical).';
m.max_relative_error = max(abs(diag(empirical) - diag(crlb)) ./ diag(crlb));
m.bias = mean(estimates, 1) - xTrue.';
m.max_abs_bias = max(abs(m.bias));
% Three standard errors of the mean, not nine: the earlier expression
% multiplied the 3-sigma bound by another factor of three.
m.bias_tolerance_3sem = 3 * sqrt(max(diag(crlb)) / nTrial);
m.pass = m.max_relative_error < 0.05 && ...
    m.max_abs_bias < m.bias_tolerance_3sem;
end

% --------------------------------------------------------------- IV4 -----

function [m, data] = assessScenarioRank(mcfg)
% Data-only rank and eigen-structure per excitation class, at three relative
% thresholds. 1e-6 is the formal criterion; the others are reported so the
% verdict's sensitivity to the threshold is visible.
names = ["straight", "turn_R52", "turn_R58", "sbend"];
tolerances = [1e-5, 1e-6, 1e-7];
data.names = names;
data.rank = zeros(numel(names), numel(tolerances));
data.eigenvalues = zeros(numel(names), 4);
data.eigenvectors = zeros(numel(names), 4, 4);
data.crlb = zeros(numel(names), 4);
data.condition = zeros(numel(names), 1);
data.weakestDirection = zeros(numel(names), 4);

allPsd = true;
allLabelled = true;
for i = 1:numel(names)
    scenario = buildScenario(names(i), mcfg, 1.25, "empty");
    for j = 1:numel(tolerances)
        out = scenarioInformation(scenario, mcfg, 3.0, "free", ...
            tolerances(j));
        data.rank(i, j) = out.rank;
        if tolerances(j) == 1e-6
            data.eigenvalues(i, :) = out.eigenvalues(:).';
            % Eigenvectors are retained: the rank alone says HOW MANY
            % directions are resolved, not WHICH combinations of the four
            % effective coefficients they are.
            data.eigenvectors(i, :, :) = out.eigenvectors;
            data.crlb(i, :) = out.crlb_marginal(:).';
            data.condition(i) = out.condition_number;
            data.weakestDirection(i, :) = out.eigenvectors(:, end).';
            allPsd = allPsd && out.is_psd;
            allLabelled = allLabelled && ...
                out.data_case_id == mcfg.formalDataCaseId;
        end
    end
end

m.tolerances = tolerances;
m.rank_matrix = data.rank;
m.formal_rank = data.rank(:, 2).';
% max - min rather than range(): the Statistics Toolbox is not a declared
% dependency of this project.
m.rank_stable_across_tolerances = ...
    all(max(data.rank, [], 2) - min(data.rank, [], 2) == 0);
m.all_psd = allPsd;
m.all_formally_labelled = allLabelled;
m.straight_rank = data.rank(names == "straight", 2);
m.turn_rank = data.rank(names == "turn_R52", 2);
% Eigenvector health. A basis vector is only a meaningful "direction" when
% the corresponding eigenvalue is isolated; if the two smallest eigenvalues
% are nearly equal the individual vectors are arbitrary within their span,
% so the weak SUBSPACE is reported instead of a single vector.
turnIdx = find(names == "turn_R52", 1);
Vturn = squeeze(data.eigenvectors(turnIdx, :, :));
sTurn = data.eigenvalues(turnIdx, :);
m.eigenvectors_finite = all(isfinite(data.eigenvectors(:)));
m.orthogonality_residual = max(abs(Vturn.' * Vturn - eye(4)), [], 'all');
degenerateGap = 0.10;
if sTurn(3) > 0
    m.weak_eigen_gap_ratio = (sTurn(3) - sTurn(4)) / max(sTurn(3), realmin);
else
    m.weak_eigen_gap_ratio = 0;
end
m.weak_subspace_dim = 1 + double(m.weak_eigen_gap_ratio < degenerateGap);
if m.weak_subspace_dim == 1
    m.weakest_direction_turn = data.weakestDirection(turnIdx, :);
    m.weak_direction_is_unique = true;
else
    % Degenerate: report the span, not an arbitrary basis vector.
    m.weakest_direction_turn = nan(1, 4);
    m.weak_direction_is_unique = false;
end
m.pass = allPsd && allLabelled && all(isfinite(data.eigenvalues(:))) && ...
    m.eigenvectors_finite && m.orthogonality_residual <= 1e-9;
end

% --------------------------------------------------------------- IV5 -----

function [m, data] = assessWindowSweep(mcfg)
% M4 window sweep: effect sizes in rho against the CRLB gate in rho^2, an
% OFFLINE finite-difference wall-clock proxy (no real-time claim), and the
% static-closure provenance assertion.
windows = [1.0, 2.0, 3.0, 4.0, 6.0];
names = ["turn_R52", "sbend"];
% Derived from the declared effect sizes, as in IV7: the published literals
% are roundings of (MES/z)^2 and must not be transcribed as the gate itself.
zFactorGate = 2.80158;
gate = ([0.075; 0.09375; 0.075; 0.09375] / zFactorGate).^2;

data.windows = windows;
data.names = names;
data.crlb = nan(numel(names), numel(windows), 4);
data.mde = nan(numel(names), numel(windows), 4);
data.rank = zeros(numel(names), numel(windows));
data.jacobianSeconds = nan(numel(names), numel(windows));

zFactor = 2.80158;
for i = 1:numel(names)
    scenario = buildScenario(names(i), mcfg, 1.25, "empty");
    for j = 1:numel(windows)
        tStart = tic;
        out = scenarioInformation(scenario, mcfg, windows(j), "free", 1e-6);
        data.jacobianSeconds(i, j) = toc(tStart);
        data.rank(i, j) = out.rank;
        data.crlb(i, j, :) = out.crlb_marginal(:).';
        data.mde(i, j, :) = zFactor * sqrt(out.crlb_marginal(:).');
    end
end

satisfied = false(numel(names), numel(windows));
for i = 1:numel(names)
    for j = 1:numel(windows)
        crlb = squeeze(data.crlb(i, j, :));
        satisfied(i, j) = all(isfinite(crlb)) && all(crlb <= gate);
    end
end
data.gateSatisfied = satisfied;

m.windows_s = windows;
% Units are kept distinct on purpose: the MES/MDE effect sizes live in rho,
% the CRLB gate lives in rho^2. Naming them alike invites comparing a
% standard deviation against a variance.
m.mes_effect_rho13 = 0.075;
m.mes_effect_rho24 = 0.09375;
m.crlb_gate_rho13_sq = gate(1);
m.crlb_gate_rho24_sq = gate(2);
m.crlb_gate_declared_literal = [7.165e-4, 1.119e-3];
m.gate_satisfied_any = any(satisfied(:));
m.min_window_meeting_gate_s = NaN;
if m.gate_satisfied_any
    idx = find(any(satisfied, 1), 1, 'first');
    m.min_window_meeting_gate_s = windows(idx);
end
m.best_mde_rho1_rho = min(data.mde(:, :, 1), [], 'all');
m.best_mde_rho2_rho = min(data.mde(:, :, 2), [], 'all');

% OFFLINE PROFILING PROXY ONLY. This times a finite-difference Jacobian in
% interpreted MATLAB, which is an upper bound on one Gauss-Newton iteration
% and is not a real-time measurement of anything. It cannot establish that
% an online MHE meets 20 ms; the formal real-time gate belongs to G09-B,
% with an analytic or adjoint Jacobian and a repeatability protocol.
% Wall-clock of the whole offline FD-FIM evaluation in interpreted MATLAB.
% It is NOT a bound on one Gauss-Newton iteration and NOT a real-time
% measurement: it includes window rebuild, 15 two-sided rollouts and the
% projection, none of which an online MHE would repeat that way.
m.offline_fd_fim_walltime_proxy_s = max(data.jacobianSeconds(:));
m.reference_line_s = 0.020;
m.is_realtime_proof = false;
m.realtime_gate_deferred_to = "G09-B";

% Provenance, not prefix-sniffing. A field-name scan is a false-green check;
% what must hold is that the estimation path consumes ONLY the declared
% synthetic operating point, the declared sensor profile/seed and the
% declared command source -- never a Plant/Truth signal.
scenario = buildScenario("turn_R52", mcfg, 1.25, "empty");
win = scenario.windowFactory(3.0);
m.operating_point_source = scenario.operatingPointSource;
m.sensor_profile = scenario.sensorProfile;
m.sensor_seed = scenario.seed;
m.command_source = string(win.steerHistory.sourceId);
m.operating_point_declared = ...
    m.operating_point_source == "ESTIMATION_MODEL_SYNTHETIC";
m.command_source_declared = ...
    m.command_source == "DECLARED_SYNTHETIC_PROFILE";

isolation = staticIsolationCheck();
m.dependency_closure_size = isolation.dependency_count;
m.forbidden_dependencies = isolation.forbidden_list;
m.static_isolation_ok = isolation.ok;

crlbAll = data.crlb(:);
mdeAll = data.mde(:);
finiteMask = isfinite(crlbAll);
m.crlb_any_nan = any(isnan(crlbAll));
m.mde_any_nan = any(isnan(mdeAll));
m.resolvable_entries = sum(finiteMask);
% MDE and CRLB must remain consistent wherever the direction is resolvable:
% MDE = z * sqrt(CRLB), an effect size in rho against a variance in rho^2.
% When NO direction is resolvable the comparison is vacuous rather than
% satisfied, so it is recorded as such: max([]) would otherwise return an
% empty and turn the pass expression into an error or a silent false.
if any(finiteMask)
    m.mde_crlb_consistency = max(abs(mdeAll(finiteMask) - ...
        zFactor * sqrt(crlbAll(finiteMask))));
    m.consistency_vacuous = false;
else
    m.mde_crlb_consistency = 0;
    m.consistency_vacuous = true;
end

m.pass = m.operating_point_declared && m.command_source_declared && ...
    m.static_isolation_ok && ~m.crlb_any_nan && ~m.mde_any_nan && ...
    m.mde_crlb_consistency <= 1e-12 && all(isfinite(data.rank(:)));
end

function isolation = staticIsolationCheck()
% Static dependency closure, not a call-stack snapshot. A stack check can
% only say that the Plant is not executing at this instant; it can never
% establish that it was not executed earlier, so it is structurally
% false-green. The closure of the estimation path is computed instead and
% checked against a forbidden list.
% The closure must cover THIS study script as well, not only the MHE
% library: the scenario generator, the operating-point rollout and the
% stream synthesis all live here, and a Truth dependency introduced at that
% level would be invisible to a library-only scan.
entryPoints = {'analyze_parameter_identifiability', 'mhe_window_build', ...
    'mhe_window_measurements', 'mhe_window_fim', 'mhe_model_rhs'};
forbidden = {'plant_known_18state_sfun', 'plant_known_sfun'};
names = {};
try
    for i = 1:numel(entryPoints)
        files = matlab.codetools.requiredFilesAndProducts(entryPoints{i});
        for k = 1:numel(files)
            [~, base] = fileparts(files{k});
            names{end + 1} = base; %#ok<AGROW>
        end
    end
catch err
    % Inability to compute the closure is a failure, never a silent pass.
    error('PFCS:G09AStudy:IsolationCheck', ...
        'Static dependency closure could not be computed: %s', ...
        err.message);
end
names = unique(names);
found = intersect(names, forbidden);
isolation.dependency_count = numel(names);
isolation.forbidden_list = strjoin(found, ',');
isolation.ok = isempty(found);
end

% --------------------------------------------------------------- IV6 -----

function m = assessFailLoudContracts(mcfg)
% Fixed regressions for the contract guards, including the two prior-mode
% counterexamples. Before the guard existed, "free + disturbancePrior" was
% silently ignored and "free + disturbancePrior + thetaPrior" silently
% APPLIED the disturbance prior while still reporting the theta-prior-only
% identity, a computation that did not match its own label.
scenario = buildScenario("turn_R52", mcfg, 1.25, "empty");
win = scenario.windowFactory(2.0);
z0 = [interp1(scenario.tGrid, scenario.X, win.tStart).'; ...
    scenario.rhoTrue(:); zeros(3, 1)];

base.nuisance = "free";
m.rejects_dprior_in_free = expectError(@() mhe_window_fim(z0, win, ...
    mcfg, scenario.scfg, setfield(base, 'disturbancePrior', [1 1 1])), ...
    'PFCS:G09AFim:PriorModeMismatch');

both = base;
both.disturbancePrior = [1 1 1];
both.thetaPrior = [1 1 1 1];
m.rejects_dprior_with_tprior = expectError(@() mhe_window_fim(z0, win, ...
    mcfg, scenario.scfg, both), 'PFCS:G09AFim:PriorModeMismatch');

reduced = base;
reduced.allowReducedNuisance = true;
m.rejects_reduced_on_formal = expectError(@() mhe_window_fim(z0, win, ...
    mcfg, scenario.scfg, reduced), 'PFCS:G09AFim:ReducedMisapplied');

missing.nuisance = "prior";
m.rejects_prior_without_prior = expectError(@() mhe_window_fim(z0, win, ...
    mcfg, scenario.scfg, missing), 'PFCS:G09AFim:MissingPrior');

tampered = win;
tampered.events(1).tAvail = tampered.tTick + 999;
m.rejects_tampered_causality = expectError(@() mhe_window_measurements( ...
    z0, tampered, mcfg, scenario.scfg), 'PFCS:G09AWindow:Causality');

backwards = win;
backwards.events(1).tAvail = backwards.events(1).t - 1;
m.rejects_avail_before_sample = expectError(@() ...
    mhe_window_measurements(z0, backwards, mcfg, scenario.scfg), ...
    'PFCS:G09AWindow:Availability');

m.pass = m.rejects_dprior_in_free && m.rejects_dprior_with_tprior && ...
    m.rejects_reduced_on_formal && m.rejects_prior_without_prior && ...
    m.rejects_tampered_causality && m.rejects_avail_before_sample;
end

function [m, data] = assessReducedModelSweep(mcfg)
% Nested reduced models across the full window sweep. I_k = T_k' * I4 * T_k
% is the reduced information; the reduced coordinates inherit their support
% from the coordinates they scale, so sigma_f carries the rho1 gate and
% sigma_r the rho2 gate, and the single common scale of M1 takes the
% tighter of the two.
maps = mhe_reduction_maps();
windows = [1.0, 2.0, 3.0, 4.0, 6.0];
names = ["turn_R52", "sbend"];
zFactor = 2.80158;
% The gate is DERIVED from the declared effect size, not transcribed: the
% published literals 7.165e-4 and 1.119e-3 are four-significant-figure
% roundings of (MES/z)^2, so comparing against them exactly would fail on
% the rounding rather than on anything physical.
mesEffect = [0.075; 0.09375];
gateM2 = (mesEffect / zFactor).^2;
gateM1 = (min(mesEffect) / zFactor)^2;
declaredLiterals = [7.165e-4; 1.119e-3];

data.windows = windows;
data.names = names;
data.mdeM2 = nan(numel(names), numel(windows), 2);
data.mdeM1 = nan(numel(names), numel(windows));
data.rankM2 = zeros(numel(names), numel(windows));
data.rankM1 = zeros(numel(names), numel(windows));

allPsd = true;
allLabelled = true;
for i = 1:numel(names)
    scenario = buildScenario(names(i), mcfg, 1.25, "empty");
    for j = 1:numel(windows)
        out = scenarioInformation(scenario, mcfg, windows(j), "free", 1e-6);
        I4 = out.I_data;
        allPsd = allPsd && out.is_psd;
        allLabelled = allLabelled && ...
            out.data_case_id == mcfg.formalDataCaseId;

        I2 = maps.M2.T.' * I4 * maps.M2.T;
        data.rankM2(i, j) = numericalRank(I2, 1e-6);
        if data.rankM2(i, j) == 2
            C2 = I2 \ eye(2);
            data.mdeM2(i, j, :) = zFactor * sqrt(diag(C2)).';
        end

        I1 = maps.M1.T.' * I4 * maps.M1.T;
        data.rankM1(i, j) = numericalRank(I1, 1e-6);
        if data.rankM1(i, j) == 1
            data.mdeM1(i, j) = zFactor * sqrt(1 / I1);
        end
    end
end

crlbM2 = (squeeze(data.mdeM2(:, :, :)) / zFactor).^2;
crlbM1 = (data.mdeM1 / zFactor).^2;
m.windows_s = windows;
m.crlb_gate_m2_sq = gateM2.';
m.crlb_gate_m1_sq = gateM1;
m.best_mde_m2_sigma_f_rho = min(data.mdeM2(:, :, 1), [], 'all', 'omitnan');
m.best_mde_m2_sigma_r_rho = min(data.mdeM2(:, :, 2), [], 'all', 'omitnan');
m.best_mde_m1_rho = min(data.mdeM1(:), [], 'omitnan');
m.m2_gate_met_anywhere = any(crlbM2(:, :, 1) <= gateM2(1) & ...
    crlbM2(:, :, 2) <= gateM2(2), 'all');
m.m1_gate_met_anywhere = any(crlbM1(:) <= gateM1);
m.max_rank_m2 = max(data.rankM2(:));
m.max_rank_m1 = max(data.rankM1(:));

% Structural well-formedness of the sweep. Wherever a reduced model reaches
% full structural rank its MDE must be a finite real number, and the gate
% comparison must be the exact square of the effect size: a rho vs rho^2
% slip here would silently move every verdict.
fullRankM2 = data.rankM2 == 2;
fullRankM1 = data.rankM1 == 1;
mdeM2f = data.mdeM2(:, :, 1);
mdeM2r = data.mdeM2(:, :, 2);
m.m2_finite_where_full_rank = all(isfinite(mdeM2f(fullRankM2))) && ...
    all(isfinite(mdeM2r(fullRankM2))) && ...
    isreal(mdeM2f(fullRankM2)) && isreal(mdeM2r(fullRankM2));
m.m1_finite_where_full_rank = all(isfinite(data.mdeM1(fullRankM1))) && ...
    isreal(data.mdeM1(fullRankM1));
m.mes_effect_rho = mesEffect.';
m.declared_literal_gate = declaredLiterals.';
m.gate_literal_relative_error = ...
    max(abs(gateM2 - declaredLiterals) ./ declaredLiterals);
% The derived gate must reproduce the published literal to its stated
% precision; anything worse means the effect size and the gate have drifted
% apart rather than merely been rounded.
m.gate_conversion_consistent = m.gate_literal_relative_error <= 1e-3;
m.all_psd = allPsd;
m.all_formally_labelled = allLabelled;

% Whether any reduction becomes resolvable is the RESULT; the check only
% asserts the sweep itself is well formed.
m.pass = all(isfinite(data.rankM2(:))) && all(isfinite(data.rankM1(:))) && ...
    m.m2_finite_where_full_rank && m.m1_finite_where_full_rank && ...
    m.gate_conversion_consistent && allPsd && allLabelled;
end

function ok = expectError(fcn, identifier)
ok = false;
try
    fcn();
catch err
    ok = strcmp(err.identifier, identifier);
end
end

% ---------------------------------------------------------- scenarios ----

function scenario = buildScenario(name, mcfg, vx, loadState)
% Excitation classes matching the G06 path library, produced by driving the
% DECLARED estimation model with a synthetic 10 Hz ZOH steer profile. The
% study needs the operating trajectory the FIM is evaluated about; using the
% model's own trajectory keeps the analysis independent of the closed loop,
% which is validated separately at G09-B.
tEnd = 12.0;
Ts = mcfg.Tsync;
tCmd = (0:Ts:tEnd).';
deltaSs = atan(mcfg.wheelbase / sqrt(5.2^2 - (mcfg.aFront - ...
    (mcfg.wheelbase - mcfg.xRef))^2 + eps));
deltaSs = min(deltaSs, deg2rad(30.1));

switch string(name)
    case "straight"
        u = zeros(size(tCmd));
    case "turn_R52"
        u = deltaSs * min(1, max(0, (tCmd - 1) / 2));
    case "turn_R58"
        u = 0.9 * deltaSs * min(1, max(0, (tCmd - 1) / 2));
    case "sbend"
        u = deltaSs * sin(2 * pi * (tCmd - 1) / 8) .* (tCmd > 1);
    otherwise
        error('PFCS:G09AStudy:Scenario', 'Unknown scenario "%s".', name);
end

steerHistory.t = tCmd;
steerHistory.u = u;
steerHistory.sourceId = "DECLARED_SYNTHETIC_PROFILE";

% The load state enters the DYNAMICS through the true effective theta, which
% is the only way it can: the estimation model carries no mass. Recording a
% payload number without using it would make the load axis decorative.
PFCSlocal = init_pfcs18_params();
switch string(loadState)
    case "empty"
        trueTheta = effectiveThetaAtLoad(PFCSlocal, 0.0, mcfg.xRef);
    case "full"
        trueTheta = effectiveThetaAtLoad(PFCSlocal, ...
            max(PFCSlocal.plant.massModel.payload), mcfg.xRef);
    otherwise
        error('PFCS:G09AStudy:LoadState', ...
            'loadState must be "empty" or "full".');
end
rhoTrue = (trueTheta - mcfg.theta0) ./ abs(mcfg.theta0);

x0 = [0; 0; 0; vx; 0; 0; 0; 0];
theta = trueTheta;
d = zeros(3, 1);
dt = 0.005;
tGrid = (0:dt:tEnd).';
X = zeros(numel(tGrid), 8);
x = x0;
X(1, :) = x.';
for k = 2:numel(tGrid)
    u0 = steerAtLocal(steerHistory, tGrid(k-1));
    x = rk4Local(x, u0, theta, d, mcfg, dt);
    X(k, :) = x.';
end

scfg = sensor_config("SENS-NOISY-SYNC");
truthFcn = @(t) trajectoryToObservable(t, tGrid, X, mcfg);
streams = sensor_stream_generate(truthFcn, tEnd, scfg, 20260728);

scenario.name = string(name);
scenario.vx = vx;
scenario.loadState = string(loadState);
scenario.trueTheta = trueTheta;
scenario.rhoTrue = rhoTrue;
scenario.steerHistory = steerHistory;
scenario.tGrid = tGrid;
scenario.X = X;
scenario.scfg = scfg;
scenario.sensorProfile = scfg.profile;
scenario.seed = 20260728;
scenario.operatingPointSource = "ESTIMATION_MODEL_SYNTHETIC";
scenario.streams = streams;
scenario.tTick = tEnd - 1.0;
scenario.windowFactory = @(tWindow) mhe_window_build(streams, ...
    scenario.tTick, tWindow, steerHistory, mcfg, scfg);
end

function [out, z0] = scenarioInformation(scenario, mcfg, tWindow, ...
    nuisance, tol, fdStep)
win = scenario.windowFactory(tWindow);
% The FIM is evaluated AT the operating point the trajectory was generated
% with, so rho starts at its true offset rather than at zero: linearizing
% about the wrong parameter would report the sensitivity of a trajectory
% the data never followed.
z0 = [interp1(scenario.tGrid, scenario.X, win.tStart).'; ...
    scenario.rhoTrue(:); zeros(3, 1)];
opts.nuisance = nuisance;
opts.rankTolerance = tol;
if nargin >= 6 && ~isempty(fdStep)
    opts.fdStep = fdStep;
end
out = mhe_window_fim(z0, win, mcfg, scenario.scfg, opts);
end

function obs = trajectoryToObservable(t, tGrid, X, mcfg)
x = interp1(tGrid, X, min(max(t, tGrid(1)), tGrid(end))).';
obs.X = x(1);
obs.Y = x(2);
obs.psi = x(3);
obs.vx = x(4);
obs.vy = x(5);
obs.r = x(6);
obs.delta = x(7);
obs.cgFromRear = mcfg.xRef;
obs.ax = 0;
obs.ay = 0;
obs.omegaMot = 0;
end

function u = steerAtLocal(history, t)
idx = find(history.t <= t + 1e-12, 1, 'last');
if isempty(idx)
    idx = 1;
end
u = history.u(idx);
end

function x = rk4Local(x, u, theta, d, mcfg, h)
k1 = mhe_model_rhs(x, u, theta, d, mcfg);
k2 = mhe_model_rhs(x + h/2*k1, u, theta, d, mcfg);
k3 = mhe_model_rhs(x + h/2*k2, u, theta, d, mcfg);
k4 = mhe_model_rhs(x + h*k3, u, theta, d, mcfg);
x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end

% ------------------------------------------------------------- output ----

function plotStudy(dataD, dataE, meta, filePath)
figure('Visible', 'off', 'Position', [100 100 1200 720]);

subplot(2, 2, 1);
bar(dataD.rank);
set(gca, 'XTickLabel', cellstr(dataD.names(:)));
grid on; ylabel('data-only rank');
legend({'1e-5', '1e-6', '1e-7'}, 'Location', 'best');
title('IV4 rank vs relative threshold');

subplot(2, 2, 2);
semilogy(dataD.eigenvalues.', 'o-');
grid on; xlabel('eigen index'); ylabel('\lambda');
legend(cellstr(dataD.names(:)), 'Location', 'best', 'Interpreter', 'none');
title('IV4 eigen-spectrum (1e-6)');

subplot(2, 2, 3);
semilogy(dataE.windows, squeeze(dataE.mde(1, :, 1)), 'o-'); hold on;
semilogy(dataE.windows, squeeze(dataE.mde(1, :, 2)), 's-');
yline(0.075, '--'); yline(0.09375, ':');
grid on; xlabel('window [s]'); ylabel('MDE (normalized)');
legend({'\rho_1', '\rho_2', '\Delta_{MES,1/3}', '\Delta_{MES,2/4}'}, ...
    'Location', 'best');
title('IV5 detectable effect vs window');

subplot(2, 2, 4);
plot(dataE.windows, dataE.jacobianSeconds.' * 1e3, 'o-');
yline(20, '--');
grid on; xlabel('window [s]'); ylabel('FD Jacobian [ms]');
legend([cellstr(dataE.names(:)); {'20 ms reference line'}], ...
    'Location', 'best', 'Interpreter', 'none');
title('IV5 offline FD profiling proxy (not an RT proof)');

sgtitle(sprintf('G09-A identifiability (%s, conclusion_allowed=false)', ...
    meta.status), 'Interpreter', 'none');
exportgraphics(gcf, filePath, 'Resolution', 300);
close(gcf);
end

function writeSummary(path, meta, checks)
fid = fopen(path, 'w');
if fid < 0
    error('PFCS:G09AStudy:SummaryOpen', ...
        'Cannot open the study summary path.');
end
cleaner = onCleanup(@() fclose(fid));
fprintf(fid, 'Gate: %s\n', meta.gate);
fprintf(fid, 'Scope: %s\n', meta.scope);
fprintf(fid, 'Status: %s\n', meta.status);
fprintf(fid, 'Conclusion allowed: %d\n', meta.conclusion_allowed);
fprintf(fid, 'Formal data case: %s (nd = %d)\n', ...
    meta.formal_data_case, meta.nuisance_count);
fprintf(fid, 'Formal rank tolerance: %.3g (robustness %.3g / %.3g / %.3g)\n', ...
    meta.rank_tolerance_formal, meta.rank_tolerance_robustness);
fprintf(fid, ['MES effect size [rho]: rho1,rho3 = %.5g; ' ...
    'rho2,rho4 = %.5g (z = %.5f)\n'], ...
    meta.mes_effect_rho13, meta.mes_effect_rho24, meta.mes_z_factor);
fprintf(fid, ['CRLB gate [rho^2], derived as (MES/z)^2: ' ...
    'rho1,rho3 <= %.12g; rho2,rho4 <= %.12g\n'], ...
    meta.crlb_gate_rho13_sq, meta.crlb_gate_rho24_sq);
fprintf(fid, ['  published rounded literals (trace only): ' ...
    '%.4g / %.4g\n'], meta.crlb_gate_declared_literal(1), ...
    meta.crlb_gate_declared_literal(2));
fprintf(fid, ['Reference line for the offline profiling proxy: %.3f s ' ...
    '(NOT a real-time gate; formal budget deferred to %s)\n'], ...
    meta.reference_line_s, meta.realtime_gate_deferred_to);
fprintf(fid, 'Parameter status: %s\n', meta.parameter_status);
fprintf(fid, 'Predictions declared before run: %d\n', ...
    meta.predictions_declared_before_run);
fprintf(fid, 'Overall pass: %d\n\n', checks.overall_pass);

writeBlock(fid, 'IV1a analytic rank oracle', checks.IV1a);
writeBlock(fid, 'IV1b fixed-load rank (not predetermined)', checks.IV1b);
writeBlock(fid, 'IV1c two-parameter physical map', checks.IV1c);
writeBlock(fid, 'IV1d load separation and mass freeze', checks.IV1d);
writeBlock(fid, 'IV2 noise coordinates', checks.IV2);
writeBlock(fid, 'IV3 linear-Gaussian WLS/CRLB', checks.IV3);
writeBlock(fid, 'IV4 per-scenario rank', checks.IV4);
writeBlock(fid, ['IV5 M4 window sweep: CRLB gate [rho^2], offline ' ...
    'FD proxy, provenance'], checks.IV5);
writeBlock(fid, 'IV6 fail-loud contract regressions', checks.IV6);
writeBlock(fid, 'IV7 reduced-model (M2/M1) sweep', checks.IV7);

fprintf(fid, ['\nInterpretation: this study reports what the causal ' ...
    'measurements can resolve under the declared model and the ' ...
    'PHYSICS_DERIVED_UNVALIDATED parameters. It designs no estimator, ' ...
    'and a weak parameter-adaptation result is an admissible outcome ' ...
    'that must not be repaired by changing scenarios or weights.\n']);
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
    elseif isstring(value) && isscalar(value)
        fprintf(fid, '  %s: %s\n', field, value);
    elseif isnumeric(value) && numel(value) <= 8
        fprintf(fid, '  %s: [%s]\n', field, ...
            strjoin(compose('%.6g', value(:).'), ' '));
    end
end
fprintf(fid, '\n');
end
