function mcfg = mhe_config(PFCS, steeringModelId)
%MHE_CONFIG Single declared configuration for the G09 estimation model.
%
% The second input declares the causal steering sub-model:
%   "STEER_MEASUREMENT_INPUT"  runtime default (2026-08-15 revision):
%                               6-state body model with the calibrated
%                               measured steering angle as causal ZOH input
%   "MEASUREMENT_SMOOTHED"      8-state double-integrator smoothing model
%   "ACTUATOR_CMDLINE"          legacy G09-A command-line actuator model
% The G09-A entry pins its declared model by passing it explicitly.
%
% controller_theta_nominal supplies theta0 and the actuator identification,
% but it is expressed about the CENTRE OF MASS. The estimator works at the
% fixed structural reference station, so the structural distances and the
% speed floor are assembled here instead of being improvised at each call
% site. One constructor, one source of truth.
%
% PARAMETER MEANING AT THE STRUCTURAL POINT. With e = xRef - x_CG frozen
% over a window, referring the lateral equation to xRef gives
%
%   thetabar_1 = theta_1 + e*theta_3,   thetabar_2 = theta_2 - e*theta_4
%
% so the first two entries the estimator sees are EFFECTIVE coefficients at
% the structural station, not the raw Cf/m and Cr/m. They coincide with the
% physical values only when e = 0, i.e. at the empty nominal load where
% theta0 is defined. theta_3 and theta_4 keep their physical meaning because
% the yaw equation is independent of which body point carries the velocity
% state. This keeps the model affine in theta with NO unknown CG appearing
% anywhere; the load-induced CG migration is reported as an effective-
% coefficient shift, never as a hidden nominal-lr approximation.
%
% Each analysis window must therefore declare the mass/CG quasi-static
% freeze it assumes: e is treated as constant inside the window.

if nargin < 1 || isempty(PFCS)
    PFCS = init_pfcs18_params();
end
if nargin < 2 || strlength(string(steeringModelId)) == 0
    steeringModelId = "STEER_MEASUREMENT_INPUT";
end
steeringModelId = string(steeringModelId);
if ~isscalar(steeringModelId) || ~any(steeringModelId == ...
        ["ACTUATOR_CMDLINE", "MEASUREMENT_SMOOTHED", ...
        "STEER_MEASUREMENT_INPUT"])
    error('PFCS:MHEConfig:SteeringModelArgument', ...
        'The declared steering model id is unknown.');
end

nom = controller_theta_nominal(PFCS);
refCfg = reference_config();
scfg = sensor_config("SENS-NOISY-SYNC");
ccfg = controller_config();

mcfg.theta0 = nom.theta0(:);
mcfg.steerWn = nom.steerWn;
mcfg.steerZeta = nom.steerZeta;
% The known steering actuator uses the same hard state projection contract
% as Plant-Known. These are copied from the authoritative Plant parameter
% struct; they are not estimator tuning or acceptance thresholds.
mcfg.deltaMax = PFCS.plant.deltaMax;
mcfg.deltaRateMax = PFCS.plant.deltaRateMax;
if isfield(PFCS.plant, 'projectionTolerance')
    mcfg.projectionTolerance = PFCS.plant.projectionTolerance;
else
    mcfg.projectionTolerance = 1e-10;
end

% Structural geometry: velocities and pose are carried at xRef, and the
% axle distances are measured FROM that station, so the slip-angle
% kinematics are exact rather than nominal-CG approximations.
mcfg.xRef = scfg.xRef;
mcfg.wheelbase = PFCS.plant.L;
mcfg.aFront = mcfg.wheelbase - mcfg.xRef;
mcfg.aRear = mcfg.xRef;
mcfg.antennaLeverArm = scfg.antennaX - scfg.xRef;

mcfg.vxFloor = ccfg.vxFloor;
mcfg.Tsync = refCfg.Ts;

% Nuisance contract: d = [dbar_y; d_r; d_x], all window-constant.
% dbar_y = d_y + e*d_r is the EFFECTIVE lateral disturbance at the
% structural station, transformed exactly as thetabar_1 = theta_1 + e*theta_3
% (see mhe_model_rhs); at the empty nominal load e = 0 and it coincides with
% the disturbance at the centre of mass. d_x lumps the unmodelled
% longitudinal speed loop and longitudinal forces through vxdot = vy*r + d_x
% and is eliminated as a free nuisance.
mcfg.nuisanceCount = 3;

% DECLARED CASE TABLE -- the single source of truth for which computations
% may be run and what each is called. mhe_window_fim looks the tuple up
% here instead of carrying its own copy: two independent copies of an
% identity table drift apart, which is exactly how the earlier
% DX_FIXED_ZERO_UPPER_BOUND collision arose.
%
% The data identity and the posterior identity are separate because they
% differ within a single run: under nuisance "prior" the data-only
% information is still the free-nuisance one (hence free and prior return
% bit-identical I_data), and only the posterior carries the prior. Every
% distinct prior combination gets its own posterior name, so a
% disturbance-prior posterior can never be confused with a
% disturbance-plus-theta-prior posterior.
mcfg.declaredCases = [ ...
    makeCase(3, "free",  false, false, ...
        "D3_FREE_DATA_FORMAL", ""); ...
    makeCase(3, "free",  true,  false, ...
        "D3_FREE_DATA_FORMAL", "D3_FREE_TPRIOR_POSTERIOR"); ...
    makeCase(3, "prior", false, false, ...
        "D3_FREE_DATA_FORMAL", "D3_PRIOR_POSTERIOR"); ...
    makeCase(3, "prior", true,  false, ...
        "D3_FREE_DATA_FORMAL", "D3_PRIOR_TPRIOR_POSTERIOR"); ...
    makeCase(3, "fixed", false, true, ...
        "D3_FIXED_ALLD0_DATA_UPPER_BOUND", ""); ...
    makeCase(2, "free",  false, true, ...
        "D2_FREE_DX0_DATA_UPPER_BOUND", "")];

mcfg.formalDataCaseId = "D3_FREE_DATA_FORMAL";
% The 7-state variant with vx treated as a known input is a different MODEL,
% not a nuisance tuple, so it is labelled separately and never enters the
% table above.
mcfg.separateModelCaseIds = "VX_KNOWN_UPPER_BOUND";

% Baseline identification measurement set, hard-coded so a window cannot
% quietly widen it. Accelerometers are excluded: G07 has not yet locked the
% IMU mounting station, so ax/ay cannot be attributed to a known point. The
% motor channel is never used.
mcfg.baselineComponents = struct('gnss', 1:5, 'imu', 1, 'steer', 1);
mcfg.excludedChannels = "motor";
mcfg.accelerometerAblationEnabled = false;
mcfg.accelerometerDeferralReason = ...
    "G07 has not locked the IMU mounting station";

% Runtime MHE implementation profile. These are EXPLORATORY engineering
% choices owned by the present MHE-module acceptance study; they are not
% frozen controller tuning and cannot support a formal performance claim.
% M0 is the only default mode: theta remains bit-exact theta0. M1/M2/M4
% share the same solver but their estimates are published only after the
% independent data-information and quasi-static-evidence gate passes.
r = struct();
r.profileId = "PFCS_MHE_RUNTIME_EXPLORATORY_V3";
r.lifecycleStatus = "IMPLEMENTED_UNVERIFIED";
r.defaultMode = "M0";
% 5 Hz re-scope (user decision 2026-08-22): window extended to 2.0 s so the
% beat count stays at 10 (was 1.0 s x 10 Hz); the quasi-static freeze
% horizon per window therefore doubles to 2.0 s, still within the declared
% slow-parameter-drift assumption.
r.windowLength = 2.0;              % [s], 10 beats at the 5 Hz synchronizer
r.minimumWindowLength = 2.0;       % [s], full default window before solving
r.deadlineMs = 80.0;               % indicative MHE sub-budget (E2E200 split)
% The steer input now arrives at 5 Hz (period 0.2 s); the 0.02 s integration
% step is retained because a dt=0.005 reference produced bit-identical
% trajectories over the acceptance window (2026-08-16 verification).
r.integratorStep = min(0.02, mcfg.Tsync / 5);
% Causal steering input revision (2026-08-15 design memo, second round):
% the runtime consumes the calibrated measured steering angle as a causal
% ZOH input, so no command-driven actuator and no unvalidated z_h enter the
% estimator.  The legacy actuator and the double-integrator smoothing model
% stay declared; the G09-A entry pins the actuator model explicitly.
r.steeringModelId = steeringModelId;
% Jacobian method follows the declared model: only the smooth models carry
% the exact forward-sensitivity Jacobian; the legacy actuator model keeps
% the forward finite differences of the G09-A entry.
if steeringModelId == "ACTUATOR_CMDLINE"
    r.jacobianMethod = "FORWARD_DIFFERENCES";
else
    r.jacobianMethod = "FORWARD_SENSITIVITY";
end
r.solver = "lsqnonlin-trust-region-reflective";
r.maxIterations = 40;
r.maxFunctionEvaluations = 800;
% Solver tolerances and the historical first-order threshold remain logged
% as optimization-quality diagnostics. Online publication now requires
% only a finite iterate inside the declared decision/trajectory bounds.
r.functionTolerance = 1e-10;
r.stepTolerance = 1e-10;
r.optimalityTolerance = 1e-5;
r.acceptFirstOrderOptimality = 1e-3; % diagnostic reference, not a use gate
r.constraintTolerance = 1e-6;
r.fdStep = 1e-6;
r.minimumMeasurementRows = 14;

% Decision and accepted-trajectory bounds. Position and continuous heading
% are deliberately unbounded; no arbitrary field envelope is introduced.
% The steering-angle states exist only in the two 8-state models.
if steeringModelId == "STEER_MEASUREMENT_INPUT"
    mcfg.stateCount = 6;
    r.xLower = [-inf; -inf; -inf; 0.05; -2.0; -1.5];
    r.xUpper = [ inf;  inf;  inf; 3.00;  2.0;  1.5];
else
    mcfg.stateCount = 8;
    r.xLower = [-inf; -inf; -inf; 0.05; -2.0; -1.5; ...
        -PFCS.plant.deltaMax; -PFCS.plant.deltaRateMax];
    r.xUpper = [ inf;  inf;  inf; 3.00;  2.0;  1.5; ...
         PFCS.plant.deltaMax;  PFCS.plant.deltaRateMax];
end
r.parameterLower = -ones(4, 1);    % normalized rho coordinates
r.parameterUpper = 0.80 * ones(4, 1); % keeps every theta coefficient < 0
r.disturbanceLower = [-5.0; -2.0; -3.0];
r.disturbanceUpper = [ 5.0;  2.0;  3.0];

% Initial arrival uncertainty and continuous covariance inflation. The
% arrival update consumes only samples leaving the window; measurements
% remaining in the next window are never counted in both places.
if steeringModelId == "STEER_MEASUREMENT_INPUT"
    r.arrivalSigmaX = [2.0; 2.0; deg2rad(15); 0.50; 0.50; 0.30];
    r.processSigmaX = [0.05; 0.05; deg2rad(0.5); 0.10; 0.10; 0.05];
else
    r.arrivalSigmaX = [2.0; 2.0; deg2rad(15); 0.50; 0.50; 0.30; ...
        deg2rad(5); deg2rad(10)];
    r.processSigmaX = [0.05; 0.05; deg2rad(0.5); 0.10; 0.10; 0.05; ...
        deg2rad(0.5); deg2rad(1.0)];
end
r.arrivalSigmaParameter = 0.50 * ones(4, 1);
r.arrivalSigmaDisturbance = [2.0; 1.0; 1.0];
r.processSigmaParameter = 0.02 * ones(4, 1);
r.processSigmaDisturbance = [0.20; 0.10; 0.20];
r.covarianceFloor = 1e-12;

% A zero-noise synthetic profile still needs a finite numerical whitening
% scale. Floors are far below the declared physical sensor errors and are
% part of the solver identity, not fitted to a result.
r.measurementSigmaFloor.gnss = [1e-4; 1e-4; 1e-5; 1e-4; 1e-4];
r.measurementSigmaFloor.imu = [1e-5; 1e-4; 1e-4];
r.measurementSigmaFloor.steer = 1e-5;
r.measurementSigmaFloor.motor = 1e-3;

% Analysis-only parameter-quality diagnostic. It no longer controls online
% publication: every numerically valid constrained M1/M2/M4 solution is
% passed to ANMPC directly. These fields remain to diagnose weak excitation
% and cost-function quality after a run.
r.parameterGate.rankTolerance = 1e-6;
r.parameterGate.maxConditionNumber = 1e8;
r.parameterGate.maxMarginalStd = 0.25;
r.parameterGate.boundMargin = 1e-3;
r.parameterGate.requiredConsecutiveWindows = 3;
r.parameterGate.maxAbsDeltaE = 0.05;
r.parameterGate.maxAbsEDot = 0.02;
r.parameterGate.requireMassCgEvidence = true;
r.fallbackRuleId = "PREDICT_ARRIVAL_WITH_THETA0_MARK_INVALID_V1";
r.arrivalRuleId = "SHIFT_ACCEPTED_START_AND_INFLATE_DIAGONAL_V1";
r.warmStartRuleId = "ONE_TICK_MODEL_SHIFT_SAME_MODE_V1";
r.measurementCostId = "RAW_ASYNC_DIAGONAL_GAUSSIAN_NO_ROBUST_KERNEL_V1";
r.constraintProfileId = "PFCS_MHE_RUNTIME_BOUNDS_EXPLORATORY_V1";
r.resultStatus = "EXPLORATORY_NOT_OFFICIAL";
r.conclusionAllowed = false;
mcfg.runtime = r;

mcfg.parameter_status = nom.parameter_status;
validateConfig(mcfg);
end

function entry = makeCase(nd, nuisance, thetaPrior, requiresReduced, ...
    dataCaseId, posteriorCaseId)
entry = struct('nd', nd, 'nuisance', string(nuisance), ...
    'thetaPrior', logical(thetaPrior), ...
    'requiresReduced', logical(requiresReduced), ...
    'dataCaseId', string(dataCaseId), ...
    'posteriorCaseId', string(posteriorCaseId));
end

function validateConfig(mcfg)
mustBeFiniteColumn(mcfg.theta0, 'theta0');
if numel(mcfg.theta0) ~= 4
    error('PFCS:G09Config:ThetaSize', 'theta0 must have four entries.');
end
if any(mcfg.theta0 >= 0)
    error('PFCS:G09Config:ThetaSign', ...
        'theta0 must be strictly negative (C_alpha < 0 contract).');
end
mustBePositiveScalar(mcfg.aFront, 'aFront');
mustBePositiveScalar(mcfg.aRear, 'aRear');
mustBePositiveScalar(mcfg.vxFloor, 'vxFloor');
mustBePositiveScalar(mcfg.steerWn, 'steerWn');
mustBePositiveScalar(mcfg.deltaMax, 'deltaMax');
mustBePositiveScalar(mcfg.deltaRateMax, 'deltaRateMax');
if ~isscalar(mcfg.projectionTolerance) || ...
        ~isfinite(mcfg.projectionTolerance) || mcfg.projectionTolerance < 0
    error('PFCS:G09Config:ProjectionTolerance', ...
        'projectionTolerance must be a finite nonnegative scalar.');
end
mustBePositiveScalar(mcfg.Tsync, 'Tsync');
if abs(mcfg.aFront + mcfg.aRear - mcfg.wheelbase) > 1e-12
    error('PFCS:G09Config:Geometry', ...
        'aFront + aRear must equal the measured wheelbase.');
end
if mcfg.nuisanceCount ~= 3
    error('PFCS:G09Config:NuisanceCount', ...
        'The formal G09-A configuration requires nd = 3.');
end
validateCaseTable(mcfg.declaredCases, mcfg.formalDataCaseId);
validateRuntime(mcfg.runtime, mcfg);
end

function validateRuntime(r, mcfg)
if r.defaultMode ~= "M0"
    error('PFCS:MHEConfig:DefaultMode', ...
        'The standalone MHE runtime default remains the explicit M0 baseline.');
end
mustBePositiveScalar(r.windowLength, 'runtime.windowLength');
mustBePositiveScalar(r.minimumWindowLength, ...
    'runtime.minimumWindowLength');
mustBePositiveScalar(r.deadlineMs, 'runtime.deadlineMs');
if r.minimumWindowLength > r.windowLength || ...
        r.windowLength <= max([0, mcfg.Tsync])
    error('PFCS:MHEConfig:Window', ...
        'The runtime MHE window declarations are inconsistent.');
end
if numel(r.xLower) ~= mcfg.stateCount || ...
        numel(r.xUpper) ~= mcfg.stateCount || ...
        any(r.xLower >= r.xUpper)
    error('PFCS:MHEConfig:StateBounds', ...
        'Runtime state bounds must match the declared state count.');
end
if numel(r.parameterLower) ~= 4 || numel(r.parameterUpper) ~= 4 || ...
        any(r.parameterLower >= r.parameterUpper) || ...
        any(r.parameterUpper >= 1)
    error('PFCS:MHEConfig:ParameterBounds', ...
        'Normalized parameter bounds must be ordered and keep rho < 1.');
end
if numel(r.disturbanceLower) ~= mcfg.nuisanceCount || ...
        numel(r.disturbanceUpper) ~= mcfg.nuisanceCount || ...
        any(r.disturbanceLower >= r.disturbanceUpper)
    error('PFCS:MHEConfig:DisturbanceBounds', ...
        'Runtime disturbance bounds do not match the nuisance contract.');
end
if ~any(string(r.steeringModelId) == ["ACTUATOR_CMDLINE", ...
        "MEASUREMENT_SMOOTHED", "STEER_MEASUREMENT_INPUT"])
    error('PFCS:MHEConfig:SteeringModel', ...
        'runtime.steeringModelId must be a declared steering sub-model.');
end
if ~any(string(r.jacobianMethod) == ["FORWARD_DIFFERENCES", ...
        "FORWARD_SENSITIVITY"])
    error('PFCS:MHEConfig:JacobianMethod', ...
        'runtime.jacobianMethod must be a declared Jacobian method.');
end
if string(r.jacobianMethod) == "FORWARD_SENSITIVITY" && ...
        string(r.steeringModelId) == "ACTUATOR_CMDLINE"
    error('PFCS:MHEConfig:JacobianModelPair', ...
        'The sensitivity Jacobian is declared only for the smooth steering models.');
end
if numel(r.xLower) ~= mcfg.stateCount || ...
        numel(r.xUpper) ~= mcfg.stateCount || ...
        numel(r.arrivalSigmaX) ~= mcfg.stateCount || ...
        numel(r.processSigmaX) ~= mcfg.stateCount
    error('PFCS:MHEConfig:StateDimensions', ...
        'Runtime state bounds and sigmas must match the declared state count.');
end
end

function validateCaseTable(cases, formalDataCaseId)
% No two declared cases may share a (data, posterior) identity pair, and the
% formal data case must appear exactly once with no prior attached.
ids = arrayfun(@(c) c.dataCaseId + "|" + c.posteriorCaseId, cases);
if numel(unique(ids)) ~= numel(ids)
    error('PFCS:G09Config:CaseCollision', ...
        'Two declared cases share the same data/posterior identity pair.');
end
formalMask = arrayfun(@(c) c.dataCaseId == formalDataCaseId && ...
    c.posteriorCaseId == "" && ~c.thetaPrior && ~c.requiresReduced, cases);
if sum(formalMask) ~= 1
    error('PFCS:G09Config:FormalCase', ...
        'The formal data case must appear exactly once, prior-free.');
end
end

function mustBeFiniteColumn(value, name)
if ~isnumeric(value) || ~iscolumn(value) || ~all(isfinite(value))
    error('PFCS:G09Config:Column', ...
        '%s must be a finite numeric column vector.', name);
end
end

function mustBePositiveScalar(value, name)
if ~isscalar(value) || ~isfinite(value) || value <= 0
    error('PFCS:G09Config:Positive', ...
        '%s must be a finite positive scalar.', name);
end
end
