function run = prefix_runner(path, vxRef, loadId, ...
    sensorProfile, seed, initialErrors, plantOverride, tEnd, runContext, ...
    shadowOptions, plantVariant, longitudinalForce, fusion, job)
%FIXED_MPC_SCENARIO_RUNNER Exploratory Fixed-MPC closed-loop scenario.
%
%   run = fixed_mpc_scenario_runner(path, vxRef, loadId, sensorProfile, ...
%       seed, initialErrors, plantOverride, tEnd)
%   run = fixed_mpc_scenario_runner(..., tEnd, runContext)
%   run = fixed_mpc_scenario_runner(..., tEnd, runContext, shadowOptions)
%
% Runs the verified G08 Fixed-MPC information chain
%
%   Plant-Known (43) -> Sensor (12) -> Fixed controller -> delta_cmd
%
% with the Plant's no-direct-feedthrough command port kept separate from its
% eight direct-feedthrough exogenous inputs. A private persistent Simulink
% harness is built once and reused by serial calls; Fast Restart and parallel
% execution are deliberately not used. Call
%
%   fixed_mpc_scenario_runner("reset")
%
% to close and clear the persistent harness.
%
% The Sensor exposes an Analysis-only provenance exit (output port 2)
% recorded to run.logs.provenance. The exit carries the raw per-channel
% sample record per base tick (sampleId, tSample, tAvail, values, rate,
% delay, ageMax) in the declared PFCS_SENSOR_PROVENANCE_V1 layout. It is
% never wired to the Controller; the harness integrity gate verifies the
% isolation with sensor_provenance_isolation_audit. The runner writes no
% files and computes no final performance metrics.
% Eight-input calls remain EXPLORATORY_NOT_OFFICIAL diagnostics. The optional
% ninth input is a fail-closed TUNING_SET context: it can override exactly the
% nine declared controller weights and no other controller behavior.
% The optional tenth input either enables a measurement-only MHE shadow or,
% when controller_authority is MHE_MPC, selects the independent MHE-ANMPC
% subsystem. The latter uses a separate ANMPC prediction/optimization stack.
% For enabled M4/MHE_MPC/JOINT_PAPER only, arrival_penalty_mode may select
% "joint" (the default) or the opt-in "state_marginal" arrival penalty.
% The optional stop_at_path_end flag ends Fixed or JOINT_PAPER runs when
% Controller diagnostic sStar reaches path.totalLength; its default is false.
% Opt-in JOINT_PAPER input semantics (default-off, 2026-10-23):
% input_reconstruction "zoh"|"linear_measured", curvature_reconstruction
% "left_held"|"path_station", published_state "estimate"|"measurement".
% Opt-in actuator options (default-off, 2026-10-23): actuator_identification
% (MHE identifies the steering actuator from the prior applied command),
% mpc_actuator_model "first"|"second", mpc_actuator_source "nominal"|"mhe",
% mpc_use_mhe_estimate (false: ANMPC ignores MHE state/theta, A-prime arm).
% Stage 2 (default-off, 2026-10-24): mpc_actuator_model "second" is also
% accepted for disabled M0 Fixed-MPC, and mpc_actuator_parameters
% struct(wn, zeta, offset_deg) declares the fixed second-order actuator
% (also the D-prime fallback and identifier start). Fixed-MPC receives the
% fields after its configuration fingerprint; see meta.fixed_actuator_options.
% Stage 3 (default-off, 2026-10-24): mpc_reference_model "rate"|"steady_state",
% controller_calpha_scale (controller-side nominal cornering stiffness, Fixed
% and ANMPC models and the MHE theta0; the Plant is untouched) and
% actuator_identification_gate "range"|"rate_rms"; see meta.stage3_options.
% Stage 4 (default-off, 2026-10-25): mpc_reference_model "steady_state_blend"
% (steady reference faded out between 0.8 and 2.0 m/s) and
% actuator_identification_gate "rate_rms_static" (offset from steady samples).
% RL-S stage S1 (default-off, 2026-10-27): mpc_weight_schedule struct(mode
% "constant"|"bend", gain in [0.5, 2]) sets anmpcCfg.weightSchedule, the ANMPC
% aggressiveness schedule (see anmpc_core_step); see meta.weight_schedule_options.
% D2 audit (default-off, 2026-10-29): capture_qp_snapshots true records every
% ANMPC QP through anmpc_qp_snapshot_log; record-only, control is unchanged.
% E1 fix (default-off, 2026-11-04): mpc_rate_soft_retry true sets
% anmpcCfg.rateSoftRetry (see anmpc_qp): a rejected hard QP is re-solved once
% with the rate slack opened; accepted hard solves are unchanged.
% E2 diagnostic (default-off, 2026-11-04): mpc_actuator_hold struct(t_start,
% t_end, fields "wn"|"all") sets anmpcCfg.actuatorHold (see anmpc_sfun): the
% MPC keeps its actuator over [t_start, t_end); MHE identification unchanged.
% F1 fix (default-off, 2026-11-04): actuator_identification_max_fit_rms_deg
% (burst_hybrid only) rejects full actuator fits whose residual RMS exceeds it.
% H1 diagnostic (default-off, 2026-11-04): plant_solver struct(solver, max_step_s)
% overrides Solver/MaxStep of one simulation; see meta.harness.

persistent harness

% Optional evaluation-only Plant; legacy calls retain their original path.
if nargin<11, plantVariant=[]; end
usingMismatch=~isempty(plantVariant);

if nargin == 1 && isTextScalar(path) && ...
        strcmpi(string(path), "reset")
    run = resetPersistentHarness(harness);
    harness = [];
    return;
end

if nargin == 8
    rawRunContext = [];
    rawShadowOptions = [];
elseif nargin == 9
    rawRunContext = runContext;
    rawShadowOptions = [];
elseif nargin == 14
    rawRunContext = runContext;
    rawShadowOptions = shadowOptions;
else
    error('PFCS:FixedMpcRunner:InputCount', ...
        ['Eight scenario inputs, nine inputs with a controlled TUNING_SET ' ...
         'context, or ten inputs with an additional MHE shadowOptions ' ...
         'struct are required. Alternatively call the function with the ' ...
         'single action "reset".']);
end

startedAt = utcTimestamp();
refCfg = reference_config();
[pathValidation, pathSummary] = validateScenarioPath(path, refCfg);
vxRef = validatePositiveScalar(vxRef, 'vxRef');
if usingMismatch
    assert(string(loadId)=="variant",'PFCS:MismatchPlant:LoadId','Use loadId="variant" with a mismatch Plant.');
    loadId="variant";
else
    loadId = validateLoadId(loadId);
end
sensorProfile = validateTextScalar(sensorProfile, 'sensorProfile');
seed = validateSeed(seed);
initialErrors = normalizeInitialErrors(initialErrors);
tEnd = validatePositiveScalar(tEnd, 'tEnd');

basePFCS = init_pfcs18_params();
ccfg = controller_config();
ccfg.captureQpSnapshots = false;
[ccfg, runContext] = applyRunContext(ccfg, rawRunContext);
controllerFingerprint = pfcs_controller_config_fingerprint(ccfg);
runContext = finalizeRunContext(ccfg, runContext, ...
    controllerFingerprint);

scfg = sensor_config(sensorProfile);
shadow = normalizeShadowOptions(rawShadowOptions);
if shadow.enabled
    mcfg = mhe_config(basePFCS);
else
    mcfg = struct();
end
if isMheMpcAuthority(shadow)
    anmpcCfg = anmpc_config();
    anmpcCfg.captureQpSnapshots = false;
    [anmpcCfg, ~] = applyRunContext(anmpcCfg, rawRunContext);
    if isfield(shadow,'capture_qp_snapshots') && shadow.capture_qp_snapshots
        anmpcCfg.captureQpSnapshots = true;
        anmpcCfg.qpSnapshotSlowSeconds = 0;
    end
    if isfield(shadow,'mpc_rate_soft_retry') && shadow.mpc_rate_soft_retry
        anmpcCfg.rateSoftRetry = true;
    end
    if isfield(shadow,'mpc_actuator_hold')
        anmpcCfg.actuatorHold = struct('tStart',shadow.mpc_actuator_hold.t_start, ...
            'tEnd',shadow.mpc_actuator_hold.t_end,'fields',shadow.mpc_actuator_hold.fields);
    end
else
    anmpcCfg = struct();
end

if usingMismatch
    assert(isempty(plantOverride) || (isstruct(plantOverride) && isempty(fieldnames(plantOverride))), ...
        'PFCS:MismatchPlant:DoubleOverride','Declare actual parameters in the Plant variant only.');
    [plant,nominalPFCS,mismatchForcing,plantVariant]=mismatch90_bind(plantVariant,tEnd);
    [~,overrideInfo]=configurePlant(basePFCS.plant,"empty",struct());
    overrideInfo.rho_calpha=plant.Calpha0(1)/basePFCS.plant.Calpha0(1);
    overrideInfo.mass_schedule_forced_constant=false;
    overrideInfo.constant_payload_kg=NaN;
else
    [plant, overrideInfo] = configurePlant(basePFCS.plant, loadId, plantOverride);
end
[plant, actualProps, initialization] = initializePlant(plant, path, ...
    vxRef, initialErrors, refCfg);

% Both independent MPC stacks receive numerically equal snapshots of the
% configured Plant at t=0.  Neither stack has a Plant/Truth parameter input
% at runtime. Fixed freezes the snapshot; ANMPC may replace only its four
% model gains with causal MHE outputs.
initialPFCS = basePFCS;
initialPFCS.plant = plant;
if usingMismatch, initialPFCS=nominalPFCS; end
if isMheMpcAuthority(shadow)
    nom = fixed_baseline_nominal_model(basePFCS);
    [anmpcNom, controllerInitialization] = ...
        anmpc_nominal_model(initialPFCS);
    activeNom = anmpcNom;
else
    anmpcNom = struct();
    [nom, controllerInitialization] = ...
        fixed_mpc_initial_parameter_snapshot(initialPFCS);
    activeNom = nom;
end
% Stage 3 opt-in controller-side stiffness mismatch: only the controller's
% nominal model (and hence the MHE theta0) is scaled; the Plant is untouched.
if isfield(shadow,'controller_calpha_scale')
    if isMheMpcAuthority(shadow)
        anmpcNom = scaleControllerStiffness(anmpcNom, shadow.controller_calpha_scale);
        activeNom = anmpcNom;
    else
        nom = scaleControllerStiffness(nom, shadow.controller_calpha_scale);
        activeNom = nom;
    end
end

if usingMismatch
    controllerInitialization.policy="FIXED_NOMINAL_CONFIGURATION_BEFORE_MISMATCH";
end

if shadow.estimator_profile=="JOINT_PAPER"
    mcfg=mhe_joint_config(anmpcNom,anmpcCfg,scfg);
    mcfg.arrivalPenaltyMode=shadow.arrival_penalty_mode;
    mcfg.runtime.parameterRateLimitPerS=shadow.parameter_rate_limit_per_s;
    mcfg=mhe_joint_apply_parameter_bounds(mcfg,shadow.parameter_bounds);
    % Opt-in input semantics (2026-10-23); absent options keep mcfg identical.
    if isfield(shadow,'input_reconstruction') && shadow.input_reconstruction=="linear_measured"
        mcfg.inputReconstruction="linear_measured";
    end
    if isfield(shadow,'curvature_reconstruction') && shadow.curvature_reconstruction=="path_station"
        mcfg.curvatureReconstruction="path_station";
    end
    if isfield(shadow,'published_state') && shadow.published_state=="measurement"
        mcfg.publishedState="measurement";
    end
    % Opt-in actuator options; absent fields keep mcfg and anmpcCfg identical.
    actuatorWn=anmpcNom.steerWn; actuatorZeta=anmpcNom.steerZeta; actuatorOffset=0;
    if isfield(shadow,'mpc_actuator_parameters')
        actuatorWn=shadow.mpc_actuator_parameters.wn;
        actuatorZeta=shadow.mpc_actuator_parameters.zeta;
        actuatorOffset=deg2rad(shadow.mpc_actuator_parameters.offset_deg);
    end
    if isfield(shadow,'actuator_identification') && shadow.actuator_identification
        identificationNominal=struct('Ts',anmpcCfg.Ts,'wn',actuatorWn,'zeta',actuatorZeta, ...
            'rate',anmpcCfg.rateMax,'angleMax',anmpcCfg.deltaSoftMax);
        if isfield(shadow,'mpc_actuator_parameters'), identificationNominal.offset=actuatorOffset; end
        if isfield(shadow,'actuator_identification_gate')
            identificationNominal.gateMetric=shadow.actuator_identification_gate;
        end
        if isfield(shadow,'actuator_identification_max_fit_rms_deg')
            identificationNominal.maxFullFitRms=deg2rad(shadow.actuator_identification_max_fit_rms_deg);
        end
        mcfg.actuatorIdentification=mhe_actuator_identify("config",identificationNominal);
    end
    if isfield(shadow,'mpc_actuator_model') && shadow.mpc_actuator_model=="second"
        anmpcCfg.actuatorModel="second";
        anmpcCfg.actuatorNominal=struct('wn',actuatorWn, ...
            'zeta',actuatorZeta,'offset',actuatorOffset,'rate',anmpcCfg.rateMax);
        anmpcCfg.actuatorSource="nominal";
        if isfield(shadow,'mpc_actuator_source')
            anmpcCfg.actuatorSource=shadow.mpc_actuator_source;
        end
        if anmpcCfg.actuatorSource=="mhe"
            anmpcCfg.actuatorBounds=struct('lower',mcfg.actuatorIdentification.lower, ...
                'upper',mcfg.actuatorIdentification.upper);
        end
    end
    if isfield(shadow,'mpc_use_mhe_estimate') && ~shadow.mpc_use_mhe_estimate
        anmpcCfg.useMheEstimate=false;
    end
    if isfield(shadow,'mpc_reference_model') && shadow.mpc_reference_model=="steady_state"
        anmpcCfg.referenceModel="steady_state";
    elseif isfield(shadow,'mpc_reference_model') && shadow.mpc_reference_model=="steady_state_blend"
        anmpcCfg.referenceModel="steady_state_blend"; anmpcCfg.referenceBlendSpeeds=[0.8 2.0];
    end
    if isfield(shadow,'mpc_weight_schedule')
        anmpcCfg.weightSchedule=struct('mode',shadow.mpc_weight_schedule.mode, ...
            'gain',shadow.mpc_weight_schedule.gain,'gMin',0.5,'gMax',2,'slewRatio',1.2);
    end
end

calpha0 = expandFour(plant.Calpha0, 'Calpha0');
fz0 = expandFour(plant.Fz0, 'Fz0');
if any(fz0 <= 0)
    error('PFCS:FixedMpcRunner:ReferenceWheelLoad', ...
        'Every Plant Fz0 value must be finite and strictly positive.');
end
normalizedCalpha = abs(calpha0) ./ fz0;
if any(~isfinite(normalizedCalpha)) || any(calpha0 >= 0)
    error('PFCS:FixedMpcRunner:CorneringStiffnessSign', ...
        ['Every Plant Calpha0 must remain finite and strictly negative ' ...
         'after applying plantOverride.']);
end

meta = buildMetadata(startedAt, path, pathSummary, pathValidation, ...
    vxRef, loadId, scfg, seed, initialErrors, plantOverride, ...
    overrideInfo, plant, actualProps, normalizedCalpha, activeNom, ccfg, ...
    controllerFingerprint, runContext, initialization, tEnd, ...
    basePFCS.meta.parameter_source, shadow, mcfg, ...
    controllerInitialization);

if isMheMpcAuthority(shadow) && (isfield(anmpcCfg,'actuatorModel') || isfield(anmpcCfg,'useMheEstimate'))
    meta.anmpc_actuator_options=struct('actuatorModel',fieldOr(anmpcCfg,'actuatorModel',"first"), ...
        'actuatorSource',fieldOr(anmpcCfg,'actuatorSource',""), ...
        'actuatorNominal',fieldOr(anmpcCfg,'actuatorNominal',struct()), ...
        'useMheEstimate',fieldOr(anmpcCfg,'useMheEstimate',true));
end
% Stage 2 opt-in second-order actuator for Fixed-MPC (default-off). The
% fields are added after the configuration fingerprint, which therefore
% describes the first-order base configuration; they are recorded here.
if ~isMheMpcAuthority(shadow) && isfield(shadow,'mpc_actuator_model') && shadow.mpc_actuator_model=="second"
    fixedActuator=struct('wn',nom.steerWn,'zeta',nom.steerZeta,'offset',0,'rate',ccfg.rateMax);
    parameterSource="PLANT_NOMINAL_SNAPSHOT";
    if isfield(shadow,'mpc_actuator_parameters')
        q=shadow.mpc_actuator_parameters;
        fixedActuator=struct('wn',q.wn,'zeta',q.zeta,'offset',deg2rad(q.offset_deg),'rate',ccfg.rateMax);
        parameterSource="DECLARED_PARAMETERS";
    end
    ccfg.actuatorModel="second"; nom.actuator=fixedActuator;
    meta.fixed_actuator_options=struct('actuatorModel',"second",'actuatorNominal',fixedActuator, ...
        'parameterSource',parameterSource,'fingerprintCoversActuator',false);
end
if ~isMheMpcAuthority(shadow) && isfield(shadow,'mpc_reference_model') && shadow.mpc_reference_model=="steady_state"
    ccfg.referenceModel="steady_state";   % also added after the fingerprint
elseif ~isMheMpcAuthority(shadow) && isfield(shadow,'mpc_reference_model') && shadow.mpc_reference_model=="steady_state_blend"
    ccfg.referenceModel="steady_state_blend"; ccfg.referenceBlendSpeeds=[0.8 2.0];
end
if any(isfield(shadow,{'mpc_reference_model','controller_calpha_scale','actuator_identification_gate'}))
    meta.stage3_options=struct('referenceModel',fieldOr(shadow,'mpc_reference_model',"rate"), ...
        'controllerCalphaScale',fieldOr(shadow,'controller_calpha_scale',1), ...
        'identificationGate',fieldOr(shadow,'actuator_identification_gate',""), ...
        'controllerModelGain',activeNom.modelGain(:).','fingerprintCoversStage3',false);
end
if isMheMpcAuthority(shadow) && isfield(anmpcCfg,'weightSchedule')
    meta.weight_schedule_options=anmpcCfg.weightSchedule;
    meta.weight_schedule_options.fingerprintCoversSchedule=false;
end
if usingMismatch
    meta.plant_variant=rmfield(plantVariant,{'plant','nominal_pfcs'});
    meta.controller_summary.frozen_before_plant_override=true;
    meta.controller_summary.initial_parameters_copied_from_plant_t0=false;
end

stiffnessDomainTolerance = 1.0e-12;
outsideNormalizedRange = normalizedCalpha < 3 - stiffnessDomainTolerance | ...
    normalizedCalpha > 6 + stiffnessDomainTolerance;
if any(outsideNormalizedRange)
    reason = sprintf(['Normalized cornering stiffness |Calpha0|/Fz0 ' ...
        'must lie in [3,6] for every wheel; observed [%s].'], ...
        char(strjoin(compose('%.9g', normalizedCalpha(:).'), ', ')));
    termination = skippedTermination(reason, tEnd);
    run = initializeRecord(meta, "SKIPPED", string(reason), refCfg, ...
        buildAnalysisMeta("SKIPPED", termination.logical_time_s, ...
        tEnd, path, basePFCS, plant, ccfg));
    run.logs = emptyLog(path, refCfg, scfg, shadow, mcfg);
    run.termination = termination;
    run.meta.finished_at_utc = utcTimestamp();
    run.meta.logical_termination_reason = ...
        run.termination.logical_reason;
    return;
end

variables.plant = plant;
variables.scfg = scfg;
variables.seed = seed;
variables.tEnd = tEnd;
variables.path = path;
variables.ccfg = ccfg;
variables.refCfg = refCfg;
variables.nom = nom;
variables.vxRef = vxRef;
variables.muX = basePFCS.environment.mu_x;
variables.muY = basePFCS.environment.mu_y;
variables.shadow = shadow;
variables.mcfg = mcfg;
variables.anmpcCfg = anmpcCfg;
variables.anmpcNom = anmpcNom;
if residualOn(shadow)
    variables.residual = residualBundle(shadow.residual, path, refCfg, anmpcCfg, anmpcNom);
    meta.residual_options = struct('max_deg',shadow.residual.max_deg, ...
        'rate_deg_s',shadow.residual.rate_deg_s,'mode',shadow.residual.mode, ...
        'fingerprintCoversResidual',false);
end
assert(isMheMpcAuthority(shadow) && shadow.estimator_profile=="JOINT_PAPER" && ...
    actuatorIdentificationOn(shadow) && mpcActuatorFromMhe(shadow) && ~residualOn(shadow));
variables.prefix_stop=job.stop_s; variables.fusion=fusion; meta.allocation_rule=fusion.mode; meta.actor_sha256=fusion.sha256;
variables.longitudinal_force=longitudinalForce;
variables.mismatch_enabled=usingMismatch;
if usingMismatch, variables.mismatch_forcing=mismatchForcing; end

try
    harness = ensureHarness(harness, variables);
    assertHarnessIntegrity(harness.model, shadow);
    assignHarnessVariables(harness.model, variables);
    meta.truth_isolation_wiring_verified = true;
    meta.truth_isolation_evidence_status = ...
        "VERIFIED_BY_ASSERT_HARNESS_INTEGRITY";
    meta.harness.model = string(harness.model);

    % Every scenario begins with a genuinely cold terminal-weight cache.
    controller_terminal_weight("reset");
    if isMheMpcAuthority(shadow)
        anmpc_terminal_weight("reset");
    end

    simIn = Simulink.SimulationInput(harness.model);
    simIn = simIn.setModelParameter('StartTime', '0', ...
        'StopTime', num2str(tEnd, '%.15g'), ...
        'SimulationMode', 'normal');
    if isfield(shadow,'plant_solver')
        % H1 diagnostic solver override of this simulation only; Plant equations/parameters unchanged.
        simIn = simIn.setModelParameter('Solver', char(shadow.plant_solver.solver), ...
            'MaxStep', num2str(shadow.plant_solver.max_step_s, '%.15g'));
        meta.harness.solver = shadow.plant_solver.solver;
        meta.harness.max_step_s = shadow.plant_solver.max_step_s;
    end
    % Use the original full horizon for initialization and all sensor buffers.
    % A 5 Hz digital clock stops evaluation only after the scored exit.
    simIn=simIn.setModelParameter('OperatingPointLogging','on','OperatingPointLoggingMethod','sim-times', ...
        'OperatingPointLoggingTimes',double(job.checkpoint_s), ...
        'OperatingPointLoggingFile',fullfile(job.directory,'working_point.mat'),'OperatingPointLoggingMaxPoints','1');
    simOut=sim(simIn);
    prefix_store_state(simOut,job);
    log = parseSimulationLogs(simOut, path, refCfg, scfg, shadow, mcfg);
    if usingMismatch, log.environment=readWorkspaceLog(simOut,'fmpsr_environment',8); end
    termination = determineLogicalTermination(log, job.stop_s);

    run = initializeRecord(meta, "COMPLETED", "", refCfg, ...
        buildAnalysisMeta("COMPLETED", termination.logical_time_s, ...
        tEnd, path, basePFCS, plant, ccfg));
    run.logs = log;
    run.termination = termination;
    run.error = struct();
catch ME
    termination = failedTermination(ME, tEnd);
    run = initializeRecord(meta, "FAILED", "", refCfg, ...
        buildAnalysisMeta("FAILED", tEnd, tEnd, path, basePFCS, ...
        plant, ccfg));
    run.logs = emptyLog(path, refCfg, scfg, shadow, mcfg);
    run.termination = termination;
    run.error = exceptionRecord(ME);
    try
        resetPersistentHarness(harness);
    catch
        % Cleanup must never replace the original simulation exception.
    end
    harness = [];
end
run.meta.finished_at_utc = utcTimestamp();
run.meta.logical_termination_reason = run.termination.logical_reason;
end

function tf = isTextScalar(value)
tf = (ischar(value) && isrow(value)) || ...
    (isstring(value) && isscalar(value));
end

function value = validateTextScalar(value, name)
if ~isTextScalar(value) || strlength(string(value)) == 0
    error('PFCS:FixedMpcRunner:TextScalar', ...
        '%s must be a nonempty character vector or string scalar.', name);
end
value = string(value);
end

function shadow = normalizeShadowOptions(raw)
shadow.schema_version = "PFCS_MHE_SHADOW_OPTIONS_V2";
shadow.enabled = false;
shadow.mode = "M0";
shadow.controller_authority = "FIXED_MPC";
shadow.estimator_profile = "LEGACY";
shadow.arrival_penalty_mode = "joint";
shadow.parameter_rate_limit_per_s = [];
shadow.parameter_bounds = [];
shadow.stop_at_path_end = false;
if isempty(raw)
    return;
end
if ~isstruct(raw) || ~isscalar(raw)
    error('PFCS:FixedMpcRunner:ShadowOptionsType', ...
        'shadowOptions must be empty or a scalar struct.');
end
required = {'enabled', 'mode'};
actual = fieldnames(raw);
allowed = [required, {'controller_authority','estimator_profile', ...
    'arrival_penalty_mode','parameter_rate_limit_per_s','parameter_bounds','stop_at_path_end', ...
    'input_reconstruction','curvature_reconstruction','published_state', ...
    'actuator_identification','mpc_actuator_model','mpc_actuator_source','mpc_use_mhe_estimate', ...
    'mpc_actuator_parameters','mpc_reference_model','controller_calpha_scale', ...
    'actuator_identification_gate','residual','mpc_weight_schedule','capture_qp_snapshots', ...
    'mpc_rate_soft_retry','mpc_actuator_hold','actuator_identification_max_fit_rms_deg','plant_solver'}];
if ~all(ismember(required, actual)) || ...
        any(~ismember(actual, allowed))
    error('PFCS:FixedMpcRunner:ShadowOptionsFields', ...
        ['shadowOptions must contain enabled and mode, with optional ' ...
         'controller_authority, estimator_profile, arrival_penalty_mode ' ...
         'parameter_rate_limit_per_s, parameter_bounds, stop_at_path_end, ' ...
         'input_reconstruction, curvature_reconstruction, published_state, ' ...
         'actuator_identification, mpc_actuator_model, mpc_actuator_source, ' ...
         'mpc_use_mhe_estimate, mpc_actuator_parameters, mpc_reference_model, ' ...
         'controller_calpha_scale, actuator_identification_gate, residual, ' ...
         'mpc_weight_schedule, capture_qp_snapshots, mpc_rate_soft_retry ' ...
         'mpc_actuator_hold, actuator_identification_max_fit_rms_deg and plant_solver.']);
end
if ~isscalar(raw.enabled) || ...
        ~(islogical(raw.enabled) || isnumeric(raw.enabled)) || ...
        ~isfinite(double(raw.enabled)) || ...
        ~ismember(double(raw.enabled), [0, 1])
    error('PFCS:FixedMpcRunner:ShadowEnabled', ...
        'shadowOptions.enabled must be a scalar logical flag.');
end
mode = upper(validateTextScalar(raw.mode, 'shadowOptions.mode'));
if ~any(mode == ["M0", "M1", "M2", "M4"])
    error('PFCS:FixedMpcRunner:ShadowMode', ...
        'shadowOptions.mode must be M0, M1, M2 or M4.');
end
shadow.enabled = logical(raw.enabled);
shadow.mode = mode;
if isfield(raw, 'controller_authority')
    authority = upper(validateTextScalar(raw.controller_authority, ...
        'shadowOptions.controller_authority'));
    if ~any(authority == ["FIXED_MPC", "MHE_MPC"])
        error('PFCS:FixedMpcRunner:ControllerAuthority', ...
            'controller_authority must be FIXED_MPC or MHE_MPC.');
    end
    shadow.controller_authority = authority;
end
if isfield(raw,'estimator_profile')
    shadow.estimator_profile=upper(string(raw.estimator_profile));
    assert(isscalar(shadow.estimator_profile) && ...
        ismember(shadow.estimator_profile,["LEGACY","JOINT_PAPER"]));
    assert(shadow.estimator_profile~="JOINT_PAPER" || ...
        (shadow.enabled && shadow.mode=="M4" && shadow.controller_authority=="MHE_MPC"));
end
if isfield(raw,'arrival_penalty_mode')
    arrivalMode = lower(validateTextScalar(raw.arrival_penalty_mode, ...
        'shadowOptions.arrival_penalty_mode'));
    if ~any(arrivalMode == ["joint", "state_marginal"])
        error('PFCS:FixedMpcRunner:ArrivalPenaltyMode', ...
            'arrival_penalty_mode must be joint or state_marginal.');
    end
    if ~(shadow.enabled && shadow.mode=="M4" && ...
            shadow.controller_authority=="MHE_MPC" && ...
            shadow.estimator_profile=="JOINT_PAPER")
        error('PFCS:FixedMpcRunner:ArrivalPenaltyScope', ...
            ['Explicit arrival_penalty_mode requires enabled M4 MHE_MPC ' ...
             'with estimator_profile JOINT_PAPER.']);
    end
    shadow.arrival_penalty_mode = arrivalMode;
end
if isfield(raw,'parameter_rate_limit_per_s')
    rate=raw.parameter_rate_limit_per_s;
    if ~isempty(rate) && ~(shadow.enabled && shadow.mode=="M4" && ...
            shadow.controller_authority=="MHE_MPC" && ...
            shadow.estimator_profile=="JOINT_PAPER")
        error('PFCS:FixedMpcRunner:ParameterRateScope', ...
            'Parameter rate limits require enabled M4 MHE_MPC with JOINT_PAPER.');
    end
    if ~isnumeric(rate) || ~isreal(rate) || (~isempty(rate) && numel(rate)~=4) || ...
            any(~isfinite(rate(:))) || any(rate(:)<0)
        error('PFCS:FixedMpcRunner:ParameterRate', ...
            'parameter_rate_limit_per_s must contain four finite nonnegative values.');
    end
    if isempty(rate)
        shadow.parameter_rate_limit_per_s=[];
    else
        shadow.parameter_rate_limit_per_s=rate(:);
    end
end
if isfield(raw,'parameter_bounds')
    bounds=raw.parameter_bounds;
    if ~isnumeric(bounds) || ~isreal(bounds) || ...
            (~isempty(bounds) && ~isequal(size(bounds),[4,2])) || ...
            any(~isfinite(bounds(:)))
        error('PFCS:FixedMpcRunner:ParameterBounds', ...
            'parameter_bounds must be empty or a finite real 4-by-2 [lower upper] matrix.');
    end
    if ~isempty(bounds) && ~(shadow.enabled && shadow.mode=="M4" && ...
            shadow.controller_authority=="MHE_MPC" && ...
            shadow.estimator_profile=="JOINT_PAPER")
        error('PFCS:FixedMpcRunner:ParameterBoundsScope', ...
            'Parameter bounds require enabled M4 MHE_MPC with JOINT_PAPER.');
    end
    shadow.parameter_bounds=bounds;
end
% Opt-in joint-MHE semantics; fields are added to shadow only when supplied
% so that legacy calls keep an identical shadow struct and MHE config.
jointOptionNames = ["input_reconstruction","curvature_reconstruction","published_state"];
jointOptionValues = {["zoh","linear_measured"],["left_held","path_station"], ...
    ["estimate","measurement"]};
for optionIndex = 1:numel(jointOptionNames)
    optionName = jointOptionNames(optionIndex);
    if isfield(raw,char(optionName))
        optionValue = lower(validateTextScalar(raw.(char(optionName)), ...
            "shadowOptions."+optionName));
        if ~any(optionValue == jointOptionValues{optionIndex})
            error('PFCS:FixedMpcRunner:JointInputOption', ...
                '%s must be one of: %s.', optionName, ...
                strjoin(jointOptionValues{optionIndex},', '));
        end
        if ~(shadow.enabled && shadow.mode=="M4" && ...
                shadow.controller_authority=="MHE_MPC" && ...
                shadow.estimator_profile=="JOINT_PAPER")
            error('PFCS:FixedMpcRunner:JointInputOptionScope', ...
                '%s requires enabled M4 MHE_MPC with estimator_profile JOINT_PAPER.', optionName);
        end
        shadow.(char(optionName)) = optionValue;
    end
end
if isfield(raw,'stop_at_path_end')
    stopAtEnd = raw.stop_at_path_end;
    if ~isscalar(stopAtEnd) || ...
            ~(islogical(stopAtEnd) || isnumeric(stopAtEnd)) || ...
            ~isreal(stopAtEnd) || ~isfinite(double(stopAtEnd)) || ...
            ~ismember(double(stopAtEnd),[0,1])
        error('PFCS:FixedMpcRunner:StopAtPathEndFlag', ...
            'stop_at_path_end must be a scalar logical flag.');
    end
    fixedScope = ~shadow.enabled && shadow.mode=="M0" && ...
        shadow.controller_authority=="FIXED_MPC" && ...
        shadow.estimator_profile=="LEGACY";
    jointScope = shadow.enabled && shadow.mode=="M4" && ...
        shadow.controller_authority=="MHE_MPC" && ...
        shadow.estimator_profile=="JOINT_PAPER";
    if logical(stopAtEnd) && ~(fixedScope || jointScope)
        error('PFCS:FixedMpcRunner:StopAtPathEndScope', ...
            ['stop_at_path_end requires disabled M0 Fixed-MPC or enabled ' ...
             'M4 MHE_MPC with estimator_profile JOINT_PAPER.']);
    end
    shadow.stop_at_path_end = logical(stopAtEnd);
end
jointScopeActuator = shadow.enabled && shadow.mode=="M4" && ...
    shadow.controller_authority=="MHE_MPC" && shadow.estimator_profile=="JOINT_PAPER";
fixedScopeActuator = ~shadow.enabled && shadow.mode=="M0" && ...
    shadow.controller_authority=="FIXED_MPC" && shadow.estimator_profile=="LEGACY";
for optionName = ["actuator_identification","mpc_use_mhe_estimate"]
    if isfield(raw,char(optionName))
        flag = raw.(char(optionName));
        if ~isscalar(flag) || ~(islogical(flag) || isnumeric(flag)) || ...
                ~isfinite(double(flag)) || ~ismember(double(flag),[0,1])
            error('PFCS:FixedMpcRunner:ActuatorFlag','%s must be a scalar logical flag.',optionName);
        end
        if ~jointScopeActuator
            error('PFCS:FixedMpcRunner:ActuatorScope', ...
                '%s requires enabled M4 MHE_MPC with estimator_profile JOINT_PAPER.',optionName);
        end
        shadow.(char(optionName)) = logical(flag);
    end
end
actuatorTextOptions = ["mpc_actuator_model","mpc_actuator_source"];
actuatorTextValues = {["first","second"],["nominal","mhe"]};
for optionIndex = 1:2
    optionName = actuatorTextOptions(optionIndex);
    if isfield(raw,char(optionName))
        optionValue = lower(validateTextScalar(raw.(char(optionName)),"shadowOptions."+optionName));
        if ~any(optionValue == actuatorTextValues{optionIndex})
            error('PFCS:FixedMpcRunner:ActuatorOption','%s must be one of: %s.', ...
                optionName,strjoin(actuatorTextValues{optionIndex},', '));
        end
        if optionName=="mpc_actuator_model" && fixedScopeActuator
            % Stage 2: the actuator model alone is also available to Fixed-MPC.
        elseif ~jointScopeActuator
            error('PFCS:FixedMpcRunner:ActuatorScope', ...
                '%s requires enabled M4 MHE_MPC with estimator_profile JOINT_PAPER.',optionName);
        end
        shadow.(char(optionName)) = optionValue;
    end
end
if isfield(shadow,'mpc_actuator_source') && ...
        ~(isfield(shadow,'mpc_actuator_model') && shadow.mpc_actuator_model=="second")
    error('PFCS:FixedMpcRunner:ActuatorSource','mpc_actuator_source requires mpc_actuator_model second.');
end
if isfield(shadow,'mpc_actuator_source') && shadow.mpc_actuator_source=="mhe" && ...
        ~(isfield(shadow,'actuator_identification') && shadow.actuator_identification)
    error('PFCS:FixedMpcRunner:ActuatorSource','mpc_actuator_source mhe requires actuator_identification.');
end
if isfield(raw,'mpc_actuator_parameters')
    if ~(jointScopeActuator || fixedScopeActuator)
        error('PFCS:FixedMpcRunner:ActuatorScope', ...
            'mpc_actuator_parameters requires JOINT_PAPER MHE_MPC or disabled M0 Fixed-MPC.');
    end
    if ~(isfield(shadow,'mpc_actuator_model') && shadow.mpc_actuator_model=="second")
        error('PFCS:FixedMpcRunner:ActuatorParameters','mpc_actuator_parameters requires mpc_actuator_model second.');
    end
    shadow.mpc_actuator_parameters = validateActuatorParameters(raw.mpc_actuator_parameters);
end
if isfield(raw,'mpc_reference_model')
    value = lower(validateTextScalar(raw.mpc_reference_model,"shadowOptions.mpc_reference_model"));
    if ~any(value == ["rate","steady_state","steady_state_blend"])
        error('PFCS:FixedMpcRunner:ReferenceModel','mpc_reference_model must be rate, steady_state or steady_state_blend.');
    end
    if ~(jointScopeActuator || fixedScopeActuator)
        error('PFCS:FixedMpcRunner:ActuatorScope', ...
            'mpc_reference_model requires JOINT_PAPER MHE_MPC or disabled M0 Fixed-MPC.');
    end
    shadow.mpc_reference_model = value;
end
if isfield(raw,'controller_calpha_scale')
    k = raw.controller_calpha_scale;
    if ~isnumeric(k) || ~isreal(k) || ~isscalar(k) || ~isfinite(k) || k < 0.2 || k > 3
        error('PFCS:FixedMpcRunner:CalphaScale','controller_calpha_scale must be a finite scalar in [0.2, 3].');
    end
    if ~(jointScopeActuator || fixedScopeActuator)
        error('PFCS:FixedMpcRunner:ActuatorScope', ...
            'controller_calpha_scale requires JOINT_PAPER MHE_MPC or disabled M0 Fixed-MPC.');
    end
    shadow.controller_calpha_scale = double(k);
end
if isfield(raw,'actuator_identification_gate')
    value = lower(validateTextScalar(raw.actuator_identification_gate,"shadowOptions.actuator_identification_gate"));
    if ~any(value == ["range","rate_rms","rate_rms_static","burst_info","burst_robust","burst_hybrid"])
        error('PFCS:FixedMpcRunner:IdentificationGate','actuator_identification_gate must be range, rate_rms, rate_rms_static, burst_info, burst_robust or burst_hybrid.');
    end
    if ~(isfield(shadow,'actuator_identification') && shadow.actuator_identification)
        error('PFCS:FixedMpcRunner:IdentificationGate','actuator_identification_gate requires actuator_identification.');
    end
    shadow.actuator_identification_gate = value;
end
if isfield(raw,'actuator_identification_max_fit_rms_deg')
    % F1 opt-in full-fit acceptance limit of the burst_hybrid identification (2026-11-04); absent = unchanged.
    v = raw.actuator_identification_max_fit_rms_deg;
    if ~isscalar(v) || ~isnumeric(v) || ~isfinite(v) || v <= 0 || v > 1.0
        error('PFCS:FixedMpcRunner:MaxFitRms','actuator_identification_max_fit_rms_deg must be a scalar in (0, 1].');
    end
    if ~(shadow.enabled && shadow.mode=="M4" && shadow.controller_authority=="MHE_MPC" && ...
            isfield(shadow,'actuator_identification') && shadow.actuator_identification && ...
            isfield(shadow,'actuator_identification_gate') && shadow.actuator_identification_gate=="burst_hybrid")
        error('PFCS:FixedMpcRunner:MaxFitRmsScope', ...
            'actuator_identification_max_fit_rms_deg requires MHE_MPC with burst_hybrid actuator identification.');
    end
    shadow.actuator_identification_max_fit_rms_deg = double(v);
end
if isfield(raw,'plant_solver')
    % H1 diagnostic solver override (2026-11-04), any arm; absent = harness ode15s, MaxStep 0.01 s.
    h = raw.plant_solver;
    if ~isstruct(h) || ~isscalar(h) || ~isempty(setxor(fieldnames(h),{'solver';'max_step_s'})) || ...
            ~any(string(h.solver) == ["ode15s","ode45"]) || ~isscalar(h.max_step_s) || ...
            ~isfinite(h.max_step_s) || h.max_step_s <= 0 || h.max_step_s > 0.01
        error('PFCS:FixedMpcRunner:PlantSolver', ...
            'plant_solver must be struct(solver "ode15s"|"ode45", max_step_s in (0, 0.01]).');
    end
    shadow.plant_solver = struct('solver',string(h.solver),'max_step_s',double(h.max_step_s));
end
if isfield(raw,'residual')
    % B1R opt-in RL residual after the ANMPC command (2026-10-26); absent = unchanged harness.
    if ~jointScopeActuator
        error('PFCS:FixedMpcRunner:ResidualScope', ...
            'residual requires enabled M4 MHE_MPC with estimator_profile JOINT_PAPER.');
    end
    shadow.residual = validateResidualOptions(raw.residual);
end
if isfield(raw,'mpc_weight_schedule')
    % RL-S stage S1 opt-in ANMPC aggressiveness schedule (2026-10-27); absent = unchanged.
    if ~jointScopeActuator
        error('PFCS:FixedMpcRunner:WeightScheduleScope', ...
            'mpc_weight_schedule requires enabled M4 MHE_MPC with estimator_profile JOINT_PAPER.');
    end
    shadow.mpc_weight_schedule = validateWeightSchedule(raw.mpc_weight_schedule);
end
if isfield(raw,'capture_qp_snapshots')
    % D2 audit-only QP snapshots (2026-10-29); absent = unchanged harness.
    flag = raw.capture_qp_snapshots;
    if ~isscalar(flag) || ~(islogical(flag) || isnumeric(flag)) || ...
            ~isfinite(double(flag)) || ~ismember(double(flag),[0,1])
        error('PFCS:FixedMpcRunner:CaptureQpSnapshots','capture_qp_snapshots must be a scalar logical flag.');
    end
    if ~(shadow.enabled && shadow.mode=="M4" && shadow.controller_authority=="MHE_MPC")
        error('PFCS:FixedMpcRunner:CaptureQpSnapshotsScope', ...
            'capture_qp_snapshots requires enabled M4 MHE_MPC.');
    end
    shadow.capture_qp_snapshots = logical(flag);
end
if isfield(raw,'mpc_rate_soft_retry')
    % E1 opt-in rate-slack retry after a rejected hard QP (2026-11-04); absent = unchanged.
    flag = raw.mpc_rate_soft_retry;
    if ~isscalar(flag) || ~(islogical(flag) || isnumeric(flag)) || ...
            ~isfinite(double(flag)) || ~ismember(double(flag),[0,1])
        error('PFCS:FixedMpcRunner:RateSoftRetry','mpc_rate_soft_retry must be a scalar logical flag.');
    end
    if ~(shadow.enabled && shadow.mode=="M4" && shadow.controller_authority=="MHE_MPC")
        error('PFCS:FixedMpcRunner:RateSoftRetryScope', ...
            'mpc_rate_soft_retry requires enabled M4 MHE_MPC.');
    end
    shadow.mpc_rate_soft_retry = logical(flag);
end
if isfield(raw,'mpc_actuator_hold')
    % E2 diagnostic MPC-side actuator hold (2026-11-04); absent = unchanged.
    h = raw.mpc_actuator_hold;
    if ~isstruct(h) || ~isscalar(h) || ~isempty(setxor(fieldnames(h),{'t_start';'t_end';'fields'})) || ...
            ~isscalar(h.t_start) || ~isscalar(h.t_end) || ~isfinite(h.t_start) || ~isfinite(h.t_end) || ...
            h.t_end <= h.t_start || ~any(string(h.fields) == ["wn","all"])
        error('PFCS:FixedMpcRunner:ActuatorHold', ...
            'mpc_actuator_hold must be struct(t_start, t_end > t_start, fields "wn"|"all").');
    end
    if ~(shadow.enabled && shadow.mode=="M4" && shadow.controller_authority=="MHE_MPC" && ...
            isfield(shadow,'mpc_actuator_model') && shadow.mpc_actuator_model=="second" && ...
            isfield(shadow,'mpc_actuator_source') && shadow.mpc_actuator_source=="mhe")
        error('PFCS:FixedMpcRunner:ActuatorHoldScope', ...
            'mpc_actuator_hold requires enabled M4 MHE_MPC with the second-order MHE actuator.');
    end
    shadow.mpc_actuator_hold = struct('t_start',double(h.t_start),'t_end',double(h.t_end), ...
        'fields',string(h.fields));
end
if shadow.controller_authority == "MHE_MPC" && ~shadow.enabled
    error('PFCS:FixedMpcRunner:MheMpcEnabled', ...
        'MHE_MPC controller authority requires enabled causal MHE data.');
end
end

function nom = scaleControllerStiffness(nom, k)
% Controller-side cornering-stiffness assumption; all four gains are linear in C_alpha.
nom.Cf = k * nom.Cf; nom.Cr = k * nom.Cr; nom.modelGain = k * nom.modelGain;
end

function q = validateActuatorParameters(raw)
% Declared fixed second-order actuator: exactly wn [rad/s], zeta and
% offset_deg, inside the actuator-identification bounds.
names = {'wn','zeta','offset_deg'};
if ~isstruct(raw) || ~isscalar(raw) || numel(fieldnames(raw))~=3 || ...
        ~all(isfield(raw,names))
    error('PFCS:FixedMpcRunner:ActuatorParameters', ...
        'mpc_actuator_parameters must be a scalar struct with exactly wn, zeta and offset_deg.');
end
lower = [1.0, 0.2, -3]; upper = [4.0, 1.0, 3];
for i = 1:3
    v = raw.(names{i});
    if ~isnumeric(v) || ~isreal(v) || ~isscalar(v) || ~isfinite(v) || v<lower(i) || v>upper(i)
        error('PFCS:FixedMpcRunner:ActuatorParameters', ...
            'mpc_actuator_parameters.%s must be a finite scalar in [%g, %g].',names{i},lower(i),upper(i));
    end
    q.(names{i}) = double(v);
end
end

function value = fieldOr(s, name, default)
if isfield(s, name), value = s.(name); else, value = default; end
end

function tf = actuatorIdentificationOn(shadow)
tf = isfield(shadow,'actuator_identification') && shadow.actuator_identification;
end

function tf = mpcActuatorFromMhe(shadow)
tf = isfield(shadow,'mpc_actuator_source') && shadow.mpc_actuator_source=="mhe";
end

function q = validateWeightSchedule(raw)
% Exactly mode ("constant"|"bend") and gain in [0.5, 2].
if ~isstruct(raw) || ~isscalar(raw) || numel(fieldnames(raw))~=2 || ~all(isfield(raw,{'mode','gain'}))
    error('PFCS:FixedMpcRunner:WeightSchedule','mpc_weight_schedule must contain exactly mode and gain.');
end
q.mode = lower(validateTextScalar(raw.mode,"shadowOptions.mpc_weight_schedule.mode"));
if ~any(q.mode == ["constant","bend"])
    error('PFCS:FixedMpcRunner:WeightSchedule','mpc_weight_schedule.mode must be constant or bend.');
end
g = raw.gain;
if ~isnumeric(g) || ~isreal(g) || ~isscalar(g) || ~isfinite(g) || g < 0.5 || g > 2
    error('PFCS:FixedMpcRunner:WeightSchedule','mpc_weight_schedule.gain must be a finite scalar in [0.5, 2].');
end
q.gain = double(g);
end

function tf = residualOn(shadow)
tf = isfield(shadow,'residual');
end

function q = validateResidualOptions(raw)
% Exactly actor (plain-matrix 17-64-64-1 MLP), mode, noise, max_deg, rate_deg_s.
names = {'actor','mode','noise','max_deg','rate_deg_s'};
if ~isstruct(raw) || ~isscalar(raw) || numel(fieldnames(raw))~=numel(names) || ~all(isfield(raw,names))
    error('PFCS:FixedMpcRunner:Residual','residual must contain exactly actor, mode, noise, max_deg and rate_deg_s.');
end
W = raw.actor; sizes = struct('W1',[64 17],'b1',[64 1],'W2',[64 64],'b2',[64 1],'W3',[1 64],'b3',[1 1]);
fields = fieldnames(sizes);
if ~isstruct(W) || ~isscalar(W) || numel(fieldnames(W))~=numel(fields) || ~all(isfield(W,fields))
    error('PFCS:FixedMpcRunner:ResidualActor','residual.actor must hold exactly W1,b1,W2,b2,W3,b3.');
end
for i = 1:numel(fields)
    v = W.(fields{i});
    if ~isa(v,'double') || ~isreal(v) || ~isequal(size(v),sizes.(fields{i})) || ~all(isfinite(v(:)))
        error('PFCS:FixedMpcRunner:ResidualActor','residual.actor.%s has the wrong size or is not finite.',fields{i});
    end
end
mode = lower(validateTextScalar(raw.mode,"shadowOptions.residual.mode"));
if ~any(mode == ["eval","explore"])
    error('PFCS:FixedMpcRunner:ResidualMode','residual.mode must be eval or explore.');
end
noise = raw.noise;
if ~isa(noise,'double') || ~isreal(noise) || ~(isempty(noise) || isvector(noise)) || ~all(isfinite(noise(:)))
    error('PFCS:FixedMpcRunner:ResidualNoise','residual.noise must be a finite real vector.');
end
limits = struct('max_deg',[0 2],'rate_deg_s',[0 5]);
for name = ["max_deg","rate_deg_s"]
    v = raw.(char(name)); b = limits.(char(name));
    if ~isnumeric(v) || ~isreal(v) || ~isscalar(v) || ~isfinite(v) || v<=b(1) || v>b(2)
        error('PFCS:FixedMpcRunner:ResidualLimit','residual.%s must be a finite scalar in (%g, %g].',name,b(1),b(2));
    end
end
q = struct('actor',W,'mode',mode,'noise',noise(:).','max_deg',double(raw.max_deg), ...
    'rate_deg_s',double(raw.rate_deg_s));
end

function c = residualBundle(q, path, refCfg, acfg, anom)
% Runtime bundle of residual_command_sfun; theta is normalized about the
% controller's own initial model gains (after any controller-side scaling).
gain = anom.modelGain(:);
c = struct('Ts',acfg.Ts,'Np',acfg.Np,'path',path,'refCfg',refCfg,'uMax',acfg.uMax, ...
    'incMax',acfg.rateMax*acfg.Ts,'angleMax',acfg.deltaSoftMax,'rateMax',acfg.rateMax, ...
    'residualMax',deg2rad(q.max_deg),'residualRate',deg2rad(q.rate_deg_s), ...
    'thetaCenter',gain,'thetaScale',abs(gain),'thetaBeta',-expm1(-acfg.Ts/(0.2/log(2))), ...
    'stateScale',[2;.5;3;1],'actor',q.actor,'mode',q.mode,'noise',q.noise, ...
    'traceWidth',residual_command_runtime("trace_index",[]).width);
end

function key = actuatorHarnessKey(shadow)
% Harness topology depends only on these two flags (legacy: both false).
key = double(actuatorIdentificationOn(shadow)) + 2*double(mpcActuatorFromMhe(shadow));
end

function value = validatePositiveScalar(value, name)
if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ...
        ~isfinite(value) || value <= 0
    error('PFCS:FixedMpcRunner:PositiveScalar', ...
        '%s must be a finite positive real scalar.', name);
end
value = double(value);
end

function [ccfg, context] = applyRunContext(ccfg, raw)
weightFields = {'qEy', 'qEpsi', 'qVy', 'qR', 'qDelta', ...
    'qDeltaDot', 'rDu', 'rTerminalInput', 'slackWeight'};
context.schema_version = "PFCS_RUN_CONTEXT_V1";
context.status = "EXPLORATORY_NOT_OFFICIAL";
context.dataset_role = "DIAGNOSTIC_ONLY";
context.conclusion_allowed = false;
context.study_purpose = "DIAGNOSTIC_ONLY";
context.tuning_set_id = "";
context.candidate_id = "";
context.phase = "DIAGNOSTIC";
context.weight_status = string(ccfg.meta.weight_status);
context.weight_override_applied = false;
context.requested_weights = struct();
context.requested_weight_set_hash = "";
context.effective_weight_set_hash = "";
context.effective_controller_config_hash = "";

if isempty(raw)
    return;
end
if ~isstruct(raw) || ~isscalar(raw)
    error('PFCS:FixedMpcRunner:RunContextType', ...
        'runContext must be an empty value or a scalar struct.');
end
required = {'tuning_set_id', 'candidate_id', 'phase', 'weights'};
actual = fieldnames(raw);
if ~all(ismember(required, actual))
    error('PFCS:FixedMpcRunner:RunContextFields', ...
        ['TUNING_SET runContext requires tuning_set_id, candidate_id, ' ...
         'phase and weights.']);
end
unexpected = setdiff(actual, required);
if ~isempty(unexpected)
    error('PFCS:FixedMpcRunner:RunContextFields', ...
        'Unsupported runContext field(s): %s.', ...
        strjoin(unexpected, ', '));
end

context.status = "TUNING_SET";
context.dataset_role = "TUNING_SET";
context.study_purpose = "FIXED_MPC_WEIGHT_TUNING";
context.tuning_set_id = validateTextScalar(raw.tuning_set_id, ...
    'runContext.tuning_set_id');
context.candidate_id = validateTextScalar(raw.candidate_id, ...
    'runContext.candidate_id');
context.phase = upper(validateTextScalar(raw.phase, ...
    'runContext.phase'));
if ~any(context.phase == ["NOMINAL_CANDIDATE", "POST_FREEZE_REPLAY"])
    error('PFCS:FixedMpcRunner:RunContextPhase', ...
        ['runContext.phase must be NOMINAL_CANDIDATE or ' ...
         'POST_FREEZE_REPLAY.']);
end

weights = raw.weights;
if ~isstruct(weights) || ~isscalar(weights)
    error('PFCS:FixedMpcRunner:WeightOverrideType', ...
        'runContext.weights must be a scalar struct.');
end
actualWeights = fieldnames(weights);
if numel(actualWeights) ~= numel(weightFields) || ...
        ~all(ismember(weightFields, actualWeights))
    error('PFCS:FixedMpcRunner:WeightOverrideFields', ...
        ['runContext.weights must contain exactly qEy, qEpsi, qVy, qR, ' ...
         'qDelta, qDeltaDot, rDu, rTerminalInput and slackWeight.']);
end
for i = 1:numel(weightFields)
    name = weightFields{i};
    value = weights.(name);
    if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ...
            ~isfinite(value) || value < 0
        error('PFCS:FixedMpcRunner:WeightOverrideValue', ...
            'runContext.weights.%s must be a finite nonnegative scalar.', ...
            name);
    end
    if any(strcmp(name, {'rDu', 'rTerminalInput', 'slackWeight'})) && ...
            value <= 0
        error('PFCS:FixedMpcRunner:WeightOverrideValue', ...
            'runContext.weights.%s must be strictly positive.', name);
    end
end
for i = 1:numel(weightFields)
    name = weightFields{i};
    context.requested_weights.(name) = double(weights.(name));
end

if context.phase == "POST_FREEZE_REPLAY"
    if string(ccfg.meta.weight_status) ~= "FROZEN_AFTER_TUNING_SET"
        error('PFCS:FixedMpcRunner:WeightsNotFrozen', ...
            ['POST_FREEZE_REPLAY requires controller_config weight_status ' ...
             'FROZEN_AFTER_TUNING_SET.']);
    end
    frozenMetaFields = {'frozen_tuning_set_id', ...
        'frozen_candidate_id', 'frozen_weight_set_hash', ...
        'frozen_controller_config_hash'};
    if ~all(isfield(ccfg.meta, frozenMetaFields))
        error('PFCS:FixedMpcRunner:MissingFreezeProvenance', ...
            ['POST_FREEZE_REPLAY requires frozen tuning-set, candidate ' ...
             'and behavior-hash provenance in controller_config.']);
    end
    if string(ccfg.meta.frozen_tuning_set_id) ~= ...
            context.tuning_set_id || ...
            string(ccfg.meta.frozen_candidate_id) ~= ...
            context.candidate_id
        error('PFCS:FixedMpcRunner:FreezeProvenanceMismatch', ...
            ['POST_FREEZE_REPLAY context does not match the tuning set ' ...
             'and candidate frozen in controller_config.']);
    end
    for i = 1:numel(weightFields)
        name = weightFields{i};
        if ~isequaln(double(weights.(name)), double(ccfg.(name)))
            error('PFCS:FixedMpcRunner:FrozenWeightMismatch', ...
                ['POST_FREEZE_REPLAY weight %s differs from the frozen ' ...
                 'controller_config value.'], name);
        end
    end
    context.weight_status = "FROZEN_AFTER_TUNING_SET";
else
    for i = 1:numel(weightFields)
        name = weightFields{i};
        ccfg.(name) = double(weights.(name));
    end
    context.weight_status = "TUNING_CANDIDATE";
    context.weight_override_applied = true;
end
ccfg.meta.weight_status = context.weight_status;
ccfg.meta.tuning_set_id = context.tuning_set_id;
ccfg.meta.tuning_candidate_id = context.candidate_id;
ccfg.meta.tuning_phase = context.phase;
end

function context = finalizeRunContext(ccfg, context, fingerprint)
context.effective_weight_set_hash = fingerprint.weight_set_hash;
context.effective_controller_config_hash = ...
    fingerprint.controller_config_hash;
if context.status ~= "TUNING_SET"
    return;
end
if ~isequaln(orderfields(context.requested_weights), ...
        orderfields(fingerprint.behavior_snapshot.weight_set))
    error('PFCS:FixedMpcRunner:RequestedWeightMismatch', ...
        'The effective weights differ from the pre-simulation request.');
end
context.requested_weight_set_hash = fingerprint.weight_set_hash;
if context.phase ~= "POST_FREEZE_REPLAY"
    return;
end
if string(ccfg.meta.frozen_weight_set_hash) ~= ...
        fingerprint.weight_set_hash || ...
        string(ccfg.meta.frozen_controller_config_hash) ~= ...
        fingerprint.controller_config_hash
    error('PFCS:FixedMpcRunner:FrozenHashMismatch', ...
        ['The active controller behavior does not match the weight and ' ...
         'controller hashes frozen in controller_config.']);
end
end

function loadId = validateLoadId(loadId)
loadId = lower(validateTextScalar(loadId, 'loadId'));
if ~any(loadId == ["empty", "full"])
    error('PFCS:FixedMpcRunner:LoadId', ...
        'loadId must be "empty" or "full".');
end
end

function seed = validateSeed(seed)
if ~isnumeric(seed) || ~isreal(seed) || ~isscalar(seed) || ...
        ~isfinite(seed) || seed < 0 || seed ~= floor(seed) || ...
        seed > double(intmax('uint32'))
    error('PFCS:FixedMpcRunner:Seed', ...
        'seed must be an integer in [0, intmax(''uint32'')].');
end
seed = double(seed);
end

function errors = normalizeInitialErrors(raw)
if ~isstruct(raw) || ~isscalar(raw) || ~isfield(raw, 'ey')
    error('PFCS:FixedMpcRunner:InitialErrors', ...
        'initialErrors must be a scalar struct containing ey and epsi.');
end
hasLower = isfield(raw, 'epsi');
hasCamel = isfield(raw, 'ePsi');
if ~hasLower && ~hasCamel
    error('PFCS:FixedMpcRunner:InitialErrors', ...
        'initialErrors must contain epsi (or the compatible ePsi spelling).');
end
if hasLower && hasCamel && ~isequaln(raw.epsi, raw.ePsi)
    error('PFCS:FixedMpcRunner:InitialErrorsConflict', ...
        'initialErrors.epsi and initialErrors.ePsi disagree.');
end
if hasLower
    epsi = raw.epsi;
else
    epsi = raw.ePsi;
end
errors.ey = validateFiniteScalar(raw.ey, 'initialErrors.ey');
errors.epsi = validateFiniteScalar(epsi, 'initialErrors.epsi');
end

function value = validateFiniteScalar(value, name)
if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ...
        ~isfinite(value)
    error('PFCS:FixedMpcRunner:FiniteScalar', ...
        '%s must be a finite real scalar.', name);
end
value = double(value);
end

function [report, summary] = validateScenarioPath(path, refCfg)
if ~isstruct(path) || ~isscalar(path)
    error('PFCS:FixedMpcRunner:Path', ...
        'path must be a scalar G06 path struct.');
end
required = {'segments', 'nSegments', 'totalLength', ...
    'startPose', 'endPose'};
for i = 1:numel(required)
    if ~isfield(path, required{i})
        error('PFCS:FixedMpcRunner:PathField', ...
            'path.%s is required.', required{i});
    end
end
if ~isnumeric(path.totalLength) || ~isscalar(path.totalLength) || ...
        ~isfinite(path.totalLength) || path.totalLength <= 2
    error('PFCS:FixedMpcRunner:PathLength', ...
        'path.totalLength must be finite and greater than the 2 m start station.');
end
if path.nSegments ~= numel(path.segments)
    error('PFCS:FixedMpcRunner:PathSegmentCount', ...
        'path.nSegments must equal numel(path.segments).');
end
report = reference_path_validate(path, refCfg);
if ~report.pass
    error('PFCS:FixedMpcRunner:PathValidation', ...
        'The supplied path failed reference_path_validate.');
end
summary = summarizePath(path);
end

function summary = summarizePath(path)
if isfield(path, 'characterizationId') && ...
        ~isempty(path.characterizationId)
    explicitId = path.characterizationId;
    idSource = "characterizationId";
elseif isfield(path, 'id') && ~isempty(path.id)
    explicitId = path.id;
    idSource = "id";
elseif isfield(path, 'name') && ~isempty(path.name)
    explicitId = path.name;
    idSource = "name";
else
    explicitId = "unnamed";
    idSource = "fallback";
end

summary.profile_id = idToString(explicitId);
summary.id_source = idSource;
if isfield(path, 'name')
    summary.name = string(path.name);
else
    summary.name = "unnamed";
end
summary.type = string(getOptionalField(path, 'type', "line_arc_chain"));
summary.total_length_m = double(path.totalLength);
summary.n_segments = double(path.nSegments);
summary.start_pose = double(path.startPose(:).');
summary.end_pose = double(path.endPose(:).');

segments = path.segments;
segmentSummary = repmat(struct('type', "", 's0_m', 0, ...
    'length_m', 0, 'kappa_per_m', 0), numel(segments), 1);
for i = 1:numel(segments)
    segmentSummary(i).type = string(segments(i).type);
    segmentSummary(i).s0_m = double(segments(i).s0);
    segmentSummary(i).length_m = double(segments(i).length);
    segmentSummary(i).kappa_per_m = double(segments(i).kappa);
end
summary.segments = segmentSummary;
kappa = [segments.kappa];
curved = abs(kappa) > 0;
summary.turn_radii_m = unique(1 ./ abs(kappa(curved)));
end

function value = getOptionalField(source, name, defaultValue)
if isfield(source, name)
    value = source.(name);
else
    value = defaultValue;
end
end

function id = idToString(value)
if isTextScalar(value)
    id = string(value);
elseif isnumeric(value) && isreal(value) && isscalar(value) && isfinite(value)
    id = string(value);
else
    error('PFCS:FixedMpcRunner:PathId', ...
        'path characterizationId/id must be a finite scalar or text scalar.');
end
if strlength(id) == 0
    error('PFCS:FixedMpcRunner:PathId', ...
        'The selected path identifier must not be empty.');
end
end

function [plant, info] = configurePlant(basePlant, loadId, rawOverride)
if isempty(rawOverride)
    rawOverride = struct();
end
if ~isstruct(rawOverride) || ~isscalar(rawOverride)
    error('PFCS:FixedMpcRunner:PlantOverride', ...
        'plantOverride must be empty or a scalar struct.');
end

rho = 1.0;
if isfield(rawOverride, 'rhoCalpha')
    rho = validatePositiveScalar(rawOverride.rhoCalpha, ...
        'plantOverride.rhoCalpha');
    cleanOverride = rmfield(rawOverride, 'rhoCalpha');
else
    cleanOverride = rawOverride;
end
rejectProtectedOverrides(cleanOverride);

plant = mergeExistingFields(basePlant, cleanOverride, 'plantOverride');
plant = reconcileWheelbaseAlias(plant, cleanOverride);

payloadCatalog.empty = min(basePlant.massModel.payload(:));
payloadCatalog.full = max(basePlant.massModel.payload(:));
payload = payloadCatalog.(char(loadId));
plant.massModel.time = 0;
plant.massModel.payload = payload;

plant.Calpha0 = rho * expandFour(plant.Calpha0, 'Calpha0');
plant.Fz0 = expandFour(plant.Fz0, 'Fz0');
if any(plant.Calpha0 >= 0)
    error('PFCS:FixedMpcRunner:CorneringStiffnessSign', ...
        ['plantOverride must preserve the physical convention ' ...
         'Calpha0 < 0 on every wheel.']);
end

props = pfcs_mass_properties(plant.massModel, 0);
validateMassProperties(props, plant.massModel);
plant.m = props.m;
plant.lf = props.lf;
plant.lr = props.lr;
plant.hG = props.hG;
plant.Iz = props.Iz;

info.rho_calpha = rho;
info.applied_field_paths = collectOverridePaths(cleanOverride, ...
    'plantOverride');
info.payload_catalog_kg = payloadCatalog;
info.constant_payload_kg = payload;
info.mass_schedule_forced_constant = true;
end

function rejectProtectedOverrides(override)
protected = {'x0', 'm', 'lf', 'lr', 'hG', 'Iz'};
for i = 1:numel(protected)
    if isfield(override, protected{i})
        error('PFCS:FixedMpcRunner:ProtectedPlantOverride', ...
            ['plantOverride.%s is owned by scenario initialization or ' ...
             'massModel and cannot be overridden directly.'], protected{i});
    end
end
if isfield(override, 'massModel')
    massOverride = override.massModel;
    if ~isstruct(massOverride) || ~isscalar(massOverride)
        error('PFCS:FixedMpcRunner:MassModelOverride', ...
            'plantOverride.massModel must be a scalar struct.');
    end
    if isfield(massOverride, 'time') || isfield(massOverride, 'payload')
        error('PFCS:FixedMpcRunner:ProtectedMassSchedule', ...
            ['massModel.time and massModel.payload are owned by loadId; ' ...
             'override massModel primitives instead.']);
    end
end
end

function target = mergeExistingFields(target, override, prefix)
names = fieldnames(override);
for i = 1:numel(names)
    name = names{i};
    if ~isfield(target, name)
        error('PFCS:FixedMpcRunner:UnknownPlantOverride', ...
            '%s.%s is not an existing Plant field.', prefix, name);
    end
    label = [prefix '.' name];
    incoming = override.(name);
    current = target.(name);
    if isstruct(incoming)
        if ~isstruct(current) || ~isscalar(incoming) || ~isscalar(current)
            error('PFCS:FixedMpcRunner:PlantOverrideShape', ...
                '%s must match the existing scalar-struct shape.', label);
        end
        target.(name) = mergeExistingFields(current, incoming, label);
    else
        validateOverrideLeaf(current, incoming, label, name);
        target.(name) = incoming;
    end
end
end

function validateOverrideLeaf(current, incoming, label, leafName)
if isnumeric(current)
    if ~isnumeric(incoming) || ~isreal(incoming) || isempty(incoming) || ...
            any(~isfinite(incoming(:)))
        error('PFCS:FixedMpcRunner:PlantOverrideValue', ...
            '%s must be nonempty, finite, real numeric data.', label);
    end
    fourFields = {'wheelRadius', 'wheelInertia', 'Ckappa', ...
        'Calpha0', 'Fz0', 'loadExponent', 'sigmaAlpha', 'cRr', ...
        'omegaRr'};
    if isscalar(current)
        if ~isscalar(incoming)
            error('PFCS:FixedMpcRunner:PlantOverrideShape', ...
                '%s must remain scalar.', label);
        end
    elseif numel(current) == 4 && any(strcmp(leafName, fourFields))
        if ~(isscalar(incoming) || numel(incoming) == 4)
            error('PFCS:FixedMpcRunner:PlantOverrideShape', ...
                '%s must contain one or four values.', label);
        end
    elseif ~isequal(size(current), size(incoming))
        error('PFCS:FixedMpcRunner:PlantOverrideShape', ...
            '%s must preserve the existing array size.', label);
    end
elseif islogical(current)
    if ~islogical(incoming) || ~isequal(size(current), size(incoming))
        error('PFCS:FixedMpcRunner:PlantOverrideShape', ...
            '%s must preserve the existing logical shape.', label);
    end
elseif ~strcmp(class(current), class(incoming))
    error('PFCS:FixedMpcRunner:PlantOverrideType', ...
        '%s must preserve the existing Plant field type.', label);
end
end

function plant = reconcileWheelbaseAlias(plant, override)
massLOverridden = isfield(override, 'massModel') && ...
    isfield(override.massModel, 'L');
topLOverridden = isfield(override, 'L');
if massLOverridden && topLOverridden && ...
        plant.massModel.L ~= plant.L
    error('PFCS:FixedMpcRunner:WheelbaseConflict', ...
        'plantOverride.L and plantOverride.massModel.L must agree.');
elseif topLOverridden && ~massLOverridden
    plant.massModel.L = plant.L;
else
    plant.L = plant.massModel.L;
end
end

function paths = collectOverridePaths(value, prefix)
paths = strings(0, 1);
if ~isstruct(value)
    paths = string(prefix);
    return;
end
names = fieldnames(value);
parts = cell(numel(names), 1);
for i = 1:numel(names)
    childPrefix = [prefix '.' names{i}];
    child = value.(names{i});
    if isstruct(child)
        parts{i} = collectOverridePaths(child, childPrefix);
    else
        parts{i} = string(childPrefix);
    end
end
if ~isempty(parts)
    paths = vertcat(parts{:});
end
end

function validateMassProperties(props, massModel)
values = [props.m, props.mg, props.xG, props.lf, props.lr, ...
    props.hG, props.Iz];
if any(~isfinite(values)) || props.m <= 0 || props.mg < 0 || ...
        props.lf <= 0 || props.lr <= 0 || props.hG < 0 || props.Iz <= 0
    error('PFCS:FixedMpcRunner:MassProperties', ...
        'The overridden massModel produces invalid mass properties.');
end
if abs(props.lf + props.lr - massModel.L) > ...
        1e-10 * max(1, massModel.L)
    error('PFCS:FixedMpcRunner:MassGeometry', ...
        'The overridden massModel violates lf + lr = L.');
end
end

function values = expandFour(raw, name)
if ~isnumeric(raw) || ~isreal(raw) || isempty(raw) || ...
        any(~isfinite(raw(:)))
    error('PFCS:FixedMpcRunner:FourVector', ...
        '%s must contain finite real numeric data.', name);
end
if isscalar(raw)
    values = repmat(double(raw), 4, 1);
elseif numel(raw) == 4
    values = double(raw(:));
else
    error('PFCS:FixedMpcRunner:FourVector', ...
        '%s must contain one or four values.', name);
end
end

function [plant, props, initialization] = initializePlant(plant, path, ...
    vxRef, errors, refCfg)
props = pfcs_mass_properties(plant.massModel, 0);
validateMassProperties(props, plant.massModel);
q0 = reference_path_eval(path, 2.0);

Xc0 = q0.X - errors.ey * sin(q0.psi);
Yc0 = q0.Y + errors.ey * cos(q0.psi);
psi0 = q0.psi + errors.epsi;
lcActual = refCfg.controlPointX - props.lr;
if ~isfinite(lcActual)
    error('PFCS:FixedMpcRunner:ControlPointGeometry', ...
        'The actual-load CG-to-control-point lever arm is not finite.');
end

x0 = zeros(18, 1);
x0(1) = Xc0 - lcActual * cos(psi0);
x0(2) = Yc0 - lcActual * sin(psi0);
x0(3) = psi0;
x0(4) = vxRef;
wheelRadius = expandFour(plant.wheelRadius, 'wheelRadius');
if any(wheelRadius <= 0)
    error('PFCS:FixedMpcRunner:WheelRadius', ...
        'Every wheel radius must be strictly positive.');
end
x0(7:10) = vxRef ./ wheelRadius;
plant.x0 = x0;

plant.m = props.m;
plant.lf = props.lf;
plant.lr = props.lr;
plant.hG = props.hG;
plant.Iz = props.Iz;

initialization.reference_station_m = 2.0;
initialization.reference_pose = [q0.X, q0.Y, q0.psi];
initialization.requested_ey_m = errors.ey;
initialization.requested_epsi_rad = errors.epsi;
initialization.actual_cg_from_rear_m = props.lr;
initialization.actual_cg_to_control_point_m = lcActual;
initialization.control_point_xy_m = [Xc0, Yc0];
initialization.cg_pose = x0(1:3).';
initialization.state18 = x0;
end

function meta = buildMetadata(startedAt, path, pathSummary, ...
    pathValidation, vxRef, loadId, scfg, seed, initialErrors, ...
    plantOverride, overrideInfo, plant, props, normalizedCalpha, nom, ...
    ccfg, controllerFingerprint, runContext, initialization, tEnd, ...
    plantParameterSource, shadow, mcfg, controllerInitialization)
if shadow.enabled
    if shadow.controller_authority == "MHE_MPC"
        meta.schema_version = 4;
        meta.runner_profile_id = "MHE_ANMPC_SCENARIO_RUNNER_V1";
    else
        meta.schema_version = 3;
        meta.runner_profile_id = "FIXED_MPC_MHE_SHADOW_SCENARIO_RUNNER_V3";
    end
else
    meta.schema_version = 2;
    meta.runner_profile_id = "FIXED_MPC_SCENARIO_RUNNER_V2";
end
meta.status = runContext.status;
meta.dataset_role = runContext.dataset_role;
meta.conclusion_allowed = runContext.conclusion_allowed;
meta.study_purpose = runContext.study_purpose;
meta.run_context = runContext;
meta.started_at_utc = startedAt;
meta.finished_at_utc = "";
meta.logical_termination_reason = "";
meta.truth_isolation_wiring_verified = false;
meta.truth_isolation_evidence_status = "NOT_APPLICABLE_NOT_RUN";
if shadow.enabled && shadow.controller_authority == "MHE_MPC"
    meta.harness.profile_id = "MHE_ANMPC_ODE15S_V1";
elseif shadow.enabled
    meta.harness.profile_id = "FIXED_MPC_MHE_SHADOW_ODE15S_V1";
else
    meta.harness.profile_id = "FIXED_MPC_G08_DUAL_PORT_ODE15S_V1";
end
meta.harness.solver = "ode15s";
meta.harness.max_step_s = 0.01;
meta.harness.relative_tolerance = 1e-6;
meta.harness.absolute_tolerance = 1e-8;
meta.harness.fast_restart_used = false;
meta.harness.parallel_execution_used = false;

meta.request.path = path;
meta.request.path_profile_id = pathSummary.profile_id;
meta.request.vx_ref_mps = vxRef;
meta.request.load_id = loadId;
meta.request.sensor_profile = scfg.profile;
meta.request.seed = seed;
meta.request.initial_errors = initialErrors;
meta.request.rho_calpha = overrideInfo.rho_calpha;
meta.request.plant_override = plantOverride;
meta.request.t_end_s = tEnd;
meta.request.stop_at_path_end = shadow.stop_at_path_end;
if shadow.enabled
    meta.request.mhe_shadow = shadow;
    meta.mhe_shadow.enabled = true;
    meta.mhe_shadow.mode = shadow.mode;
    if shadow.controller_authority == "MHE_MPC"
        meta.mhe_shadow.role = "INTERNAL_CAUSAL_STATE_AND_PARAMETER_SOURCE";
        meta.controller_classification = "MHE-ANMPC";
        meta.anmpc.runtime_stack = "INDEPENDENT_ANMPC_FUNCTIONS";
        meta.anmpc.parameter_policy = ...
            "DIRECT_NUMERICALLY_VALID_ELSE_HOLD_LAST_ELSE_THETA0";
    else
        meta.mhe_shadow.role = "ANALYSIS_ONLY_NO_CONTROL_AUTHORITY";
        meta.controller_classification = "fixed-MPC";
    end
    meta.mhe_shadow.runtime_profile_id = mcfg.runtime.profileId;
    outputSchema = estimatorSchema(mcfg);
    if shadow.estimator_profile=="JOINT_PAPER"
        meta.mhe_joint_config=mcfg;
        meta.runner_profile_id="MHE_JOINT_SCENARIO_RUNNER_V1";
    end
    batchSchema = sensor_mhe_batch_schema(scfg);
    meta.mhe_shadow.output_schema = outputSchema.schema_version;
    meta.mhe_shadow.batch_schema = batchSchema.schema_version;
    meta.mhe_shadow.deadline_ms = mcfg.runtime.deadlineMs;
    meta.mhe_shadow.conclusion_allowed = false;
end

meta.path_summary = pathSummary;
meta.path_validation = pathValidation;
meta.load_summary.id = loadId;
meta.load_summary.payload_kg = props.mg;
meta.sensor_summary.profile_id = scfg.profile;
meta.sensor_summary.multirate_allowed = scfg.multirate;
meta.sensor_summary.sync_period_s = scfg.Tsync;

meta.plant_summary.parameter_source = string(plantParameterSource);
meta.plant_summary.payload_kg = props.mg;
meta.plant_summary.mass_kg = props.m;
meta.plant_summary.cg_from_rear_m = props.lr;
meta.plant_summary.lf_m = props.lf;
meta.plant_summary.lr_m = props.lr;
meta.plant_summary.cg_height_m = props.hG;
meta.plant_summary.yaw_inertia_kg_m2 = props.Iz;
meta.plant_summary.wheelbase_m = plant.massModel.L;
meta.plant_summary.calpha0_n_per_rad = ...
    expandFour(plant.Calpha0, 'Calpha0');
meta.plant_summary.fz0_n = expandFour(plant.Fz0, 'Fz0');
meta.plant_summary.normalized_calpha_per_fz = normalizedCalpha;
meta.plant_summary.load_exponent = ...
    expandFour(plant.loadExponent, 'loadExponent');
meta.plant_summary.override_field_paths = ...
    overrideInfo.applied_field_paths;
meta.plant_summary.mass_schedule_forced_constant = ...
    overrideInfo.mass_schedule_forced_constant;

isAdaptiveAuthority = shadow.enabled && ...
    shadow.controller_authority == "MHE_MPC";
meta.controller_summary.frozen_before_plant_override = false;
meta.controller_summary.initial_parameters_copied_from_plant_t0 = ...
    true;
meta.controller_summary.runtime_plant_parameter_reads_allowed = false;
meta.controller_summary.runtime_truth_reads_allowed = false;
if isAdaptiveAuthority
    meta.controller_summary.initial_parameter_policy = ...
        controllerInitialization.policy;
    meta.controller_summary.runtime_parameter_updates_allowed = ...
        controllerInitialization.runtime_parameter_updates_allowed;
    meta.controller_summary.runtime_parameter_update_source = ...
        controllerInitialization.runtime_parameter_update_source;
    meta.controller_summary.mhe_reference_theta0 = mcfg.theta0;
else
    meta.controller_summary.initial_parameter_policy = ...
        controllerInitialization.policy;
    meta.controller_summary.runtime_parameter_updates_allowed = ...
        controllerInitialization.runtime_parameter_updates_allowed;
end
meta.controller_summary.initial_parameter_snapshot_sha256 = ...
    controllerInitialization.sha256;
meta.controller_summary.initial_parameter_snapshot_schema = ...
    controllerInitialization.schema_version;
meta.controller_summary.initial_parameter_snapshot = ...
    controllerInitialization.parameter_snapshot;
meta.controller_summary.theta0 = nom.modelGain;
meta.controller_summary.nominal_mass_kg = nom.m;
meta.controller_summary.nominal_yaw_inertia_kg_m2 = nom.Iz;
meta.controller_summary.nominal_lf_m = nom.lf;
meta.controller_summary.nominal_lr_m = nom.lr;
meta.controller_summary.nominal_cg_to_control_point_m = nom.lc;
meta.controller_summary.nominal_cf_n_per_rad = nom.Cf;
meta.controller_summary.nominal_cr_n_per_rad = nom.Cr;
meta.controller_summary.sample_period_s = ccfg.Ts;
meta.controller_summary.prediction_horizon = ccfg.Np;
meta.controller_summary.control_horizon = ccfg.Nc;
meta.controller_summary.command_limit_rad = ccfg.uMax;
meta.controller_summary.command_rate_limit_rad_s = ccfg.rateMax;
meta.controller_summary.delta_soft_limit_rad = ccfg.deltaSoftMax;
meta.controller_summary.ey_soft_limit_m = ccfg.eySoftMax;
meta.controller_summary.weight_status = ccfg.meta.weight_status;
meta.controller_summary.weights.qEy = ccfg.qEy;
meta.controller_summary.weights.qEpsi = ccfg.qEpsi;
meta.controller_summary.weights.qVy = ccfg.qVy;
meta.controller_summary.weights.qR = ccfg.qR;
meta.controller_summary.weights.qDelta = ccfg.qDelta;
meta.controller_summary.weights.qDeltaDot = ccfg.qDeltaDot;
meta.controller_summary.weights.rDu = ccfg.rDu;
meta.controller_summary.weights.rTerminalInput = ccfg.rTerminalInput;
meta.controller_summary.weights.slackWeight = ccfg.slackWeight;
meta.controller_summary.solver = ccfg.solver;
meta.controller_summary.solver_algorithm = ccfg.solverAlgorithm;
meta.controller_summary.capture_qp_snapshots = ccfg.captureQpSnapshots;
meta.controller_summary.controller_config_hash = ...
    controllerFingerprint.controller_config_hash;
meta.controller_summary.weight_set_hash = ...
    controllerFingerprint.weight_set_hash;
meta.controller_summary.nonweight_config_hash = ...
    controllerFingerprint.nonweight_config_hash;
meta.controller_summary.solver_profile_hash = ...
    controllerFingerprint.solver_profile_hash;
meta.controller_summary.behavior_snapshot = ...
    controllerFingerprint.behavior_snapshot;

meta.profile_ids.path = pathSummary.profile_id;
meta.profile_ids.load = loadId;
meta.profile_ids.sensor = scfg.profile;
meta.profile_ids.solver = ccfg.solverProfileId;
meta.profile_ids.runtime = ccfg.runtimeProfileId;
meta.profile_ids.warm_start = ccfg.warmStartRuleId;
meta.profile_ids.cold_start = ccfg.coldStartRuleId;
meta.profile_ids.iteration_limit = ccfg.iterationLimitPolicyId;
meta.profile_ids.fallback = ccfg.fallbackRuleId;

meta.software.matlab_version = string(version);
meta.software.matlab_release = string(version('-release'));
optimVersion = ver('optim');
if isempty(optimVersion)
    meta.software.optimization_toolbox_version = "";
else
    meta.software.optimization_toolbox_version = ...
        string(optimVersion.Version);
end
meta.initialization = initialization;
end

function run = initializeRecord(meta, executionStatus, skipReason, ...
    refCfg, analysisMeta)
run.status = meta.status;
run.dataset_role = meta.dataset_role;
run.conclusion_allowed = meta.conclusion_allowed;
run.study_purpose = meta.study_purpose;
run.execution_status = executionStatus;
run.skip_reason = string(skipReason);
run.path = meta.request.path;
run.refCfg = refCfg;
run.config.vx_ref_mps = meta.request.vx_ref_mps;
run.config.load_id = meta.request.load_id;
run.config.sensor_profile = meta.request.sensor_profile;
run.config.seed = meta.request.seed;
run.config.initial_errors = meta.request.initial_errors;
run.config.rho_calpha = meta.request.rho_calpha;
run.config.plant_override = meta.request.plant_override;
run.config.t_end_s = meta.request.t_end_s;
run.policy.status = meta.status;
run.policy.dataset_role = meta.dataset_role;
run.policy.conclusion_allowed = meta.conclusion_allowed;
run.policy.study_purpose = meta.study_purpose;
run.policy.runner_profile_id = meta.runner_profile_id;
run.policy.tuning_set_id = meta.run_context.tuning_set_id;
run.policy.candidate_id = meta.run_context.candidate_id;
run.policy.tuning_phase = meta.run_context.phase;
run.policy.weight_status = meta.run_context.weight_status;
run.policy.controller_config_hash = ...
    meta.controller_summary.controller_config_hash;
run.policy.weight_set_hash = meta.controller_summary.weight_set_hash;
run.policy.nonweight_config_hash = ...
    meta.controller_summary.nonweight_config_hash;
run.policy.solver_profile_hash = ...
    meta.controller_summary.solver_profile_hash;
run.analysis_meta = analysisMeta;
run.meta = meta;
end

function analysisMeta = buildAnalysisMeta(runStatus, logicalEndTime, ...
    tEnd, path, basePFCS, plant, ccfg)
analysisMeta.run_status = string(runStatus);
analysisMeta.logical_end_time = logicalEndTime;
analysisMeta.requested_duration = tEnd;
analysisMeta.path_length = path.totalLength;
analysisMeta.path_start_s = 2.0;
analysisMeta.mu_x = basePFCS.environment.mu_x;
analysisMeta.mu_y = basePFCS.environment.mu_y;
analysisMeta.uMax = ccfg.uMax;
analysisMeta.rateMax = ccfg.rateMax;
analysisMeta.physicalRateMax = plant.deltaRateMax;
analysisMeta.deltaPhysicalMax = plant.deltaMax;
analysisMeta.controllerDeltaSoftMax = ccfg.deltaSoftMax;
analysisMeta.budgetSeconds = ccfg.budgetSeconds;
end

function termination = skippedTermination(reason, tEnd)
termination.logical_reason = ...
    "SKIPPED_NORMALIZED_CORNERING_STIFFNESS_OUT_OF_RANGE";
termination.logical_time_s = tEnd;
termination.requested_stop_time_s = tEnd;
termination.simulation_final_time_s = NaN;
termination.path_end_reached = false;
termination.path_end_time_s = NaN;
termination.plant_invalid_observed = false;
termination.controller_fault_observed = false;
termination.reference_invalid_observed = false;
termination.sensor_ever_enabled = false;
termination.detail = string(reason);
end

function termination = failedTermination(ME, tEnd)
termination.logical_reason = "SIMULATION_EXCEPTION";
termination.logical_time_s = tEnd;
termination.requested_stop_time_s = tEnd;
termination.simulation_final_time_s = NaN;
termination.path_end_reached = false;
termination.path_end_time_s = NaN;
termination.plant_invalid_observed = false;
termination.controller_fault_observed = false;
termination.reference_invalid_observed = false;
termination.sensor_ever_enabled = false;
termination.detail = string(ME.identifier) + ": " + string(ME.message);
end

function info = exceptionRecord(ME)
info.identifier = string(ME.identifier);
info.message = string(ME.message);
info.stack = ME.stack;
info.cause_count = numel(ME.cause);
info.cause_messages = strings(numel(ME.cause), 1);
for i = 1:numel(ME.cause)
    info.cause_messages(i) = string(ME.cause{i}.message);
end
end

function harness = ensureHarness(harness, variables)
mustBuild = isempty(harness) || ~isstruct(harness) || ...
    ~isfield(harness, 'model') || ~bdIsLoaded(harness.model) || ...
    ~isfield(harness, 'schema_version') || harness.schema_version ~= 4 || ...
    ~isfield(harness, 'shadow_enabled') || ...
    logical(harness.shadow_enabled) ~= logical(variables.shadow.enabled) || ...
    ~isfield(harness, 'controller_authority') || ...
    string(harness.controller_authority) ~= ...
        string(variables.shadow.controller_authority) || ...
    ~isfield(harness,'estimator_profile') || ...
    harness.estimator_profile~=variables.shadow.estimator_profile || ...
    ~isfield(harness,'stop_at_path_end') || ...
    harness.stop_at_path_end~=variables.shadow.stop_at_path_end || ...
    ~isfield(harness,'mismatch_enabled') || harness.mismatch_enabled~=variables.mismatch_enabled || ...
    fieldOr(harness,'actuator_key',0)~=actuatorHarnessKey(variables.shadow) || ...
    fieldOr(harness,'residual_key',0)~=double(residualOn(variables.shadow));
if mustBuild
    if isstruct(harness) && isfield(harness, 'model') && ...
            bdIsLoaded(harness.model)
        set_param(harness.model, 'Dirty', 'off');
        close_system(harness.model, 0);
    end
    model = 'PFCS_FusionPrefix20261202';
    harness = buildHarness(model, variables);
end
end

function model = uniqueHarnessModelName()
while true
    [~, token] = fileparts(tempname);
    token = regexprep(token, '[^A-Za-z0-9_]', '_');
    % Simulink block-diagram names must also satisfy MATLAB's 63-character
    % identifier limit; the tempname UUID supplies uniqueness.
    model = ['PFCS_FMPSR_' token];
    if ~bdIsLoaded(model)
        return;
    end
end
end

function harness = buildHarness(model, variables)
new_system(model);
try
    assignHarnessVariables(model, variables);
    set_param(model, 'SolverType', 'Variable-step', ...
        'Solver', 'ode15s', 'MaxStep', '0.01', ...
        'RelTol', '1e-6', 'AbsTol', '1e-8', ...
        'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'off', ...
        'FastRestart', 'off', 'SimulationMode', 'normal');

    add_block( ...
        'simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
        [model '/Plant'], ...
        'FunctionName', 'plant_known_18state_sfun', ...
        'Parameters', 'fmpsr_plant', ...
        'Position', [700 200 880 300]);
    add_block( ...
        'simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
        [model '/Sensor'], ...
        'FunctionName', 'sensor_sfun', ...
        'Parameters', 'fmpsr_scfg,fmpsr_seed,fmpsr_tEnd', ...
        'Position', [700 360 880 440]);
    if isMheMpcAuthority(variables.shadow)
        addMheMpcController(model,variables.shadow);
    else
        add_block( ...
            'simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
            [model '/Controller'], ...
            'FunctionName', 'controller_sfun', ...
            'Parameters', ...
            'fmpsr_path,fmpsr_ccfg,fmpsr_refCfg,fmpsr_scfg,fmpsr_nom', ...
            'Position', [380 360 560 460]);
    end

    add_block('simulink/Sources/Constant', [model '/vxRef'], ...
        'Value', 'fmpsr_vxRef', 'Position', [460 320 520 340]);
    disturbanceNames = {'Fdx', 'Fdy', 'Md', 'hDx', 'hDy'};
    for i = 1:numel(disturbanceNames)
        if i==1
            add_block('simulink/Sources/From Workspace',[model '/Fdx'], ...
                'VariableName','fmpsr_longitudinal','Interpolate','on','OutputAfterFinalValue','Holding final value');
            continue;
        end
        if variables.mismatch_enabled && i==2
            add_block('simulink/Sources/From Workspace',[model '/Fdy'], ...
                'VariableName','fmpsr_lateral_force','Interpolate','on', ...
                'OutputAfterFinalValue','Holding final value');
            continue;
        end
        add_block('simulink/Sources/Constant', ...
            [model '/' disturbanceNames{i}], ...
            'Value', '0', ...
            'Position', [460 340 + 20*i 520 356 + 20*i]);
    end
    if variables.mismatch_enabled
        set_param([model '/hDy'],'Value','fmpsr_force_height');
        addWorkspaceLog(model,'Environment Log','fmpsr_environment',[940 110 1080 150]);
    end
    add_block('simulink/Sources/Constant', [model '/muX'], ...
        'Value', 'fmpsr_muX', 'Position', [460 470 520 490]);
    add_block('simulink/Sources/Constant', [model '/muY'], ...
        'Value', 'fmpsr_muY', 'Position', [460 500 520 520]);
    add_block('simulink/Signal Routing/Mux', [model '/Plant In'], ...
        'Inputs', '8', 'Position', [600 200 605 520]);

    addWorkspaceLog(model, 'Truth Log', 'fmpsr_truth', ...
        [940 200 1080 240]);
    addWorkspaceLog(model, 'Controller Diag Log', ...
        'fmpsr_controller_diag', [700 500 860 540]);
    addWorkspaceLog(model, 'Sensor Log', 'fmpsr_sensor', ...
        [940 380 1080 420]);
    addWorkspaceLog(model, 'Sensor Provenance Log', ...
        'fmpsr_sensor_provenance', [940 420 1080 460]);
    addWorkspaceLog(model, 'Applied Command Log', ...
        'fmpsr_applied_command', [460 160 620 190]);
    if variables.shadow.enabled
        addWorkspaceLog(model, 'MHE Arrival Log', ...
            'fmpsr_mhe_arrivals', [1140 450 1300 490]);
        addWorkspaceLog(model, 'MHE Estimate Log', ...
            'fmpsr_mhe_estimate', [1140 510 1300 550]);
        addWorkspaceLog(model, 'MHE Diagnostic Log', ...
            'fmpsr_mhe_diagnostic', [1140 570 1300 610]);
        if actuatorIdentificationOn(variables.shadow)
            addWorkspaceLog(model, 'MHE Actuator Log', ...
                'fmpsr_mhe_actuator', [1140 630 1300 670]);
        end
        if residualOn(variables.shadow)
            addWorkspaceLog(model, 'Residual Trace Log', ...
                'fmpsr_residual_trace', [1140 690 1300 730]);
        end
        if ~isMheMpcAuthority(variables.shadow)
            add_block( ...
                'simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
                [model '/MHE Shadow'], ...
                'FunctionName', 'mhe_sfun', ...
                'Parameters', ...
                'fmpsr_mcfg,fmpsr_scfg,fmpsr_mhe_mode', ...
                'Position', [930 500 1090 590]);
        end
    end

    add_line(model, 'Controller/1', 'Plant/1', 'autorouting', 'on');
    add_line(model, 'Controller/2', 'Controller Diag Log/1', ...
        'autorouting', 'on');
    if variables.shadow.stop_at_path_end
        addPathEndStop(model);
    end
    add_line(model, 'Controller/1', 'Applied Command Log/1', ...
        'autorouting', 'on');
    add_line(model, 'vxRef/1', 'Plant In/1', 'autorouting', 'on');
    for i = 1:numel(disturbanceNames)
        add_line(model, [disturbanceNames{i} '/1'], ...
            sprintf('Plant In/%d', i + 1), 'autorouting', 'on');
    end
    add_line(model, 'muX/1', 'Plant In/7', 'autorouting', 'on');
    add_line(model, 'muY/1', 'Plant In/8', 'autorouting', 'on');
    add_line(model, 'Plant In/1', 'Plant/2', 'autorouting', 'on');
    if variables.mismatch_enabled
        add_line(model,'Plant In/1','Environment Log/1','autorouting','on');
    end
    add_line(model, 'Plant/1', 'Sensor/1', 'autorouting', 'on');
    add_line(model, 'Plant/1', 'Truth Log/1', 'autorouting', 'on');
    add_line(model, 'Sensor/1', 'Controller/1', 'autorouting', 'on');
    add_line(model, 'Sensor/1', 'Sensor Log/1', 'autorouting', 'on');
    add_line(model, 'Sensor/2', 'Sensor Provenance Log/1', ...
        'autorouting', 'on');
    if variables.shadow.enabled
        add_line(model, 'Sensor/3', 'MHE Arrival Log/1', ...
            'autorouting', 'on');
        if isMheMpcAuthority(variables.shadow)
            add_line(model, 'Sensor/3', 'Controller/2', ...
                'autorouting', 'on');
            add_line(model, 'Controller/3', 'MHE Estimate Log/1', ...
                'autorouting', 'on');
            add_line(model, 'Controller/4', 'MHE Diagnostic Log/1', ...
                'autorouting', 'on');
            if actuatorIdentificationOn(variables.shadow)
                add_line(model, 'Controller/5', 'MHE Actuator Log/1', ...
                    'autorouting', 'on');
            end
            if residualOn(variables.shadow)
                add_line(model, sprintf('Controller/%d', residualTracePort(variables.shadow)), ...
                    'Residual Trace Log/1', 'autorouting', 'on');
            end
        else
            add_line(model, 'Sensor/3', 'MHE Shadow/1', ...
                'autorouting', 'on');
            add_line(model, 'Controller/1', 'MHE Shadow/2', ...
                'autorouting', 'on');
            add_line(model, 'MHE Shadow/1', 'MHE Estimate Log/1', ...
                'autorouting', 'on');
            add_line(model, 'MHE Shadow/2', 'MHE Diagnostic Log/1', ...
                'autorouting', 'on');
        end
    end

    add_block('simulink/Sources/Digital Clock',[model '/End Clock'],'SampleTime','0.2');
    add_block('simulink/Logic and Bit Operations/Compare To Constant',[model '/End Of Evaluation'],'relop','>=','const','handoff_stop_s-1e-8');
    add_block('simulink/Sinks/Stop Simulation',[model '/Stop Evaluation']);
    add_line(model,'End Clock/1','End Of Evaluation/1');add_line(model,'End Of Evaluation/1','Stop Evaluation/1');
    assertHarnessIntegrity(model, variables.shadow);
catch ME
    if bdIsLoaded(model)
        bdclose(model);
    end
    rethrow(ME);
end

harness.model = model;
harness.schema_version = 4;
harness.shadow_enabled = logical(variables.shadow.enabled);
harness.controller_authority = variables.shadow.controller_authority;
harness.estimator_profile = variables.shadow.estimator_profile;
harness.stop_at_path_end = variables.shadow.stop_at_path_end;
harness.mismatch_enabled=variables.mismatch_enabled;
harness.actuator_key=actuatorHarnessKey(variables.shadow);
harness.residual_key=double(residualOn(variables.shadow));
harness.truth_isolation_verified = true;
end

function addPathEndStop(model)
% Diagnostic entry 3 is sStar for both controller implementations.
add_block('simulink/Signal Routing/Demux', ...
    [model '/Path End Progress'], 'Outputs', '[2 1 27]');
add_block('simulink/Sinks/Terminator', [model '/Path End Unused First']);
add_block('simulink/Sinks/Terminator', [model '/Path End Unused Last']);
add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
    [model '/Path End Reached'], 'relop', '>=', ...
    'const', 'fmpsr_path.totalLength');
add_block('simulink/Sinks/Stop Simulation', [model '/Stop At Path End']);
add_line(model, 'Controller/2', 'Path End Progress/1', 'autorouting', 'on');
add_line(model, 'Path End Progress/1', 'Path End Unused First/1');
add_line(model, 'Path End Progress/3', 'Path End Unused Last/1');
add_line(model, 'Path End Progress/2', 'Path End Reached/1');
add_line(model, 'Path End Reached/1', 'Stop At Path End/1');
end

function addMheMpcController(model,shadow)
% The outer subsystem is the one independent MHE-ANMPC controller. Its
% internal Unit Delay supplies MHE only the command applied on the prior
% sample, so no future command is visible to the state estimate.
controller = [model '/Controller'];
add_block('simulink/Ports & Subsystems/Subsystem', controller, ...
    'Position', [360 340 570 510]);
delete_line(controller, 'In1/1', 'Out1/1');
delete_block([controller '/In1']);
delete_block([controller '/Out1']);

add_block('simulink/Sources/In1', [controller '/Sensor Sync']);
set_param([controller '/Sensor Sync'], 'Port', '1', ...
    'Position', [30 45 60 65]);
add_block('simulink/Sources/In1', [controller '/MHE Arrivals']);
set_param([controller '/MHE Arrivals'], 'Port', '2', ...
    'Position', [30 105 60 125]);
outputNames = {'Command', 'Controller Diagnostic', 'MHE Estimate', ...
    'MHE Diagnostic'};
if actuatorIdentificationOn(shadow)
    outputNames{end + 1} = 'MHE Actuator Estimate';
end
if residualOn(shadow)
    outputNames{end + 1} = 'Residual Trace';
end
for k = 1:numel(outputNames)
    add_block('simulink/Sinks/Out1', [controller '/' outputNames{k}]);
    set_param([controller '/' outputNames{k}], 'Port', num2str(k), ...
        'Position', [470 35 + 70 * (k - 1) 500 55 + 70 * (k - 1)]);
end

if shadow.estimator_profile=="JOINT_PAPER"
    addJointMheInternal(controller, shadow);
    return
end
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [controller '/MHE'], 'FunctionName', 'mhe_sfun', ...
    'Parameters', 'fmpsr_mcfg,fmpsr_scfg,fmpsr_mhe_mode', ...
    'Position', [120 90 250 150]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [controller '/Measurement Fusion'], ...
    'FunctionName', 'mhe_mpc_measurement_sfun', ...
    'Parameters', 'fmpsr_mcfg,fmpsr_scfg', ...
    'Position', [285 35 400 95]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [controller '/MPC'], 'FunctionName', 'anmpc_sfun', ...
    'Parameters', ...
    ['fmpsr_path,fmpsr_anmpc_cfg,fmpsr_refCfg,fmpsr_scfg,' ...
     'fmpsr_anmpc_nom,fmpsr_mcfg'], ...
    'Position', [420 35 450 95]);
add_block('simulink/Discrete/Unit Delay', ...
    [controller '/Applied Command Delay'], ...
    'SampleTime', 'fmpsr_scfg.Tsync', 'InitialCondition', '0', ...
    'Position', [285 145 340 175]);

add_line(controller, 'Sensor Sync/1', 'Measurement Fusion/1', ...
    'autorouting', 'on');
add_line(controller, 'MHE Arrivals/1', 'MHE/1', 'autorouting', 'on');
add_line(controller, 'Applied Command Delay/1', 'MHE/2', ...
    'autorouting', 'on');
add_line(controller, 'MHE/1', 'Measurement Fusion/2', ...
    'autorouting', 'on');
add_line(controller, 'Measurement Fusion/1', 'MPC/1', ...
    'autorouting', 'on');
add_line(controller, 'MHE/1', 'MPC/2', 'autorouting', 'on');
add_line(controller, 'MPC/1', 'Command/1', 'autorouting', 'on');
add_line(controller, 'MPC/1', 'Applied Command Delay/1', ...
    'autorouting', 'on');
add_line(controller, 'MPC/2', 'Controller Diagnostic/1', ...
    'autorouting', 'on');
add_line(controller, 'MHE/1', 'MHE Estimate/1', 'autorouting', 'on');
add_line(controller, 'MHE/2', 'MHE Diagnostic/1', 'autorouting', 'on');
end

function addJointMheInternal(controller, shadow)
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [controller '/MHE'],'FunctionName','mhe_joint_sfun', ...
    'Parameters','fmpsr_mcfg,fmpsr_scfg,fmpsr_path,fmpsr_refCfg');
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [controller '/MPC'],'FunctionName','fusion13_candidate_sfun', ...
    'Parameters','fmpsr_path,fmpsr_anmpc_cfg,fmpsr_refCfg,fmpsr_scfg,fmpsr_anmpc_nom,fmpsr_mcfg');
% Opt-in residual (B1R): the applied command is Residual/1 = MPC/1 + r.
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [controller '/Authority'],'FunctionName','handoff_sfun','Parameters','fmpsr_fusion,fmpsr_path,fmpsr_refCfg');
addWorkspaceLog(controller,'Authority Trace','fmpsr_authority',[570 350 660 375]);
applied='Authority/1';
if residualOn(shadow)
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
        [controller '/Residual'],'FunctionName','residual_command_sfun', ...
        'Parameters','fmpsr_residual');
    applied='Residual/1';
end
edges={'Sensor Sync/1','MHE/1';'MHE Arrivals/1','MHE/2'; ...
    'Sensor Sync/1','MPC/1';'MHE/1','MPC/2';applied,'Command/1'; ...
    'Authority/2','Controller Diagnostic/1';'MHE/1','MHE Estimate/1'; ...
    'MHE/2','MHE Diagnostic/1'};
if residualOn(shadow)
    edges=[edges;{'Sensor Sync/1','Residual/1';'MHE/1','Residual/2';'MPC/1','Residual/3'; ...
        'MPC/2','Residual/4';'Residual/2','Residual Trace/1'}];
end
if actuatorIdentificationOn(shadow)
    % Opt-in: the MHE sees only the command applied on the prior tick.
    add_block('simulink/Discrete/Unit Delay', ...
        [controller '/Applied Command Delay'], ...
        'SampleTime', 'fmpsr_scfg.Tsync', 'InitialCondition', '0');
    edges=[edges;{applied,'Applied Command Delay/1';'Applied Command Delay/1','MHE/3'; ...
        'MHE/3','MHE Actuator Estimate/1'}];
    if mpcActuatorFromMhe(shadow)
        edges=[edges;{'MHE/3','MPC/3'}];
    end
end
edges=[edges;{'Sensor Sync/1','Authority/1';'MHE/1','Authority/2';'MPC/1','Authority/3'; ...
    'MPC/2','Authority/4';'Applied Command Delay/1','Authority/5'; ...
    'Applied Command Delay/1','MPC/4';'Authority/3','Authority Trace/1'}];
for i=1:size(edges,1)
    add_line(controller,edges{i,1},edges{i,2},'autorouting','on');
end
end

function tf = isMheMpcAuthority(shadow)
tf = isstruct(shadow) && isfield(shadow, 'controller_authority') && ...
    string(shadow.controller_authority) == "MHE_MPC";
end

function addWorkspaceLog(model, blockName, variableName, position)
add_block('simulink/Sinks/To Workspace', [model '/' blockName], ...
    'VariableName', variableName, ...
    'SaveFormat', 'Structure With Time', ...
    'Decimation', '1', 'MaxDataPoints', 'inf', 'Position', position);
end

function assignHarnessVariables(model, variables)
mw = get_param(model, 'ModelWorkspace');
assignin(mw, 'fmpsr_plant', variables.plant);
assignin(mw, 'fmpsr_scfg', variables.scfg);
assignin(mw, 'fmpsr_seed', variables.seed);
assignin(mw, 'fmpsr_tEnd', variables.tEnd);
assignin(mw, 'fmpsr_path', variables.path);
assignin(mw, 'fmpsr_ccfg', variables.ccfg);
assignin(mw, 'fmpsr_refCfg', variables.refCfg);
assignin(mw, 'fmpsr_nom', variables.nom);
assignin(mw, 'fmpsr_vxRef', variables.vxRef);
assignin(mw,'fmpsr_longitudinal',variables.longitudinal_force);
assignin(mw,'fmpsr_fusion',variables.fusion); assignin(mw,'handoff_stop_s',variables.prefix_stop);
assignin(mw, 'fmpsr_muX', variables.muX);
assignin(mw, 'fmpsr_muY', variables.muY);
if isfield(variables,'residual')
    assignin(mw, 'fmpsr_residual', variables.residual);
end
if variables.mismatch_enabled
    assignin(mw,'fmpsr_lateral_force',variables.mismatch_forcing.lateral_force_data);
    assignin(mw,'fmpsr_force_height',variables.mismatch_forcing.height_m);
end
if variables.shadow.enabled
    assignin(mw, 'fmpsr_mcfg', variables.mcfg);
    assignin(mw, 'fmpsr_mhe_mode', variables.shadow.mode);
end
if isMheMpcAuthority(variables.shadow)
    assignin(mw, 'fmpsr_anmpc_cfg', variables.anmpcCfg);
    assignin(mw, 'fmpsr_anmpc_nom', variables.anmpcNom);
end
end

function assertHarnessIntegrity(model, shadow)
    if ~bdIsLoaded(model)
        error('PFCS:FixedMpcRunner:HarnessClosed', ...
            'The persistent Fixed-MPC harness is not loaded.');
    end
if shadow.stop_at_path_end
    controllerPorts = get_param([model '/Controller'], 'PortHandles');
    progressPorts = get_param([model '/Path End Progress'], 'PortHandles');
    comparePorts = get_param([model '/Path End Reached'], 'PortHandles');
    requireInputFromPort(progressPorts.Inport(1), controllerPorts.Outport(2), ...
        'Path-end progress must originate from Controller diagnostic output 2.');
    requireInputFromPort(comparePorts.Inport(1), progressPorts.Outport(2), ...
        'Path-end comparison must use Controller diagnostic element 3.');
    requireInputFromPort(singleInport([model '/Stop At Path End']), ...
        comparePorts.Outport(1), ...
        'Path-end stop must originate from the progress comparison.');
end
if isMheMpcAuthority(shadow)
    assertMheMpcHarnessIntegrity(model,shadow);
    return;
end
shadowEnabled = logical(shadow.enabled);
blockNames = {'Plant', 'Sensor', 'Controller'};
functionNames = {'plant_known_18state_sfun', 'sensor_sfun', ...
    'controller_sfun'};
if shadowEnabled
    blockNames{end + 1} = 'MHE Shadow';
    functionNames{end + 1} = 'mhe_sfun';
end
for i = 1:numel(blockNames)
    blockName = blockNames{i};
    observed = get_param([model '/' blockName], 'FunctionName');
    if ~strcmp(observed, functionNames{i})
        error('PFCS:FixedMpcRunner:HarnessFunction', ...
            'Harness block %s has an unexpected S-Function.', blockName);
    end
end

controllerPorts = get_param([model '/Controller'], 'PortHandles');
if numel(controllerPorts.Inport) ~= 1 || ...
        ~inputComesFrom(controllerPorts.Inport(1), [model '/Sensor'])
    error('PFCS:FixedMpcRunner:TruthLeakage', ...
        ['Truth isolation failed: every Controller input must originate ' ...
         'only from the Sensor block.']);
end

plantPorts = get_param([model '/Plant'], 'PortHandles');
if numel(plantPorts.Inport) ~= 2 || ...
        ~inputComesFrom(plantPorts.Inport(1), [model '/Controller']) || ...
        ~inputComesFrom(plantPorts.Inport(2), [model '/Plant In'])
    error('PFCS:FixedMpcRunner:PlantWiring', ...
        ['The Plant must retain separate Controller-command and ' ...
         'eight-channel exogenous input ports.']);
end

sensorPorts = get_param([model '/Sensor'], 'PortHandles');
if numel(sensorPorts.Inport) ~= 1 || ...
        ~inputComesFrom(sensorPorts.Inport(1), [model '/Plant'])
    error('PFCS:FixedMpcRunner:SensorWiring', ...
        'The Sensor input must originate from the Plant truth output.');
end

% The Sensor provenance exit (output port 2) is Analysis-only. Any
% re-wiring of that exit into the Controller or any non-Analysis sink must
% fail closed here and in sensor_provenance_isolation_audit.
isolation = sensor_provenance_isolation_audit(model);
if ~isolation.pass
    error('PFCS:FixedMpcRunner:ProvenanceIsolation', ...
        'Sensor provenance isolation failed: %s', ...
        strjoin(isolation.details, '; '));
end
shadowIsolation = mhe_shadow_isolation_audit(model, shadowEnabled);
if ~shadowIsolation.pass
    error('PFCS:FixedMpcRunner:MheShadowIsolation', ...
        'MHE shadow isolation failed: %s', ...
        strjoin(shadowIsolation.details, '; '));
end
end

function assertMheMpcHarnessIntegrity(model,shadow)
% MHE-MPC is an independent controller subsystem.  Sensor output 3 is its
% causal measurement input; Sensor output 2 remains Analysis-only.
plant = [model '/Plant'];
sensor = [model '/Sensor'];
controller = [model '/Controller'];
if ~strcmp(get_param(controller, 'BlockType'), 'SubSystem')
    error('PFCS:FixedMpcRunner:MheMpcControllerType', ...
        'MHE-MPC Controller must be an external Simulink subsystem.');
end
sensorPorts = get_param(sensor, 'PortHandles');
controllerPorts = get_param(controller, 'PortHandles');
plantPorts = get_param(plant, 'PortHandles');
if numel(sensorPorts.Inport) ~= 1 || numel(sensorPorts.Outport) ~= 3 || ...
        numel(controllerPorts.Inport) ~= 2 || ...
        numel(controllerPorts.Outport) ~= 4 + double(actuatorIdentificationOn(shadow)) + ...
            double(residualOn(shadow)) || ...
        numel(plantPorts.Inport) ~= 2
    error('PFCS:FixedMpcRunner:MheMpcPorts', ...
        'MHE-MPC harness does not expose the declared Sensor/Controller/Plant ports.');
end
requireInputFromPort(sensorPorts.Inport(1), plantPorts.Outport(1), ...
    'Sensor input must originate from Plant Truth.');
requireInputFromPort(controllerPorts.Inport(1), sensorPorts.Outport(1), ...
    'MHE-MPC synchronised input must originate from Sensor output 1.');
requireInputFromPort(controllerPorts.Inport(2), sensorPorts.Outport(3), ...
    'MHE-MPC causal batch input must originate from Sensor output 3.');
requireInputFromPort(plantPorts.Inport(1), controllerPorts.Outport(1), ...
    'Plant command must originate from MHE-MPC output 1.');
if ~inputComesFrom(plantPorts.Inport(2), [model '/Plant In'])
    error('PFCS:FixedMpcRunner:MheMpcPlantInput', ...
        'Plant exogenous input must originate from Plant In.');
end

requireExactDestinations(sensorPorts.Outport(1), ...
    [controllerPorts.Inport(1); singleInport([model '/Sensor Log'])], ...
    'Sensor output 1 destinations');
requireExactDestinations(sensorPorts.Outport(2), ...
    singleInport([model '/Sensor Provenance Log']), ...
    'Sensor output 2 destinations');
requireExactDestinations(sensorPorts.Outport(3), ...
    [controllerPorts.Inport(2); singleInport([model '/MHE Arrival Log'])], ...
    'Sensor output 3 destinations');
requireExactDestinations(controllerPorts.Outport(1), ...
    [plantPorts.Inport(1); singleInport([model '/Applied Command Log'])], ...
    'MHE-MPC command destinations');
diagnosticDestinations = singleInport([model '/Controller Diag Log']);
if shadow.stop_at_path_end
    diagnosticDestinations(end+1,1) = singleInport([model '/Path End Progress']);
end
requireExactDestinations(controllerPorts.Outport(2), diagnosticDestinations, ...
    'MHE-MPC controller-diagnostic destinations');
requireExactDestinations(controllerPorts.Outport(3), ...
    singleInport([model '/MHE Estimate Log']), ...
    'MHE estimate destinations');
requireExactDestinations(controllerPorts.Outport(4), ...
    singleInport([model '/MHE Diagnostic Log']), ...
    'MHE diagnostic destinations');
if actuatorIdentificationOn(shadow)
    requireExactDestinations(controllerPorts.Outport(5), ...
        singleInport([model '/MHE Actuator Log']), ...
        'MHE actuator-estimate destinations');
    validateWorkspaceSink([model '/MHE Actuator Log'], 'fmpsr_mhe_actuator');
end
if residualOn(shadow)
    requireExactDestinations(controllerPorts.Outport(residualTracePort(shadow)), ...
        singleInport([model '/Residual Trace Log']), 'Residual trace destinations');
    validateWorkspaceSink([model '/Residual Trace Log'], 'fmpsr_residual_trace');
end
requireExactDestinations(plantPorts.Outport(1), ...
    [sensorPorts.Inport(1); singleInport([model '/Truth Log'])], ...
    'Plant Truth destinations');

validateWorkspaceSink([model '/Sensor Log'], 'fmpsr_sensor');
validateWorkspaceSink([model '/Sensor Provenance Log'], ...
    'fmpsr_sensor_provenance');
validateWorkspaceSink([model '/MHE Arrival Log'], 'fmpsr_mhe_arrivals');
validateWorkspaceSink([model '/MHE Estimate Log'], 'fmpsr_mhe_estimate');
validateWorkspaceSink([model '/MHE Diagnostic Log'], 'fmpsr_mhe_diagnostic');
validateWorkspaceSink([model '/Applied Command Log'], ...
    'fmpsr_applied_command');

mhe = [controller '/MHE'];
if shadow.estimator_profile=="JOINT_PAPER"
    assert(strcmp(get_param(mhe,'FunctionName'),'mhe_joint_sfun'));
    mp=get_param([controller '/MPC'],'PortHandles');
    hp=get_param(mhe,'PortHandles');
    sp=get_param([controller '/Sensor Sync'],'PortHandles');
    bp=get_param([controller '/MHE Arrivals'],'PortHandles');
    requireInputFromPort(hp.Inport(1),sp.Outport(1),'Joint MHE must receive Sensor Sync.');
    requireInputFromPort(hp.Inport(2),bp.Outport(1),'Joint MHE must receive causal arrivals.');
    requireInputFromPort(mp.Inport(1),sp.Outport(1),'MPC must receive measured steering/speed.');
    requireInputFromPort(mp.Inport(2),hp.Outport(1),'MPC must receive joint estimates directly.');
    assert(strcmp(get_param([controller '/MPC'],'FunctionName'),'fusion13_candidate_sfun'));
    assert(numel(hp.Inport)==2+double(actuatorIdentificationOn(shadow)) && ...
        numel(mp.Inport)==4, ...
        'PFCS:FixedMpcRunner:ActuatorPorts','Unexpected MHE/MPC port count for the actuator options.');
    allocation=[controller '/Authority']; fp=get_param(allocation,'PortHandles');
    dp=get_param([controller '/Applied Command Delay'],'PortHandles');
    assert(strcmp(get_param(allocation,'FunctionName'),'handoff_sfun') && numel(fp.Inport)==5);
    sources=[sp.Outport(1),hp.Outport(1),mp.Outport(1),mp.Outport(2),dp.Outport(1)];
    for k=1:5, requireInputFromPort(fp.Inport(k),sources(k),'Wrong authority input.'); end
    requireInputFromPort(mp.Inport(4),dp.Outport(1),'MPC must use the previous applied command.');
    requireInputFromPort(singleInport([controller '/Controller Diagnostic']),fp.Outport(2),'Applied diagnostic source.');
    requireInputFromPort(singleInport([controller '/Authority Trace']),fp.Outport(3),'Allocation trace source.');
    applied=fp.Outport(1);
    if residualOn(shadow)
        rb=[controller '/Residual'];
        assert(strcmp(get_param(rb,'FunctionName'),'residual_command_sfun'));
        rp=get_param(rb,'PortHandles');
        requireInputFromPort(rp.Inport(1),sp.Outport(1),'Residual input 1 must be Sensor Sync.');
        requireInputFromPort(rp.Inport(2),hp.Outport(1),'Residual input 2 must be the joint MHE estimate.');
        requireInputFromPort(rp.Inport(3),mp.Outport(1),'Residual input 3 must be the MPC command.');
        requireInputFromPort(rp.Inport(4),mp.Outport(2),'Residual input 4 must be the MPC diagnostic.');
        applied=rp.Outport(1);
    end
    requireInputFromPort(singleInport([controller '/Command']),applied,'Controller command must be the applied command.');
    if actuatorIdentificationOn(shadow)
        dp=get_param([controller '/Applied Command Delay'],'PortHandles');
        requireInputFromPort(dp.Inport(1),applied,'Actuator identification must see only the applied command.');
        requireInputFromPort(hp.Inport(3),dp.Outport(1),'MHE input 3 must be the prior applied command.');
        if mpcActuatorFromMhe(shadow)
            requireInputFromPort(mp.Inport(3),hp.Outport(3),'MPC input 3 must be the MHE actuator estimate.');
        end
    end
    return
end
fusion = [controller '/Measurement Fusion'];
mpc = [controller '/MPC'];
delay = [controller '/Applied Command Delay'];
if ~strcmp(get_param(mhe, 'FunctionName'), 'mhe_sfun') || ...
        ~strcmp(get_param(fusion, 'FunctionName'), ...
            'mhe_mpc_measurement_sfun') || ...
        ~strcmp(get_param(mpc, 'FunctionName'), 'anmpc_sfun') || ...
        ~strcmp(get_param(delay, 'BlockType'), 'UnitDelay')
    error('PFCS:FixedMpcRunner:MheMpcInternalBlocks', ...
        'MHE-ANMPC must contain the declared MHE, fusion, ANMPC and delay blocks.');
end
mhePorts = get_param(mhe, 'PortHandles');
fusionPorts = get_param(fusion, 'PortHandles');
mpcPorts = get_param(mpc, 'PortHandles');
if numel(mpcPorts.Inport) ~= 2
    error('PFCS:FixedMpcRunner:AnmpcInputPorts', ...
        'Independent ANMPC must expose fused-state and MHE-parameter inputs.');
end
requireInputFromPort(mpcPorts.Inport(1), fusionPorts.Outport(1), ...
    'ANMPC input 1 must originate from Measurement Fusion.');
requireInputFromPort(mpcPorts.Inport(2), mhePorts.Outport(1), ...
    'ANMPC input 2 must originate directly from the MHE estimate.');
end

function requireInputFromPort(inputPort, expectedOutputPort, message)
line = get_param(inputPort, 'Line');
if line == -1 || get_param(line, 'SrcPortHandle') ~= expectedOutputPort
    error('PFCS:FixedMpcRunner:MheMpcWiring', '%s', message);
end
end

function requireExactDestinations(outputPort, expected, label)
observed = lineDestinations(outputPort);
if ~sameHandleSet(observed, expected)
    error('PFCS:FixedMpcRunner:MheMpcDestinations', ...
        '%s do not match the declared destination set.', label);
end
end

function port = singleInport(block)
ports = get_param(block, 'PortHandles');
if numel(ports.Inport) ~= 1
    error('PFCS:FixedMpcRunner:MheMpcSink', ...
        '%s must expose exactly one input port.', block);
end
port = ports.Inport(1);
end

function validateWorkspaceSink(block, variableName)
if ~strcmp(get_param(block, 'BlockType'), 'ToWorkspace') || ...
        ~strcmp(get_param(block, 'VariableName'), variableName) || ...
        ~strcmp(get_param(block, 'SaveFormat'), 'Structure With Time') || ...
        str2double(get_param(block, 'Decimation')) ~= 1 || ...
        ~strcmpi(get_param(block, 'MaxDataPoints'), 'inf')
    error('PFCS:FixedMpcRunner:MheMpcLog', ...
        '%s must be an untruncated To Workspace log named %s.', ...
        block, variableName);
end
end

function tf = sameHandleSet(a, b)
tf = isequal(sort(double(a(:))), sort(double(b(:))));
end

function destinations = lineDestinations(outputPort)
line = get_param(outputPort, 'Line');
if line == -1
    destinations = zeros(0, 1);
    return;
end
destinations = get_param(line, 'DstPortHandle');
if isempty(destinations)
    destinations = zeros(0, 1);
end
destinations = destinations(:);
end

function tf = inputComesFrom(inputPort, expectedBlock)
line = get_param(inputPort, 'Line');
if line == -1
    tf = false;
    return;
end
sourcePort = get_param(line, 'SrcPortHandle');
sourceBlock = get_param(sourcePort, 'Parent');
tf = strcmp(sourceBlock, expectedBlock);
end

function schema=estimatorSchema(mcfg)
if isfield(mcfg,'profile') && string(mcfg.profile)=="JOINT_PAPER"
    schema=mhe_joint_output_schema();
else
    schema=mhe_output_schema("schema",mcfg.stateCount);
end
end

function log = parseSimulationLogs(simOut, path, refCfg, scfg, shadow, mcfg)
log.truth = readWorkspaceLog(simOut, 'fmpsr_truth', 43);
log.controller = readWorkspaceLog(simOut, ...
    'fmpsr_controller_diag', 30);
log.sensor = readWorkspaceLog(simOut, 'fmpsr_sensor', 12);
log.applied = readWorkspaceLog(simOut, ...
    'fmpsr_applied_command', 1);
% Analysis-only provenance exit of the Sensor (output port 2).
log.provenance = readWorkspaceLog(simOut, 'fmpsr_sensor_provenance', ...
    sensor_provenance_schema(scfg).width);

log.truth.named = nameTruth43(log.truth.values);
log.controller.named = nameController30(log.controller.values, ...
    path, refCfg);
log.sensor.named = nameSensor12(log.sensor.values);
log.applied.named.deltaCmd = log.applied.values(:, 1);
log.authority=readWorkspaceLog(simOut,'fmpsr_authority',numel(handoff_trace_names()));
if shadow.enabled
    outputSchema = estimatorSchema(mcfg);
    log.mhe.enabled = true;
    log.mhe.mode = shadow.mode;
    log.mhe.arrivals = readWorkspaceLog(simOut, 'fmpsr_mhe_arrivals', ...
        sensor_mhe_batch_schema(scfg).width);
    log.mhe.estimate = readWorkspaceLog(simOut, 'fmpsr_mhe_estimate', ...
        outputSchema.estimateWidth);
    log.mhe.diagnostic = readWorkspaceLog(simOut, ...
        'fmpsr_mhe_diagnostic', outputSchema.diagnosticWidth);
    log.mhe.estimate.named = nameMheEstimate( ...
        log.mhe.estimate.values, outputSchema.stateCount);
    log.mhe.diagnostic.named = nameMheDiagnostic32( ...
        log.mhe.diagnostic.values);
    if actuatorIdentificationOn(shadow)
        actuatorSchema = mhe_actuator_output_schema();
        log.mhe.actuator = readWorkspaceLog(simOut, 'fmpsr_mhe_actuator', ...
            actuatorSchema.estimateWidth);
        log.mhe.actuator.named = columnsToNamedStruct( ...
            log.mhe.actuator.values, actuatorSchema.estimateNames);
    end
    if residualOn(shadow)
        log.residual = readWorkspaceLog(simOut, 'fmpsr_residual_trace', ...
            residual_command_runtime("trace_index",[]).width);
    end
end
end

function port = residualTracePort(shadow)
port = 5 + double(actuatorIdentificationOn(shadow));
end

function channel = readWorkspaceLog(simOut, variableName, width)
raw = simOut.get(variableName);
if ~isstruct(raw) || ~isfield(raw, 'time') || ...
        ~isfield(raw, 'signals') || ~isfield(raw.signals, 'values')
    error('PFCS:FixedMpcRunner:LogFormat', ...
        '%s is not a Structure With Time log.', variableName);
end
t = double(raw.time(:));
values = orientLoggedValues(raw.signals.values, numel(t), width, ...
    variableName);
if numel(t) ~= size(values, 1)
    error('PFCS:FixedMpcRunner:LogLength', ...
        '%s time and value lengths disagree.', variableName);
end
if isempty(t) || any(~isfinite(t)) || any(diff(t) < 0)
    error('PFCS:FixedMpcRunner:LogTime', ...
        '%s must have a nonempty finite nondecreasing time vector.', ...
        variableName);
end
channel.t = t;
channel.values = values;
end

function values = orientLoggedValues(rawValues, nTime, width, variableName)
values = squeeze(double(rawValues));
if width == 1
    values = values(:);
elseif nTime == 1 && isvector(values) && numel(values) == width
    values = reshape(values, 1, width);
elseif ismatrix(values) && size(values, 1) == nTime && ...
        size(values, 2) == width
    % Already time-by-channel.
elseif ismatrix(values) && size(values, 2) == nTime && ...
        size(values, 1) == width
    values = values.';
else
    error('PFCS:FixedMpcRunner:LogWidth', ...
        '%s must contain exactly %d channels.', variableName, width);
end
if size(values, 2) ~= width
    error('PFCS:FixedMpcRunner:LogWidth', ...
        '%s must contain exactly %d channels.', variableName, width);
end
end

function named = nameTruth43(values)
names = { ...
    'X','Y','psi','vx','vy','r','delta','deltaDot', ...
    'omegaFL','omegaFR','omegaRL','omegaRR', ...
    'alphaEffFL','alphaEffFR','alphaEffRL','alphaEffRR', ...
    'FzRawFL','FzRawFR','FzRawRL','FzRawRR', ...
    'FxFL','FxFR','FxRL','FxRR', ...
    'FyFL','FyFR','FyRL','FyRR', ...
    'ax','ay','valid','implicitResidual','implicitIterations', ...
    'zH','xiV','Tdrive','Traw','mass','lf','lr','hG','Iz', ...
    'payloadMass'};
named = columnsToNamedStruct(values, names);
end

function named = nameController30(values, path, refCfg)
names = { ...
    'ey','ePsi','sStar','kappaRef','refValid','nlMode', ...
    'exitflag','solveTime','failCount','fault','sensorEnable','cost', ...
    'deltaCmd','predictionBuildTime','terminalPairTime', ...
    'terminalWeightTime','terminalCacheStatus','terminalIterations', ...
    'qpAssemblyTime','quadprogTime','qpTotalTime','qpIterations', ...
    'terminalVxKey','warmStartBuildTime','warmStartCold', ...
    'warmStartFeasible','warmStartMaxViolation', ...
    'warmStartCommandInfNorm','iterationLimitHit','fallbackCode'};
named = columnsToNamedStruct(values, names);
named.pathEnd = named.sStar >= path.totalLength - refCfg.tolEdge;
end

function named = nameSensor12(values)
names = {'enable','Xc','Yc','psi','vx','vy','r','deltaCal', ...
    'gnssVX','gnssVY','omegaMot','gnssAge'};
named = columnsToNamedStruct(values, names);
end

function named = nameMheEstimate(values, stateCount)
if stateCount == 4
    schema=mhe_joint_output_schema();
    names=schema.estimateNames;
elseif stateCount == 6
    names = {'schemaCode','valid','Xref','Yref','psi','vx','vy','r', ...
        'theta1','theta2','theta3','theta4','publishedModeCode'};
else
    names = {'schemaCode','valid','Xref','Yref','psi','vx','vy','r', ...
        'delta','deltaDot','theta1','theta2','theta3','theta4', ...
        'publishedModeCode'};
end
named = columnsToNamedStruct(values, names);
end

function named = nameMheDiagnostic32(values)
if size(values,2)==mhe_joint_output_schema().diagnosticWidth
    schema=mhe_joint_output_schema();
    named=columnsToNamedStruct(values,schema.diagnosticNames);
    return
end
names = {'schemaCode','valid','tTick','tWindow','measurementRows', ...
    'solverExitFlag','solverStatusCode','solveTimeMs', ...
    'deadlineExceeded','objective','firstOrderOptimality','iterations', ...
    'functionCount','fallbackUsed','fallbackReasonCode', ...
    'requestedModeCode','publishedModeCode','gatePassed', ...
    'gateReasonCode','gateStreak','informationRank','conditionNumber', ...
    'maxMarginalStd','evidencePassed','boundsInterior', ...
    'trajectoryBoundsPassed','failCount','d1','d2','d3', ...
    'batchEventCount','runtimeStatusCode'};
named = columnsToNamedStruct(values, names);
end

function named = columnsToNamedStruct(values, names)
if size(values, 2) ~= numel(names)
    error('PFCS:FixedMpcRunner:NamedLogWidth', ...
        'Named-log schema width does not match the numeric matrix.');
end
named = struct();
for i = 1:numel(names)
    named.(names{i}) = values(:, i);
end
end

function log = emptyLog(path, refCfg, scfg, shadow, mcfg)
log.truth.t = zeros(0, 1);
log.truth.values = zeros(0, 43);
log.truth.named = nameTruth43(log.truth.values);
log.controller.t = zeros(0, 1);
log.controller.values = zeros(0, 30);
log.controller.named = nameController30(log.controller.values, ...
    path, refCfg);
log.sensor.t = zeros(0, 1);
log.sensor.values = zeros(0, 12);
log.sensor.named = nameSensor12(log.sensor.values);
log.provenance.t = zeros(0, 1);
log.provenance.values = zeros(0, sensor_provenance_schema(scfg).width);
log.applied.t = zeros(0, 1);
log.applied.values = zeros(0, 1);
log.applied.named.deltaCmd = zeros(0, 1);
if shadow.enabled
    outputSchema = estimatorSchema(mcfg);
    log.mhe.enabled = true;
    log.mhe.mode = shadow.mode;
    log.mhe.arrivals.t = zeros(0, 1);
    log.mhe.arrivals.values = zeros(0, ...
        sensor_mhe_batch_schema(scfg).width);
    log.mhe.estimate.t = zeros(0, 1);
    log.mhe.estimate.values = zeros(0, outputSchema.estimateWidth);
    log.mhe.estimate.named = nameMheEstimate( ...
        log.mhe.estimate.values, outputSchema.stateCount);
    log.mhe.diagnostic.t = zeros(0, 1);
    log.mhe.diagnostic.values = zeros(0, outputSchema.diagnosticWidth);
    log.mhe.diagnostic.named = nameMheDiagnostic32( ...
        log.mhe.diagnostic.values);
    if actuatorIdentificationOn(shadow)
        actuatorSchema = mhe_actuator_output_schema();
        log.mhe.actuator.t = zeros(0, 1);
        log.mhe.actuator.values = zeros(0, actuatorSchema.estimateWidth);
        log.mhe.actuator.named = columnsToNamedStruct( ...
            log.mhe.actuator.values, actuatorSchema.estimateNames);
    end
    if residualOn(shadow)
        log.residual.t = zeros(0, 1);
        log.residual.values = zeros(0, residual_command_runtime("trace_index",[]).width);
    end
end
end

function termination = determineLogicalTermination(log, requestedTEnd)
truth = log.truth.named;
controller = log.controller.named;

plantInvalidTime = firstEventTime(log.truth.t, truth.valid < 0.5);
controllerFaultTime = firstEventTime(log.controller.t, ...
    controller.fault > 0.5);
referenceInvalidTime = firstEventTime(log.controller.t, ...
    controller.sensorEnable > 0.5 & controller.refValid < 0.5);
pathEndTime = firstEventTime(log.controller.t, controller.pathEnd);
sensorEnabled = any(controller.sensorEnable > 0.5);

simulationFinalTime = max([log.truth.t(end), ...
    log.controller.t(end), log.sensor.t(end), ...
    log.applied.t(end)]);
earlyStop = simulationFinalTime < requestedTEnd - ...
    1e-9 * max(1, requestedTEnd);
if ~sensorEnabled
    sensorNeverTime = simulationFinalTime;
else
    sensorNeverTime = inf;
end
if earlyStop
    horizonReason = "SIMULATION_STOPPED_EARLY";
else
    horizonReason = "TIME_HORIZON_REACHED";
end

eventTimes = [plantInvalidTime, controllerFaultTime, ...
    referenceInvalidTime, pathEndTime, sensorNeverTime, ...
    simulationFinalTime];
eventReasons = [ ...
    "PLANT_INVALID", ...
    "CONTROLLER_FAULT", ...
    "REFERENCE_INVALID", ...
    "PATH_END_REACHED", ...
    "SENSOR_NEVER_ENABLED", ...
    horizonReason];
[logicalTime, eventIndex] = min(eventTimes);

termination.logical_reason = eventReasons(eventIndex);
termination.logical_time_s = logicalTime;
termination.requested_stop_time_s = requestedTEnd;
termination.simulation_final_time_s = simulationFinalTime;
termination.path_end_reached = isfinite(pathEndTime);
termination.path_end_time_s = finiteOrNaN(pathEndTime);
termination.plant_invalid_observed = isfinite(plantInvalidTime);
termination.controller_fault_observed = isfinite(controllerFaultTime);
termination.reference_invalid_observed = isfinite(referenceInvalidTime);
termination.sensor_ever_enabled = sensorEnabled;
termination.detail = "";
end

function time = firstEventTime(t, mask)
index = find(mask, 1, 'first');
if isempty(index)
    time = inf;
else
    time = t(index);
end
end

function value = finiteOrNaN(value)
if ~isfinite(value)
    value = NaN;
end
end

function run = resetPersistentHarness(harness)
model = "";
if isstruct(harness) && isfield(harness, 'model')
    model = string(harness.model);
end
if strlength(model) > 0 && bdIsLoaded(char(model))
    % The private harness is generated infrastructure and is never a user
    % artifact. Simulink marks it dirty after Model Workspace assignments;
    % clear that flag explicitly so reset remains non-interactive in batch
    % scans and never asks whether the temporary model should be saved.
    set_param(char(model), 'Dirty', 'off');
    close_system(char(model), 0);
end
if exist('controller_terminal_weight', 'file') == 2
    controller_terminal_weight("reset");
end
if exist('anmpc_terminal_weight', 'file') == 2
    anmpc_terminal_weight("reset");
end
timestamp = utcTimestamp();
run.status = "EXPLORATORY_NOT_OFFICIAL";
run.conclusion_allowed = false;
run.study_purpose = "DIAGNOSTIC_ONLY";
run.execution_status = "RESET";
run.skip_reason = "";
run.meta.schema_version = 1;
run.meta.runner_profile_id = "FIXED_MPC_SCENARIO_RUNNER_V1";
run.meta.status = "EXPLORATORY_NOT_OFFICIAL";
run.meta.conclusion_allowed = false;
run.meta.study_purpose = "DIAGNOSTIC_ONLY";
run.meta.started_at_utc = timestamp;
run.meta.finished_at_utc = timestamp;
run.meta.logical_termination_reason = "HARNESS_RESET";
end

function stamp = utcTimestamp()
stamp = string(datetime('now', 'TimeZone', 'UTC', ...
    'Format', "yyyy-MM-dd'T'HH:mm:ss.SSS'Z'"));
end
