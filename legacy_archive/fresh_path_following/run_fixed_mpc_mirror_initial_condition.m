function report = run_fixed_mpc_mirror_initial_condition(resumeDir)
%RUN_FIXED_MPC_MIRROR_INITIAL_CONDITION Resumable Fixed-MPC mirror check.
%
% This diagnostic executes exactly three turn_right_R52 cases. Relative to
% immutable characterization records EXEC-0061..EXEC-0063, the sole
% intervention is ey0=+0.4 m -> -0.4 m. The primary, inclusive decision
% interval is the user-frozen [0.2835, 0.3257] m. Exact values from the
% turn_left source records are reporting metadata only.
%
% Resume with:
%   run_fixed_mpc_mirror_initial_condition(existingRunDirectory)
%
% Every declaration and the initial ledger are atomically durable before
% the first runner reset or simulation call. Each terminal run record is
% committed before its terminal ledger row. Returned runner failures and
% caught exceptions are retained as individual MAT records.
%
% MIR-01  Strict exploratory labels at every artifact layer.
% MIR-02  Exactly the three frozen master seeds, once each.
% MIR-03  Exact turn_right_R52 geometry and exact frozen tEnd rule.
% MIR-04  ey0 sign flip is the sole intervention against EXEC-0061..0063.
% MIR-05  Recovered initial Truth errors equal ey0=-0.4 m, epsi0=0.
% MIR-06  Controller, sensor and Plant semantics remain frozen.
% MIR-07  Supported PFCS Truth RMSE is independently recomputed; newly
%         generated metrics use the current 299-field V3 shape.
% MIR-08  Exactly three terminal records exist; failures are retained.
% MIR-09  Six source MAT files remain byte-identical.
% MIR-10  The frozen inclusive classifier, including synthetic boundaries,
%         produces the saved verdict.
%
% Each MIR item includes a deliberate-break anti-check. This file does not
% tune weights: controller_config must remain PROPOSED_INITIAL.

if nargin < 1
    resumeDir = "";
end
if ~(ischar(resumeDir) || (isstring(resumeDir) && isscalar(resumeDir)))
    error('PFCS:MirrorInitialCondition:ResumeDirectory', ...
        'resumeDir must be empty or a character/string scalar path.');
end
resumeDir = string(resumeDir);

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
addpath(rootDir, srcDir);

labels = declaredLabels();
constants = declaredConstants();
policy = declaredMetricPolicy();
metricsWriteSchema = "PFCS_METRICS_V3";
pathCatalog = declaredPath();
requestedDurationS = max(20.0, ...
    (pathCatalog.path.totalLength - 2.0) / constants.speed_mps + 8.0);

sourceDir = fullfile(rootDir, 'results', ...
    'fixed_mpc_characterization_exploratory', 'run_20260729_180419_211');
executionCsv = fullfile(sourceDir, 'predeclared_executions.csv');
ledgerCsv = fullfile(sourceDir, 'ledger.csv');
requireFiles({executionCsv, ledgerCsv});
sourceExecutions = readtable(executionCsv, 'TextType', 'string');
sourceLedger = readtable(ledgerCsv, 'TextType', 'string');

leftBaseline = baselineRows(sourceExecutions, sourceLedger, ...
    "turn_left_R52", constants);
rightBaseline = baselineRows(sourceExecutions, sourceLedger, ...
    "turn_right_R52", constants);
decision = declaredDecisionRule(leftBaseline, rightBaseline);
configSnapshot = captureSemanticConfiguration(constants.sensor_profile_id);
validateProposedInitial(configSnapshot, labels);

plan = buildPlan(constants, labels, pathCatalog, requestedDurationS, ...
    leftBaseline, rightBaseline);
sourceFiles = immutableSourceFiles(sourceDir, leftBaseline, rightBaseline);
sourceBefore = fileSnapshots(sourceFiles);
codeBefore = fileSnapshots(currentCodeFiles(rootDir));
limitations = declaredLimitations();

declarationCurrent = buildDeclaration(labels, constants, policy, ...
    pathCatalog, plan, decision, leftBaseline, rightBaseline, ...
    configSnapshot, sourceBefore, codeBefore, limitations);
validateDeclaration(declarationCurrent, sourceExecutions);

resultRoot = fullfile(rootDir, 'results', ...
    'fixed_mpc_mirror_initial_condition_exploratory');
lifecycleIdentity = buildLifecycleIdentity(declarationCurrent, ...
    metricsWriteSchema);

isResume = strlength(strtrim(resumeDir)) > 0;
if isResume
    outputDir = resolveResumeDirectory(resumeDir, rootDir);
    [~, lifecycleLease] = pfcs_result_lifecycle("resume", ...
        resultRoot, outputDir, lifecycleIdentity);
else
    if ~isfolder(resultRoot)
        mkdir(resultRoot);
    end
    outputDir = uniqueRunDirectory(resultRoot);
    [~, lifecycleLease] = pfcs_result_lifecycle("create", ...
        resultRoot, outputDir, lifecycleIdentity);
end
lifecycleCleanup = onCleanup(@() safeReleaseLifecycle( ...
    resultRoot, outputDir, lifecycleLease));
writeGuard.allowed_root = resultRoot;
writeGuard.run_directory = outputDir;
writeGuard.lease = lifecycleLease;

declarationFile = fullfile(outputDir, 'predeclared_declaration.mat');
if isResume
    requireFiles({declarationFile});
    savedDeclaration = load(declarationFile, 'declaration');
    if ~isfield(savedDeclaration, 'declaration')
        error('PFCS:MirrorInitialCondition:ResumeSchema', ...
            'The resume declaration MAT is malformed.');
    end
    validateResumeDeclaration(savedDeclaration.declaration, ...
        declarationCurrent);
    declaration = savedDeclaration.declaration;
else
    declaration = declarationCurrent;
end

plan = declaration.plan;
decision = declaration.decision;
policy = declaration.metric_policy;
leftBaseline = declaration.left_baseline;
rightBaseline = declaration.right_baseline;
pathCatalog = declaration.path_catalog;

runsDir = fullfile(outputDir, 'runs');
assertGuardedWrite(runsDir, writeGuard);
if ~isfolder(runsDir)
    mkdir(runsDir);
end

planCsvFile = fullfile(outputDir, 'predeclared_mirror_plan.csv');
planTextFile = fullfile(outputDir, 'predeclared_mirror_plan.txt');
if ~isResume
    atomicSaveStruct(declarationFile, struct('declaration', declaration), ...
        false, writeGuard);
end
% Rebuild the readable mirrors after a validated OPEN resume so interruption
% between declaration commits cannot leave a sealed directory incomplete.
atomicWriteTable(planCsvFile, plan, writeGuard);
atomicWriteLines(planTextFile, predeclarationLines(declaration), writeGuard);

ledgerMatFile = fullfile(outputDir, 'ledger.mat');
ledgerCsvFile = fullfile(outputDir, 'ledger.csv');
if isResume && isfile(ledgerMatFile)
    savedLedger = load(ledgerMatFile, 'ledger');
    if ~isfield(savedLedger, 'ledger')
        error('PFCS:MirrorInitialCondition:LedgerSchema', ...
            'The resume ledger MAT is malformed.');
    end
    ledger = savedLedger.ledger;
    validateLedger(ledger, plan);
else
    ledger = initializeLedger(plan);
end
% Synchronize the MAT authority and CSV mirror after every validated resume.
persistLedger(ledgerMatFile, ledgerCsvFile, ledger, writeGuard);

% No reset or simulation call occurs above this line.
fixed_mpc_scenario_runner("reset");
runnerCleanup = onCleanup(@() safeResetRunner());

terminalStates = ["COMPLETED", "FAILED"];
for i = 1:height(plan)
    runFile = fullfile(outputDir, char(plan.run_file(i)));

    if ~ismember(ledger.ledger_status(i), terminalStates) && isfile(runFile)
        [ledger, reconciled] = reconcileRunRecord(ledger, i, runFile, ...
            declaration.semantic_configuration, plan(i, :));
        if reconciled
            persistLedger(ledgerMatFile, ledgerCsvFile, ledger, writeGuard);
        else
            error('PFCS:MirrorInitialCondition:UnreconciledRecord', ...
                ['A run MAT exists but cannot be reconciled safely: %s. ' ...
                 'Preserve it and inspect it before retrying.'], runFile);
        end
    end

    if ismember(ledger.ledger_status(i), terminalStates) && isfile(runFile)
        validateReusableRecord(runFile, ledger(i, :), ...
            declaration.semantic_configuration, plan(i, :));
        fprintf('[%d/%d] reuse %s (%s)\n', i, height(plan), ...
            plan.mirror_id(i), ledger.ledger_status(i));
        continue
    end

    if ismember(ledger.ledger_status(i), terminalStates) && ~isfile(runFile)
        ledger = clearLedgerOutcome(ledger, plan, i);
        persistLedger(ledgerMatFile, ledgerCsvFile, ledger, writeGuard);
    elseif ledger.ledger_status(i) == "RUNNING" && ~isfile(runFile)
        ledger = clearLedgerOutcome(ledger, plan, i);
        persistLedger(ledgerMatFile, ledgerCsvFile, ledger, writeGuard);
    end

    ledger.ledger_status(i) = "RUNNING";
    ledger.attempt_count(i) = ledger.attempt_count(i) + 1;
    ledger.started_at(i) = timestampNow();
    ledger.finished_at(i) = "";
    persistLedger(ledgerMatFile, ledgerCsvFile, ledger, writeGuard);

    request = executionRequest(plan(i, :));
    run = struct();
    metrics = struct();
    errInfo = struct();
    wallClockS = NaN;
    wallTimer = [];
    assertCurrentSemanticConfiguration( ...
        declaration.semantic_configuration, constants.sensor_profile_id);
    try
        initialErrors = struct('ey', plan.ey0_m(i), ...
            'ePsi', plan.epsi0_rad(i));
        plantOverride = struct('rhoCalpha', plan.rho_calpha(i));
        wallTimer = tic;
        run = fixed_mpc_scenario_runner(pathCatalog.path, ...
            plan.speed_mps(i), plan.load_id(i), ...
            plan.sensor_profile_id(i), plan.random_seed(i), ...
            initialErrors, plantOverride, ...
            plan.requested_duration_s(i));
        wallClockS = toc(wallTimer);
        assertReturnedControllerConfiguration(run, ...
            declaration.semantic_configuration);

        if isReturnedRunnerFailure(run)
            metrics = minimalReturnedFailureMetrics(run, labels);
            errInfo = returnedFailureInfo(run);
            ledger = applyFailure(ledger, i, metrics, errInfo, wallClockS);
        else
            metrics = pfcs_metrics(run, policy);
            validateCurrentMetricSchema(metrics);
            series = pfcs_performance_series(run, metrics);
            rebuiltRmse = sqrt(mean(series.controller.ey_truth_m .^ 2));
            ledger = applyCompletedMetrics(ledger, i, metrics, ...
                rebuiltRmse, wallClockS);
        end
    catch err
        if isSystemicIntegrityError(err)
            rethrow(err);
        end
        if ~isempty(wallTimer)
            wallClockS = toc(wallTimer);
        end
        errInfo = exceptionInfo(err);
        ledger = applyException(ledger, i, errInfo, wallClockS);
    end

    record = buildRecord(labels, request, ledger(i, :), run, metrics, ...
        errInfo);
    % Safe interruption order: terminal record first, terminal ledger next.
    atomicSaveStruct(runFile, struct('record', record), true, writeGuard);
    persistLedger(ledgerMatFile, ledgerCsvFile, ledger, writeGuard);
    fprintf('[%d/%d] %s %s (indicative wall %.3f s)\n', ...
        i, height(plan), ledger.ledger_status(i), ...
        plan.mirror_id(i), wallClockS);
end

clear runnerCleanup
safeResetRunner();

records = loadRecords(outputDir, plan);
sourceAfter = fileSnapshots(declaration.source_files);
verdict = applyDecisionRule(ledger, decision);
[checkTable, antiCheckTable] = runChecksAndAntiChecks( ...
    declaration, ledger, records, sourceAfter, verdict, ...
    sourceExecutions);

atomicWriteTable(fullfile(outputDir, 'mirror_results.csv'), ledger, ...
    writeGuard);
atomicWriteTable(fullfile(outputDir, 'mirror_checks.csv'), checkTable, ...
    writeGuard);
atomicWriteTable(fullfile(outputDir, 'mirror_anti_checks.csv'), ...
    antiCheckTable, writeGuard);

plotStatus = generateComparisonPlot(leftBaseline, rightBaseline, ledger, ...
    decision, labels, fullfile(outputDir, ...
    'mirror_initial_condition.png'), writeGuard);
atomicWriteTable(fullfile(outputDir, 'plot_status.csv'), plotStatus, ...
    writeGuard);

reportLines = buildReportLines(declaration, ledger, verdict, checkTable, ...
    antiCheckTable, plotStatus, outputDir);
atomicWriteLines(fullfile(outputDir, 'mirror_report.txt'), reportLines, ...
    writeGuard);

artifactMeta.schema_version = "FIXED_MPC_MIRROR_IC_FINAL_V2";
artifactMeta.status = labels.status;
artifactMeta.conclusion_allowed = labels.conclusion_allowed;
artifactMeta.study_purpose = labels.study_purpose;
artifactMeta.controller_weight_status = labels.controller_weight_status;
artifactMeta.output_directory = string(outputDir);
artifactMeta.source_result_directory = string(sourceDir);
artifactMeta.saved_at = timestampNow();
artifactMeta.wall_clock_is_indicative = true;
artifactMeta.historical_code_identity_proven = false;
artifactMeta.historical_noise_sequence_identity_proven = false;
artifactMeta.metrics_write_schema = metricsWriteSchema;
artifactMeta.result_lifecycle_state = "OPEN_UNTIL_FINAL_SEAL";
atomicSaveStruct(fullfile(outputDir, 'mirror_data.mat'), struct( ...
    'artifactMeta', artifactMeta, 'declaration', declaration, ...
    'ledger', ledger, 'records', {records}, 'verdict', verdict, ...
    'checkTable', checkTable, 'antiCheckTable', antiCheckTable, ...
    'sourceAfter', sourceAfter, 'plotStatus', plotStatus), true, writeGuard);

report.status = labels.status;
report.conclusion_allowed = labels.conclusion_allowed;
report.study_purpose = labels.study_purpose;
report.controller_weight_status = labels.controller_weight_status;
report.result_dir = string(outputDir);
report.verdict = verdict;
report.completed_count = sum(ledger.ledger_status == "COMPLETED");
report.failed_count = sum(ledger.ledger_status == "FAILED");
report.all_checks_pass = all(checkTable.passed);
report.all_deliberate_breaks_rejected = ...
    all(antiCheckTable.rejected_deliberate_break);

if report.completed_count == 0 || ~report.all_checks_pass || ...
        ~report.all_deliberate_breaks_rejected
    error('PFCS:MirrorInitialCondition:CheckFailure', ...
        ['The OPEN artifacts were retained, but there were no successful ' ...
         'runs or at least one MIR check/anti-check failed.']);
end
assertCurrentSemanticConfiguration(declaration.semantic_configuration, ...
    constants.sensor_profile_id);
sealedLifecycle = pfcs_result_lifecycle("seal", resultRoot, outputDir, ...
    lifecycleLease);
clear lifecycleCleanup
report.result_lifecycle_state = sealedLifecycle.state;
report.result_tree_sha256 = sealedLifecycle.content_tree_sha256;

fprintf('Mirror initial-condition artifacts: %s\n', outputDir);
fprintf('Verdict: %s\n', verdict.label);
fprintf('Result lifecycle: %s (%s)\n', sealedLifecycle.state, ...
    sealedLifecycle.content_tree_sha256);
end

% -------------------------------------------------------------------------
function labels = declaredLabels()
labels.status = "EXPLORATORY_NOT_OFFICIAL";
labels.conclusion_allowed = false;
labels.study_purpose = "DIAGNOSTIC_ONLY";
labels.controller_weight_status = "PROPOSED_INITIAL";
end

function constants = declaredConstants()
constants.mirrored_ey0_m = -0.4;
constants.reference_ey0_m = 0.4;
constants.epsi0_rad = 0.0;
constants.speed_mps = 2.0;
constants.load_id = "empty";
constants.sensor_profile_id = "SENS-DELAYED";
constants.rho_calpha = 1.0;
constants.master_seeds = [2026072901, 2026072902, 2026072903];
constants.reconstruction_tolerance_m = 1.0e-10;
constants.initial_error_tolerance = 1.0e-9;
constants.user_interval_m = [0.2835, 0.3257];
end

function policy = declaredMetricPolicy()
policy.id = "PFCS_METRICS_POLICY_EXPLORATORY_V1";
policy.steadyEyAbsMaxM = 0.10;
policy.steadyEpsiAbsMaxRad = deg2rad(2.0);
policy.steadyHoldS = 2.0;
policy.eySoftMaxM = 1.5;
policy.controllerTsS = 0.1;
policy.solverMaxIterations = 200;
policy.constraintTolerance = 1.0e-9;
policy.saturationAngleToleranceRad = 1.0e-6;
policy.saturationRateToleranceRadS = 1.0e-6;
policy.timeComparisonToleranceS = 1.0e-9;
policy.includeTerminalSample = true;
end

function catalog = declaredPath()
cfg = reference_config();
catalog.id = "turn_right_R52";
catalog.library_name = "turn_right";
catalog.opts = struct('radius', 5.2);
catalog.path = reference_path_library(catalog.library_name, catalog.opts);
catalog.path.characterizationId = catalog.id;
catalog.validation = reference_path_validate(catalog.path, cfg);
if ~catalog.validation.pass
    error('PFCS:MirrorInitialCondition:InvalidPath', ...
        'The declared turn_right_R52 path failed the G06 validator.');
end
catalog.geometry_key = canonicalPathGeometry(catalog.path);
end

function rows = baselineRows(executions, ledger, pathId, constants)
mask = executions.path_id == pathId & ...
    abs(executions.speed_mps - constants.speed_mps) < 1.0e-12 & ...
    executions.load_id == constants.load_id & ...
    executions.sensor_profile_id == constants.sensor_profile_id & ...
    abs(executions.rho_calpha - constants.rho_calpha) < 1.0e-12 & ...
    abs(executions.ey0_m - constants.reference_ey0_m) < 1.0e-12 & ...
    abs(executions.epsi0_rad - constants.epsi0_rad) < 1.0e-12;
rows = executions(mask, :);
rows = sortrows(rows, 'random_seed');
if height(rows) ~= 3 || ...
        ~isequal(rows.random_seed(:).', constants.master_seeds)
    error('PFCS:MirrorInitialCondition:BaselineRows', ...
        'Expected the three immutable %s source rows.', pathId);
end
[found, ledgerIndex] = ismember(rows.execution_id, ledger.execution_id);
if ~all(found) || any(ledger.ledger_status(ledgerIndex) ~= "COMPLETED")
    error('PFCS:MirrorInitialCondition:BaselineLedger', ...
        'Every immutable source row must have a completed ledger entry.');
end
rows.tracking_true_ey_rmse_m = ...
    ledger.tracking_true_ey_rmse_m(ledgerIndex);
rows.tracking_true_ey_peak_abs_m = ...
    ledger.tracking_true_ey_peak_abs_m(ledgerIndex);
rows.control_command_rate_saturation_fraction = ...
    ledger.control_command_rate_saturation_fraction(ledgerIndex);
rows.control_command_angle_saturation_fraction = ...
    ledger.control_command_angle_saturation_fraction(ledgerIndex);
end

function decision = declaredDecisionRule(leftBaseline, rightBaseline)
decision.schema_version = "MIRROR_IC_DECISION_V2";
decision.rule_id = "MIRROR_IC_USER_INTERVAL_INCLUSIVE_V2";
decision.primary_metric = "PFCS_METRICS_V3.tracking_true_ey_rmse_m";
decision.primary_interval_m = [0.2835, 0.3257];
decision.lower_bound_inclusive = true;
decision.upper_bound_inclusive = true;
decision.primary_interval_source = "USER_FROZEN";
decision.all_three_seeds_required = true;
decision.source_left_exact_interval_m = [ ...
    min(leftBaseline.tracking_true_ey_rmse_m), ...
    max(leftBaseline.tracking_true_ey_rmse_m)];
decision.source_right_exact_interval_m = [ ...
    min(rightBaseline.tracking_true_ey_rmse_m), ...
    max(rightBaseline.tracking_true_ey_rmse_m)];
decision.source_intervals_are_reporting_only = true;
decision.confirmed_label = "MIRROR_CONFIRMED";
decision.not_confirmed_label = "MIRROR_NOT_CONFIRMED";
decision.inconclusive_label = "INCONCLUSIVE_RUN_FAILURE_RETAINED";
decision.conclusion_allowed = false;
validateDecisionRule(decision);
end

function snapshot = captureSemanticConfiguration(sensorProfileId)
pfcs = init_pfcs18_params();
ccfg = controller_config();
fingerprint = pfcs_controller_config_fingerprint(ccfg);
scfg = sensor_config(sensorProfileId);
snapshot.schema_version = "MIRROR_SEMANTIC_CONFIGURATION_V1";
snapshot.controller.solver_profile_id = ccfg.solverProfileId;
snapshot.controller.runtime_profile_id = ccfg.runtimeProfileId;
snapshot.controller.warm_start_rule_id = ccfg.warmStartRuleId;
snapshot.controller.cold_start_rule_id = ccfg.coldStartRuleId;
snapshot.controller.iteration_limit_policy_id = ...
    ccfg.iterationLimitPolicyId;
snapshot.controller.fallback_rule_id = ccfg.fallbackRuleId;
snapshot.controller.weight_status = ccfg.meta.weight_status;
snapshot.controller.sample_period_s = ccfg.Ts;
snapshot.controller.prediction_horizon = ccfg.Np;
snapshot.controller.control_horizon = ccfg.Nc;
snapshot.controller.command_limit_rad = ccfg.uMax;
snapshot.controller.command_rate_limit_rad_s = ccfg.rateMax;
snapshot.controller.solver = ccfg.solver;
snapshot.controller.solver_algorithm = ccfg.solverAlgorithm;
snapshot.controller.solver_max_iterations = ccfg.solverMaxIterations;
snapshot.controller.weights.qEy = ccfg.qEy;
snapshot.controller.weights.qEpsi = ccfg.qEpsi;
snapshot.controller.weights.qVy = ccfg.qVy;
snapshot.controller.weights.qR = ccfg.qR;
snapshot.controller.weights.qDelta = ccfg.qDelta;
snapshot.controller.weights.qDeltaDot = ccfg.qDeltaDot;
snapshot.controller.weights.rDu = ccfg.rDu;
snapshot.controller.weights.rTerminalInput = ccfg.rTerminalInput;
snapshot.controller.weights.slackWeight = ccfg.slackWeight;
snapshot.controller.controller_config_hash = ...
    string(fingerprint.controller_config_hash);
snapshot.controller.weight_set_hash = string(fingerprint.weight_set_hash);
snapshot.controller.nonweight_config_hash = ...
    string(fingerprint.nonweight_config_hash);
snapshot.controller.solver_profile_hash = ...
    string(fingerprint.solver_profile_hash);
snapshot.controller.behavior_snapshot = fingerprint.behavior_snapshot;
snapshot.sensor = scfg;
snapshot.plant.parameter_source = pfcs.meta.parameter_source;
snapshot.plant.calpha0_n_per_rad = pfcs.plant.Calpha0(:).';
snapshot.plant.fz0_n = pfcs.plant.Fz0(:).';
snapshot.plant.kappa_front_per_rad = ...
    -pfcs.plant.Calpha0(1) / pfcs.plant.Fz0(1);
snapshot.plant.kappa_rear_per_rad = ...
    -pfcs.plant.Calpha0(3) / pfcs.plant.Fz0(3);
end

function identity = buildLifecycleIdentity(declaration, metricsWriteSchema)
identity.schema_version = "FIXED_MPC_MIRROR_IC_LIFECYCLE_IDENTITY_V1";
identity.driver_id = "FIXED_MPC_MIRROR_INITIAL_CONDITION";
identity.status = declaration.status;
identity.conclusion_allowed = declaration.conclusion_allowed;
identity.study_purpose = declaration.study_purpose;
identity.controller_configuration = declaration.semantic_configuration;
identity.design.schema_version = declaration.schema_version;
identity.design.constants = declaration.constants;
identity.design.path_catalog = declaration.path_catalog;
identity.design.plan = declaration.plan;
identity.design.decision = declaration.decision;
identity.metric_policy = declaration.metric_policy;
identity.metrics_write_schema = string(metricsWriteSchema);
identity.source_snapshot = declaration.source_before;
identity.code_snapshot = declaration.current_code_snapshot;
end

function safeReleaseLifecycle(allowedRoot, runDirectory, lease)
try
    pfcs_result_lifecycle("release", allowedRoot, runDirectory, lease);
catch
    % Cleanup must not replace the original execution or persistence error.
end
end

function assertCurrentSemanticConfiguration(expected, sensorProfileId)
current = captureSemanticConfiguration(sensorProfileId);
if ~isequaln(orderfields(current), orderfields(expected))
    error('PFCS:MirrorInitialCondition:ControllerConfigurationDrift', ...
        ['The live controller, sensor, or Plant configuration differs ' ...
         'from the lifecycle identity. The run remains OPEN.']);
end
end

function assertReturnedControllerConfiguration(run, expected)
try
    artifact = pfcs_run_artifact_policy(run);
catch cause
    wrapped = MException( ...
        'PFCS:MirrorInitialCondition:ReturnedControllerProvenance', ...
        ['The runner returned incomplete or inconsistent controller ' ...
         'configuration provenance.']);
    wrapped = addCause(wrapped, cause);
    throw(wrapped);
end

expectedController = expected.controller;
if string(artifact.weight_status) ~= ...
        string(expectedController.weight_status)
    error('PFCS:MirrorInitialCondition:ReturnedControllerMismatch', ...
        'The returned run has a different controller weight status.');
end
hashNames = {'controller_config_hash', 'weight_set_hash', ...
    'nonweight_config_hash', 'solver_profile_hash'};
for i = 1:numel(hashNames)
    name = hashNames{i};
    if string(artifact.(name)) ~= string(expectedController.(name))
        error('PFCS:MirrorInitialCondition:ReturnedControllerMismatch', ...
            'The returned run differs in %s.', name);
    end
end
if ~isfield(run, 'meta') || ~isfield(run.meta, 'controller_summary')
    error('PFCS:MirrorInitialCondition:ReturnedControllerMismatch', ...
        'The returned run lacks meta.controller_summary.');
end
summary = run.meta.controller_summary;
if ~isfield(summary, 'weights') || ~isstruct(summary.weights) || ...
        ~isscalar(summary.weights) || ...
        ~isequaln(orderfields(summary.weights), ...
        orderfields(expectedController.weights)) || ...
        ~isfield(summary, 'behavior_snapshot') || ...
        ~isequaln(summary.behavior_snapshot, ...
        expectedController.behavior_snapshot)
    error('PFCS:MirrorInitialCondition:ReturnedControllerMismatch', ...
        ['The returned controller weights or behavior snapshot differ ' ...
         'from the lifecycle identity.']);
end
end

function tf = isSystemicIntegrityError(err)
identifier = string(err.identifier);
tf = startsWith(identifier, ...
    "PFCS:MirrorInitialCondition:ControllerConfiguration") || ...
    startsWith(identifier, ...
    "PFCS:MirrorInitialCondition:ReturnedController") || ...
    startsWith(identifier, ...
    "PFCS:MirrorInitialCondition:MetricSchema") || ...
    startsWith(identifier, "PFCS:ResultLifecycle:") || ...
    startsWith(identifier, "PFCS:ArtifactPolicy:") || ...
    startsWith(identifier, "PFCS:MetricsSchema:");
end

function validateProposedInitial(snapshot, labels)
if string(snapshot.controller.weight_status) ~= ...
        labels.controller_weight_status
    error('PFCS:MirrorInitialCondition:WeightStatus', ...
        'controller_config must remain PROPOSED_INITIAL.');
end
end

function plan = buildPlan(constants, labels, catalog, requestedDurationS, ...
        leftBaseline, rightBaseline)
n = numel(constants.master_seeds);
mirrorId = "MIRROR-" + compose("%04d", (1:n).');
pathId = repmat(catalog.id, n, 1);
pathGeometryKey = repmat(catalog.geometry_key, n, 1);
speedMps = repmat(constants.speed_mps, n, 1);
loadId = repmat(constants.load_id, n, 1);
sensorProfileId = repmat(constants.sensor_profile_id, n, 1);
randomSeed = constants.master_seeds(:);
rhoCalpha = repmat(constants.rho_calpha, n, 1);
ey0M = repmat(constants.mirrored_ey0_m, n, 1);
epsi0Rad = repmat(constants.epsi0_rad, n, 1);
durationS = repmat(requestedDurationS, n, 1);
status = repmat(labels.status, n, 1);
conclusionAllowed = repmat(labels.conclusion_allowed, n, 1);
studyPurpose = repmat(labels.study_purpose, n, 1);
weightStatus = repmat(labels.controller_weight_status, n, 1);
sourcePositiveId = rightBaseline.execution_id;
sourceLeftId = leftBaseline.execution_id;
interventionPairId = "ICPAIR-" + compose("%.0f", randomSeed);
runFile = "runs/" + mirrorId + ".mat";
executionKey = strings(n, 1);
sensorPairingKey = strings(n, 1);
for i = 1:n
    executionKey(i) = canonicalMirrorExecutionKey(catalog.geometry_key, ...
        constants, randomSeed(i), requestedDurationS, true);
    sensorPairingKey(i) = canonicalMirrorExecutionKey( ...
        catalog.geometry_key, constants, randomSeed(i), ...
        requestedDurationS, false);
end
plan = table(mirrorId, executionKey, sensorPairingKey, ...
    sourcePositiveId, sourceLeftId, interventionPairId, runFile, ...
    status, conclusionAllowed, studyPurpose, weightStatus, pathId, ...
    pathGeometryKey, speedMps, loadId, sensorProfileId, randomSeed, ...
    rhoCalpha, ey0M, epsi0Rad, durationS, ...
    'VariableNames', {'mirror_id', 'execution_key', ...
    'sensor_pairing_key', 'source_positive_ey_execution_id', ...
    'source_left_execution_id', 'intervention_pair_id', 'run_file', ...
    'status', 'conclusion_allowed', 'study_purpose', ...
    'controller_weight_status', 'path_id', 'path_geometry_key', ...
    'speed_mps', 'load_id', 'sensor_profile_id', 'random_seed', ...
    'rho_calpha', 'ey0_m', 'epsi0_rad', 'requested_duration_s'});
end

function key = canonicalMirrorExecutionKey(geometryKey, constants, ...
        seed, requestedDurationS, includeSensor)
if includeSensor
    sensorPart = "|sensor=" + constants.sensor_profile_id;
else
    sensorPart = "";
end
key = "path=turn_right_R52|geometry=" + geometryKey + ...
    "|vx=" + string(sprintf('%.17g', constants.speed_mps)) + ...
    "|load=" + constants.load_id + sensorPart + ...
    "|seed=" + string(sprintf('%.0f', seed)) + ...
    "|rho=" + string(sprintf('%.17g', constants.rho_calpha)) + ...
    "|ey0=" + string(sprintf('%.17g', constants.mirrored_ey0_m)) + ...
    "|epsi0=" + string(sprintf('%.17g', constants.epsi0_rad)) + ...
    "|tEnd=" + string(sprintf('%.17g', requestedDurationS));
end

function files = immutableSourceFiles(sourceDir, leftBaseline, ...
        rightBaseline)
ids = [leftBaseline.execution_id; rightBaseline.execution_id];
files = fullfile(sourceDir, 'runs', ids + ".mat");
files = string(files(:));
requireFiles(cellstr(files));
end

function files = currentCodeFiles(rootDir)
files = [ ...
    string(fullfile(rootDir, ...
    'run_fixed_mpc_mirror_initial_condition.m')); ...
    string(fullfile(rootDir, 'init_pfcs18_params.m')); ...
    string(fullfile(rootDir, 'src', 'controller_config.m')); ...
    string(fullfile(rootDir, 'src', 'sensor_config.m')); ...
    string(fullfile(rootDir, 'src', 'fixed_mpc_scenario_runner.m')); ...
    string(fullfile(rootDir, 'src', ...
    'pfcs_controller_config_fingerprint.m')); ...
    string(fullfile(rootDir, 'src', 'pfcs_result_lifecycle.m')); ...
    string(fullfile(rootDir, 'src', 'pfcs_run_artifact_policy.m')); ...
    string(fullfile(rootDir, 'src', 'pfcs_metrics.m')); ...
    string(fullfile(rootDir, 'src', 'pfcs_metrics_schema_info.m')); ...
    string(fullfile(rootDir, 'src', 'pfcs_performance_series.m')); ...
    string(fullfile(rootDir, 'src', 'reference_path_library.m'))];
requireFiles(cellstr(files));
end

function limitations = declaredLimitations()
limitations.sensor_noise_is_mirrored = false;
limitations.sensor_logs_expected_bitwise_equal = false;
limitations.reason = [ ...
    "The physical Truth trajectory changes when ey0 changes."; ...
    "Sensor noise uses the same profile, seed and horizon, but historical " + ...
        "raw-noise sequences are not stored separately."; ...
    "Consequently sensor-log bit identity is neither expected nor tested."];
limitations.historical_code_identity_proven = false;
limitations.historical_code_identity_note = ...
    "Historical source records do not contain complete source-code hashes.";
limitations.historical_noise_sequence_identity_proven = false;
end

function declaration = buildDeclaration(labels, constants, policy, ...
        pathCatalog, plan, decision, leftBaseline, rightBaseline, ...
        configSnapshot, sourceBefore, codeBefore, limitations)
declaration.schema_version = "FIXED_MPC_MIRROR_IC_DECLARATION_V2";
declaration.status = labels.status;
declaration.conclusion_allowed = labels.conclusion_allowed;
declaration.study_purpose = labels.study_purpose;
declaration.controller_weight_status = labels.controller_weight_status;
declaration.constants = constants;
declaration.metric_policy = policy;
declaration.path_catalog = pathCatalog;
declaration.plan = plan;
declaration.decision = decision;
declaration.left_baseline = leftBaseline;
declaration.right_baseline = rightBaseline;
declaration.semantic_configuration = configSnapshot;
declaration.source_files = sourceBefore.path;
declaration.source_before = sourceBefore;
declaration.current_code_snapshot = codeBefore;
declaration.limitations = limitations;
declaration.predeclared_before_runner_reset = true;
declaration.record_commit_order = "RUN_MAT_FIRST_LEDGER_SECOND";
declaration.wall_clock_is_indicative = true;
end

function validateDeclaration(declaration, sourceExecutions)
validateDecisionRule(declaration.decision);
validateSeedGrid(declaration.plan, ...
    declaration.constants.master_seeds);
validatePathAndDuration(declaration.path_catalog, declaration.plan, ...
    declaration.right_baseline, declaration.constants.speed_mps);
validateSingleIntervention(declaration.plan, ...
    declaration.right_baseline, declaration.left_baseline, ...
    declaration.constants);
validateSemanticIdentity(declaration.plan, declaration.right_baseline, ...
    declaration.semantic_configuration, {}, table(), declaration);
validateLabels(declaration.plan, table(), {}, declaration);
if ~all(ismember(declaration.plan.source_positive_ey_execution_id, ...
        sourceExecutions.execution_id))
    error('PFCS:MirrorInitialCondition:SourceLink', ...
        'A predeclared source execution ID is missing.');
end
end

function validateResumeDeclaration(saved, current)
if ~isequaln(saved, current)
    error('PFCS:MirrorInitialCondition:ResumeDesignMismatch', ...
        ['Current inputs, code/configuration snapshots, source hashes or ' ...
         'the frozen design differ from the resume declaration.']);
end
validateSourceSnapshots(saved.source_before, ...
    fileSnapshots(saved.source_files));
end

function lines = predeclarationLines(declaration)
d = declaration.decision;
c = declaration.constants;
lines = [ ...
    "schema_version=" + declaration.schema_version; ...
    "status=" + declaration.status; ...
    "conclusion_allowed=false"; ...
    "study_purpose=" + declaration.study_purpose; ...
    "controller_weight_status=" + ...
        declaration.controller_weight_status; ...
    "question=does the ey0 sign relative to curvature explain the " + ...
        "turn-direction RMSE gap"; ...
    "single_intervention=turn_right_R52 ey0 +0.4 m -> -0.4 m"; ...
    "held_fixed=vx=2 m/s, empty, SENS-DELAYED, rho=1, epsi0=0, " + ...
        "same path geometry, tEnd and seeds"; ...
    "master_seeds=" + strjoin(compose("%.0f", c.master_seeds), ","); ...
    "primary_metric=" + d.primary_metric; ...
    "primary_user_interval_m=[" + ...
        string(sprintf('%.4f', d.primary_interval_m(1))) + "," + ...
        string(sprintf('%.4f', d.primary_interval_m(2))) + "]"; ...
    "primary_interval_is_inclusive=true"; ...
    "confirmation_rule=all three eligible seed RMSE values must be " + ...
        "inside the user interval"; ...
    "source_left_exact_interval_m=[" + ...
        string(sprintf('%.15f', d.source_left_exact_interval_m(1))) + ...
        "," + string(sprintf('%.15f', ...
        d.source_left_exact_interval_m(2))) + "]"; ...
    "source_left_exact_interval_role=REPORTING_ONLY"; ...
    "source_right_exact_interval_m=[" + ...
        string(sprintf('%.15f', d.source_right_exact_interval_m(1))) + ...
        "," + string(sprintf('%.15f', ...
        d.source_right_exact_interval_m(2))) + "]"; ...
    "source_right_exact_interval_role=REPORTING_ONLY"; ...
    "record_commit_order=RUN_MAT_FIRST_LEDGER_SECOND"; ...
    "historical_code_identity_proven=false"; ...
    "historical_noise_sequence_identity_proven=false"; ...
    "sensor_log_bitwise_equality_required=false"];
end

% -------------------------------------------------------------------------
function ledger = initializeLedger(plan)
n = height(plan);
ledger = plan(:, {'mirror_id', 'execution_key', ...
    'source_positive_ey_execution_id', 'source_left_execution_id', ...
    'intervention_pair_id', 'run_file', 'status', ...
    'conclusion_allowed', 'study_purpose', ...
    'controller_weight_status', 'random_seed'});
ledger.ledger_status = repmat("PLANNED", n, 1);
ledger.attempt_count = zeros(n, 1);
ledger.started_at = repmat("", n, 1);
ledger.finished_at = repmat("", n, 1);
ledger.indicative_wall_clock_s = nan(n, 1);
ledger.outcome_status = repmat("NOT_RUN", n, 1);
ledger.result_failure = false(n, 1);
ledger.failure_primary_reason = repmat("", n, 1);
ledger.path_completed = false(n, 1);
ledger.metrics_schema = repmat("", n, 1);
ledger.tracking_true_ey_rmse_m = nan(n, 1);
ledger.tracking_true_ey_peak_abs_m = nan(n, 1);
ledger.tracking_true_ey_p95_abs_m = nan(n, 1);
ledger.rebuilt_truth_ey_rmse_m = nan(n, 1);
ledger.rebuild_abs_difference_m = nan(n, 1);
ledger.tracking_path_completion_percent = nan(n, 1);
ledger.plant_valid_fraction = nan(n, 1);
ledger.solver_success_fraction = nan(n, 1);
ledger.solver_fallback_fraction = nan(n, 1);
ledger.control_command_rate_saturation_fraction = nan(n, 1);
ledger.control_command_angle_saturation_fraction = nan(n, 1);
ledger.error_identifier = repmat("", n, 1);
ledger.error_message = repmat("", n, 1);
end

function validateLedger(ledger, plan)
expected = initializeLedger(plan);
fixedNames = {'mirror_id', 'execution_key', ...
    'source_positive_ey_execution_id', 'source_left_execution_id', ...
    'intervention_pair_id', 'run_file', 'status', ...
    'conclusion_allowed', 'study_purpose', ...
    'controller_weight_status', 'random_seed'};
if ~isequal(ledger.Properties.VariableNames, ...
        expected.Properties.VariableNames) || height(ledger) ~= height(plan)
    error('PFCS:MirrorInitialCondition:LedgerMismatch', ...
        'The resume ledger schema or row count differs from the plan.');
end
for i = 1:numel(fixedNames)
    name = fixedNames{i};
    if ~isequaln(ledger.(name), expected.(name))
        error('PFCS:MirrorInitialCondition:LedgerMismatch', ...
            'The resume ledger changed immutable field %s.', name);
    end
end
allowed = ["PLANNED", "RUNNING", "COMPLETED", "FAILED"];
if any(~ismember(ledger.ledger_status, allowed))
    error('PFCS:MirrorInitialCondition:LedgerStatus', ...
        'The resume ledger contains an unknown state.');
end
end

function ledger = clearLedgerOutcome(ledger, plan, i)
attemptCount = ledger.attempt_count(i);
fresh = initializeLedger(plan(i, :));
fresh.attempt_count(1) = attemptCount;
ledger(i, :) = fresh;
end

function request = executionRequest(planRow)
request = table2struct(planRow);
end

function ledger = applyCompletedMetrics(ledger, i, metrics, ...
        rebuiltRmse, wallClockS)
ledger.ledger_status(i) = "COMPLETED";
ledger.finished_at(i) = timestampNow();
ledger.indicative_wall_clock_s(i) = wallClockS;
ledger.outcome_status(i) = stringValue(metrics, ...
    {'outcome_status'}, "");
ledger.result_failure(i) = logicalValue(metrics, ...
    {'result_failure'}, true);
ledger.failure_primary_reason(i) = stringValue(metrics, ...
    {'failure_primary_reason'}, "");
ledger.path_completed(i) = logicalValue(metrics, ...
    {'path_completed'}, false);
ledger.metrics_schema(i) = stringValue(metrics, {'schema_version'}, "");
ledger.tracking_true_ey_rmse_m(i) = numericValue(metrics, ...
    {'tracking_true_ey_rmse_m'}, NaN);
ledger.tracking_true_ey_peak_abs_m(i) = numericValue(metrics, ...
    {'tracking_true_ey_peak_abs_m'}, NaN);
ledger.tracking_true_ey_p95_abs_m(i) = numericValue(metrics, ...
    {'tracking_true_ey_p95_abs_m'}, NaN);
ledger.rebuilt_truth_ey_rmse_m(i) = rebuiltRmse;
ledger.rebuild_abs_difference_m(i) = abs(rebuiltRmse - ...
    ledger.tracking_true_ey_rmse_m(i));
ledger.tracking_path_completion_percent(i) = numericValue(metrics, ...
    {'tracking_path_completion_percent'}, NaN);
ledger.plant_valid_fraction(i) = numericValue(metrics, ...
    {'plant_valid_fraction'}, NaN);
ledger.solver_success_fraction(i) = numericValue(metrics, ...
    {'solver_success_fraction'}, NaN);
ledger.solver_fallback_fraction(i) = numericValue(metrics, ...
    {'solver_fallback_fraction'}, NaN);
ledger.control_command_rate_saturation_fraction(i) = ...
    numericValue(metrics, ...
    {'control_command_rate_saturation_fraction'}, NaN);
ledger.control_command_angle_saturation_fraction(i) = ...
    numericValue(metrics, ...
    {'control_command_angle_saturation_fraction'}, NaN);
ledger.error_identifier(i) = "";
ledger.error_message(i) = "";
end

function ledger = applyFailure(ledger, i, metrics, errInfo, wallClockS)
ledger.ledger_status(i) = "FAILED";
ledger.finished_at(i) = timestampNow();
ledger.indicative_wall_clock_s(i) = wallClockS;
ledger.outcome_status(i) = stringValue(metrics, ...
    {'outcome_status'}, "FAILURE");
ledger.result_failure(i) = true;
ledger.failure_primary_reason(i) = stringValue(metrics, ...
    {'failure_primary_reason'}, "RUNNER_RETURNED_FAILED");
ledger.path_completed(i) = false;
ledger.metrics_schema(i) = stringValue(metrics, {'schema_version'}, "");
ledger.error_identifier(i) = stringValue(errInfo, ...
    {'identifier'}, "PFCS:FixedMpcRunner:ReturnedFailure");
ledger.error_message(i) = stringValue(errInfo, ...
    {'message'}, ledger.failure_primary_reason(i));
end

function ledger = applyException(ledger, i, errInfo, wallClockS)
ledger.ledger_status(i) = "FAILED";
ledger.finished_at(i) = timestampNow();
ledger.indicative_wall_clock_s(i) = wallClockS;
ledger.outcome_status(i) = "DRIVER_OR_SIMULATION_EXCEPTION";
ledger.result_failure(i) = true;
ledger.failure_primary_reason(i) = ...
    "DRIVER_OR_SIMULATION_EXCEPTION";
ledger.path_completed(i) = false;
ledger.metrics_schema(i) = "";
ledger.error_identifier(i) = stringValue(errInfo, {'identifier'}, "");
ledger.error_message(i) = stringValue(errInfo, {'message'}, "");
end

function record = buildRecord(labels, request, ledgerRow, run, metrics, ...
        errInfo)
record.schema_version = "FIXED_MPC_MIRROR_IC_RECORD_V2";
record.status = labels.status;
record.conclusion_allowed = labels.conclusion_allowed;
record.studyPurpose = labels.study_purpose;
record.controller_weight_status = labels.controller_weight_status;
record.disclaimer = [ ...
    "Fixed-MPC only; no controller comparison; diagnostic evidence only."; ...
    "Weights remain PROPOSED_INITIAL; timing is indicative."];
record.request = request;
record.ledger_status = ledgerRow.ledger_status;
record.ledger_row = ledgerRow;
record.run = run;
record.metrics = metrics;
record.error = errInfo;
record.saved_at = timestampNow();
record.wall_clock_is_indicative = true;
end

function [ledger, reconciled] = reconcileRunRecord(ledger, i, runFile, ...
        semanticConfiguration, planRow)
reconciled = false;
try
    saved = load(runFile, 'record');
    if ~isfield(saved, 'record') || ...
            stringValue(saved.record, {'schema_version'}, "") ~= ...
            "FIXED_MPC_MIRROR_IC_RECORD_V2" || ...
            ~isfield(saved.record, 'ledger_row') || ...
            height(saved.record.ledger_row) ~= 1
        return
    end
    row = saved.record.ledger_row;
    if row.execution_key ~= ledger.execution_key(i) || ...
            ~ismember(row.ledger_status, ["COMPLETED", "FAILED"])
        return
    end
    assertMirrorImmutableLedgerRow(row, ledger(i, :), runFile);
    validateStoredMirrorRecord(saved.record, row, ...
        semanticConfiguration, planRow, runFile);
    ledger(i, :) = row;
    reconciled = true;
catch
    reconciled = false;
end
end

function validateReusableRecord(runFile, ledgerRow, semanticConfiguration, ...
        planRow)
saved = load(runFile, 'record');
if ~isfield(saved, 'record') || ...
        stringValue(saved.record, {'schema_version'}, "") ~= ...
        "FIXED_MPC_MIRROR_IC_RECORD_V2" || ...
        ~isfield(saved.record, 'ledger_row') || ...
        height(saved.record.ledger_row) ~= 1 || ...
        ~isequaln(saved.record.ledger_row, ledgerRow)
    error('PFCS:MirrorInitialCondition:ReusableRecord', ...
        'Terminal record %s is malformed or disagrees with the ledger.', ...
        runFile);
end
validateStoredMirrorRecord(saved.record, ledgerRow, ...
    semanticConfiguration, planRow, runFile);
end

function validateStoredMirrorRecord(record, ledgerRow, ...
        semanticConfiguration, planRow, recordLabel)
if ~isfield(record, 'ledger_status') || ...
        string(record.ledger_status) ~= ledgerRow.ledger_status || ...
        ~isfield(record, 'run') || ~isstruct(record.run) || ...
        ~isscalar(record.run) || ~isfield(record, 'metrics') || ...
        ~isstruct(record.metrics) || ~isscalar(record.metrics)
    error('PFCS:MirrorInitialCondition:ReusableRecord', ...
        'Stored record %s has malformed terminal payloads.', recordLabel);
end
hasRun = ~isempty(fieldnames(record.run));
hasMetrics = ~isempty(fieldnames(record.metrics));
if hasRun
    assertReturnedControllerConfiguration(record.run, ...
        semanticConfiguration);
end
if ledgerRow.ledger_status == "COMPLETED"
    if ~hasRun || ~hasMetrics
        error('PFCS:MirrorInitialCondition:ReusableRecord', ...
            'Completed record %s lacks run or metrics evidence.', ...
            recordLabel);
    end
    validateCurrentMetricSchema(record.metrics);
elseif hasMetrics
    version = stringValue(record.metrics, {'schema_version'}, "");
    if version == "PFCS_METRICS_V3"
        validateCurrentMetricSchema(record.metrics);
    elseif version ~= "PFCS_MIRROR_FAILURE_MINIMAL_V1"
        error('PFCS:MirrorInitialCondition:LegacyMetricsReadOnly', ...
            ['Failed record %s contains a legacy or unknown metrics ' ...
             'schema and cannot be resumed.'], recordLabel);
    end
end
validateMirrorLedgerRowFromRecord(record, planRow, recordLabel);
end

function assertMirrorImmutableLedgerRow(actual, expected, recordLabel)
immutable = {'mirror_id', 'execution_key', ...
    'source_positive_ey_execution_id', 'source_left_execution_id', ...
    'intervention_pair_id', 'run_file', 'status', ...
    'conclusion_allowed', 'study_purpose', ...
    'controller_weight_status', 'random_seed'};
if ~istable(actual) || ~istable(expected) || height(actual) ~= 1 || ...
        height(expected) ~= 1 || ...
        ~isequal(actual.Properties.VariableNames, ...
        expected.Properties.VariableNames) || ...
        ~isequaln(actual(:, immutable), expected(:, immutable))
    error('PFCS:MirrorInitialCondition:ReconcileImmutableMismatch', ...
        'Stored record %s conflicts with immutable ledger fields.', ...
        recordLabel);
end
end

function validateMirrorLedgerRowFromRecord(record, planRow, recordLabel)
row = record.ledger_row;
rebuilt = initializeLedger(planRow);
if ~isequal(row.Properties.VariableNames, ...
        rebuilt.Properties.VariableNames) || ...
        ~isnumeric(row.attempt_count) || ~isscalar(row.attempt_count) || ...
        row.attempt_count < 1 || row.attempt_count ~= floor(row.attempt_count) || ...
        strlength(row.started_at) == 0 || strlength(row.finished_at) == 0 || ...
        ~isnumeric(row.indicative_wall_clock_s) || ...
        ~isscalar(row.indicative_wall_clock_s) || ...
        ~isfinite(row.indicative_wall_clock_s) || ...
        row.indicative_wall_clock_s < 0
    error('PFCS:MirrorInitialCondition:RecordLedgerEvidence', ...
        'Stored record %s has malformed operational ledger evidence.', ...
        recordLabel);
end
rebuilt.attempt_count = row.attempt_count;
rebuilt.started_at = row.started_at;
wallClock = row.indicative_wall_clock_s;
if row.ledger_status == "COMPLETED"
    performance = pfcs_performance_series(record.run, record.metrics);
    rebuiltRmse = sqrt(mean(performance.controller.ey_truth_m .^ 2));
    rebuilt = applyCompletedMetrics(rebuilt, 1, record.metrics, ...
        rebuiltRmse, wallClock);
elseif row.ledger_status == "FAILED"
    if ~isfield(record, 'error') || ~isstruct(record.error) || ...
            ~isscalar(record.error)
        error('PFCS:MirrorInitialCondition:RecordLedgerEvidence', ...
            'Failed record %s lacks its retained error payload.', ...
            recordLabel);
    end
    if ~isempty(fieldnames(record.metrics)) && ...
            stringValue(record.metrics, {'schema_version'}, "") == ...
            "PFCS_MIRROR_FAILURE_MINIMAL_V1"
        rebuilt = applyFailure(rebuilt, 1, record.metrics, record.error, ...
            wallClock);
    else
        rebuilt = applyException(rebuilt, 1, record.error, wallClock);
    end
else
    error('PFCS:MirrorInitialCondition:RecordLedgerEvidence', ...
        'Stored record %s is not terminal.', recordLabel);
end
rebuilt.finished_at = row.finished_at;
immutable = ["mirror_id", "execution_key", ...
    "source_positive_ey_execution_id", "source_left_execution_id", ...
    "intervention_pair_id", "run_file", "status", ...
    "conclusion_allowed", "study_purpose", ...
    "controller_weight_status", "random_seed"];
excluded = [immutable, "attempt_count", "started_at", ...
    "finished_at"];
dynamic = setdiff(string(row.Properties.VariableNames), excluded, 'stable');
if ~isequaln(rebuilt(:, cellstr(dynamic)), row(:, cellstr(dynamic)))
    error('PFCS:MirrorInitialCondition:RecordLedgerEvidence', ...
        ['Stored record %s has verdict-bearing ledger values that cannot ' ...
         'be rebuilt from its run and metrics evidence.'], recordLabel);
end
end

function records = loadRecords(outputDir, plan)
records = cell(height(plan), 1);
for i = 1:height(plan)
    runFile = fullfile(outputDir, char(plan.run_file(i)));
    saved = load(runFile, 'record');
    if ~isfield(saved, 'record')
        error('PFCS:MirrorInitialCondition:MissingRecord', ...
            'Missing terminal record in %s.', runFile);
    end
    records{i} = saved.record;
end
end

function persistLedger(matFile, csvFile, ledger, writeGuard)
atomicSaveStruct(matFile, struct('ledger', ledger), false, writeGuard);
atomicWriteTable(csvFile, ledger, writeGuard);
end

% -------------------------------------------------------------------------
function verdict = applyDecisionRule(ledger, decision)
eligible = ledger.ledger_status == "COMPLETED" & ...
    ~ledger.result_failure & ledger.path_completed & ...
    ledger.outcome_status == "SUCCESS" & ...
    ledger.metrics_schema == "PFCS_METRICS_V3" & ...
    isfinite(ledger.tracking_true_ey_rmse_m);
verdict = classifyValues(ledger.tracking_true_ey_rmse_m, eligible, ...
    decision);
verdict.rule_id = decision.rule_id;
verdict.seed_order = ledger.random_seed(:).';
verdict.source_intervals_are_reporting_only = true;
verdict.conclusion_allowed = false;
end

function verdict = classifyValues(values, eligible, decision)
values = values(:);
eligible = logical(eligible(:));
verdict.values_m = values(:).';
verdict.eligible = eligible(:).';
verdict.eligible_count = sum(eligible);
verdict.requested_count = numel(values);
verdict.confirmed = false;
if numel(values) ~= 3 || numel(eligible) ~= 3 || ~all(eligible)
    verdict.label = decision.inconclusive_label;
    verdict.reason = ...
        "All three eligible terminal seed results are required.";
    return
end
if any(~isfinite(values))
    verdict.label = decision.inconclusive_label;
    verdict.reason = "A nonfinite Truth RMSE makes the result inconclusive.";
    return
end
inside = values >= decision.primary_interval_m(1) & ...
    values <= decision.primary_interval_m(2);
if all(inside)
    verdict.label = decision.confirmed_label;
    verdict.confirmed = true;
    verdict.reason = ...
        "All three Truth RMSE values are inside the inclusive user interval.";
else
    verdict.label = decision.not_confirmed_label;
    verdict.reason = ...
        "At least one eligible Truth RMSE is outside the user interval.";
end
end

function [checkTable, antiTable] = runChecksAndAntiChecks(declaration, ...
        ledger, records, sourceAfter, verdict, sourceExecutions)
ids = "MIR-" + compose("%02d", (1:10).');
description = [ ...
    "strict exploratory labels at every artifact layer"; ...
    "exact three-seed frozen execution grid"; ...
    "exact path geometry and tEnd"; ...
    "ey0 sign flip is the sole intervention"; ...
    "actual initial Truth error reconstruction"; ...
    "controller/sensor/Plant semantic identity"; ...
    "supported PFCS Truth RMSE reproduction"; ...
    "three terminal records with failure retention"; ...
    "six immutable source MAT files unchanged"; ...
    "frozen inclusive decision classifier"];
deliberateBreak = [ ...
    "set one plan conclusion_allowed=true"; ...
    "duplicate one seed"; ...
    "flip arc curvature and perturb tEnd"; ...
    "change rho in one mirrored request"; ...
    "replace recovered Truth ey0 by -0.35 m"; ...
    "change controller rDu"; ...
    "tamper saved V2 Truth RMSE/schema"; ...
    "change one terminal ledger state to PLANNED"; ...
    "replace one source SHA-256"; ...
    "replace the classifier verdict"];
passed = false(10, 1);
detail = strings(10, 1);
antiRejected = false(10, 1);

[passed(1), detail(1)] = evaluateCheck(@() validateLabels( ...
    declaration.plan, ledger, records, declaration));
badPlan = declaration.plan;
badPlan.conclusion_allowed(1) = true;
antiRejected(1) = rejects(@() validateLabels( ...
    badPlan, ledger, records, declaration));

[passed(2), detail(2)] = evaluateCheck(@() validateSeedGrid( ...
    declaration.plan, declaration.constants.master_seeds));
badPlan = declaration.plan;
badPlan.random_seed(2) = badPlan.random_seed(1);
antiRejected(2) = rejects(@() validateSeedGrid(badPlan, ...
    declaration.constants.master_seeds));

[passed(3), detail(3)] = evaluateCheck(@() validatePathAndDuration( ...
    declaration.path_catalog, declaration.plan, ...
    declaration.right_baseline, declaration.constants.speed_mps));
badCatalog = declaration.path_catalog;
badCatalog.path.segments(2).kappa = ...
    -badCatalog.path.segments(2).kappa;
badPlan = declaration.plan;
badPlan.requested_duration_s(1) = ...
    badPlan.requested_duration_s(1) + 0.1;
antiRejected(3) = rejects(@() validatePathAndDuration( ...
    badCatalog, declaration.plan, declaration.right_baseline, ...
    declaration.constants.speed_mps)) && ...
    rejects(@() validatePathAndDuration(declaration.path_catalog, ...
    badPlan, declaration.right_baseline, ...
    declaration.constants.speed_mps));

[passed(4), detail(4)] = evaluateCheck(@() validateSingleIntervention( ...
    declaration.plan, declaration.right_baseline, ...
    declaration.left_baseline, declaration.constants));
badPlan = declaration.plan;
badPlan.rho_calpha(1) = 1.01;
antiRejected(4) = rejects(@() validateSingleIntervention( ...
    badPlan, declaration.right_baseline, declaration.left_baseline, ...
    declaration.constants));

[passed(5), detail(5)] = evaluateCheck(@() ...
    validateActualInitialTruth(records, ledger, ...
    declaration.path_catalog.path, declaration.constants));
antiRejected(5) = rejects(@() validateInitialErrorValues( ...
    -0.35, 0, declaration.constants));

[passed(6), detail(6)] = evaluateCheck(@() validateSemanticIdentity( ...
    declaration.plan, declaration.right_baseline, ...
    declaration.semantic_configuration, records, ledger, declaration));
badDeclaration = declaration;
badDeclaration.semantic_configuration.controller.weights.rDu = ...
    badDeclaration.semantic_configuration.controller.weights.rDu + 1;
antiRejected(6) = rejects(@() validateSemanticIdentity( ...
    badDeclaration.plan, badDeclaration.right_baseline, ...
    badDeclaration.semantic_configuration, records, ledger, ...
    badDeclaration));

[passed(7), detail(7)] = evaluateCheck(@() validateMetricReproduction( ...
    records, ledger, declaration.metric_policy, ...
    declaration.constants.reconstruction_tolerance_m));
completedIndex = find(ledger.ledger_status == "COMPLETED", 1);
if isempty(completedIndex)
    antiRejected(7) = rejects(@() ...
        validateReadableMetricSchema(struct( ...
        'schema_version', "PFCS_METRICS_V1")));
else
    badRecords = records;
    badRecords{completedIndex}.metrics.tracking_true_ey_rmse_m = ...
        badRecords{completedIndex}.metrics.tracking_true_ey_rmse_m + 0.1;
    antiRejected(7) = rejects(@() validateMetricReproduction( ...
        badRecords, ledger, declaration.metric_policy, ...
        declaration.constants.reconstruction_tolerance_m));
end

[passed(8), detail(8)] = evaluateCheck(@() validateTerminalEvidence( ...
    declaration.plan, ledger, records));
badLedger = ledger;
badLedger.ledger_status(1) = "PLANNED";
antiRejected(8) = rejects(@() validateTerminalEvidence( ...
    declaration.plan, badLedger, records));

[passed(9), detail(9)] = evaluateCheck(@() validateSixSourceFiles( ...
    declaration.source_before, sourceAfter, declaration));
badAfter = sourceAfter;
badAfter.sha256(1) = "deliberately_broken_sha256";
antiRejected(9) = rejects(@() validateSixSourceFiles( ...
    declaration.source_before, badAfter, declaration));

[passed(10), detail(10)] = evaluateCheck(@() ...
    validateFrozenDecisionClassifier(declaration.decision, ...
    declaration.left_baseline, declaration.right_baseline, ledger, ...
    verdict));
badVerdict = verdict;
if badVerdict.label == declaration.decision.confirmed_label
    badVerdict.label = declaration.decision.not_confirmed_label;
    badVerdict.confirmed = false;
else
    badVerdict.label = declaration.decision.confirmed_label;
    badVerdict.confirmed = true;
end
antiRejected(10) = rejects(@() validateFrozenDecisionClassifier( ...
    declaration.decision, declaration.left_baseline, ...
    declaration.right_baseline, ledger, badVerdict));

if ~all(ismember(declaration.plan.source_positive_ey_execution_id, ...
        sourceExecutions.execution_id))
    passed(4) = false;
    detail(4) = "Source execution link disappeared.";
end
checkTable = table(ids, description, passed, detail, ...
    'VariableNames', {'check_id', 'description', 'passed', 'detail'});
antiTable = table(ids, deliberateBreak, antiRejected, ...
    'VariableNames', {'check_id', 'deliberate_break', ...
    'rejected_deliberate_break'});
end

function validateLabels(plan, ledger, records, declaration)
status = "EXPLORATORY_NOT_OFFICIAL";
purpose = "DIAGNOSTIC_ONLY";
weightStatus = "PROPOSED_INITIAL";
if declaration.status ~= status || declaration.conclusion_allowed || ...
        declaration.study_purpose ~= purpose || ...
        declaration.controller_weight_status ~= weightStatus || ...
        any(plan.status ~= status) || ...
        any(logical(plan.conclusion_allowed)) || ...
        any(plan.study_purpose ~= purpose) || ...
        any(plan.controller_weight_status ~= weightStatus)
    error('PFCS:MirrorInitialCondition:Labels', ...
        'The declaration or plan violates strict exploratory labels.');
end
if ~isempty(ledger)
    if any(ledger.status ~= status) || ...
            any(logical(ledger.conclusion_allowed)) || ...
            any(ledger.study_purpose ~= purpose) || ...
            any(ledger.controller_weight_status ~= weightStatus)
        error('PFCS:MirrorInitialCondition:Labels', ...
            'The ledger violates strict exploratory labels.');
    end
end
for i = 1:numel(records)
    record = records{i};
    if isempty(record)
        error('PFCS:MirrorInitialCondition:Labels', ...
            'A requested record is missing.');
    end
    if stringValue(record, {'status'}, "") ~= status || ...
            logicalValue(record, {'conclusion_allowed'}, true) || ...
            stringValue(record, {'studyPurpose'}, "") ~= purpose || ...
            stringValue(record, {'controller_weight_status'}, "") ~= ...
            weightStatus || ...
            stringValue(record, {'request.status'}, "") ~= status || ...
            logicalValue(record, ...
            {'request.conclusion_allowed'}, true) || ...
            stringValue(record, {'request.study_purpose'}, "") ~= purpose
        error('PFCS:MirrorInitialCondition:Labels', ...
            'A terminal record violates strict exploratory labels.');
    end
    if isfield(record, 'run') && isstruct(record.run) && ...
            isscalar(record.run) && ~isempty(fieldnames(record.run))
        if stringValue(record.run, {'status'}, "") ~= status || ...
                logicalValue(record.run, ...
                {'conclusion_allowed'}, true) || ...
                stringValue(record.run, {'study_purpose'}, "") ~= purpose
            error('PFCS:MirrorInitialCondition:Labels', ...
                'A runner payload violates strict exploratory labels.');
        end
    end
    if isfield(record, 'metrics') && isstruct(record.metrics) && ...
            isscalar(record.metrics) && ...
            ~isempty(fieldnames(record.metrics))
        if stringValue(record.metrics, {'status'}, "") ~= status || ...
                logicalValue(record.metrics, ...
                {'conclusion_allowed'}, true) || ...
                stringValue(record.metrics, ...
                {'study_purpose'}, "") ~= purpose
            error('PFCS:MirrorInitialCondition:Labels', ...
                'A metrics payload violates strict exploratory labels.');
        end
    end
end
end

function validateSeedGrid(plan, seeds)
if height(plan) ~= 3 || numel(seeds) ~= 3 || ...
        ~isequal(plan.random_seed(:).', seeds(:).') || ...
        numel(unique(plan.random_seed)) ~= 3 || ...
        ~isequal(plan.mirror_id, "MIRROR-" + compose("%04d", (1:3).'))
    error('PFCS:MirrorInitialCondition:SeedGrid', ...
        'The plan must contain the three frozen seeds exactly once.');
end
end

function validatePathAndDuration(catalog, plan, rightBaseline, speedMps)
expectedLength = 40.0 + 5.2 * pi / 2.0;
expectedDuration = max(20.0, (expectedLength - 2.0) / speedMps + 8.0);
segments = catalog.path.segments;
geometryKey = canonicalPathGeometry(catalog.path);
geometryOk = catalog.id == "turn_right_R52" && ...
    catalog.library_name == "turn_right" && ...
    catalog.path.nSegments == 3 && numel(segments) == 3 && ...
    string(segments(1).type) == "line" && ...
    string(segments(2).type) == "arc" && ...
    string(segments(3).type) == "line" && ...
    abs(segments(1).length - 20.0) <= 1.0e-12 && ...
    abs(segments(2).length - 5.2 * pi / 2.0) <= 1.0e-12 && ...
    abs(segments(2).kappa + 1.0 / 5.2) <= 1.0e-12 && ...
    abs(segments(3).length - 20.0) <= 1.0e-12 && ...
    abs(catalog.path.totalLength - expectedLength) <= 1.0e-12 && ...
    catalog.validation.pass;
durationOk = all(abs(plan.requested_duration_s - expectedDuration) <= ...
    1.0e-12) && all(abs(rightBaseline.requested_duration_s - ...
    expectedDuration) <= 1.0e-12);
keyOk = catalog.geometry_key == geometryKey && ...
    all(plan.path_geometry_key == geometryKey) && ...
    all(rightBaseline.path_geometry_key == geometryKey);
if ~geometryOk || ~durationOk || ~keyOk
    error('PFCS:MirrorInitialCondition:PathDuration', ...
        'Path geometry or tEnd differs from the immutable source.');
end
end

function validateSingleIntervention(plan, rightBaseline, leftBaseline, ...
        constants)
if height(plan) ~= height(rightBaseline) || ...
        ~isequal(plan.source_positive_ey_execution_id, ...
        rightBaseline.execution_id) || ...
        ~isequal(plan.source_left_execution_id, ...
        leftBaseline.execution_id) || ...
        ~isequal(plan.random_seed, rightBaseline.random_seed)
    error('PFCS:MirrorInitialCondition:InterventionLinks', ...
        'Source/intervention links do not align by seed.');
end
sameFields = ...
    all(plan.path_id == rightBaseline.path_id) && ...
    all(plan.path_geometry_key == rightBaseline.path_geometry_key) && ...
    all(abs(plan.speed_mps - rightBaseline.speed_mps) <= 1.0e-12) && ...
    all(plan.load_id == rightBaseline.load_id) && ...
    all(plan.sensor_profile_id == rightBaseline.sensor_profile_id) && ...
    all(abs(plan.rho_calpha - rightBaseline.rho_calpha) <= 1.0e-12) && ...
    all(abs(plan.epsi0_rad - rightBaseline.epsi0_rad) <= 1.0e-12) && ...
    all(abs(plan.requested_duration_s - ...
    rightBaseline.requested_duration_s) <= 1.0e-12);
eyOnly = all(abs(rightBaseline.ey0_m - ...
    constants.reference_ey0_m) <= 1.0e-12) && ...
    all(abs(plan.ey0_m - constants.mirrored_ey0_m) <= 1.0e-12) && ...
    abs(constants.mirrored_ey0_m + constants.reference_ey0_m) <= ...
    1.0e-12;
newKeys = all(plan.execution_key ~= rightBaseline.execution_key) && ...
    all(plan.sensor_pairing_key ~= rightBaseline.sensor_pairing_key) && ...
    numel(unique(plan.execution_key)) == 3 && ...
    numel(unique(plan.intervention_pair_id)) == 3;
expectedExecutionKeys = strings(height(plan), 1);
expectedPairingKeys = strings(height(plan), 1);
for i = 1:height(plan)
    expectedExecutionKeys(i) = canonicalMirrorExecutionKey( ...
        plan.path_geometry_key(i), constants, plan.random_seed(i), ...
        plan.requested_duration_s(i), true);
    expectedPairingKeys(i) = canonicalMirrorExecutionKey( ...
        plan.path_geometry_key(i), constants, plan.random_seed(i), ...
        plan.requested_duration_s(i), false);
end
newKeys = newKeys && isequal(plan.execution_key, ...
    expectedExecutionKeys) && isequal(plan.sensor_pairing_key, ...
    expectedPairingKeys) && isequal(plan.intervention_pair_id, ...
    "ICPAIR-" + compose("%.0f", plan.random_seed));
if ~sameFields || ~eyOnly || ~newKeys
    error('PFCS:MirrorInitialCondition:SingleIntervention', ...
        'The mirrored plan changes more than the sign of ey0.');
end
end

function validateActualInitialTruth(records, ledger, path, constants)
completed = ledger.ledger_status == "COMPLETED";
if ~any(completed)
    error('PFCS:MirrorInitialCondition:NoTruthEvidence', ...
        'No completed run is available for actual Truth reconstruction.');
end
q0 = reference_path_eval(path, 2.0);
for i = find(completed).'
    run = records{i}.run;
    truth = run.logs.truth.named;
    if isempty(truth.X) || isempty(truth.Y) || isempty(truth.psi)
        error('PFCS:MirrorInitialCondition:InitialTruth', ...
            'A completed record has no initial Truth sample.');
    end
    lever = numericValue(run, ...
        {'meta.initialization.actual_cg_to_control_point_m'}, NaN);
    xc = truth.X(1) + lever * cos(truth.psi(1));
    yc = truth.Y(1) + lever * sin(truth.psi(1));
    actualEy = -(xc - q0.X) * sin(q0.psi) + ...
        (yc - q0.Y) * cos(q0.psi);
    actualEpsi = atan2(sin(truth.psi(1) - q0.psi), ...
        cos(truth.psi(1) - q0.psi));
    validateInitialErrorValues(actualEy, actualEpsi, constants);
    requestedEy = numericValue(run, ...
        {'meta.initialization.requested_ey_m', ...
        'config.initial_errors.ey'}, NaN);
    requestedEpsi = numericValue(run, ...
        {'meta.initialization.requested_epsi_rad', ...
        'config.initial_errors.ePsi'}, NaN);
    validateInitialErrorValues(requestedEy, requestedEpsi, constants);
end
end

function validateInitialErrorValues(actualEy, actualEpsi, constants)
if ~isfinite(actualEy) || ~isfinite(actualEpsi) || ...
        abs(actualEy - constants.mirrored_ey0_m) > ...
        constants.initial_error_tolerance || ...
        abs(actualEpsi - constants.epsi0_rad) > ...
        constants.initial_error_tolerance
    error('PFCS:MirrorInitialCondition:InitialTruth', ...
        'Recovered initial Truth errors differ from the frozen request.');
end
end

function validateSemanticIdentity(plan, rightBaseline, config, records, ...
        ledger, declaration)
controller = config.controller;
currentConfig = captureSemanticConfiguration(plan.sensor_profile_id(1));
currentCode = fileSnapshots(declaration.current_code_snapshot.path);
sourceOk = ...
    all(rightBaseline.controller_weight_status == ...
    string(controller.weight_status)) && ...
    all(rightBaseline.controller_solver_profile_id == ...
    string(controller.solver_profile_id)) && ...
    all(rightBaseline.controller_runtime_profile_id == ...
    string(controller.runtime_profile_id)) && ...
    all(abs(rightBaseline.kappa_front_per_rad - ...
    config.plant.kappa_front_per_rad) <= 1.0e-12) && ...
    all(abs(rightBaseline.kappa_rear_per_rad - ...
    config.plant.kappa_rear_per_rad) <= 1.0e-12);
planOk = all(plan.controller_weight_status == ...
    string(controller.weight_status)) && ...
    all(plan.sensor_profile_id == string(config.sensor.profile)) && ...
    all(abs(plan.rho_calpha - 1.0) <= 1.0e-12);
limitationOk = ...
    ~declaration.limitations.historical_code_identity_proven && ...
    ~declaration.limitations.historical_noise_sequence_identity_proven && ...
    ~declaration.limitations.sensor_logs_expected_bitwise_equal;
if ~sourceOk || ~planOk || ~limitationOk || ...
        ~isequaln(config, currentConfig) || ...
        ~isequaln(declaration.current_code_snapshot, currentCode) || ...
        string(controller.weight_status) ~= "PROPOSED_INITIAL"
    error('PFCS:MirrorInitialCondition:SemanticIdentity', ...
        'Frozen controller, sensor or Plant semantics do not match.');
end
if isempty(ledger)
    return
end
for i = find(ledger.ledger_status == "COMPLETED").'
    run = records{i}.run;
    runOk = ...
        stringValue(run, {'meta.profile_ids.solver'}, "") == ...
        string(controller.solver_profile_id) && ...
        stringValue(run, {'meta.profile_ids.runtime'}, "") == ...
        string(controller.runtime_profile_id) && ...
        stringValue(run, {'meta.sensor_summary.profile_id'}, "") == ...
        string(config.sensor.profile) && ...
        stringValue(run, {'meta.controller_summary.weight_status'}, "") == ...
        "PROPOSED_INITIAL" && ...
        isequaln(run.meta.controller_summary.weights, ...
        controller.weights) && ...
        max(abs(run.meta.plant_summary.normalized_calpha_per_fz(:).' - ...
        [config.plant.kappa_front_per_rad, ...
        config.plant.kappa_front_per_rad, ...
        config.plant.kappa_rear_per_rad, ...
        config.plant.kappa_rear_per_rad])) <= 1.0e-12;
    if ~runOk
        error('PFCS:MirrorInitialCondition:SemanticIdentity', ...
            'A completed run payload differs from frozen semantics.');
    end
end
end

function validateMetricReproduction(records, ledger, policy, tolerance)
completed = ledger.ledger_status == "COMPLETED";
if ~any(completed)
    error('PFCS:MirrorInitialCondition:NoMetricEvidence', ...
        'No completed run is available for metric reproduction.');
end
for i = find(completed).'
    stored = records{i}.metrics;
    validateCurrentMetricSchema(stored);
    rebuilt = pfcs_metrics(records{i}.run, policy);
    validateCurrentMetricSchema(rebuilt);
    storedRmse = numericValue(stored, ...
        {'tracking_true_ey_rmse_m'}, NaN);
    rebuiltRmse = numericValue(rebuilt, ...
        {'tracking_true_ey_rmse_m'}, NaN);
    series = pfcs_performance_series(records{i}.run, rebuilt);
    directRmse = sqrt(mean(series.controller.ey_truth_m .^ 2));
    same = isfinite(storedRmse) && isfinite(rebuiltRmse) && ...
        isfinite(directRmse) && ...
        abs(storedRmse - rebuiltRmse) <= tolerance && ...
        abs(storedRmse - directRmse) <= tolerance && ...
        abs(storedRmse - ledger.tracking_true_ey_rmse_m(i)) <= ...
        tolerance && ...
        stringValue(stored, {'outcome_status'}, "") == ...
        stringValue(rebuilt, {'outcome_status'}, "") && ...
        logicalValue(stored, {'path_completed'}, false) == ...
        logicalValue(rebuilt, {'path_completed'}, false);
    if ~same
        error('PFCS:MirrorInitialCondition:MetricReproduction', ...
            'Stored supported PFCS Truth metrics are not reproducible.');
    end
end
end

function validateReadableMetricSchema(metrics)
try
    schema = pfcs_metrics_schema_info(metrics);
catch cause
    error('PFCS:MirrorInitialCondition:MetricSchema', ...
        'The stored metric shape is not supported: %s', cause.message);
end
if ~schema.read_compatible
    error('PFCS:MirrorInitialCondition:MetricSchema', ...
        'The stored metric shape is not read-compatible.');
end
end

function validateCurrentMetricSchema(metrics)
try
    schema = pfcs_metrics_schema_info(metrics);
catch cause
    error('PFCS:MirrorInitialCondition:MetricSchema', ...
        'The new metric shape is invalid: %s', cause.message);
end
if ~schema.write_allowed
    error('PFCS:MirrorInitialCondition:MetricSchema', ...
        'New metrics must use the current 299-field PFCS_METRICS_V3 shape.');
end
end

function validateTerminalEvidence(plan, ledger, records)
if height(plan) ~= 3 || height(ledger) ~= 3 || numel(records) ~= 3 || ...
        any(~ismember(ledger.ledger_status, ["COMPLETED", "FAILED"]))
    error('PFCS:MirrorInitialCondition:TerminalEvidence', ...
        'Exactly three terminal ledger rows and records are required.');
end
for i = 1:3
    record = records{i};
    if isempty(record) || ...
            stringValue(record, {'schema_version'}, "") ~= ...
            "FIXED_MPC_MIRROR_IC_RECORD_V2" || ...
            stringValue(record, {'ledger_status'}, "") ~= ...
            ledger.ledger_status(i) || ...
            ~isfield(record, 'ledger_row') || ...
            height(record.ledger_row) ~= 1 || ...
            record.ledger_row.execution_key ~= ledger.execution_key(i)
        error('PFCS:MirrorInitialCondition:TerminalEvidence', ...
            'A terminal record is missing or inconsistent.');
    end
    if ledger.ledger_status(i) == "FAILED" && ...
            strlength(ledger.error_identifier(i)) == 0 && ...
            strlength(ledger.failure_primary_reason(i)) == 0
        error('PFCS:MirrorInitialCondition:FailureRetention', ...
            'A failed record lacks its failure reason.');
    end
end
end

function validateSixSourceFiles(before, after, declaration)
expectedIds = ["EXEC-0040"; "EXEC-0041"; "EXEC-0042"; ...
    "EXEC-0061"; "EXEC-0062"; "EXEC-0063"];
beforeNames = strings(height(before), 1);
for i = 1:height(before)
    [~, beforeNames(i)] = fileparts(before.path(i));
end
if height(before) ~= 6 || ~isequal(beforeNames, expectedIds) || ...
        ~isequal(declaration.source_files, before.path)
    error('PFCS:MirrorInitialCondition:SourceSet', ...
        'The immutable source set must be exactly six declared MAT files.');
end
validateSourceSnapshots(before, after);
end

function validateFrozenDecisionClassifier(decision, leftBaseline, ...
        rightBaseline, ledger, verdict)
validateDecisionRule(decision);
exactLeft = [min(leftBaseline.tracking_true_ey_rmse_m), ...
    max(leftBaseline.tracking_true_ey_rmse_m)];
exactRight = [min(rightBaseline.tracking_true_ey_rmse_m), ...
    max(rightBaseline.tracking_true_ey_rmse_m)];
if ~isequal(decision.source_left_exact_interval_m, exactLeft) || ...
        ~isequal(decision.source_right_exact_interval_m, exactRight)
    error('PFCS:MirrorInitialCondition:DecisionMetadata', ...
        'Reporting-only source intervals do not match source records.');
end

boundaryVerdict = classifyValues([0.2835; 0.3000; 0.3257], ...
    true(3, 1), decision);
outsideVerdict = classifyValues([0.3000; 0.3100; 0.3258], ...
    true(3, 1), decision);
rightVerdict = classifyValues( ...
    rightBaseline.tracking_true_ey_rmse_m, true(3, 1), decision);
failureVerdict = classifyValues([0.3000; 0.3100; 0.3200], ...
    [true; false; true], decision);
nanVerdict = classifyValues([0.3000; NaN; 0.3200], ...
    [true; true; true], decision);
if boundaryVerdict.label ~= decision.confirmed_label || ...
        outsideVerdict.label ~= decision.not_confirmed_label || ...
        rightVerdict.label ~= decision.not_confirmed_label || ...
        failureVerdict.label ~= decision.inconclusive_label || ...
        nanVerdict.label ~= decision.inconclusive_label
    error('PFCS:MirrorInitialCondition:DecisionSynthetic', ...
        'The frozen classifier failed a synthetic boundary/failure case.');
end
expected = applyDecisionRule(ledger, decision);
if ~isequaln(verdict, expected)
    error('PFCS:MirrorInitialCondition:DecisionVerdict', ...
        'The saved verdict was not produced by the frozen classifier.');
end
end

function validateDecisionRule(decision)
expected = [0.2835, 0.3257];
valid = stringValue(decision, {'schema_version'}, "") == ...
    "MIRROR_IC_DECISION_V2" && ...
    stringValue(decision, {'rule_id'}, "") == ...
    "MIRROR_IC_USER_INTERVAL_INCLUSIVE_V2" && ...
    isequal(decision.primary_interval_m, expected) && ...
    decision.lower_bound_inclusive && decision.upper_bound_inclusive && ...
    decision.primary_interval_source == "USER_FROZEN" && ...
    decision.all_three_seeds_required && ...
    decision.source_intervals_are_reporting_only && ...
    ~decision.conclusion_allowed;
if ~valid
    error('PFCS:MirrorInitialCondition:DecisionRule', ...
        'The user-frozen inclusive decision rule changed.');
end
end

function [passed, detail] = evaluateCheck(functionHandle)
try
    functionHandle();
    passed = true;
    detail = "PASS";
catch err
    passed = false;
    detail = string(err.identifier) + ": " + string(err.message);
end
end

function tf = rejects(functionHandle)
tf = false;
try
    functionHandle();
catch
    tf = true;
end
end

% -------------------------------------------------------------------------
function plotStatus = generateComparisonPlot(leftBaseline, rightBaseline, ...
        ledger, decision, labels, filePath, writeGuard)
success = false;
try
    fig = figure('Visible', 'off', 'Color', 'w', ...
        'Position', [80, 60, 1200, 720]);
    cleanup = onCleanup(@() closeIfValid(fig));
    hold on
    groups = {rightBaseline.tracking_true_ey_rmse_m, ...
        leftBaseline.tracking_true_ey_rmse_m, ...
        ledger.tracking_true_ey_rmse_m};
    colors = [0.85, 0.33, 0.10; 0.00, 0.45, 0.74; 0.47, 0.67, 0.19];
    for i = 1:3
        values = groups{i};
        values = values(isfinite(values));
        if ~isempty(values)
            plot(i * ones(size(values)), values, 'o', ...
                'MarkerSize', 9, 'MarkerFaceColor', colors(i, :), ...
                'MarkerEdgeColor', 'k');
        end
    end
    patch([0.5, 3.5, 3.5, 0.5], ...
        [decision.primary_interval_m(1), ...
        decision.primary_interval_m(1), ...
        decision.primary_interval_m(2), ...
        decision.primary_interval_m(2)], ...
        [0.00, 0.45, 0.74], 'FaceAlpha', 0.12, ...
        'EdgeColor', 'none');
    yline(decision.source_left_exact_interval_m(1), ':', ...
        'source-left exact min (report only)');
    yline(decision.source_left_exact_interval_m(2), ':', ...
        'source-left exact max (report only)');
    xlim([0.5, 3.5]);
    xticks(1:3);
    xticklabels({'right,+0.4 source', 'left,+0.4 source', ...
        'right,-0.4 mirror'});
    ylabel('Truth e_y RMSE [m]');
    title(["Fixed-MPC mirrored initial condition"; ...
        labels.status + ...
        " | PROPOSED_INITIAL | conclusion\_allowed=false"]);
    grid on
    atomicExportFigure(fig, filePath, writeGuard);
    success = true;
    detail = "PASS";
    clear cleanup
    closeIfValid(fig);
catch err
    detail = string(err.identifier) + ": " + string(err.message);
end
plotStatus = table(success, detail);
end

function lines = buildReportLines(declaration, ledger, verdict, checks, ...
        antiChecks, plotStatus, outputDir)
d = declaration.decision;
lines = [ ...
    "Fixed-MPC 镜像初值验证"; ...
    "status=" + declaration.status; ...
    "conclusion_allowed=false"; ...
    "study_purpose=" + declaration.study_purpose; ...
    "controller_weight_status=" + ...
        declaration.controller_weight_status; ...
    "output_directory=" + string(outputDir); ...
    ""; ...
    "唯一干预：turn_right_R52 的 ey0 从 +0.4 m 改为 -0.4 m。"; ...
    "固定项：vx=2 m/s、empty、SENS-DELAYED、rho=1、epsi0=0、" + ...
        "路径几何、tEnd 与三个种子。"; ...
    "主指标：新生成使用 PFCS_METRICS_V3；历史 V2 仅只读兼容，" + ...
        "不得续跑或进入本次判定。"; ...
    "主判据（闭区间）：三个合格种子均位于 [0.2835,0.3257] m。"; ...
    "来源左转精确区间（仅报告）=[" + ...
        string(sprintf('%.15f', d.source_left_exact_interval_m(1))) + ...
        "," + string(sprintf('%.15f', ...
        d.source_left_exact_interval_m(2))) + "] m"; ...
    "来源右转精确区间（仅报告）=[" + ...
        string(sprintf('%.15f', d.source_right_exact_interval_m(1))) + ...
        "," + string(sprintf('%.15f', ...
        d.source_right_exact_interval_m(2))) + "] m"; ...
    "历史代码逐字节同一性可证明=false（来源记录未保存完整代码哈希）"; ...
    "历史原始噪声序列同一性可证明=false；不要求传感器日志逐点相等"; ...
    ""; ...
    "逐种子终态"];
for i = 1:height(ledger)
    lines(end + 1) = string(sprintf([ ...
        '%s seed %.0f source=%s status=%s outcome=%s ' ...
        'Truth_RMSE=%.9f m path_completed=%d failure=%d'], ...
        ledger.mirror_id(i), ledger.random_seed(i), ...
        ledger.source_positive_ey_execution_id(i), ...
        ledger.ledger_status(i), ledger.outcome_status(i), ...
        ledger.tracking_true_ey_rmse_m(i), ...
        ledger.path_completed(i), ledger.result_failure(i))); %#ok<AGROW>
end
lines = [lines; ""; ...
    "verdict=" + verdict.label; ...
    "confirmed=" + string(verdict.confirmed); ...
    "reason=" + verdict.reason; ...
    "eligible_count=" + string(verdict.eligible_count) + "/3"; ...
    "MIR_checks_passed=" + string(sum(checks.passed)) + "/10"; ...
    "deliberate_breaks_rejected=" + ...
        string(sum(antiChecks.rejected_deliberate_break)) + "/10"; ...
    "plot_success=" + string(plotStatus.success); ...
    ""; ...
    "解释限制：该结果始终是 DIAGNOSTIC_ONLY，不得直接形成正式性能结论。"];
end

% -------------------------------------------------------------------------
function snapshots = fileSnapshots(paths)
paths = string(paths(:));
n = numel(paths);
bytes = zeros(n, 1);
modifiedDatenum = zeros(n, 1);
sha256 = strings(n, 1);
for i = 1:n
    info = dir(paths(i));
    if isempty(info)
        error('PFCS:MirrorInitialCondition:MissingSourceFile', ...
            'Missing file: %s', paths(i));
    end
    bytes(i) = info.bytes;
    modifiedDatenum(i) = info.datenum;
    sha256(i) = fileSha256(paths(i));
end
path = paths;
snapshots = table(path, bytes, modifiedDatenum, sha256, ...
    'VariableNames', {'path', 'bytes', 'modified_datenum', 'sha256'});
end

function digestText = fileSha256(path)
messageDigest = java.security.MessageDigest.getInstance('SHA-256');
fid = fopen(path, 'r');
if fid < 0
    error('PFCS:MirrorInitialCondition:HashOpen', ...
        'Cannot open %s for hashing.', path);
end
cleanup = onCleanup(@() fcloseIfOpen(fid));
while ~feof(fid)
    data = fread(fid, 1024 * 1024, '*uint8');
    if ~isempty(data)
        messageDigest.update(int8(data));
    end
end
digest = typecast(messageDigest.digest(), 'uint8');
digestText = lower(string(reshape(dec2hex(digest, 2).', 1, [])));
clear cleanup
fcloseIfOpen(fid);
end

function validateSourceSnapshots(before, after)
if height(before) ~= height(after) || ...
        any(before.path ~= after.path) || ...
        any(before.bytes ~= after.bytes) || ...
        any(before.modified_datenum ~= after.modified_datenum) || ...
        any(before.sha256 ~= after.sha256)
    error('PFCS:MirrorInitialCondition:SourceMutation', ...
        'An immutable source MAT changed during the mirror study.');
end
end

function key = canonicalPathGeometry(path)
parts = strings(path.nSegments + 2, 1);
parts(1) = string(sprintf('start=%.17g,%.17g,%.17g', ...
    path.startPose));
for i = 1:path.nSegments
    segment = path.segments(i);
    parts(i + 1) = string(sprintf('%s:%.17g:%.17g', ...
        char(segment.type), segment.length, segment.kappa));
end
parts(end) = string(sprintf('end=%.17g,%.17g,%.17g', path.endPose));
key = strjoin(parts, ";");
end

function tf = isReturnedRunnerFailure(run)
tf = isstruct(run) && isscalar(run) && ...
    isfield(run, 'execution_status') && ...
    strcmpi(string(run.execution_status), "FAILED");
end

function metrics = minimalReturnedFailureMetrics(run, labels)
reason = stringValue(run, {'termination.logical_reason'}, ...
    "RUNNER_RETURNED_FAILED");
metrics.schema_version = "PFCS_MIRROR_FAILURE_MINIMAL_V1";
metrics.status = labels.status;
metrics.conclusion_allowed = labels.conclusion_allowed;
metrics.study_purpose = labels.study_purpose;
metrics.run_status = "FAILED";
metrics.outcome_status = "FAILURE";
metrics.result_failure = true;
metrics.failure_primary_reason = reason;
metrics.path_completed = false;
end

function info = returnedFailureInfo(run)
reason = stringValue(run, {'termination.logical_reason'}, ...
    "RUNNER_RETURNED_FAILED");
info.identifier = "PFCS:FixedMpcRunner:ReturnedFailure";
info.message = reason;
info.logical_reason = reason;
if isfield(run, 'exception')
    info.runner_exception = run.exception;
    info.identifier = stringValue(run, {'exception.identifier'}, ...
        info.identifier);
    info.message = stringValue(run, {'exception.message'}, info.message);
end
end

function info = exceptionInfo(err)
info.identifier = string(err.identifier);
info.message = string(err.message);
info.stack = err.stack;
info.cause_count = numel(err.cause);
info.cause_messages = strings(numel(err.cause), 1);
for i = 1:numel(err.cause)
    info.cause_messages(i) = string(err.cause{i}.message);
end
end

function value = numericValue(s, paths, defaultValue)
value = nestedValue(s, paths, defaultValue);
if ~(isnumeric(value) && isreal(value) && isscalar(value) && ...
        isfinite(value))
    value = defaultValue;
else
    value = double(value);
end
end

function value = logicalValue(s, paths, defaultValue)
value = nestedValue(s, paths, defaultValue);
if islogical(value) && isscalar(value)
    value = logical(value);
elseif isnumeric(value) && isreal(value) && isscalar(value) && ...
        isfinite(value) && ismember(value, [0, 1])
    value = logical(value);
else
    value = logical(defaultValue);
end
end

function value = stringValue(s, paths, defaultValue)
value = nestedValue(s, paths, defaultValue);
if ischar(value) || (isstring(value) && isscalar(value))
    value = string(value);
else
    value = string(defaultValue);
end
end

function value = nestedValue(s, paths, defaultValue)
value = defaultValue;
if ~isstruct(s) || ~isscalar(s)
    return
end
for i = 1:numel(paths)
    parts = split(string(paths{i}), ".");
    candidate = s;
    found = true;
    for j = 1:numel(parts)
        name = char(parts(j));
        if ~isstruct(candidate) || ~isscalar(candidate) || ...
                ~isfield(candidate, name)
            found = false;
            break
        end
        candidate = candidate.(name);
    end
    if found
        value = candidate;
        return
    end
end
end

function requireFiles(paths)
for i = 1:numel(paths)
    if ~isfile(paths{i})
        error('PFCS:MirrorInitialCondition:MissingFile', ...
            'Required file is missing: %s', paths{i});
    end
end
end

function outputDir = resolveResumeDirectory(resumeDir, rootDir)
candidate = char(resumeDir);
if isfolder(candidate)
    outputDir = candidate;
    return
end
candidate = fullfile(rootDir, candidate);
if isfolder(candidate)
    outputDir = candidate;
    return
end
error('PFCS:MirrorInitialCondition:MissingResumeDirectory', ...
    'The requested resume directory does not exist: %s', resumeDir);
end

function outputDir = uniqueRunDirectory(root)
if ~isfolder(root)
    mkdir(root);
end
stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
outputDir = fullfile(root, ['run_' stamp]);
suffix = 0;
while isfolder(outputDir)
    suffix = suffix + 1;
    outputDir = fullfile(root, sprintf('run_%s_%02d', stamp, suffix));
end
end

function value = timestampNow()
value = string(datetime('now', 'TimeZone', 'UTC', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss.SSSXXX'));
end

function safeResetRunner()
try
    fixed_mpc_scenario_runner("reset");
catch
end
end

function closeIfValid(fig)
if isgraphics(fig)
    close(fig);
end
end

% -------------------------------------------------------------------------
function atomicSaveStruct(filePath, values, useV73, writeGuard)
assertGuardedWrite(filePath, writeGuard);
folder = fileparts(filePath);
if ~isfolder(folder)
    assertGuardedWrite(folder, writeGuard);
    mkdir(folder);
end
temporaryFile = [tempname(folder), '.mat'];
assertGuardedWrite(temporaryFile, writeGuard);
cleanup = onCleanup(@() deleteIfPresent(temporaryFile, writeGuard));
if useV73
    save(temporaryFile, '-struct', 'values', '-v7.3');
else
    save(temporaryFile, '-struct', 'values');
end
forceMove(temporaryFile, filePath, writeGuard);
clear cleanup
end

function atomicWriteTable(filePath, value, writeGuard)
assertGuardedWrite(filePath, writeGuard);
folder = fileparts(filePath);
if ~isfolder(folder)
    assertGuardedWrite(folder, writeGuard);
    mkdir(folder);
end
temporaryFile = [tempname(folder), '.csv'];
assertGuardedWrite(temporaryFile, writeGuard);
cleanup = onCleanup(@() deleteIfPresent(temporaryFile, writeGuard));
writetable(value, temporaryFile);
forceMove(temporaryFile, filePath, writeGuard);
clear cleanup
end

function atomicWriteLines(filePath, lines, writeGuard)
assertGuardedWrite(filePath, writeGuard);
folder = fileparts(filePath);
if ~isfolder(folder)
    assertGuardedWrite(folder, writeGuard);
    mkdir(folder);
end
temporaryFile = [tempname(folder), '.txt'];
assertGuardedWrite(temporaryFile, writeGuard);
cleanupFile = onCleanup(@() deleteIfPresent(temporaryFile, writeGuard));
fid = fopen(temporaryFile, 'w', 'n', 'UTF-8');
if fid < 0
    error('PFCS:MirrorInitialCondition:WriteText', ...
        'Cannot open temporary text file: %s', temporaryFile);
end
cleanupFid = onCleanup(@() fcloseIfOpen(fid));
for i = 1:numel(lines)
    fprintf(fid, '%s\n', char(lines(i)));
end
fclose(fid);
clear cleanupFid
forceMove(temporaryFile, filePath, writeGuard);
clear cleanupFile
end

function atomicExportFigure(fig, filePath, writeGuard)
assertGuardedWrite(filePath, writeGuard);
folder = fileparts(filePath);
temporaryFile = [tempname(folder), '.png'];
assertGuardedWrite(temporaryFile, writeGuard);
cleanup = onCleanup(@() deleteIfPresent(temporaryFile, writeGuard));
exportgraphics(fig, temporaryFile, 'Resolution', 180);
forceMove(temporaryFile, filePath, writeGuard);
clear cleanup
end

function forceMove(source, destination, writeGuard)
assertGuardedWrite(source, writeGuard);
assertGuardedWrite(destination, writeGuard);
[ok, message] = movefile(source, destination, 'f');
if ~ok
    error('PFCS:MirrorInitialCondition:AtomicMove', ...
        'Cannot commit %s: %s', destination, message);
end
end

function deleteIfPresent(pathValue, writeGuard)
if isfile(pathValue)
    assertGuardedWrite(pathValue, writeGuard);
    delete(pathValue);
end
end

function assertGuardedWrite(targetPath, writeGuard)
pfcs_result_lifecycle("assert_writable", writeGuard.allowed_root, ...
    writeGuard.run_directory, writeGuard.lease, targetPath);
end

function fcloseIfOpen(fid)
if fid > 0
    try
        fclose(fid);
    catch
    end
end
end
