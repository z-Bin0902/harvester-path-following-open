function report = run_fixed_mpc_post_freeze_replay()
%RUN_FIXED_MPC_POST_FREEZE_REPLAY Replay the nine DELAYED cases after freeze.
%
% This is the reporting tail of the weight-tuning protocol. It re-runs the
% nine predeclared SENS-DELAYED representative scenarios with the frozen
% controller weights and compares them point by point against the immutable
% pre-tuning characterization records.
%
%   status             = TUNING_SET
%   dataset_role       = TUNING_SET
%   study_purpose      = FIXED_MPC_WEIGHT_TUNING
%   conclusion_allowed = false
%   replay_role        = POST_FREEZE_VERIFICATION_NOT_SELECTION_INPUT
%
% The weights are ALREADY frozen. Nothing produced here may be used to
% select, revise or justify a different weight set; that would be selection
% on the verification set. This function never edits any source file.
%
% Predeclared checks and their deliberate in-memory breaks:
%   RPL-01  the plan is the frozen freeze-request replay plan, verbatim:
%           nine rows, all SENS-DELAYED, first master seed, ey0 = +0.4 m;
%           break: delete one planned row.
%   RPL-02  controller_config is FROZEN_AFTER_TUNING_SET and its live
%           fingerprint reproduces all four freeze-request hashes;
%           break: perturb one active weight before hashing.
%   RPL-03  every scenario yields a terminal record; completed runs must
%           show path completion, valid Plant, 100% QP success and zero
%           fallback, and failures are retained rather than dropped;
%           break: mark one row as non-terminal.
%   RPL-04  an independent Truth rebuild reproduces the stored supported
%           PFCS e_y RMSE within 1e-10; newly generated metrics use V3;
%           break: add 0.1 m to one rebuilt Truth sample.
%   RPL-05  the rebuilt scenario geometry matches the frozen plan geometry
%           key exactly;
%           break: replace one path with the opposite turn direction.
%   RPL-06  the nine historical pre-tuning MAT files and the frozen tuning
%           evidence remain byte-identical;
%           break: replace one expected SHA-256.
%   RPL-07  every artifact layer carries the TUNING_SET labels and the
%           non-selection replay role;
%           break: set one conclusion_allowed true.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
addpath(rootDir, srcDir);

artifactStatus = "TUNING_SET";
datasetRole = "TUNING_SET";
studyPurpose = "FIXED_MPC_WEIGHT_TUNING";
replayRole = "POST_FREEZE_VERIFICATION_NOT_SELECTION_INPUT";
conclusionAllowed = false;
phase = "POST_FREEZE_REPLAY";
rebuildTolerance = 1.0e-10;
metricsWriteSchema = "PFCS_METRICS_V3";

ccfg = controller_config();
if string(ccfg.meta.weight_status) ~= "FROZEN_AFTER_TUNING_SET"
    error('PFCS:PostFreezeReplay:NotFrozen', ...
        ['controller_config must be FROZEN_AFTER_TUNING_SET before the ' ...
         'post-freeze replay; it reports %s.'], ...
        string(ccfg.meta.weight_status));
end
tuningDir = fullfile(rootDir, char(ccfg.meta.frozen_evidence_dir));
if ~isfolder(tuningDir)
    error('PFCS:PostFreezeReplay:MissingTuningEvidence', ...
        'The frozen tuning evidence directory is missing: %s', tuningDir);
end
freezeRequest = loadFreezeRequest(tuningDir);
fingerprint = pfcs_controller_config_fingerprint(ccfg);
validateFrozenIdentity(ccfg, fingerprint, freezeRequest);
controllerProfile = buildControllerProfile(ccfg, fingerprint);

plan = normalizePlan(freezeRequest.post_freeze_replay_plan);
validatePlan(plan, freezeRequest);
policy = declaredMetricPolicy();

historicalFiles = unique(plan.historical_delayed_run_file, 'stable');
sourceFiles = [historicalFiles; ...
    string(fullfile(tuningDir, 'selected_weights_freeze_request.mat')); ...
    string(fullfile(tuningDir, 'ledger.csv'))];
sourceBefore = fileSnapshots(sourceFiles);

outputRoot = fullfile(rootDir, 'results', ...
    'fixed_mpc_post_freeze_replay');
if ~isfolder(outputRoot)
    mkdir(outputRoot);
end
outputDir = uniqueRunDirectory(outputRoot);
lifecycleIdentity = buildLifecycleIdentity(artifactStatus, datasetRole, ...
    studyPurpose, replayRole, plan, policy, controllerProfile, ...
    metricsWriteSchema);
[~, lifecycleLease] = pfcs_result_lifecycle("create", outputRoot, ...
    outputDir, lifecycleIdentity);
lifecycleCleanup = onCleanup(@() safeReleaseLifecycle(outputRoot, ...
    outputDir, lifecycleLease));
writeGuard.allowed_root = outputRoot;
writeGuard.run_directory = outputDir;
writeGuard.lease = lifecycleLease;
runDir = fullfile(outputDir, 'runs');
assertGuardedWrite(runDir, writeGuard);
mkdir(runDir);

predeclared = [ ...
    "Fixed-MPC post-freeze replay predeclaration"; ...
    "schema_version=FIXED_MPC_POST_FREEZE_REPLAY_V1"; ...
    "status=" + artifactStatus; ...
    "dataset_role=" + datasetRole; ...
    "study_purpose=" + studyPurpose; ...
    "conclusion_allowed=false"; ...
    "replay_role=" + replayRole; ...
    "replay_is_selection_input=false"; ...
    "weights_already_frozen=true"; ...
    "weight_status=" + string(ccfg.meta.weight_status); ...
    "frozen_tuning_set_id=" + string(ccfg.meta.frozen_tuning_set_id); ...
    "frozen_candidate_id=" + string(ccfg.meta.frozen_candidate_id); ...
    "weight_set_hash=" + string(fingerprint.weight_set_hash); ...
    "controller_config_hash=" + ...
        string(fingerprint.controller_config_hash); ...
    "nonweight_config_hash=" + ...
        string(fingerprint.nonweight_config_hash); ...
    "solver_profile_hash=" + string(fingerprint.solver_profile_hash); ...
    "scenario_count=" + string(height(plan)); ...
    "comparison_baseline=immutable pre-tuning characterization records " + ...
        "produced with the PROPOSED_INITIAL weights"; ...
    "failure_retention=true"; ...
    "wall_clock_semantics=INDICATIVE_ONLY_NOT_A_REALTIME_CLAIM"; ...
    "source_file_count=" + string(numel(sourceFiles)); ...
    "metrics_write_schema=" + metricsWriteSchema; ...
    "result_lifecycle_state=OPEN_UNTIL_FINAL_SEAL"];
writeText(fullfile(outputDir, 'predeclared_replay_plan.txt'), predeclared, ...
    writeGuard);
guardedWriteTable(plan, fullfile(outputDir, ...
    'predeclared_replay_plan.csv'), writeGuard);

runContextWeights = weightStruct(ccfg);

fixed_mpc_scenario_runner("reset");
cleanupRunner = onCleanup(@() safeResetRunner());

n = height(plan);
rows = repmat(emptyRow(), n, 1);
seriesByRow = cell(n, 1);
recordByRow = cell(n, 1);
for i = 1:n
    fprintf('[%d/%d] replay %s (%s @ %.2f m/s).\n', i, n, ...
        plan.scenario_id(i), plan.path_id(i), plan.speed_mps(i));
    rows(i) = seedRow(emptyRow(), plan(i, :), artifactStatus, ...
        datasetRole, studyPurpose, replayRole, conclusionAllowed);
    historical = loadHistoricalRecord(plan.historical_delayed_run_file(i));
    rows(i) = fillHistoricalColumns(rows(i), historical);

    scenarioPath = rebuildPath(plan.path_id(i));
    rows(i).geometry_key_match = ...
        canonicalPathGeometry(scenarioPath) == plan.path_geometry_key(i);

    context = struct( ...
        'tuning_set_id', string(ccfg.meta.frozen_tuning_set_id), ...
        'candidate_id', string(ccfg.meta.frozen_candidate_id), ...
        'phase', phase, ...
        'weights', runContextWeights);
    assertCurrentControllerProfile(controllerProfile, freezeRequest);
    wallTimer = tic;
    try
        run = fixed_mpc_scenario_runner(scenarioPath, plan.speed_mps(i), ...
            plan.load_id(i), plan.sensor_profile_id(i), ...
            plan.random_seed(i), struct('ey', plan.ey0_m(i), ...
            'ePsi', plan.epsi0_rad(i)), ...
            struct('rhoCalpha', plan.rho_calpha(i)), ...
            plan.requested_duration_s(i), context);
        rows(i).indicative_wall_clock_s = toc(wallTimer);
        returnedPolicy = assertReturnedControllerProfile(run, ...
            controllerProfile);
        rows(i).run_artifact_policy_status = string(returnedPolicy.status);
        if string(run.execution_status) ~= "COMPLETED"
            rows(i).ledger_status = "FAILED";
            rows(i).failure_note = string(run.execution_status) + ":" + ...
                string(run.termination.logical_reason);
        else
            metrics = pfcs_metrics(run, policy);
            validateCurrentMetricSchema(metrics);
            series = pfcs_performance_series(run, metrics);
            record = struct('status', artifactStatus, ...
                'dataset_role', datasetRole, ...
                'study_purpose', studyPurpose, ...
                'conclusion_allowed', conclusionAllowed, ...
                'replay_role', replayRole, ...
                'scenario_id', plan.scenario_id(i), ...
                'ledger_status', "COMPLETED", ...
                'run', run, 'metrics', metrics);
            guardedSaveStruct(fullfile(runDir, ...
                char(plan.scenario_id(i) + "_replay.mat")), ...
                struct('record', record), writeGuard);
            recordByRow{i} = record;
            seriesByRow{i} = series;
            rows(i) = fillTunedColumns(rows(i), metrics, series);
        end
    catch ME
        if isSystemicIntegrityError(ME)
            rethrow(ME);
        end
        rows(i).indicative_wall_clock_s = toc(wallTimer);
        rows(i).ledger_status = "FAILED";
        rows(i).failure_note = string(ME.identifier) + ":" + ...
            string(ME.message);
        fprintf(2, '[%d/%d] FAILED: %s\n', i, n, ME.message);
    end
    rows(i) = fillDeltaColumns(rows(i));
    fprintf('[%d/%d] %s pre=%.6f post=%.6f m (%+.2f%%).\n', i, n, ...
        rows(i).ledger_status, rows(i).pre_ey_rmse_m, ...
        rows(i).post_ey_rmse_m, rows(i).ey_rmse_change_percent);
end

resultTable = struct2table(rows);
sourceAfter = fileSnapshots(sourceFiles);

[checkTable, antiTable] = runChecksAndAntiChecks(plan, resultTable, ...
    recordByRow, seriesByRow, sourceBefore, sourceAfter, ccfg, ...
    fingerprint, freezeRequest, rebuildTolerance, artifactStatus, ...
    datasetRole, studyPurpose, replayRole);

guardedWriteTable(resultTable, fullfile(outputDir, ...
    'replay_comparison.csv'), writeGuard);
guardedWriteTable(checkTable, fullfile(outputDir, 'replay_checks.csv'), ...
    writeGuard);
guardedWriteTable(antiTable, fullfile(outputDir, ...
    'replay_anti_checks.csv'), writeGuard);

figureFile = fullfile(outputDir, 'post_freeze_replay_comparison.png');
plotComparison(resultTable, figureFile, artifactStatus, writeGuard);

reportLines = buildReport(resultTable, checkTable, antiTable, ccfg, ...
    fingerprint, artifactStatus, datasetRole, studyPurpose, replayRole, ...
    outputDir);
writeText(fullfile(outputDir, 'post_freeze_replay_report.txt'), ...
    reportLines, writeGuard);

meta = struct();
meta.schema_version = "FIXED_MPC_POST_FREEZE_REPLAY_V1";
meta.status = artifactStatus;
meta.dataset_role = datasetRole;
meta.study_purpose = studyPurpose;
meta.conclusion_allowed = conclusionAllowed;
meta.replay_role = replayRole;
meta.replay_is_selection_input = false;
meta.frozen_tuning_set_id = string(ccfg.meta.frozen_tuning_set_id);
meta.frozen_candidate_id = string(ccfg.meta.frozen_candidate_id);
meta.weight_set_hash = string(fingerprint.weight_set_hash);
meta.controller_config_hash = string(fingerprint.controller_config_hash);
meta.nonweight_config_hash = string(fingerprint.nonweight_config_hash);
meta.solver_profile_hash = string(fingerprint.solver_profile_hash);
meta.metrics_write_schema = metricsWriteSchema;
meta.result_lifecycle_state = "OPEN_UNTIL_FINAL_SEAL";
meta.tuning_evidence_dir = string(tuningDir);
meta.output_directory = string(outputDir);
meta.created_at = string(datetime('now', 'TimeZone', 'local', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss.SSSXXX'));
guardedSaveStruct(fullfile(outputDir, 'post_freeze_replay_data.mat'), ...
    struct('meta', meta, 'plan', plan, 'resultTable', resultTable, ...
    'checkTable', checkTable, 'antiTable', antiTable, ...
    'sourceBefore', sourceBefore, 'sourceAfter', sourceAfter), writeGuard);

report = struct();
report.status = artifactStatus;
report.replay_role = replayRole;
report.result_dir = string(outputDir);
report.scenario_count = height(resultTable);
report.completed_count = sum(resultTable.ledger_status == "COMPLETED");
report.failed_count = sum(resultTable.ledger_status == "FAILED");
report.checks_passed = sum(checkTable.passed);
report.anti_checks_rejected = sum(antiTable.rejected_deliberate_break);

if report.completed_count == 0 || ~all(checkTable.passed) || ...
        ~all(antiTable.rejected_deliberate_break)
    error('PFCS:PostFreezeReplay:CheckFailure', ...
        ['The OPEN artifacts were retained, but there were no successful ' ...
         'replays or at least one check/anti-check failed.']);
end
assertCurrentControllerProfile(controllerProfile, freezeRequest);
sealedLifecycle = pfcs_result_lifecycle("seal", outputRoot, outputDir, ...
    lifecycleLease);
clear lifecycleCleanup
report.result_lifecycle_state = sealedLifecycle.state;
report.result_tree_sha256 = sealedLifecycle.content_tree_sha256;

fprintf('Post-freeze replay complete: %s\n', outputDir);
fprintf('All RPL checks and deliberate-break anti-checks passed.\n');
fprintf('Result lifecycle: %s (%s)\n', sealedLifecycle.state, ...
    sealedLifecycle.content_tree_sha256);
end

% -------------------------------------------------------------------------
function request = loadFreezeRequest(tuningDir)
loaded = load(fullfile(tuningDir, 'selected_weights_freeze_request.mat'), ...
    'freezeRequest');
request = loaded.freezeRequest;
if ~request.freeze_requested
    error('PFCS:PostFreezeReplay:NoFreezeRequested', ...
        'The frozen tuning run did not request a freeze.');
end
if logical(request.post_freeze_replay_is_selection_input)
    error('PFCS:PostFreezeReplay:SelectionInput', ...
        'The replay plan must not be declared a selection input.');
end
end

function validateFrozenIdentity(ccfg, fingerprint, request)
names = fieldnames(request.weights);
for i = 1:numel(names)
    if ~isequaln(double(request.weights.(names{i})), ...
            double(ccfg.(names{i})))
        error('PFCS:PostFreezeReplay:WeightMismatch', ...
            'Active weight %s differs from the freeze request.', names{i});
    end
end
if string(fingerprint.weight_set_hash) ~= ...
        string(request.weight_set_hash) || ...
        string(fingerprint.controller_config_hash) ~= ...
        string(request.controller_config_hash) || ...
        string(fingerprint.nonweight_config_hash) ~= ...
        string(request.nonweight_config_hash) || ...
        string(fingerprint.solver_profile_hash) ~= ...
        string(request.solver_profile_hash)
    error('PFCS:PostFreezeReplay:HashMismatch', ...
        'The live controller fingerprint differs from the freeze request.');
end
if string(ccfg.meta.frozen_weight_set_hash) ~= ...
        string(fingerprint.weight_set_hash) || ...
        string(ccfg.meta.frozen_controller_config_hash) ~= ...
        string(fingerprint.controller_config_hash) || ...
        string(ccfg.meta.frozen_candidate_id) ~= ...
        string(request.selected_candidate_id)
    error('PFCS:PostFreezeReplay:ProvenanceMismatch', ...
        'controller_config freeze provenance is not self-consistent.');
end
end

function plan = normalizePlan(raw)
plan = raw;
if ~istable(plan)
    plan = struct2table(plan);
end
plan.scenario_id = string(plan.scenario_id);
plan.path_id = string(plan.path_id);
plan.path_geometry_key = string(plan.path_geometry_key);
plan.load_id = string(plan.load_id);
plan.sensor_profile_id = string(plan.sensor_profile_id);
plan.historical_delayed_execution_id = ...
    string(plan.historical_delayed_execution_id);
plan.historical_delayed_run_file = ...
    string(plan.historical_delayed_run_file);
end

function validatePlan(plan, request)
expectedPaths = ["straight"; "turn_right_R52"; "s_bend_R52_I10"];
expectedSpeeds = [0.8; 1.25; 2.0];
if height(plan) ~= 9
    error('PFCS:PostFreezeReplay:PlanHeight', ...
        'The post-freeze replay plan must contain exactly nine rows.');
end
if any(plan.sensor_profile_id ~= "SENS-DELAYED") || ...
        any(plan.load_id ~= "empty") || ...
        any(abs(plan.rho_calpha - 1) > 1.0e-12) || ...
        any(abs(plan.ey0_m - 0.4) > 1.0e-12) || ...
        any(plan.epsi0_rad ~= 0) || ...
        numel(unique(plan.random_seed)) ~= 1
    error('PFCS:PostFreezeReplay:PlanContent', ...
        'The replay plan is not the declared nine DELAYED nominal cases.');
end
for p = 1:numel(expectedPaths)
    for v = 1:numel(expectedSpeeds)
        hits = sum(plan.path_id == expectedPaths(p) & ...
            abs(plan.speed_mps - expectedSpeeds(v)) < 1.0e-12);
        if hits ~= 1
            error('PFCS:PostFreezeReplay:PlanGrid', ...
                'The replay plan path/speed grid is incomplete.');
        end
    end
end
if numel(unique(plan.historical_delayed_execution_id)) ~= 9 || ...
        any(strlength(plan.historical_delayed_run_file) == 0)
    error('PFCS:PostFreezeReplay:PlanBaseline', ...
        'Every replay row needs a distinct historical baseline record.');
end
if ~isequaln(height(plan), height(normalizePlan( ...
        request.post_freeze_replay_plan)))
    error('PFCS:PostFreezeReplay:PlanSource', ...
        'The plan does not match the frozen freeze request.');
end
end

function record = loadHistoricalRecord(runFile)
if ~isfile(runFile)
    error('PFCS:PostFreezeReplay:MissingHistorical', ...
        'Missing immutable pre-tuning record: %s', runFile);
end
loaded = load(runFile, 'record');
record = loaded.record;
if string(record.ledger_status) ~= "COMPLETED"
    error('PFCS:PostFreezeReplay:HistoricalStatus', ...
        'The pre-tuning baseline record is not COMPLETED.');
end
if string(record.run.meta.controller_summary.weight_status) ~= ...
        "PROPOSED_INITIAL"
    error('PFCS:PostFreezeReplay:HistoricalWeights', ...
        ['The pre-tuning baseline must have been produced with the ' ...
         'PROPOSED_INITIAL weights.']);
end
if ~isfield(record, 'metrics')
    error('PFCS:PostFreezeReplay:HistoricalMetrics', ...
        'The immutable pre-tuning record has no metrics payload.');
end
validateReadableMetricSchema(record.metrics);
end

function path = rebuildPath(pathId)
switch pathId
    case "straight"
        path = reference_path_library("straight", struct('length', 60.0));
    case "turn_right_R52"
        path = reference_path_library("turn_right", struct('radius', 5.2));
    case "s_bend_R52_I10"
        path = reference_path_library("s_bend", ...
            struct('radius', 5.2, 'insert', 10.0));
    otherwise
        error('PFCS:PostFreezeReplay:UnknownPath', ...
            'Unsupported replay path %s.', pathId);
end
path.characterizationId = pathId;
validation = reference_path_validate(path, reference_config());
if ~validation.pass
    error('PFCS:PostFreezeReplay:InvalidPath', ...
        'Rebuilt path %s failed the G06 validator.', pathId);
end
end

function key = canonicalPathGeometry(path)
parts = strings(path.nSegments + 2, 1);
parts(1) = string(sprintf('start=%.17g,%.17g,%.17g', path.startPose));
for i = 1:path.nSegments
    seg = path.segments(i);
    parts(i + 1) = string(sprintf('%s:%.17g:%.17g', ...
        char(seg.type), seg.length, seg.kappa));
end
parts(end) = string(sprintf('end=%.17g,%.17g,%.17g', path.endPose));
key = strjoin(parts, ";");
end

function weights = weightStruct(ccfg)
weights = struct('qEy', ccfg.qEy, 'qEpsi', ccfg.qEpsi, ...
    'qVy', ccfg.qVy, 'qR', ccfg.qR, 'qDelta', ccfg.qDelta, ...
    'qDeltaDot', ccfg.qDeltaDot, 'rDu', ccfg.rDu, ...
    'rTerminalInput', ccfg.rTerminalInput, ...
    'slackWeight', ccfg.slackWeight);
end

function profile = buildControllerProfile(ccfg, fingerprint)
profile.schema_version = "PFCS_REPLAY_CONTROLLER_PROFILE_V1";
profile.weight_status = string(ccfg.meta.weight_status);
profile.weights = weightStruct(ccfg);
profile.controller_config_hash = ...
    string(fingerprint.controller_config_hash);
profile.weight_set_hash = string(fingerprint.weight_set_hash);
profile.nonweight_config_hash = string(fingerprint.nonweight_config_hash);
profile.solver_profile_hash = string(fingerprint.solver_profile_hash);
profile.behavior_snapshot = fingerprint.behavior_snapshot;
end

function identity = buildLifecycleIdentity(status, role, purpose, ...
        replayRole, plan, policy, controllerProfile, metricsWriteSchema)
identity.schema_version = ...
    "FIXED_MPC_POST_FREEZE_REPLAY_LIFECYCLE_IDENTITY_V1";
identity.driver_id = "FIXED_MPC_POST_FREEZE_REPLAY";
identity.status = status;
identity.dataset_role = role;
identity.study_purpose = purpose;
identity.conclusion_allowed = false;
identity.replay_role = replayRole;
identity.design = plan;
identity.metric_policy = policy;
identity.metrics_write_schema = string(metricsWriteSchema);
identity.controller_profile = controllerProfile;
end

function safeReleaseLifecycle(allowedRoot, runDirectory, lease)
try
    pfcs_result_lifecycle("release", allowedRoot, runDirectory, lease);
catch
    % Cleanup must not replace the original execution or persistence error.
end
end

function assertCurrentControllerProfile(expected, freezeRequest)
try
    currentConfig = controller_config();
    currentFingerprint = ...
        pfcs_controller_config_fingerprint(currentConfig);
    validateFrozenIdentity(currentConfig, currentFingerprint, freezeRequest);
    current = buildControllerProfile(currentConfig, currentFingerprint);
catch cause
    wrapped = MException( ...
        'PFCS:PostFreezeReplay:ControllerConfigurationDrift', ...
        ['The live frozen controller configuration cannot reproduce the ' ...
         'declared lifecycle identity.']);
    wrapped = addCause(wrapped, cause);
    throw(wrapped);
end
if ~isequaln(orderfields(current), orderfields(expected))
    error('PFCS:PostFreezeReplay:ControllerConfigurationDrift', ...
        ['The live frozen controller configuration changed after result ' ...
         'creation. The run remains OPEN.']);
end
end

function artifact = assertReturnedControllerProfile(run, expected)
try
    artifact = pfcs_run_artifact_policy(run);
catch cause
    wrapped = MException( ...
        'PFCS:PostFreezeReplay:ReturnedControllerProvenance', ...
        ['The runner returned incomplete or inconsistent controller ' ...
         'configuration provenance.']);
    wrapped = addCause(wrapped, cause);
    throw(wrapped);
end
if string(artifact.weight_status) ~= string(expected.weight_status)
    error('PFCS:PostFreezeReplay:ReturnedControllerMismatch', ...
        'The returned run has a different controller weight status.');
end
hashNames = {'controller_config_hash', 'weight_set_hash', ...
    'nonweight_config_hash', 'solver_profile_hash'};
for i = 1:numel(hashNames)
    name = hashNames{i};
    if string(artifact.(name)) ~= string(expected.(name))
        error('PFCS:PostFreezeReplay:ReturnedControllerMismatch', ...
            'The returned run differs in %s.', name);
    end
end
if ~isfield(run, 'meta') || ~isfield(run.meta, 'controller_summary')
    error('PFCS:PostFreezeReplay:ReturnedControllerMismatch', ...
        'The returned run lacks meta.controller_summary.');
end
summary = run.meta.controller_summary;
if ~isfield(summary, 'weights') || ~isstruct(summary.weights) || ...
        ~isscalar(summary.weights) || ...
        ~isequaln(orderfields(summary.weights), ...
        orderfields(expected.weights)) || ...
        ~isfield(summary, 'behavior_snapshot') || ...
        ~isequaln(summary.behavior_snapshot, expected.behavior_snapshot)
    error('PFCS:PostFreezeReplay:ReturnedControllerMismatch', ...
        ['The returned controller weights or behavior snapshot differ ' ...
         'from the lifecycle identity.']);
end
end

function tf = isSystemicIntegrityError(err)
identifier = string(err.identifier);
tf = startsWith(identifier, ...
    "PFCS:PostFreezeReplay:ControllerConfiguration") || ...
    startsWith(identifier, ...
    "PFCS:PostFreezeReplay:ReturnedController") || ...
    startsWith(identifier, "PFCS:PostFreezeReplay:MetricSchema") || ...
    startsWith(identifier, "PFCS:PostFreezeReplay:ResultPersistence") || ...
    startsWith(identifier, "PFCS:ResultLifecycle:") || ...
    startsWith(identifier, "PFCS:ArtifactPolicy:") || ...
    startsWith(identifier, "PFCS:MetricsSchema:");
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

function row = emptyRow()
row = struct('status', "", 'dataset_role', "", 'study_purpose', "", ...
    'conclusion_allowed', false, 'replay_role', "", ...
    'scenario_id', "", 'path_id', "", 'speed_mps', NaN, ...
    'load_id', "", 'sensor_profile_id', "", 'random_seed', NaN, ...
    'rho_calpha', NaN, 'ey0_m', NaN, 'requested_duration_s', NaN, ...
    'historical_execution_id', "", 'geometry_key_match', false, ...
    'ledger_status', "NOT_RUN", 'failure_note', "", ...
    'run_artifact_policy_status', "", ...
    'pre_ey_rmse_m', NaN, 'post_ey_rmse_m', NaN, ...
    'ey_rmse_change_m', NaN, 'ey_rmse_change_percent', NaN, ...
    'pre_ey_peak_abs_m', NaN, 'post_ey_peak_abs_m', NaN, ...
    'ey_peak_change_percent', NaN, ...
    'pre_epsi_rmse_rad', NaN, 'post_epsi_rmse_rad', NaN, ...
    'pre_rate_saturation_fraction', NaN, ...
    'post_rate_saturation_fraction', NaN, ...
    'pre_angle_saturation_fraction', NaN, ...
    'post_angle_saturation_fraction', NaN, ...
    'pre_command_total_variation_rad', NaN, ...
    'post_command_total_variation_rad', NaN, ...
    'post_rebuilt_ey_rmse_m', NaN, 'post_rebuild_abs_difference_m', NaN, ...
    'post_path_completion_percent', NaN, ...
    'post_plant_valid_fraction', NaN, ...
    'post_solver_success_fraction', NaN, ...
    'post_fallback_fraction', NaN, ...
    'indicative_wall_clock_s', NaN);
end

function row = seedRow(row, planRow, status, role, purpose, replayRole, ...
        conclusionAllowed)
row.status = status;
row.dataset_role = role;
row.study_purpose = purpose;
row.conclusion_allowed = conclusionAllowed;
row.replay_role = replayRole;
row.scenario_id = planRow.scenario_id;
row.path_id = planRow.path_id;
row.speed_mps = planRow.speed_mps;
row.load_id = planRow.load_id;
row.sensor_profile_id = planRow.sensor_profile_id;
row.random_seed = planRow.random_seed;
row.rho_calpha = planRow.rho_calpha;
row.ey0_m = planRow.ey0_m;
row.requested_duration_s = planRow.requested_duration_s;
row.historical_execution_id = planRow.historical_delayed_execution_id;
end

function row = fillHistoricalColumns(row, historical)
m = historical.metrics;
row.pre_ey_rmse_m = m.tracking_true_ey_rmse_m;
row.pre_ey_peak_abs_m = m.tracking_true_ey_peak_abs_m;
row.pre_epsi_rmse_rad = m.tracking_true_epsi_rmse_rad;
row.pre_rate_saturation_fraction = ...
    m.control_command_rate_saturation_fraction;
row.pre_angle_saturation_fraction = ...
    m.control_command_angle_saturation_fraction;
row.pre_command_total_variation_rad = ...
    m.control_command_total_variation_rad;
end

function row = fillTunedColumns(row, metrics, series)
row.ledger_status = "COMPLETED";
row.post_ey_rmse_m = metrics.tracking_true_ey_rmse_m;
row.post_ey_peak_abs_m = metrics.tracking_true_ey_peak_abs_m;
row.post_epsi_rmse_rad = metrics.tracking_true_epsi_rmse_rad;
row.post_rate_saturation_fraction = ...
    metrics.control_command_rate_saturation_fraction;
row.post_angle_saturation_fraction = ...
    metrics.control_command_angle_saturation_fraction;
row.post_command_total_variation_rad = ...
    metrics.control_command_total_variation_rad;
row.post_rebuilt_ey_rmse_m = ...
    sqrt(mean(series.controller.ey_truth_m .^ 2));
row.post_rebuild_abs_difference_m = ...
    abs(row.post_rebuilt_ey_rmse_m - metrics.tracking_true_ey_rmse_m);
row.post_path_completion_percent = ...
    metrics.tracking_path_completion_percent;
row.post_plant_valid_fraction = metrics.plant_valid_fraction;
row.post_solver_success_fraction = metrics.solver_success_fraction;
row.post_fallback_fraction = metrics.solver_fallback_fraction;
end

function row = fillDeltaColumns(row)
row.ey_rmse_change_m = row.post_ey_rmse_m - row.pre_ey_rmse_m;
row.ey_rmse_change_percent = ...
    100 * safeRatio(row.ey_rmse_change_m, row.pre_ey_rmse_m);
row.ey_peak_change_percent = 100 * safeRatio( ...
    row.post_ey_peak_abs_m - row.pre_ey_peak_abs_m, row.pre_ey_peak_abs_m);
end

function value = safeRatio(numerator, denominator)
if isfinite(denominator) && abs(denominator) > 0
    value = numerator / denominator;
else
    value = NaN;
end
end

% -------------------------------------------------------------------------
function [checkTable, antiTable] = runChecksAndAntiChecks(plan, ...
        resultTable, records, series, before, after, ccfg, fingerprint, ...
        request, tolerance, status, role, purpose, replayRole)
ids = ["RPL-01"; "RPL-02"; "RPL-03"; "RPL-04"; "RPL-05"; "RPL-06"; ...
    "RPL-07"];
description = [ ...
    "frozen nine-case replay plan consumed verbatim"; ...
    "frozen weight identity and behavior hashes"; ...
    "terminal record and closed-loop health per scenario"; ...
    "independent Truth RMSE rebuild"; ...
    "rebuilt scenario geometry matches the frozen plan"; ...
    "historical and frozen-evidence byte identity"; ...
    "TUNING_SET labels and non-selection replay role"];
passed = false(7, 1);
antiRejected = false(7, 1);

validatePlan(plan, request);
passed(1) = true;
badPlan = plan(1:end - 1, :);
antiRejected(1) = rejects(@() validatePlan(badPlan, request));

validateFrozenIdentity(ccfg, fingerprint, request);
passed(2) = true;
badCfg = ccfg;
badCfg.qR = ccfg.qR + 1.0e-9;
antiRejected(2) = rejects(@() validateFrozenIdentity(badCfg, ...
    pfcs_controller_config_fingerprint(badCfg), request));

validateRunHealth(resultTable);
passed(3) = true;
badResults = resultTable;
badResults.ledger_status(1) = "NOT_RUN";
antiRejected(3) = rejects(@() validateRunHealth(badResults));

validateRebuild(resultTable, records, series, tolerance);
passed(4) = true;
badSeries = series;
first = find(resultTable.ledger_status == "COMPLETED", 1);
if ~isempty(first) && ~isempty(badSeries{first})
    badSeries{first}.controller.ey_truth_m(1) = ...
        badSeries{first}.controller.ey_truth_m(1) + 0.10;
end
antiRejected(4) = rejects(@() validateRebuild(resultTable, records, ...
    badSeries, tolerance));

validateGeometry(resultTable);
passed(5) = true;
badGeometry = resultTable;
badGeometry.geometry_key_match(1) = false;
antiRejected(5) = rejects(@() validateGeometry(badGeometry));

validateSourceSnapshots(before, after);
passed(6) = true;
badAfter = after;
badAfter.sha256(1) = "deliberately_broken_hash";
antiRejected(6) = rejects(@() validateSourceSnapshots(before, badAfter));

validateLabels(resultTable, status, role, purpose, replayRole);
passed(7) = true;
badLabels = resultTable;
badLabels.conclusion_allowed(1) = true;
antiRejected(7) = rejects(@() validateLabels(badLabels, status, role, ...
    purpose, replayRole));

checkTable = table(ids, description, passed, ...
    'VariableNames', {'check_id', 'description', 'passed'});
antiTable = table(ids, description, antiRejected, ...
    'VariableNames', {'check_id', 'deliberate_break', ...
    'rejected_deliberate_break'});
end

function validateRunHealth(resultTable)
if any(resultTable.ledger_status == "NOT_RUN")
    error('PFCS:PostFreezeReplay:MissingTerminalRecord', ...
        'Every replay scenario must produce a terminal record.');
end
completed = resultTable.ledger_status == "COMPLETED";
if ~any(completed)
    error('PFCS:PostFreezeReplay:NoSuccessfulReplay', ...
        ['At least one replay must complete successfully before the ' ...
         'health check can be reported as passed.']);
end
subset = resultTable(completed, :);
if any(abs(subset.post_plant_valid_fraction - 1) > 1.0e-12) || ...
        any(abs(subset.post_solver_success_fraction - 1) > 1.0e-12) || ...
        any(abs(subset.post_fallback_fraction) > 1.0e-12) || ...
        any(abs(subset.post_path_completion_percent - 100) > 1.0e-9)
    error('PFCS:PostFreezeReplay:RunHealth', ...
        ['A completed replay shows a degraded Plant, solver or ' ...
         'path-completion state; it must be reported, not ignored.']);
end
end

function validateRebuild(resultTable, records, series, tolerance)
for i = 1:height(resultTable)
    if resultTable.ledger_status(i) ~= "COMPLETED"
        continue;
    end
    if isempty(records{i}) || isempty(series{i})
        error('PFCS:PostFreezeReplay:MissingRebuild', ...
            'A completed replay has no stored Truth rebuild.');
    end
    validateCurrentMetricSchema(records{i}.metrics);
    rebuilt = sqrt(mean(series{i}.controller.ey_truth_m .^ 2));
    if abs(rebuilt - records{i}.metrics.tracking_true_ey_rmse_m) > tolerance
        error('PFCS:PostFreezeReplay:Rebuild', ...
            'The independent Truth rebuild does not reproduce metrics.');
    end
end
end

function validateReadableMetricSchema(metrics)
try
    schema = pfcs_metrics_schema_info(metrics);
catch cause
    error('PFCS:PostFreezeReplay:MetricSchema', ...
        'The historical metric shape is not supported: %s', cause.message);
end
if ~schema.read_compatible
    error('PFCS:PostFreezeReplay:MetricSchema', ...
        'The historical metric shape is not read-compatible.');
end
end

function validateCurrentMetricSchema(metrics)
try
    schema = pfcs_metrics_schema_info(metrics);
catch cause
    error('PFCS:PostFreezeReplay:MetricSchema', ...
        'The new metric shape is invalid: %s', cause.message);
end
if ~schema.write_allowed
    error('PFCS:PostFreezeReplay:MetricSchema', ...
        'New metrics must use the current 299-field PFCS_METRICS_V3 shape.');
end
end

function validateGeometry(resultTable)
if ~all(logical(resultTable.geometry_key_match))
    error('PFCS:PostFreezeReplay:Geometry', ...
        'A rebuilt scenario path does not match the frozen geometry key.');
end
end

function validateLabels(resultTable, status, role, purpose, replayRole)
if any(resultTable.status ~= status) || ...
        any(resultTable.dataset_role ~= role) || ...
        any(resultTable.study_purpose ~= purpose) || ...
        any(resultTable.replay_role ~= replayRole) || ...
        any(logical(resultTable.conclusion_allowed))
    error('PFCS:PostFreezeReplay:Labels', ...
        'A replay artifact violates the TUNING_SET labelling policy.');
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

function snapshots = fileSnapshots(paths)
path = string(paths(:));
n = numel(path);
bytes = zeros(n, 1);
modified_datenum = zeros(n, 1);
sha256 = strings(n, 1);
for i = 1:n
    info = dir(path(i));
    if isempty(info)
        error('PFCS:PostFreezeReplay:MissingSourceFile', ...
            'Missing immutable source file: %s', path(i));
    end
    bytes(i) = info.bytes;
    modified_datenum(i) = info.datenum;
    sha256(i) = fileSha256(path(i));
end
snapshots = table(path, bytes, modified_datenum, sha256);
end

function digestText = fileSha256(path)
messageDigest = java.security.MessageDigest.getInstance('SHA-256');
fid = fopen(path, 'r');
if fid < 0
    error('PFCS:PostFreezeReplay:HashOpen', ...
        'Cannot open %s for hashing.', path);
end
cleanup = onCleanup(@() fclose(fid));
while ~feof(fid)
    data = fread(fid, 1024 * 1024, '*uint8');
    if ~isempty(data)
        messageDigest.update(int8(data));
    end
end
digest = typecast(messageDigest.digest(), 'uint8');
digestText = lower(string(reshape(dec2hex(digest, 2).', 1, [])));
clear cleanup;
end

function validateSourceSnapshots(before, after)
if height(before) ~= height(after) || ...
        any(before.path ~= after.path) || ...
        any(before.bytes ~= after.bytes) || ...
        any(before.modified_datenum ~= after.modified_datenum) || ...
        any(before.sha256 ~= after.sha256)
    error('PFCS:PostFreezeReplay:SourceMutation', ...
        'An immutable source file changed during the replay.');
end
end

function plotComparison(resultTable, filePath, status, writeGuard)
figureHandle = figure('Visible', 'off', 'Color', 'w', ...
    'Position', [60 50 1500 900]);
tiledlayout(figureHandle, 2, 1, 'TileSpacing', 'compact', ...
    'Padding', 'compact');
labels = resultTable.path_id + " @" + ...
    compose("%.2f", resultTable.speed_mps);

nexttile;
bar([resultTable.pre_ey_rmse_m, resultTable.post_ey_rmse_m]);
grid on;
xticks(1:height(resultTable));
xticklabels(labels);
xtickangle(30);
ylabel('Truth e_y RMSE [m]');
legend({'before tuning (PROPOSED\_INITIAL)', ...
    'after freeze (W03)'}, 'Location', 'northwest');
title('(a) Nine SENS-DELAYED representative cases, e_y RMSE');

nexttile;
bar([resultTable.pre_rate_saturation_fraction, ...
    resultTable.post_rate_saturation_fraction]);
grid on;
xticks(1:height(resultTable));
xticklabels(labels);
xtickangle(30);
ylabel('Command rate saturation fraction');
legend({'before tuning', 'after freeze'}, 'Location', 'northwest');
title('(b) Command-rate saturation fraction');

sgtitle([status + " | conclusion\_allowed=false | " + ...
    "POST\_FREEZE\_VERIFICATION\_NOT\_SELECTION\_INPUT"; ...
    "Fixed-MPC only; no controller comparison"], 'FontWeight', 'bold');
assertGuardedWrite(filePath, writeGuard);
exportgraphics(figureHandle, filePath, 'Resolution', 180);
close(figureHandle);
end

function lines = buildReport(resultTable, checkTable, antiTable, ccfg, ...
        fingerprint, status, role, purpose, replayRole, outputDir)
lines = [ ...
    "Fixed-MPC 冻结权重后的九个 DELAYED 代表配置重放对比"; ...
    "status=" + status; ...
    "dataset_role=" + role; ...
    "study_purpose=" + purpose; ...
    "conclusion_allowed=false"; ...
    "replay_role=" + replayRole; ...
    "replay_is_selection_input=false"; ...
    "weight_status=" + string(ccfg.meta.weight_status); ...
    "frozen_tuning_set_id=" + string(ccfg.meta.frozen_tuning_set_id); ...
    "frozen_candidate_id=" + string(ccfg.meta.frozen_candidate_id); ...
    "weight_set_hash=" + string(fingerprint.weight_set_hash); ...
    "controller_config_hash=" + ...
        string(fingerprint.controller_config_hash); ...
    "output_directory=" + string(outputDir); ...
    ""; ...
    "对照基线：不可变刻画扫描中同一 execution key 的 PROPOSED_INITIAL 记录。"; ...
    "整定改动：qEpsi 15 -> 30、qR 2 -> 4；其余七个权重与全部非权重项不变。"; ...
    "权重已在本次重放之前冻结；本页只做报告，不得据此再改权重。"; ...
    ""];

lines(end + 1) = "逐配置对比（Truth e_y RMSE / 峰值 / 速率饱和）";
for i = 1:height(resultTable)
    lines(end + 1) = string(sprintf([ ...
        '%s %-16s %.2f m/s | %s | RMSE %.4f -> %.4f m (%+.1f%%) | ' ...
        'peak %.4f -> %.4f m (%+.1f%%) | rate_sat %.1f%% -> %.1f%% | ' ...
        'angle_sat %.1f%% -> %.1f%%'], ...
        resultTable.scenario_id(i), resultTable.path_id(i), ...
        resultTable.speed_mps(i), resultTable.ledger_status(i), ...
        resultTable.pre_ey_rmse_m(i), resultTable.post_ey_rmse_m(i), ...
        resultTable.ey_rmse_change_percent(i), ...
        resultTable.pre_ey_peak_abs_m(i), ...
        resultTable.post_ey_peak_abs_m(i), ...
        resultTable.ey_peak_change_percent(i), ...
        100 * resultTable.pre_rate_saturation_fraction(i), ...
        100 * resultTable.post_rate_saturation_fraction(i), ...
        100 * resultTable.pre_angle_saturation_fraction(i), ...
        100 * resultTable.post_angle_saturation_fraction(i))); %#ok<AGROW>
end

completed = resultTable.ledger_status == "COMPLETED";
lines(end + 1) = "";
lines(end + 1) = "汇总";
lines(end + 1) = string(sprintf( ...
    'completed=%d/%d, failed=%d', sum(completed), height(resultTable), ...
    sum(resultTable.ledger_status == "FAILED")));
if any(completed)
    subset = resultTable(completed, :);
    lines(end + 1) = string(sprintf( ...
        'worst RMSE %.4f -> %.4f m; mean RMSE %.4f -> %.4f m', ...
        max(subset.pre_ey_rmse_m), max(subset.post_ey_rmse_m), ...
        mean(subset.pre_ey_rmse_m), mean(subset.post_ey_rmse_m)));
    lines(end + 1) = string(sprintf( ...
        'worst peak %.4f -> %.4f m; mean rate saturation %.1f%% -> %.1f%%', ...
        max(subset.pre_ey_peak_abs_m), max(subset.post_ey_peak_abs_m), ...
        100 * mean(subset.pre_rate_saturation_fraction), ...
        100 * mean(subset.post_rate_saturation_fraction)));
    improved = sum(subset.post_ey_rmse_m < subset.pre_ey_rmse_m);
    lines(end + 1) = string(sprintf( ...
        'RMSE improved in %d of %d completed cases', improved, ...
        height(subset)));
end
lines(end + 1) = "";
lines(end + 1) = string(sprintf('RPL checks passed %d/%d', ...
    sum(checkTable.passed), height(checkTable)));
lines(end + 1) = string(sprintf( ...
    'deliberate-break anti-checks rejected %d/%d', ...
    sum(antiTable.rejected_deliberate_break), height(antiTable)));
lines(end + 1) = "";
lines(end + 1) = "限制：本页仍是 TUNING_SET，不是正式实验；只有 Fixed-MPC " + ...
    "一套控制链，不构成控制器对比；计时仅指示性。";
end

function safeResetRunner()
try
    fixed_mpc_scenario_runner("reset");
catch
end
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

function writeText(path, lines, writeGuard)
assertGuardedWrite(path, writeGuard);
fid = fopen(path, 'w', 'n', 'UTF-8');
if fid < 0
    error('PFCS:PostFreezeReplay:WriteText', ...
        'Cannot open %s for writing.', path);
end
cleanup = onCleanup(@() fclose(fid));
for i = 1:numel(lines)
    fprintf(fid, '%s\n', lines(i));
end
clear cleanup;
end

function guardedWriteTable(value, path, writeGuard)
assertGuardedWrite(path, writeGuard);
try
    writetable(value, path);
catch cause
    wrapped = MException( ...
        'PFCS:PostFreezeReplay:ResultPersistence', ...
        'Cannot write result table %s.', path);
    wrapped = addCause(wrapped, cause);
    throw(wrapped);
end
end

function guardedSaveStruct(path, values, writeGuard)
assertGuardedWrite(path, writeGuard);
try
    save(path, '-struct', 'values', '-v7.3');
catch cause
    wrapped = MException( ...
        'PFCS:PostFreezeReplay:ResultPersistence', ...
        'Cannot write result MAT %s.', path);
    wrapped = addCause(wrapped, cause);
    throw(wrapped);
end
end

function assertGuardedWrite(targetPath, writeGuard)
pfcs_result_lifecycle("assert_writable", writeGuard.allowed_root, ...
    writeGuard.run_directory, writeGuard.lease, targetPath);
end
