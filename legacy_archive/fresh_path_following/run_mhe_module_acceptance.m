function report = run_mhe_module_acceptance()
%RUN_MHE_MODULE_ACCEPTANCE Exploratory acceptance for the causal MHE module.
%
% This entry is deliberately outside the formal experiment matrix.  It
% predeclares one short Plant-Known straight scenario, runs the MHE-related
% class tests, compares Fixed-MPC with the same scenario with/without the
% online MHE shadow, and replays the online arrived-only batches through the
% same mhe_runtime_step core.  MHE has no control authority in either run.
%
% A functional failure leaves the managed result directory OPEN.  Passing
% the functional checks but exceeding the predeclared 20 ms MHE sub-budget
% is classified RESCOPE_REALTIME_BUDGET and also remains OPEN.  Only a full
% exploratory pass is sealed.  Every outcome has conclusion_allowed=false.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
testsDir = fullfile(rootDir, 'tests');
addpath(rootDir, srcDir);

plan = declaredPlan();
thresholds = declaredThresholds();
mcfg = mhe_config(init_pfcs18_params());
scfg = sensor_config(plan.sensor_profile);
validatePredeclaration(plan, thresholds, mcfg, scfg);

controllerBefore = controllerIdentity();
codeFiles = declaredCodeFiles(rootDir, srcDir, testsDir);
codeBefore = fileSnapshots(codeFiles, rootDir);

outputRoot = fullfile(rootDir, 'results', 'mhe_module_acceptance');
if ~isfolder(outputRoot)
    mkdir(outputRoot);
end
outputDir = uniqueRunDirectory(outputRoot);
identity = lifecycleIdentity(plan, thresholds, controllerBefore, codeBefore);
[~, lifecycleLease] = pfcs_result_lifecycle("create", outputRoot, ...
    outputDir, identity);
lifecycleCleanup = onCleanup(@() safeReleaseLifecycle(outputRoot, ...
    outputDir, lifecycleLease));
writeGuard = struct('allowed_root', outputRoot, ...
    'run_directory', outputDir, 'lease', lifecycleLease);

guardedWriteText(fullfile(outputDir, 'predeclared_acceptance.txt'), ...
    predeclarationLines(plan, thresholds, mcfg, scfg, controllerBefore, ...
    codeBefore), writeGuard);
guardedWriteTable(codeBefore, fullfile(outputDir, ...
    'code_hashes_before.csv'), writeGuard);

testFiles = declaredTestFiles(testsDir);
[unitTests, unitStage] = executeClassTests(testFiles);
guardedWriteTable(unitTests, fullfile(outputDir, ...
    'unit_test_results.csv'), writeGuard);

scenario = emptyScenarioEvidence();

try
    [scenario, scenarioStage] = executeShadowComparison(plan, mcfg, scfg, ...
        thresholds);
catch exception
    scenarioStage = stageRecord("FAILED", string(exception.identifier), ...
        string(exception.message));
    safeResetRunner();
end

controllerAfter = controllerIdentity();
codeAfter = fileSnapshots(codeFiles, rootDir);
sourceUnchanged = snapshotsEqual(codeBefore, codeAfter);
controllerUnchanged = isequaln(controllerBefore, controllerAfter);
guardedWriteTable(codeAfter, fullfile(outputDir, ...
    'code_hashes_after.csv'), writeGuard);

checks = buildCheckTable(unitTests, unitStage, scenario, scenarioStage, ...
    sourceUnchanged, controllerUnchanged, thresholds);
foundationPassed = all(checks.passed(checks.category == "FOUNDATION"));
modelValidityPassed = all(checks.passed( ...
    checks.category == "MODEL_VALIDITY"));
realtimePassed = all(checks.passed(checks.category == "REALTIME_BUDGET"));
functionalPassed = foundationPassed && modelValidityPassed;
if ~foundationPassed
    acceptanceStatus = "FAILED_ACCEPTANCE";
elseif ~modelValidityPassed && ~realtimePassed
    acceptanceStatus = "RESCOPE_MODEL_AND_REALTIME";
elseif ~modelValidityPassed
    acceptanceStatus = "RESCOPE_MODEL_VALIDITY";
elseif ~realtimePassed
    acceptanceStatus = "RESCOPE_REALTIME_BUDGET";
else
    acceptanceStatus = "ACCEPTED_EXPLORATORY";
end
sealAllowed = acceptanceStatus == "ACCEPTED_EXPLORATORY";

guardedWriteTable(checks, fullfile(outputDir, ...
    'acceptance_checks.csv'), writeGuard);
meta = resultMeta(plan, thresholds, outputDir, acceptanceStatus, ...
    foundationPassed, modelValidityPassed, realtimePassed, sealAllowed);
guardedSaveStruct(fullfile(outputDir, 'mhe_module_acceptance_data.mat'), ...
    struct('meta', meta, 'plan', plan, 'thresholds', thresholds, ...
    'controllerBefore', controllerBefore, ...
    'controllerAfter', controllerAfter, 'codeBefore', codeBefore, ...
    'codeAfter', codeAfter, 'unitTests', unitTests, ...
    'unitStage', unitStage, 'scenario', scenario, ...
    'scenarioStage', scenarioStage, 'checks', checks), writeGuard);
guardedWriteText(fullfile(outputDir, 'mhe_module_acceptance_report.txt'), ...
    reportLines(meta, unitTests, scenario, scenarioStage, checks), ...
    writeGuard);

if sealAllowed
    pfcs_result_lifecycle("seal", outputRoot, outputDir, lifecycleLease);
    clear lifecycleCleanup;
else
    pfcs_result_lifecycle("release", outputRoot, outputDir, lifecycleLease);
    clear lifecycleCleanup;
end
inspection = pfcs_result_lifecycle("inspect", outputRoot, outputDir);
validateFinalLifecycle(inspection, sealAllowed);

report.schema_version = "PFCS_MHE_MODULE_ACCEPTANCE_REPORT_V1";
report.status = acceptanceStatus;
report.conclusion_allowed = false;
report.result_dir = string(outputDir);
report.result_lifecycle_state = string(inspection.state);
report.functional_acceptance_passed = functionalPassed;
report.foundation_contract_passed = foundationPassed;
report.model_validity_passed = modelValidityPassed;
report.realtime_budget_passed = realtimePassed;
report.checks_passed = sum(checks.passed);
report.checks_total = height(checks);
report.tests_passed = sum(unitTests.passed);
report.tests_total = height(unitTests);
report.online_valid_ticks = scenario.online.valid_tick_count;
report.online_post_window_ticks = scenario.online.post_window_tick_count;
report.online_solve_attempts = scenario.online.solve_attempt_count;
report.max_solve_time_ms = scenario.online.max_solve_time_ms;
report.p95_solve_time_ms = scenario.online.p95_solve_time_ms;
report.deadline_exceeded_count = scenario.online.deadline_exceeded_count;
report.result_manifest_verified = logical(inspection.manifest_verified);
report.result_tree_sha256 = string(inspection.content_tree_sha256);

fprintf('\nMHE module acceptance: %s\n', acceptanceStatus);
fprintf('Checks %d/%d; class tests %d/%d.\n', ...
    report.checks_passed, report.checks_total, ...
    report.tests_passed, report.tests_total);
fprintf('Lifecycle: %s\nResults: %s\n', ...
    report.result_lifecycle_state, outputDir);
end

% -------------------------------------------------------------------------
function plan = declaredPlan()
plan.schema_version = "PFCS_MHE_MODULE_ACCEPTANCE_PLAN_V1";
plan.status = "EXPLORATORY_NOT_OFFICIAL";
plan.dataset_role = "DIAGNOSTIC_ONLY";
plan.study_purpose = "MHE_MODULE_ACCEPTANCE_ONLY";
plan.conclusion_allowed = false;
plan.plant = "PLANT_KNOWN";
plan.path_id = "straight";
plan.path_length_m = 60.0;
plan.speed_mps = 0.8;
plan.load_id = "empty";
plan.sensor_profile = "SENS-MULTIRATE";
plan.random_seed = 41729;
plan.initial_ey_m = 0.4;
plan.initial_epsi_rad = 0;
plan.rho_calpha = 1;
% 5 Hz re-scope (2026-08-23): window is 2.0 s (10 beats x 0.2 s), so the
% acceptance run spans 3.0 s to cover at least four post-window solves.
plan.t_end_s = 3.0;
plan.mhe_mode = "M0";
plan.shadow_role = "ANALYSIS_ONLY_NO_CONTROL_AUTHORITY";
plan.wall_clock_semantics = "INDICATIVE_LOCAL_MACHINE_ONLY";
plan.excluded_scope = ["FORMAL_EXPERIMENT_MATRIX", "PLANT_UNKNOWN", ...
    "ANMPC", "PARAMETER_PUBLICATION", "PAPER_CONCLUSION"];
end

function thresholds = declaredThresholds()
thresholds.schema_version = "PFCS_MHE_MODULE_ACCEPTANCE_THRESHOLDS_V1";
thresholds.shared_core_abs_tolerance = 1e-10;
thresholds.fixed_command_abs_tolerance = 0;
thresholds.fixed_behavior_abs_tolerance = 0;
thresholds.minimum_post_window_valid_ticks = 1;
thresholds.maximum_failed_class_tests = 0;
thresholds.maximum_incomplete_class_tests = 0;
% 5 Hz re-scope (2026-08-23): MHE sub-budget is 80 ms of the E2E200 split
% (user-approved), replacing the 0.1 s-era 20 ms.
thresholds.deadline_ms = 80.0;
thresholds.deadline_rule = "EVERY_POST_WINDOW_SOLVE_ATTEMPT_AT_OR_BELOW_BUDGET";
thresholds.failure_lifecycle = "OPEN";
thresholds.rescope_lifecycle = "OPEN";
end

function validatePredeclaration(plan, thresholds, mcfg, scfg)
if plan.conclusion_allowed || plan.plant ~= "PLANT_KNOWN" || ...
        plan.mhe_mode ~= "M0" || plan.t_end_s <= mcfg.runtime.windowLength
    error('PFCS:MHEAcceptance:Plan', ...
        'The MHE acceptance plan violates its exploratory M0 scope.');
end
if scfg.profile ~= plan.sensor_profile || ...
        mcfg.runtime.deadlineMs ~= thresholds.deadline_ms || ...
        mcfg.runtime.defaultMode ~= "M0" || ...
        mcfg.runtime.windowLength <= max([scfg.channels.delay])
    error('PFCS:MHEAcceptance:Configuration', ...
        'The live MHE/sensor configuration differs from the predeclaration.');
end
end

function identity = lifecycleIdentity(plan, thresholds, controller, code)
identity.schema_version = "PFCS_MHE_MODULE_ACCEPTANCE_IDENTITY_V1";
identity.driver_id = "RUN_MHE_MODULE_ACCEPTANCE";
identity.status = plan.status;
identity.dataset_role = plan.dataset_role;
identity.study_purpose = plan.study_purpose;
identity.conclusion_allowed = false;
identity.plan = plan;
identity.thresholds = thresholds;
identity.controller = controller;
identity.code_hashes = table2struct(code(:, ...
    {'relative_path', 'bytes', 'sha256'}));
end

function meta = resultMeta(plan, thresholds, outputDir, status, ...
        foundationPassed, modelValidityPassed, realtimePassed, sealAllowed)
meta.schema_version = "PFCS_MHE_MODULE_ACCEPTANCE_V1";
meta.status = status;
meta.dataset_role = plan.dataset_role;
meta.study_purpose = plan.study_purpose;
meta.conclusion_allowed = false;
meta.created_at_local = localTimestamp();
meta.output_directory = string(outputDir);
meta.foundation_contract_passed = foundationPassed;
meta.model_validity_passed = modelValidityPassed;
meta.functional_acceptance_passed = foundationPassed && modelValidityPassed;
meta.realtime_budget_passed = realtimePassed;
meta.deadline_ms = thresholds.deadline_ms;
if sealAllowed
    meta.planned_lifecycle_action = "SEAL_AFTER_ALL_CHECKS_PASS";
else
    meta.planned_lifecycle_action = "RELEASE_WRITER_KEEP_OPEN";
end
meta.formal_experiment_authorized = false;
meta.anmpc_implemented_by_this_run = false;
end

% -------------------------------------------------------------------------
function files = declaredTestFiles(testsDir)
names = ["sensorProvenanceFailClosedTest.m", ...
    "sensorMheBatchTest.m", "mheCausalWindowContractTest.m", ...
    "mheActuatorBoundaryTest.m", "mheDecisionAndGateTest.m", "mheCoreSyntheticTest.m", ...
    "mheRuntimeContractTest.m"];
files = fullfile(string(testsDir), names);
for k = 1:numel(files)
    if ~isfile(files(k))
        error('PFCS:MHEAcceptance:MissingTest', ...
            'Missing declared class test %s.', files(k));
    end
end
end

function [testTable, stage] = executeClassTests(testFiles)
try
    suite = testsuite(char(testFiles(1)));
    for k = 2:numel(testFiles)
        suite = [suite, testsuite(char(testFiles(k)))]; %#ok<AGROW>
    end
    results = run(suite);
    n = numel(results);
    name = strings(n, 1);
    passed = false(n, 1);
    failed = false(n, 1);
    incomplete = false(n, 1);
    duration_s = nan(n, 1);
    diagnostic = strings(n, 1);
    for k = 1:n
        name(k) = string(results(k).Name);
        passed(k) = logical(results(k).Passed);
        failed(k) = logical(results(k).Failed);
        incomplete(k) = logical(results(k).Incomplete);
        duration_s(k) = double(results(k).Duration);
        diagnostic(k) = testDiagnostic(results(k));
    end
    testTable = table(name, passed, failed, incomplete, duration_s, ...
        diagnostic);
    stage = stageRecord("COMPLETED", "", "");
catch exception
    testTable = table("CLASS_TEST_EXECUTION", false, true, false, NaN, ...
        string(exception.identifier) + ": " + string(exception.message), ...
        'VariableNames', {'name', 'passed', 'failed', 'incomplete', ...
        'duration_s', 'diagnostic'});
    stage = stageRecord("FAILED", string(exception.identifier), ...
        string(exception.message));
end
end

function value = testDiagnostic(result)
if result.Passed && ~result.Incomplete
    value = "";
    return;
end
try
    records = result.Details.DiagnosticRecord;
    parts = strings(numel(records), 1);
    for k = 1:numel(records)
        parts(k) = string(records(k).Report);
    end
    value = strjoin(parts, newline);
catch
    value = "Diagnostic record unavailable.";
end
end

% -------------------------------------------------------------------------
function [evidence, stage] = executeShadowComparison(plan, mcfg, scfg, ...
        thresholds)
safeResetRunner();
cleanupRunner = onCleanup(@() safeResetRunner());
path = reference_path_library("straight", ...
    struct('length', plan.path_length_m));
validation = reference_path_validate(path, reference_config());
if ~validation.pass
    error('PFCS:MHEAcceptance:Path', ...
        'The predeclared short Plant-Known path failed validation.');
end
initial = struct('ey', plan.initial_ey_m, ...
    'ePsi', plan.initial_epsi_rad);
override = struct('rhoCalpha', plan.rho_calpha);

offRun = fixed_mpc_scenario_runner(path, plan.speed_mps, plan.load_id, ...
    plan.sensor_profile, plan.random_seed, initial, override, plan.t_end_s);
safeResetRunner();
onRun = mhe_shadow_scenario_runner(path, plan.speed_mps, plan.load_id, ...
    plan.sensor_profile, plan.random_seed, initial, override, plan.t_end_s, ...
    plan.mhe_mode);
if string(offRun.execution_status) ~= "COMPLETED" || ...
        string(onRun.execution_status) ~= "COMPLETED"
    error('PFCS:MHEAcceptance:ScenarioExecution', ...
        'The shadow off/on Plant-Known comparison did not complete.');
end

isolation = mhe_shadow_isolation_audit(char(onRun.meta.harness.model), true);
fixed = assessFixedEquivalence(offRun, onRun, thresholds);
[causal, sameCore, online] = assessOnlineMhe(onRun, mcfg, scfg, ...
    thresholds);

evidence.schema_version = "PFCS_MHE_SHADOW_COMPARISON_V1";
evidence.off = offRun;
evidence.on = onRun;
evidence.path_validation = validation;
evidence.isolation = isolation;
evidence.fixed = fixed;
evidence.causal = causal;
evidence.same_core = sameCore;
evidence.online = online;
stage = stageRecord("COMPLETED", "", "");
clear cleanupRunner;
end

function fixed = assessFixedEquivalence(offRun, onRun, thresholds)
fixed.command_bit_identical = logEqual(offRun.logs.applied, ...
    onRun.logs.applied, thresholds.fixed_command_abs_tolerance, []);
fixed.truth_bit_identical = logEqual(offRun.logs.truth, onRun.logs.truth, ...
    thresholds.fixed_behavior_abs_tolerance, []);
fixed.sensor_bit_identical = logEqual(offRun.logs.sensor, ...
    onRun.logs.sensor, thresholds.fixed_behavior_abs_tolerance, []);
fixed.provenance_bit_identical = logEqual(offRun.logs.provenance, ...
    onRun.logs.provenance, thresholds.fixed_behavior_abs_tolerance, []);
% Controller wall-clock fields are explicitly indicative and may change
% when a shadow solver consumes CPU.  Every behavioral field remains exact.
fixed.controller_excluded_timing_columns = [8, 14, 15, 16, 19, 20, 21, 24];
fixed.controller_behavior_bit_identical = logEqual( ...
    offRun.logs.controller, onRun.logs.controller, ...
    thresholds.fixed_behavior_abs_tolerance, ...
    fixed.controller_excluded_timing_columns);
fixed.termination_identical = isequaln(offRun.termination, onRun.termination);
fixed.pass = fixed.command_bit_identical && fixed.truth_bit_identical && ...
    fixed.sensor_bit_identical && fixed.provenance_bit_identical && ...
    fixed.controller_behavior_bit_identical && fixed.termination_identical;
end

function [causal, sameCore, online] = assessOnlineMhe(onRun, mcfg, scfg, ...
        thresholds)
if ~isfield(onRun.logs, 'mhe') || ~onRun.logs.mhe.enabled
    error('PFCS:MHEAcceptance:ShadowLog', ...
        'The enabled scenario did not return MHE Analysis logs.');
end
batchSchema = sensor_mhe_batch_schema(scfg);
arrivalLog = onRun.logs.mhe.arrivals;
active = isfinite(arrivalLog.values(:, batchSchema.schemaCodeIndex));
inactiveValues = arrivalLog.values(~active, :);
inactiveClean = isempty(inactiveValues) || all(isnan(inactiveValues(:)));
if ~any(active) || ~inactiveClean
    error('PFCS:MHEAcceptance:ArrivalMarkers', ...
        'The MHE arrival log has no active rows or dirty inactive rows.');
end
batchRows = arrivalLog.values(active, :);
batchLogTimes = arrivalLog.t(active);
[~, batchMeta] = sensor_mhe_batch_decode(batchRows, scfg);
tickTolerance = 1e-10 * max(1, max(abs(batchMeta.tTick)));
ticksMatch = all(abs(batchLogTimes(:) - batchMeta.tTick(:)) <= ...
    tickTolerance);
if ~ticksMatch
    error('PFCS:MHEAcceptance:ArrivalLogClock', ...
        'Active MHE batch headers do not match their log times.');
end

maxFutureMargin = -inf;
minAvailabilityMargin = inf;
eventCount = 0;
for k = 1:size(batchRows, 1)
    [single, singleMeta] = sensor_mhe_batch_decode(batchRows(k, :), scfg);
    for c = 1:4
        if ~isempty(single(c).tAvail)
            maxFutureMargin = max(maxFutureMargin, ...
                max(single(c).tAvail - singleMeta.tTick));
            minAvailabilityMargin = min(minAvailabilityMargin, ...
                min(single(c).tAvail - single(c).tSample));
            eventCount = eventCount + numel(single(c).tAvail);
        end
    end
end
if eventCount == 0
    error('PFCS:MHEAcceptance:NoEvents', ...
        'The causal online batch sequence contains no measurement events.');
end
causal.schema_version = batchSchema.schema_version;
causal.active_batch_count = size(batchRows, 1);
causal.inactive_marker_count = sum(~active);
causal.inactive_markers_all_nan = inactiveClean;
causal.event_count = eventCount;
causal.max_tavail_minus_tick_s = maxFutureMargin;
causal.min_tavail_minus_tsample_s = minAvailabilityMargin;
causal.batch_ticks_match_log = ticksMatch;
causal.pass = maxFutureMargin <= tickTolerance && ...
    minAvailabilityMargin >= -tickTolerance;

commands = sampleLogAtTicks(onRun.logs.applied, batchMeta.tTick(:));
onlineEstimate = sampleLogAtTicks(onRun.logs.mhe.estimate, ...
    batchMeta.tTick(:));
onlineDiagnostic = sampleLogAtTicks(onRun.logs.mhe.diagnostic, ...
    batchMeta.tTick(:));
[offlineEstimate, offlineDiagnostic] = mhe_offline_replay( ...
    batchRows, commands(:, 1), mcfg, scfg, "M0");
outputSchema = mhe_output_schema("schema", mcfg.stateCount);
timingColumns = [outputSchema.diagnostic.solveTimeMs, ...
    outputSchema.diagnostic.deadlineExceeded];
deterministicColumns = setdiff(1:outputSchema.diagnosticWidth, ...
    timingColumns);
[estimateEqual, estimateMaxDiff] = numericEqual(onlineEstimate, ...
    offlineEstimate, thresholds.shared_core_abs_tolerance);
[diagnosticEqual, diagnosticMaxDiff] = numericEqual( ...
    onlineDiagnostic(:, deterministicColumns), ...
    offlineDiagnostic(:, deterministicColumns), ...
    thresholds.shared_core_abs_tolerance);
sameCore.estimate_equal = estimateEqual;
sameCore.diagnostic_equal_excluding_timing = diagnosticEqual;
sameCore.excluded_diagnostic_columns = timingColumns;
sameCore.max_estimate_abs_difference = estimateMaxDiff;
sameCore.max_diagnostic_abs_difference = diagnosticMaxDiff;
sameCore.pass = estimateEqual && diagnosticEqual;

online = summarizeOnline(onlineEstimate, onlineDiagnostic, mcfg, ...
    thresholds);
end

function online = summarizeOnline(estimateLog, diagnosticLog, mcfg, ...
        thresholds)
schema = mhe_output_schema("schema", mcfg.stateCount);
d = schema.diagnostic;
tol = 1e-10;
postWindow = diagnosticLog(:, d.tWindow) >= ...
    mcfg.runtime.windowLength - tol;
valid = estimateLog(:, schema.estimate.valid) == 1 & ...
    diagnosticLog(:, d.valid) == 1;
postValid = postWindow & valid;
theta = estimateLog(:, schema.estimate.theta);
expectedTheta = repmat(mcfg.theta0(:).', size(theta, 1), 1);
thetaNominal = isequaln(theta, expectedTheta);
modeM0 = all(estimateLog(:, schema.estimate.publishedMode) == ...
    mhe_output_schema("mode_code", "M0"));
postAllValid = any(postWindow) && all(valid(postWindow));

statusNames = strings(size(diagnosticLog, 1), 1);
for k = 1:size(diagnosticLog, 1)
    decoded = mhe_output_schema("decode", estimateLog(k, :), ...
        diagnosticLog(k, :), mcfg.stateCount);
    statusNames(k) = decoded.solverStatus;
end
solveAttempt = postWindow & isfinite(diagnosticLog(:, d.solveTimeMs)) & ...
    diagnosticLog(:, d.solveTimeMs) > 0 & ...
    statusNames ~= "NOT_RUN" & statusNames ~= "WINDOW_EMPTY";
solveTimes = diagnosticLog(solveAttempt, d.solveTimeMs);
deadlineFlags = diagnosticLog(solveAttempt, d.deadlineExceeded) == 1;
if isempty(solveTimes)
    maximum = NaN;
    medianValue = NaN;
    p95 = NaN;
else
    maximum = max(solveTimes);
    medianValue = median(solveTimes);
    ordered = sort(solveTimes);
    p95 = ordered(max(1, ceil(0.95 * numel(ordered))));
end
online.tick_count = size(estimateLog, 1);
online.post_window_tick_count = sum(postWindow);
online.solve_attempt_count = sum(solveAttempt);
online.valid_tick_count = sum(postValid);
online.invalid_post_window_tick_count = sum(postWindow & ~valid);
online.solver_statuses = unique(statusNames, 'stable');
online.theta_bit_exact_theta0 = thetaNominal;
online.published_mode_all_m0 = modeM0;
online.max_solve_time_ms = maximum;
online.median_solve_time_ms = medianValue;
online.p95_solve_time_ms = p95;
online.deadline_exceeded_count = sum(deadlineFlags);
online.solve_status_pass = postAllValid && thetaNominal && modeM0 && ...
    sum(postValid) >= thresholds.minimum_post_window_valid_ticks;
online.realtime_budget_pass = ~isempty(solveTimes) && ...
    all(isfinite(solveTimes)) && all(solveTimes <= thresholds.deadline_ms) && ...
    ~any(deadlineFlags);
end
function values = sampleLogAtTicks(log, ticks)
values = nan(numel(ticks), size(log.values, 2));
for k = 1:numel(ticks)
    tol = 1e-10 * max(1, abs(ticks(k)));
    matches = find(abs(log.t - ticks(k)) <= tol);
    if isempty(matches)
        error('PFCS:MHEAcceptance:MissingLogTick', ...
            'A required Analysis log has no row at %.17g s.', ticks(k));
    end
    values(k, :) = log.values(matches(end), :);
end
end

function tf = logEqual(first, second, tolerance, excludedColumns)
if ~isequaln(first.t, second.t)
    tf = false;
    return;
end
columns = setdiff(1:size(first.values, 2), excludedColumns);
if size(first.values, 2) ~= size(second.values, 2)
    tf = false;
    return;
end
[tf, ~] = numericEqual(first.values(:, columns), ...
    second.values(:, columns), tolerance);
end

function [tf, maxDifference] = numericEqual(first, second, tolerance)
if ~isequal(size(first), size(second))
    tf = false;
    maxDifference = Inf;
    return;
end
nanPairs = isnan(first) & isnan(second);
first(nanPairs) = 0;
second(nanPairs) = 0;
infPairs = isinf(first) & isinf(second) & sign(first) == sign(second);
first(infPairs) = 0;
second(infPairs) = 0;
if any(isnan(first(:))) || any(isnan(second(:))) || ...
        any(isinf(first(:))) || any(isinf(second(:)))
    tf = false;
    maxDifference = Inf;
    return;
end
if isempty(first)
    maxDifference = 0;
else
    maxDifference = max(abs(first(:) - second(:)));
end
tf = maxDifference <= tolerance;
end

% -------------------------------------------------------------------------
function checks = buildCheckTable(unitTests, unitStage, scenario, ...
        scenarioStage, sourceUnchanged, controllerUnchanged, thresholds)
testPass = unitStage.status == "COMPLETED" && ...
    sum(unitTests.failed) <= thresholds.maximum_failed_class_tests && ...
    sum(unitTests.incomplete) <= thresholds.maximum_incomplete_class_tests && ...
    all(unitTests.passed);
scenarioCompleted = scenarioStage.status == "COMPLETED";
if scenarioCompleted
    offCompleted = string(scenario.off.execution_status) == "COMPLETED";
    onCompleted = string(scenario.on.execution_status) == "COMPLETED";
    causalPass = scenario.causal.pass;
    sameCorePass = scenario.same_core.pass;
    isolationPass = scenario.isolation.pass;
    fixedPass = scenario.fixed.pass;
    onlinePass = scenario.online.solve_status_pass;
    realtimePass = scenario.online.realtime_budget_pass;
    scenarioObserved = "COMPLETED";
else
    offCompleted = false;
    onCompleted = false;
    causalPass = false;
    sameCorePass = false;
    isolationPass = false;
    fixedPass = false;
    onlinePass = false;
    realtimePass = false;
    scenarioObserved = scenarioStage.identifier + ": " + ...
        scenarioStage.message;
end

check_id = ["MHE-A01"; "MHE-A02"; "MHE-A03"; "MHE-A04"; ...
    "MHE-A05"; "MHE-A06"; "MHE-A07"; "MHE-A08"; "MHE-A09"; ...
    "MHE-A10"];
category = ["FOUNDATION"; "FOUNDATION"; "FOUNDATION"; "FOUNDATION"; ...
    "FOUNDATION"; "FOUNDATION"; "FOUNDATION"; "FOUNDATION"; ...
    "MODEL_VALIDITY"; "REALTIME_BUDGET"];
requirement = [ ...
    "Declared source hashes remain unchanged during acceptance"; ...
    "Frozen Fixed-MPC configuration identity remains unchanged"; ...
    "All declared class-based MHE/Sensor tests pass"; ...
    "Plant-Known shadow-off scenario completes"; ...
    "Same Plant-Known shadow-on scenario completes"; ...
    "Every MHE event is an arrived measurement with no future sample"; ...
    "Offline replay matches online outputs from the shared runtime core"; ...
    "MHE shadow has Analysis-only wiring and Fixed behavior is unchanged"; ...
    "Post-window M0 solves are valid and publish bit-exact theta0"; ...
    "Every post-window online MHE solve attempt is at or below 20 ms"];
passed = [sourceUnchanged; controllerUnchanged; testPass; offCompleted; ...
    onCompleted; causalPass; sameCorePass; isolationPass && fixedPass; ...
    onlinePass; realtimePass];
observed = [string(sourceUnchanged); string(controllerUnchanged); ...
    sprintf('%d/%d passed; %d failed; %d incomplete', ...
    sum(unitTests.passed), height(unitTests), sum(unitTests.failed), ...
    sum(unitTests.incomplete)); scenarioObserved; scenarioObserved; ...
    observedCausal(scenario, scenarioCompleted); ...
    observedSameCore(scenario, scenarioCompleted); ...
    observedIsolation(scenario, scenarioCompleted); ...
    observedOnline(scenario, scenarioCompleted); ...
    observedRealtime(scenario, scenarioCompleted, thresholds)];
checks = table(check_id, category, requirement, logical(passed), observed, ...
    'VariableNames', {'check_id', 'category', 'requirement', 'passed', ...
    'observed'});
end

function value = observedCausal(scenario, available)
if ~available
    value = "NOT_AVAILABLE";
else
    value = sprintf('batches=%d, events=%d, max(tAvail-tTick)=%.9g s', ...
        scenario.causal.active_batch_count, scenario.causal.event_count, ...
        scenario.causal.max_tavail_minus_tick_s);
end
end

function value = observedSameCore(scenario, available)
if ~available
    value = "NOT_AVAILABLE";
else
    value = sprintf('estimate max diff=%.9g, diagnostic max diff=%.9g', ...
        scenario.same_core.max_estimate_abs_difference, ...
        scenario.same_core.max_diagnostic_abs_difference);
end
end

function value = observedIsolation(scenario, available)
if ~available
    value = "NOT_AVAILABLE";
else
    value = "isolation=" + string(scenario.isolation.pass) + ...
        ", fixed_behavior=" + string(scenario.fixed.pass) + ...
        ", command_bit_identical=" + ...
        string(scenario.fixed.command_bit_identical);
end
end

function value = observedOnline(scenario, available)
if ~available
    value = "NOT_AVAILABLE";
else
    value = "valid/post-window=" + ...
        string(scenario.online.valid_tick_count) + "/" + ...
        string(scenario.online.post_window_tick_count) + ...
        ", attempts=" + string(scenario.online.solve_attempt_count) + ...
        ", statuses=" + strjoin(scenario.online.solver_statuses, '/');
end
end

function value = observedRealtime(scenario, available, thresholds)
if ~available
    value = "NOT_AVAILABLE; budget=" + string(thresholds.deadline_ms) + ...
        " ms";
else
    value = sprintf('max=%.9g ms, p95=%.9g ms, overruns=%d, budget=%.9g ms', ...
        scenario.online.max_solve_time_ms, ...
        scenario.online.p95_solve_time_ms, ...
        scenario.online.deadline_exceeded_count, thresholds.deadline_ms);
end
end

% -------------------------------------------------------------------------
function lines = predeclarationLines(plan, thresholds, mcfg, scfg, ...
        controller, code)
lines = [ ...
    "MHE 模块验收事前声明"; ...
    "schema_version=" + plan.schema_version; ...
    "status=" + plan.status; ...
    "dataset_role=" + plan.dataset_role; ...
    "study_purpose=" + plan.study_purpose; ...
    "conclusion_allowed=false"; ...
    "plant=" + plan.plant; ...
    "path_id=" + plan.path_id; ...
    "path_length_m=" + string(plan.path_length_m); ...
    "speed_mps=" + string(plan.speed_mps); ...
    "load_id=" + plan.load_id; ...
    "sensor_profile=" + plan.sensor_profile; ...
    "random_seed=" + string(plan.random_seed); ...
    "initial_ey_m=" + string(plan.initial_ey_m); ...
    "initial_epsi_rad=" + string(plan.initial_epsi_rad); ...
    "rho_calpha=" + string(plan.rho_calpha); ...
    "t_end_s=" + string(plan.t_end_s); ...
    "mhe_mode=" + plan.mhe_mode; ...
    "mhe_runtime_profile=" + mcfg.runtime.profileId; ...
    "mhe_window_s=" + string(mcfg.runtime.windowLength); ...
    "sensor_max_delay_s=" + string(max([scfg.channels.delay])); ...
    "deadline_ms=" + string(thresholds.deadline_ms); ...
    "deadline_rule=" + thresholds.deadline_rule; ...
    "shared_core_abs_tolerance=" + ...
        string(thresholds.shared_core_abs_tolerance); ...
    "fixed_command_abs_tolerance=0"; ...
    "failure_or_rescope_lifecycle=OPEN"; ...
    "wall_clock_semantics=" + plan.wall_clock_semantics; ...
    "weight_set_hash=" + controller.weight_set_hash; ...
    "controller_config_hash=" + controller.controller_config_hash; ...
    "nonweight_config_hash=" + controller.nonweight_config_hash; ...
    "solver_profile_hash=" + controller.solver_profile_hash; ...
    "declared_code_hash_count=" + string(height(code)); ...
    "declared_code_hash_file=code_hashes_before.csv"; ...
    "excluded_scope=" + strjoin(plan.excluded_scope, ','); ...
    "result_lifecycle_state=OPEN_UNTIL_FINAL_CLASSIFICATION"];
end

function lines = reportLines(meta, unitTests, scenario, scenarioStage, checks)
lines = [ ...
    "MHE 模块验收报告"; ...
    "schema_version=" + meta.schema_version; ...
    "status=" + meta.status; ...
    "dataset_role=" + meta.dataset_role; ...
    "study_purpose=" + meta.study_purpose; ...
    "conclusion_allowed=false"; ...
    "functional_acceptance_passed=" + ...
        string(meta.functional_acceptance_passed); ...
    "realtime_budget_passed=" + string(meta.realtime_budget_passed); ...
    "planned_lifecycle_action=" + meta.planned_lifecycle_action; ...
    "checks_passed=" + string(sum(checks.passed)) + "/" + ...
        string(height(checks)); ...
    "class_tests_passed=" + string(sum(unitTests.passed)) + "/" + ...
        string(height(unitTests)); ...
    "scenario_stage=" + scenarioStage.status; ...
    "scenario_error=" + scenarioStage.identifier + ": " + ...
        scenarioStage.message; ...
    reportScenarioLines(scenario, scenarioStage.status == "COMPLETED"); ...
    "限制：仅为 Plant-Known 短场景模块验收；未运行正式矩阵、" + ...
        "Plant-Unknown 或 ANMPC，不能形成论文性能结论。"];
end

function lines = reportScenarioLines(scenario, available)
if ~available
    lines = "shadow 场景证据不可用";
    return;
end
lines = [ ...
    "causal_batches=" + string(scenario.causal.active_batch_count); ...
    "causal_events=" + string(scenario.causal.event_count); ...
    "same_core_pass=" + string(scenario.same_core.pass); ...
    "isolation_pass=" + string(scenario.isolation.pass); ...
    "fixed_behavior_pass=" + string(scenario.fixed.pass); ...
    "fixed_command_bit_identical=" + ...
        string(scenario.fixed.command_bit_identical); ...
    "online_valid_ticks=" + string(scenario.online.valid_tick_count); ...
    "online_post_window_ticks=" + ...
        string(scenario.online.post_window_tick_count); ...
    "online_solve_attempts=" + ...
        string(scenario.online.solve_attempt_count); ...
    "online_solver_statuses=" + ...
        strjoin(scenario.online.solver_statuses, ','); ...
    "online_max_solve_time_ms=" + ...
        string(scenario.online.max_solve_time_ms); ...
    "online_p95_solve_time_ms=" + ...
        string(scenario.online.p95_solve_time_ms); ...
    "online_deadline_exceeded_count=" + ...
        string(scenario.online.deadline_exceeded_count)];
end

% -------------------------------------------------------------------------
function files = declaredCodeFiles(rootDir, srcDir, testsDir)
files = string(fullfile(rootDir, 'run_mhe_module_acceptance.m'));
mheFiles = dir(fullfile(srcDir, 'mhe*.m'));
files = [files; string(fullfile({mheFiles.folder}, {mheFiles.name})).'];
supportNames = [ ...
    "sensor_config.m", "sensor_history.m", "sensor_measurement_model.m", ...
    "sensor_mhe_batch_build.m", "sensor_mhe_batch_decode.m", ...
    "sensor_mhe_batch_schema.m", "sensor_provenance_build.m", ...
    "sensor_provenance_isolation_audit.m", ...
    "sensor_provenance_reconstruct.m", "sensor_provenance_schema.m", ...
    "sensor_sfun.m", "sensor_stream_generate.m", ...
    "sensor_synchronizer.m", "sensor_synchronizer_rebuild.m", ...
    "fixed_mpc_scenario_runner.m", "plant_known_18state_sfun.m", ...
    "controller_sfun.m", "controller_config.m", ...
    "controller_theta_nominal.m", ...
    "reference_config.m", "reference_path_builder.m", ...
    "reference_path_library.m", "reference_path_validate.m", ...
    "pfcs_controller_config_fingerprint.m", "pfcs_result_lifecycle.m"];
files = [files; fullfile(string(srcDir), supportNames(:)); ...
    string(fullfile(rootDir, 'init_pfcs18_params.m'))];
files = [files; declaredTestFiles(testsDir).'];
files = unique(files, 'stable');
for k = 1:numel(files)
    if ~isfile(files(k))
        error('PFCS:MHEAcceptance:MissingCode', ...
            'Missing declared acceptance code file %s.', files(k));
    end
end
end

function snapshots = fileSnapshots(files, rootDir)
n = numel(files);
relative_path = strings(n, 1);
bytes = zeros(n, 1);
modified_datenum = zeros(n, 1);
sha256 = strings(n, 1);
for k = 1:n
    info = dir(char(files(k)));
    if isempty(info)
        error('PFCS:MHEAcceptance:SnapshotMissing', ...
            'Cannot snapshot missing file %s.', files(k));
    end
    relative_path(k) = projectRelativePath(files(k), rootDir);
    bytes(k) = info.bytes;
    modified_datenum(k) = info.datenum;
    sha256(k) = fileSha256(files(k));
end
snapshots = table(relative_path, bytes, modified_datenum, sha256);
end

function tf = snapshotsEqual(before, after)
tf = height(before) == height(after) && ...
    isequal(before.relative_path, after.relative_path) && ...
    isequal(before.bytes, after.bytes) && ...
    isequal(before.sha256, after.sha256);
end

function value = projectRelativePath(pathValue, rootDir)
root = string(char(java.io.File(rootDir).getCanonicalPath()));
pathValue = string(char(java.io.File(char(pathValue)).getCanonicalPath()));
prefix = root + string(filesep);
if ispc
    inside = startsWith(lower(pathValue), lower(prefix));
else
    inside = startsWith(pathValue, prefix);
end
if ~inside
    error('PFCS:MHEAcceptance:CodeOutsideProject', ...
        'Declared code file is outside fresh_path_following.');
end
value = extractAfter(pathValue, strlength(prefix));
value = replace(value, string(filesep), "/");
end

function digestText = fileSha256(pathValue)
messageDigest = java.security.MessageDigest.getInstance('SHA-256');
fid = fopen(char(pathValue), 'rb');
if fid < 0
    error('PFCS:MHEAcceptance:HashOpen', ...
        'Cannot open %s for hashing.', pathValue);
end
cleanup = onCleanup(@() fclose(fid));
while ~feof(fid)
    data = fread(fid, 1024 * 1024, '*uint8');
    if ~isempty(data)
        messageDigest.update(typecast(data(:), 'int8'));
    end
end
digest = typecast(messageDigest.digest(), 'uint8');
digestText = lower(string(reshape(dec2hex(digest, 2).', 1, [])));
clear cleanup;
end

function identity = controllerIdentity()
ccfg = controller_config();
fingerprint = pfcs_controller_config_fingerprint(ccfg);
identity.weight_status = string(ccfg.meta.weight_status);
identity.weight_set_hash = string(fingerprint.weight_set_hash);
identity.controller_config_hash = string(fingerprint.controller_config_hash);
identity.nonweight_config_hash = string(fingerprint.nonweight_config_hash);
identity.solver_profile_hash = string(fingerprint.solver_profile_hash);
identity.frozen_weight_set_hash = ...
    string(ccfg.meta.frozen_weight_set_hash);
identity.frozen_controller_config_hash = ...
    string(ccfg.meta.frozen_controller_config_hash);
identity.frozen_nonweight_config_hash = ...
    string(ccfg.meta.frozen_nonweight_config_hash);
identity.frozen_solver_profile_hash = ...
    string(ccfg.meta.frozen_solver_profile_hash);
if identity.weight_status ~= "FROZEN_AFTER_TUNING_SET" || ...
        identity.weight_set_hash ~= identity.frozen_weight_set_hash || ...
        identity.controller_config_hash ~= ...
        identity.frozen_controller_config_hash || ...
        identity.nonweight_config_hash ~= ...
        identity.frozen_nonweight_config_hash || ...
        identity.solver_profile_hash ~= identity.frozen_solver_profile_hash
    error('PFCS:MHEAcceptance:FrozenControllerIdentity', ...
        'Live Fixed-MPC hashes do not reproduce their frozen anchors.');
end
end

% -------------------------------------------------------------------------
function evidence = emptyScenarioEvidence()
evidence.schema_version = "PFCS_MHE_SHADOW_COMPARISON_V1";
evidence.off = struct();
evidence.on = struct();
evidence.path_validation = struct();
evidence.isolation = struct('pass', false);
evidence.fixed = struct('pass', false, ...
    'command_bit_identical', false);
evidence.causal = struct('pass', false);
evidence.same_core = struct('pass', false);
evidence.online = emptyOnlineSummary();
end

function online = emptyOnlineSummary()
online.tick_count = 0;
online.post_window_tick_count = 0;
online.solve_attempt_count = 0;
online.valid_tick_count = 0;
online.invalid_post_window_tick_count = 0;
online.solver_statuses = strings(0, 1);
online.theta_bit_exact_theta0 = false;
online.published_mode_all_m0 = false;
online.max_solve_time_ms = NaN;
online.median_solve_time_ms = NaN;
online.p95_solve_time_ms = NaN;
online.deadline_exceeded_count = 0;
online.solve_status_pass = false;
online.realtime_budget_pass = false;
end

function stage = stageRecord(status, identifier, message)
stage.status = string(status);
stage.identifier = string(identifier);
stage.message = string(message);
end

function validateFinalLifecycle(inspection, sealAllowed)
if sealAllowed
    if string(inspection.state) ~= "SEALED" || ...
            ~inspection.manifest_verified || ...
            string(inspection.integrity_status) ~= "MATCH"
        error('PFCS:MHEAcceptance:Seal', ...
            'A successful acceptance was not sealed with MATCH integrity.');
    end
else
    if string(inspection.state) ~= "OPEN" || ...
            inspection.writer_lock_present
        error('PFCS:MHEAcceptance:OpenLifecycle', ...
            'A failed/RESCOPE acceptance must remain unlocked and OPEN.');
    end
end
end

function outputDir = uniqueRunDirectory(root)
stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
outputDir = fullfile(root, ['run_' stamp]);
suffix = 0;
while isfolder(outputDir)
    suffix = suffix + 1;
    outputDir = fullfile(root, sprintf('run_%s_%02d', stamp, suffix));
end
end

function value = localTimestamp()
value = string(datetime('now', 'TimeZone', 'local', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss.SSSXXX'));
end

function guardedWriteText(pathValue, lines, writeGuard)
assertGuardedWrite(pathValue, writeGuard);
fid = fopen(pathValue, 'w', 'n', 'UTF-8');
if fid < 0
    error('PFCS:MHEAcceptance:WriteText', ...
        'Cannot open %s for writing.', pathValue);
end
cleanup = onCleanup(@() fclose(fid));
for k = 1:numel(lines)
    fprintf(fid, '%s\n', lines(k));
end
clear cleanup;
end

function guardedWriteTable(value, pathValue, writeGuard)
assertGuardedWrite(pathValue, writeGuard);
try
    writetable(value, pathValue);
catch cause
    wrapped = MException('PFCS:MHEAcceptance:WriteTable', ...
        'Cannot write result table %s.', pathValue);
    wrapped = addCause(wrapped, cause);
    throw(wrapped);
end
end

function guardedSaveStruct(pathValue, values, writeGuard)
assertGuardedWrite(pathValue, writeGuard);
try
    save(pathValue, '-struct', 'values', '-v7.3');
catch cause
    wrapped = MException('PFCS:MHEAcceptance:Save', ...
        'Cannot write result MAT %s.', pathValue);
    wrapped = addCause(wrapped, cause);
    throw(wrapped);
end
end

function assertGuardedWrite(pathValue, writeGuard)
pfcs_result_lifecycle("assert_writable", writeGuard.allowed_root, ...
    writeGuard.run_directory, writeGuard.lease, pathValue);
end

function safeReleaseLifecycle(allowedRoot, runDirectory, lease)
try
    pfcs_result_lifecycle("release", allowedRoot, runDirectory, lease);
catch
end
end

function safeResetRunner()
try
    fixed_mpc_scenario_runner("reset");
catch
end
end
