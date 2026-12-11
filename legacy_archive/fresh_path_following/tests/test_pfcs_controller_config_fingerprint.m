function tests = test_pfcs_controller_config_fingerprint
%TEST_PFCS_CONTROLLER_CONFIG_FINGERPRINT Behavioral hash partition tests.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
projectRoot = fileparts(fileparts(mfilename('fullpath')));
sourceDirectory = fullfile(projectRoot, 'src');
addpath(sourceDirectory);
testCase.TestData.SourceDirectory = sourceDirectory;
end

function teardownOnce(testCase)
rmpath(testCase.TestData.SourceDirectory);
end

function testIdenticalConfigurationIsStable(testCase)
ccfg = controller_config();
first = pfcs_controller_config_fingerprint(ccfg);
second = pfcs_controller_config_fingerprint(ccfg);

verifyEqual(testCase, first.weight_set_hash, second.weight_set_hash);
verifyEqual(testCase, first.nonweight_config_hash, ...
    second.nonweight_config_hash);
verifyEqual(testCase, first.solver_profile_hash, ...
    second.solver_profile_hash);
verifyEqual(testCase, first.controller_config_hash, ...
    second.controller_config_hash);
verifyEqual(testCase, first.weight_set_canonical_json, ...
    second.weight_set_canonical_json);
verifyEqual(testCase, first.nonweight_config_canonical_json, ...
    second.nonweight_config_canonical_json);
verifyEqual(testCase, first.solver_profile_canonical_json, ...
    second.solver_profile_canonical_json);
verifyEqual(testCase, first.controller_config_canonical_json, ...
    second.controller_config_canonical_json);

verifyEqual(testCase, ...
    numel(fieldnames(first.behavior_snapshot.weight_set)), 9);
verifyHashShape(testCase, first.weight_set_hash);
verifyHashShape(testCase, first.nonweight_config_hash);
verifyHashShape(testCase, first.solver_profile_hash);
verifyHashShape(testCase, first.controller_config_hash);
end

function testChangingOneWeightChangesOnlyWeightAndController(testCase)
baselineConfig = controller_config();
changedConfig = baselineConfig;
changedConfig.qEy = baselineConfig.qEy + 1;

baseline = pfcs_controller_config_fingerprint(baselineConfig);
changed = pfcs_controller_config_fingerprint(changedConfig);

verifyNotEqual(testCase, changed.weight_set_hash, ...
    baseline.weight_set_hash);
verifyEqual(testCase, changed.nonweight_config_hash, ...
    baseline.nonweight_config_hash);
verifyEqual(testCase, changed.solver_profile_hash, ...
    baseline.solver_profile_hash);
verifyNotEqual(testCase, changed.controller_config_hash, ...
    baseline.controller_config_hash);
end

function testChangingPredictionHorizonChangesNonweightAndController(testCase)
baselineConfig = controller_config();
changedConfig = baselineConfig;
changedConfig.Np = baselineConfig.Np + 1;

baseline = pfcs_controller_config_fingerprint(baselineConfig);
changed = pfcs_controller_config_fingerprint(changedConfig);

verifyEqual(testCase, changed.weight_set_hash, baseline.weight_set_hash);
verifyEqual(testCase, changed.solver_profile_hash, ...
    baseline.solver_profile_hash);
verifyNotEqual(testCase, changed.nonweight_config_hash, ...
    baseline.nonweight_config_hash);
verifyNotEqual(testCase, changed.controller_config_hash, ...
    baseline.controller_config_hash);
end

function testChangingSolverToleranceChangesSolverNonweightAndController( ...
        testCase)
baselineConfig = controller_config();
changedConfig = baselineConfig;
newTolerance = 10 * baselineConfig.solverOptions.StepTolerance;
changedConfig.solverOptions = optimoptions( ...
    baselineConfig.solverOptions, 'StepTolerance', newTolerance);
changedConfig.solverStepTolerance = ...
    changedConfig.solverOptions.StepTolerance;

baseline = pfcs_controller_config_fingerprint(baselineConfig);
changed = pfcs_controller_config_fingerprint(changedConfig);

verifyEqual(testCase, changed.weight_set_hash, baseline.weight_set_hash);
verifyNotEqual(testCase, changed.solver_profile_hash, ...
    baseline.solver_profile_hash);
verifyNotEqual(testCase, changed.nonweight_config_hash, ...
    baseline.nonweight_config_hash);
verifyNotEqual(testCase, changed.controller_config_hash, ...
    baseline.controller_config_hash);
end

function testChangingWeightStatusDoesNotChangeBehaviorHashes(testCase)
baselineConfig = controller_config();
changedConfig = baselineConfig;
changedConfig.meta.weight_status = "FROZEN_TUNED";

baseline = pfcs_controller_config_fingerprint(baselineConfig);
changed = pfcs_controller_config_fingerprint(changedConfig);

verifyEqual(testCase, changed.weight_set_hash, baseline.weight_set_hash);
verifyEqual(testCase, changed.solver_profile_hash, ...
    baseline.solver_profile_hash);
verifyEqual(testCase, changed.nonweight_config_hash, ...
    baseline.nonweight_config_hash);
verifyEqual(testCase, changed.controller_config_hash, ...
    baseline.controller_config_hash);
verifyEqual(testCase, changed.weight_set_canonical_text, ...
    baseline.weight_set_canonical_text);
verifyEqual(testCase, changed.nonweight_config_canonical_text, ...
    baseline.nonweight_config_canonical_text);
verifyEqual(testCase, changed.solver_profile_canonical_text, ...
    baseline.solver_profile_canonical_text);
verifyEqual(testCase, changed.controller_config_canonical_text, ...
    baseline.controller_config_canonical_text);
end

function verifyHashShape(testCase, hash)
matched = regexp(char(hash), '^[0-9a-f]{64}$', 'once');
verifyNotEmpty(testCase, matched);
end
