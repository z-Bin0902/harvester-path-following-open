classdef pfcsEndpointCompletionPolicyTest < matlab.unittest.TestCase
    %PFCSENDPOINTCOMPLETIONPOLICYTEST Fail-closed endpoint policy tests.

    methods (TestClassSetup)
        function addSourceDirectory(testCase)
            projectRoot = fileparts(fileparts(mfilename('fullpath')));
            sourceDirectory = fullfile(projectRoot, 'src');
            testCase.applyFixture( ...
                matlab.unittest.fixtures.PathFixture(sourceDirectory));
        end
    end

    methods (Test)
        function testHealthyBoundaryCompletesAtNextTick(testCase)
            [data, policy] = boundaryCase();

            result = classify(data, policy);

            verifyHealthyNextTickCompletion(testCase, result);
        end

        function testMissingNextControllerTickIsRejected(testCase)
            [data, policy] = boundaryCase();
            data = removeControllerTicksAfterAnchor(data);

            result = classify(data, policy);

            verifyRejected(testCase, result, ...
                "NEXT_CONTROLLER_TICK_UNAVAILABLE");
            testCase.verifyFalse(result.completion_available);
            testCase.verifyFalse(result.completion_guard_evaluated);
        end

        function testTruthStillIncompleteAtNextTickIsRejected(testCase)
            [data, policy] = boundaryCase();
            data = makeTruthRemainIncomplete(data);

            result = classify(data, policy);

            verifyRejected(testCase, result, ...
                "TRUTH_INCOMPLETE_AFTER_ONE_CONTROLLER_TICK");
            testCase.verifyTrue(result.completion_guard_passed);
        end

        function testPlantInvalidDuringConfirmationIsRejected(testCase)
            [data, policy] = boundaryCase();
            data = setConfirmationGuard(data, 'truth_time_s', ...
                'truth_guard_plant_invalid');

            result = classify(data, policy);

            verifyRejected(testCase, result, ...
                "PLANT_INVALID_DURING_CONFIRMATION");
        end

        function testSolverFailureDuringConfirmationIsRejected(testCase)
            [data, policy] = boundaryCase();
            data = setNextControllerGuard(data, ...
                'controller_guard_solver_failure');

            result = classify(data, policy);

            verifyRejected(testCase, result, ...
                "SOLVER_FAILURE_DURING_CONFIRMATION");
        end

        function testFallbackDuringConfirmationIsRejected(testCase)
            [data, policy] = boundaryCase();
            data = setNextControllerGuard(data, ...
                'controller_guard_fallback');

            result = classify(data, policy);

            verifyRejected(testCase, result, ...
                "SOLVER_FALLBACK_DURING_CONFIRMATION");
        end

        function testControllerFaultDuringConfirmationIsRejected(testCase)
            [data, policy] = boundaryCase();
            data = setNextControllerGuard(data, ...
                'controller_guard_controller_fault');

            result = classify(data, policy);

            verifyRejected(testCase, result, ...
                "CONTROLLER_FAULT_DURING_CONFIRMATION");
        end

        function testSensorInvalidDuringConfirmationIsRejected(testCase)
            [data, policy] = boundaryCase();
            data = setConfirmationGuard(data, 'sensor_time_s', ...
                'sensor_guard_link_invalid');

            result = classify(data, policy);

            verifyRejected(testCase, result, ...
                "SENSOR_OR_REFERENCE_INVALID_DURING_CONFIRMATION");
        end

        function testReferenceInvalidDuringConfirmationIsRejected(testCase)
            [data, policy] = boundaryCase();
            data = setNextControllerGuard(data, ...
                'controller_guard_link_invalid');

            result = classify(data, policy);

            verifyRejected(testCase, result, ...
                "SENSOR_OR_REFERENCE_INVALID_DURING_CONFIRMATION");
        end

        function testConstraintViolationDuringConfirmationIsRejected(testCase)
            [data, policy] = boundaryCase();
            data = setNextControllerGuard(data, ...
                'controller_guard_constraint_violation');

            result = classify(data, policy);

            verifyRejected(testCase, result, ...
                "CONSTRAINT_VIOLATION_DURING_CONFIRMATION");
        end

        function testNonfiniteDataInEveryLogDomainIsRejected(testCase)
            [data, policy] = boundaryCase();

            verifyEveryDataDomainFailsClosed(testCase, data, policy);
        end

        function testTruthOnlyAtSecondTickDoesNotRollGrace(testCase)
            [data, policy] = boundaryCase();
            data = makeTruthReachOnlyAtSecondTick(data);

            result = classify(data, policy);

            verifyNoRollingGrace(testCase, result, data);
        end

        function testFaultAtStrictSameTickOverridesCompletion(testCase)
            [data, policy] = strictSameTickCase();
            data = setAnchorControllerGuard(data, ...
                'controller_guard_controller_fault');

            result = classify(data, policy);

            verifyRejected(testCase, result, ...
                "CONTROLLER_FAULT_DURING_CONFIRMATION");
            testCase.verifyFalse(result.completion_grace_used);
            testCase.verifyEqual(result.completion_confirmation_tick_count, 0);
        end
    end
end

function [data, policy] = boundaryCase()
data.controller_time_s = (0:0.1:0.3).';
data.truth_time_s = (0:0.05:0.3).';
data.sensor_time_s = data.controller_time_s;
data.applied_time_s = data.controller_time_s;
data.controller_path_end_time_s = 0.1;
data.available_log_end_time_s = 0.3;
data.runner_path_end_reached = true;
data.strict_path_completed = false;
data.truth_path_end_at_controller = [false; false; true; true];
data.measured_sstar_m = [9.80; 10.00; 10.10; 10.20];
data.truth_sstar_m = [9.70; 9.98; 10.06; 10.14];

controllerCount = numel(data.controller_time_s);
truthCount = numel(data.truth_time_s);
sensorCount = numel(data.sensor_time_s);
appliedCount = numel(data.applied_time_s);
data.controller_guard_solver_failure = false(controllerCount, 1);
data.controller_guard_fallback = false(controllerCount, 1);
data.controller_guard_controller_fault = false(controllerCount, 1);
data.controller_guard_constraint_violation = false(controllerCount, 1);
data.controller_guard_plant_invalid = false(controllerCount, 1);
data.controller_guard_data_invalid = false(controllerCount, 1);
data.controller_guard_link_invalid = false(controllerCount, 1);
data.truth_guard_constraint_violation = false(truthCount, 1);
data.truth_guard_plant_invalid = false(truthCount, 1);
data.truth_guard_data_invalid = false(truthCount, 1);
data.sensor_guard_data_invalid = false(sensorCount, 1);
data.sensor_guard_link_invalid = false(sensorCount, 1);
data.applied_guard_data_invalid = false(appliedCount, 1);

policy.completionPolicyId = ...
    "PFCS_ENDPOINT_COMPLETION_POLICY_ONE_TICK_V1";
policy.completionMaxGraceControllerTicks = 1;
policy.completionRequireSafeGrace = true;
policy.controllerTsS = 0.1;
policy.timeComparisonToleranceS = 1.0e-9;
end

function [data, policy] = strictSameTickCase()
[data, policy] = boundaryCase();
anchorIndex = controllerAnchorIndex(data);
data.strict_path_completed = true;
data.truth_path_end_at_controller(anchorIndex) = true;
data.truth_sstar_m(anchorIndex) = 10.0;
end

function result = classify(data, policy)
result = pfcs_classify_endpoint_completion(data, policy);
end

function data = removeControllerTicksAfterAnchor(data)
lastIndex = controllerAnchorIndex(data);
fields = { ...
    'controller_time_s', 'truth_path_end_at_controller', ...
    'measured_sstar_m', 'truth_sstar_m', ...
    'controller_guard_solver_failure', 'controller_guard_fallback', ...
    'controller_guard_controller_fault', ...
    'controller_guard_constraint_violation', ...
    'controller_guard_plant_invalid', ...
    'controller_guard_data_invalid', ...
    'controller_guard_link_invalid'};
for i = 1:numel(fields)
    name = fields{i};
    data.(name) = data.(name)(1:lastIndex);
end
data.available_log_end_time_s = min([data.controller_time_s(end), ...
    data.truth_time_s(end), data.sensor_time_s(end), ...
    data.applied_time_s(end)]);
end

function data = makeTruthRemainIncomplete(data)
firstGraceIndex = nextControllerIndex(data);
data.truth_path_end_at_controller(firstGraceIndex:end) = false;
data.truth_sstar_m(firstGraceIndex:end) = 9.99;
end

function data = makeTruthReachOnlyAtSecondTick(data)
firstGraceIndex = nextControllerIndex(data);
secondGraceIndex = firstGraceIndex + 1;
data.truth_path_end_at_controller(firstGraceIndex) = false;
data.truth_sstar_m(firstGraceIndex) = 9.99;
data.truth_path_end_at_controller(secondGraceIndex) = true;
data.truth_sstar_m(secondGraceIndex) = 10.04;
end

function data = setNextControllerGuard(data, fieldName)
index = nextControllerIndex(data);
data.(fieldName)(index) = true;
end

function data = setAnchorControllerGuard(data, fieldName)
index = controllerAnchorIndex(data);
data.(fieldName)(index) = true;
end

function data = setConfirmationGuard(data, timeField, guardField)
confirmationTime = nextControllerTime(data);
index = exactTimeIndex(data.(timeField), confirmationTime);
data.(guardField)(index) = true;
end

function index = controllerAnchorIndex(data)
index = exactTimeIndex(data.controller_time_s, ...
    data.controller_path_end_time_s);
end

function index = nextControllerIndex(data)
index = controllerAnchorIndex(data) + 1;
end

function time = nextControllerTime(data)
time = data.controller_time_s(nextControllerIndex(data));
end

function index = exactTimeIndex(time, target)
tolerance = 1.0e-12 * max(1, abs(target));
index = find(abs(time - target) <= tolerance, 1, 'first');
if isempty(index)
    error('PFCS:EndpointCompletionTest:MissingFixtureTime', ...
        'The synthetic fixture does not contain the requested time.');
end
end

function verifyHealthyNextTickCompletion(testCase, result)
testCase.verifyEqual(result.completion_status, ...
    "COMPLETED_AT_NEXT_CONTROLLER_TICK");
testCase.verifyEqual(result.completion_failure_reason, "NONE");
testCase.verifyTrue(result.completion_available);
testCase.verifyTrue(result.completion_path_completed);
testCase.verifyTrue(result.completion_grace_used);
testCase.verifyTrue(result.completion_guard_passed);
testCase.verifyEqual(result.completion_confirmation_tick_count, 1);
testCase.verifyEqual(result.completion_confirmation_delay_s, 0.1, ...
    'AbsTol', 1.0e-12);
end

function verifyRejected(testCase, result, expectedReason)
testCase.verifyEqual(result.completion_status, "INCOMPLETE");
testCase.verifyEqual(result.completion_failure_reason, expectedReason);
testCase.verifyFalse(result.completion_path_completed);
end

function verifyEveryDataDomainFailsClosed(testCase, data, policy)
cases = { ...
    'controller_time_s', 'controller_guard_data_invalid'; ...
    'truth_time_s', 'truth_guard_data_invalid'; ...
    'sensor_time_s', 'sensor_guard_data_invalid'; ...
    'applied_time_s', 'applied_guard_data_invalid'};
for i = 1:size(cases, 1)
    mutated = setConfirmationGuard(data, cases{i, 1}, cases{i, 2});
    result = classify(mutated, policy);
    verifyRejected(testCase, result, ...
        "NONFINITE_OR_MISSING_CONFIRMATION_DATA");
end
end

function verifyNoRollingGrace(testCase, result, data)
verifyRejected(testCase, result, ...
    "TRUTH_INCOMPLETE_AFTER_ONE_CONTROLLER_TICK");
testCase.verifyTrue(data.truth_path_end_at_controller( ...
    nextControllerIndex(data) + 1));
testCase.verifyEqual(result.completion_confirmation_time_s, ...
    nextControllerTime(data), 'AbsTol', 1.0e-12);
testCase.verifyEqual(result.completion_confirmation_tick_count, 1);
testCase.verifyTrue(result.completion_grace_used);
end
