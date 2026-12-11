classdef mheSfunIdempotenceTest < matlab.unittest.TestCase
    %MHESFUNIDEMPOTENCETEST Canonical clock and repeated-Outputs contract.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'tests')));
        end
    end

    methods (Test)
        function canonicalBatchClockMatchesOfflineReplay(testCase)
            result = canonicalClockEvidence();

            testCase.verifyEqual(result.onlineEstimate, ...
                result.offlineEstimate, AbsTol=1e-10);
            testCase.verifyEqual(result.onlineDiagnostic(:, result.columns), ...
                result.offlineDiagnostic(:, result.columns), AbsTol=1e-10);
            testCase.verifyEqual(result.onlineDiagnostic(:, result.tickColumn), ...
                result.headerTicks, AbsTol=0);
        end

        function repeatedOutputsDoNotRepeatCompleteWindowSolve(testCase)
            evidence = repeatedOutputsEvidence();

            testCase.verifyGreaterThan(evidence.outputsCalls, ...
                evidence.loggedTicks);
            testCase.verifyLessThan(evidence.runtimeStepCalls, ...
                evidence.outputsCalls);
            % The algebraic-loop fixture deliberately perturbs the command
            % input between Outputs calls at the solving tick; the declared
            % cache semantics recompute once per DISTINCT input snapshot,
            % so the solve count stays far below the Outputs count and at
            % least one complete-window solve must occur.
            testCase.verifyGreaterThanOrEqual(evidence.coreSolveCalls, 1);
            testCase.verifyLessThanOrEqual(evidence.coreSolveCalls, ...
                evidence.runtimeStepCalls);
            testCase.verifyLessThan(evidence.coreSolveCalls, ...
                evidence.outputsCalls);
        end
    end
end

function result = canonicalClockEvidence()
[mcfg, scfg, rows, commands] = testSequence(1.2);
[onlineEstimate, onlineDiagnostic] = runSfunModel( ...
    rows, commands, mcfg, scfg, false, false);
[offlineEstimate, offlineDiagnostic] = mhe_offline_replay( ...
    rows, commands, mcfg, scfg, "M0");
schema = mhe_output_schema();
timingColumns = [schema.diagnostic.solveTimeMs, ...
    schema.diagnostic.deadlineExceeded];
result.onlineEstimate = onlineEstimate;
result.onlineDiagnostic = onlineDiagnostic;
result.offlineEstimate = offlineEstimate;
result.offlineDiagnostic = offlineDiagnostic;
result.columns = setdiff(1:schema.diagnosticWidth, timingColumns);
result.tickColumn = schema.diagnostic.tTick;
batchSchema = sensor_mhe_batch_schema(scfg);
result.headerTicks = rows(:, batchSchema.tTickIndex);
end

function evidence = repeatedOutputsEvidence()
[mcfg, scfg, rows, commands] = testSequence(mcfgWindowLength());
[~, ~, profileInfo] = runSfunModel( ...
    rows, commands, mcfg, scfg, true, true);
names = string({profileInfo.FunctionTable.FunctionName});
calls = [profileInfo.FunctionTable.NumCalls];
evidence.outputsCalls = callCount(names, calls, "mhe_sfun>doOutputs");
evidence.runtimeStepCalls = callCount(names, calls, "mhe_runtime_step");
evidence.coreSolveCalls = callCount(names, calls, "mhe_core_solve");
evidence.loggedTicks = size(rows, 1);
end

function value = mcfgWindowLength()
% One extra tick: the measured-steer input history starts at the first
% 50 Hz steer sample (0.02 s), so the first complete window solve happens
% one tick after the nominal window length.
mcfg = mhe_config(init_pfcs18_params());
value = mcfg.runtime.windowLength + mcfg.Tsync;
end

function count = callCount(names, calls, target)
index = find(names == target, 1);
if isempty(index)
    count = 0;
else
    count = calls(index);
end
end

function [mcfg, scfg, rows, commands] = testSequence(tEnd)
mcfg = mhe_config(init_pfcs18_params());
scfg = sensor_config("SENS-IDEAL-SYNC");
batchSchema = sensor_mhe_batch_schema(scfg);
ticks = (0:scfg.Tsync:tEnd).';
streams = sensor_stream_generate(@straightTruth, tEnd, scfg, 17);
rows = nan(numel(ticks), batchSchema.width);
for tickIndex = 1:numel(ticks)
    rows(tickIndex, :) = sensor_mhe_batch_build(streams, ...
        ticks(tickIndex), ticks(tickIndex)-scfg.Tsync, scfg).';
end
commands = zeros(numel(ticks), 1);
end

function truth = straightTruth(t)
truth.X = t;
truth.Y = 0;
truth.psi = 0;
truth.vx = 1;
truth.vy = 0;
truth.r = 0;
truth.ax = 0;
truth.ay = 0;
truth.delta = 0;
truth.omegaMot = 60;
truth.cgFromRear = 1.4;
end

function [estimateLog, diagnosticLog, profileInfo] = runSfunModel( ...
        rows, commands, mcfg, scfg, algebraicLoop, collectProfile)
model = uniqueModelName();
new_system(model);
cleanup = onCleanup(@() closeTestModel(model));
assignVariables(model, rows, commands, mcfg, scfg);
configureModel(model, scfg);
buildBaseBlocks(model, algebraicLoop, mcfg);
connectBlocks(model, algebraicLoop, mcfg);
if collectProfile
    profile clear;
    profile on;
    profileCleanup = onCleanup(@() profile('off'));
end
simulationOutput = sim(model, 'StartTime', '0', ...
    'StopTime', num2str(rows(end, ...
    sensor_mhe_batch_schema(scfg).tTickIndex), 17));
if collectProfile
    profileInfo = profile('info');
    profile off;
else
    profileInfo = struct();
end
estimateLog = simulationOutput.estimateLog.signals.values;
diagnosticLog = simulationOutput.diagnosticLog.signals.values;
end

function model = uniqueModelName()
[~, token] = fileparts(tempname);
token = regexprep(token, '[^A-Za-z0-9_]', '_');
model = ['PFCS_MHE_IDEM_TEST_' token];
end

function assignVariables(model, rows, commands, mcfg, scfg)
workspace = get_param(model, 'ModelWorkspace');
assignin(workspace, 'test_rows', rows);
assignin(workspace, 'test_commands', commands);
assignin(workspace, 'test_mcfg', mcfg);
assignin(workspace, 'test_scfg', scfg);
assignin(workspace, 'test_mode', 'M0');
end

function configureModel(model, scfg)
set_param(model, 'SolverType', 'Fixed-step', ...
    'Solver', 'FixedStepDiscrete', ...
    'FixedStep', num2str(scfg.Tsync, 17), ...
    'ReturnWorkspaceOutputs', 'on', ...
    'FastRestart', 'off', 'SimulationMode', 'normal', ...
    'BlockReduction', 'off', 'AlgebraicLoopSolver', 'TrustRegion');
end

function buildBaseBlocks(model, algebraicLoop, mcfg)
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/Source'], 'FunctionName', 'mhe_sfun_test_source', ...
    'Parameters', 'test_rows,test_commands,test_scfg.Tsync', ...
    'Position', [35 75 175 155]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/MHE'], 'FunctionName', 'mhe_sfun', ...
    'Parameters', 'test_mcfg,test_scfg,test_mode', ...
    'Position', [330 60 475 175]);
add_block('simulink/Sinks/To Workspace', [model '/EstimateLog'], ...
    'VariableName', 'estimateLog', 'SaveFormat', 'Structure With Time', ...
    'Decimation', '1', 'MaxDataPoints', 'inf', ...
    'Position', [610 45 740 75]);
add_block('simulink/Sinks/To Workspace', [model '/DiagnosticLog'], ...
    'VariableName', 'diagnosticLog', 'SaveFormat', 'Structure With Time', ...
    'Decimation', '1', 'MaxDataPoints', 'inf', ...
    'Position', [525 205 665 235]);
if algebraicLoop
    estimateWidth = mhe_output_schema("schema", mcfg.stateCount).estimateWidth;
    add_block('simulink/Signal Routing/Demux', ...
        [model '/EstimateDemux'], 'Outputs', num2str(estimateWidth), ...
        'Position', [525 45 530 195]);
    add_block('simulink/Math Operations/Gain', ...
        [model '/TinyFeedback'], 'Gain', '1e-12', ...
        'Position', [610 120 690 150]);
    add_block('simulink/Math Operations/Sum', ...
        [model '/CommandSum'], 'Inputs', '++', ...
        'Position', [235 120 255 155]);
end
end

function connectBlocks(model, algebraicLoop, mcfg)
add_line(model, 'Source/1', 'MHE/1');
add_line(model, 'MHE/1', 'EstimateLog/1');
add_line(model, 'MHE/2', 'DiagnosticLog/1');
if algebraicLoop
    add_line(model, 'Source/2', 'CommandSum/1');
    add_line(model, 'CommandSum/1', 'MHE/2');
    add_line(model, 'MHE/1', 'EstimateDemux/1');
    % Tap the first frozen theta entry (constant, nonzero) to close the
    % intentional algebraic loop: index 9 for the 6-state layout,
    % index 11 for the 8-state layout.
    thetaFirstIndex = mcfg.stateCount + 3;
    add_line(model, ['EstimateDemux/' num2str(thetaFirstIndex)], ...
        'TinyFeedback/1');
    add_line(model, 'TinyFeedback/1', 'CommandSum/2');
else
    add_line(model, 'Source/2', 'MHE/2');
end
end

function closeTestModel(model)
if bdIsLoaded(model)
    set_param(model, 'Dirty', 'off');
    close_system(model, 0);
end
profile off;
end