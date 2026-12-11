classdef mheRuntimeContractTest < matlab.unittest.TestCase
    %MHERUNTIMECONTRACTTEST Runtime storage, replay equality and output schema.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function emptyRuntimePackUnpackPreservesContract(testCase)
            [mcfg, scfg] = configurations();
            expected = mhe_runtime_init(mcfg, scfg, "M0");

            [packed, schema] = mhe_runtime_pack(expected, mcfg, scfg);
            actual = mhe_runtime_unpack(packed, mcfg, scfg);

            testCase.verifyEqual(numel(packed), schema.width);
            testCase.verifyEqual(actual.schemaVersion, expected.schemaVersion);
            testCase.verifyEqual(actual.mode, expected.mode);
            testCase.verifyEqual(actual.batchRows, expected.batchRows);
            testCase.verifyEqual(actual.commands, expected.commands);
            testCase.verifyEqual(actual.lastTick, expected.lastTick, AbsTol=0);
            testCase.verifyEmpty(actual.arrival);
            testCase.verifyFalse(actual.warm.valid);
            testCase.verifyEqual(actual.warm.mode, "M0");
            testCase.verifyEmpty(actual.warm.w);
        end

        function nonemptyRuntimePackUnpackPreservesCausalState(testCase)
            [mcfg, scfg] = configurations();
            streams = straightStreams(scfg, 0.2);
            runtime = mhe_runtime_init(mcfg, scfg, "M0");
            row = sensor_mhe_batch_build(streams, 0, -scfg.Tsync, scfg);
            [runtime, ~, ~] = mhe_runtime_step(runtime, row, 0, 0, ...
                mcfg, scfg, "M0");

            [packed, ~] = mhe_runtime_pack(runtime, mcfg, scfg);
            actual = mhe_runtime_unpack(packed, mcfg, scfg);

            testCase.verifyEqual(actual.batchRows, runtime.batchRows, AbsTol=0);
            testCase.verifyEqual(actual.commands, runtime.commands, AbsTol=0);
            testCase.verifyEqual(actual.lastTick, runtime.lastTick, AbsTol=0);
            testCase.verifyEqual(actual.stepCount, runtime.stepCount);
            testCase.verifyEqual(actual.failCount, runtime.failCount);
            testCase.verifyEqual(actual.runtimeStatus, runtime.runtimeStatus);
        end

        function nonemptyPackRoundTripIsBitExact(testCase)
            [mcfg, scfg] = configurations();
            streams = straightStreams(scfg, 0.2);
            runtime = mhe_runtime_init(mcfg, scfg, "M0");
            row = sensor_mhe_batch_build(streams, 0, -scfg.Tsync, scfg);
            [runtime, ~, ~] = mhe_runtime_step(runtime, row, 0, 0, ...
                mcfg, scfg, "M0");

            first = mhe_runtime_pack(runtime, mcfg, scfg);
            restored = mhe_runtime_unpack(first, mcfg, scfg);
            second = mhe_runtime_pack(restored, mcfg, scfg);

            testCase.verifyEqual(second, first, AbsTol=0);
        end

        function consecutiveFailuresKeepArrivalClockAligned(testCase)
            [mcfg, scfg] = configurations();
            mcfg.runtime.minimumMeasurementRows = 1e6;
            streams = straightStreams(scfg, ...
                mcfg.runtime.windowLength + 2*scfg.Tsync);

            result = runFailureSequence(streams, mcfg, scfg);

            testCase.verifyFalse(result.estimate.valid);
            testCase.verifyEqual(result.estimate.solverStatus, ...
                "INSUFFICIENT_ROWS");
            testCase.verifyEqual(result.runtime.runtimeStatus, ...
                "CORE_REJECTED");
            % 到点钟语义：最后一个失败拍 t_last 之后，到达钟对齐到
            % t_last - windowLength + Tsync（同步拍网格倍数）。
            tLast = mcfg.runtime.windowLength + scfg.Tsync;
            testCase.verifyEqual(result.runtime.arrival.t, ...
                tLast - mcfg.runtime.windowLength + scfg.Tsync, ...
                AbsTol=1e-12);
            testCase.verifyFalse(result.runtime.warm.valid);
        end

        function packedAndDirectRuntimeProduceSameEstimate(testCase)
            [mcfg, scfg] = configurations();
            streams = straightStreams(scfg, 1.1);

            direct = runSequence(streams, mcfg, scfg, false);
            packed = runSequence(streams, mcfg, scfg, true);

            testCase.verifyEqual(packed.estimate.valid, direct.estimate.valid);
            testCase.verifyEqual(packed.estimate.solverStatus, ...
                direct.estimate.solverStatus);
            testCase.verifyEqual(packed.estimate.publishedMode, ...
                direct.estimate.publishedMode);
            testCase.verifyEqual(packed.estimate.xHat, ...
                direct.estimate.xHat, AbsTol=1e-10);
            testCase.verifyEqual(packed.estimate.theta, ...
                direct.estimate.theta, AbsTol=0);
            testCase.verifyEqual(packed.runtime.batchRows, ...
                direct.runtime.batchRows, AbsTol=0);
            testCase.verifyEqual(packed.runtime.commands, ...
                direct.runtime.commands, AbsTol=0);
        end

        function offlineReplayMatchesDirectRuntimeOnEveryTick(testCase)
            [mcfg, scfg] = configurations();
            streams = straightStreams(scfg, 1.1);
            [rows, commands] = batchSequence(streams, mcfg, scfg);

            [offlineY, offlineD, offlineRuntime] = mhe_offline_replay( ...
                rows, commands, mcfg, scfg, "M0");
            direct = runEncodedSequence(rows, commands, mcfg, scfg);
            schema = mhe_output_schema("schema", mcfg.stateCount);
            nondeterministicTiming = [schema.diagnostic.solveTimeMs, ...
                schema.diagnostic.deadlineExceeded];
            deterministicDiagnostic = setdiff(1:schema.diagnosticWidth, ...
                nondeterministicTiming);

            testCase.verifyEqual(offlineY, direct.estimateLog, AbsTol=1e-10);
            testCase.verifyEqual(offlineD(:, deterministicDiagnostic), ...
                direct.diagnosticLog(:, deterministicDiagnostic), ...
                AbsTol=1e-10);
            testCase.verifyEqual(offlineRuntime.batchRows, ...
                direct.runtime.batchRows, AbsTol=0);
            testCase.verifyEqual(offlineRuntime.commands, ...
                direct.runtime.commands, AbsTol=0);
            testCase.verifyEqual(offlineRuntime.arrival.x, ...
                direct.runtime.arrival.x, AbsTol=1e-10);
        end

        function outputSchemaRoundTripPreservesPublicFields(testCase)
            [mcfg, scfg] = configurations();
            streams = straightStreams(scfg, 0.2);
            runtime = mhe_runtime_init(mcfg, scfg, "M0");
            row = sensor_mhe_batch_build(streams, 0, -scfg.Tsync, scfg);
            [~, estimate, meta] = mhe_runtime_step(runtime, row, 0, 0, ...
                mcfg, scfg, "M0");

            [y, diagnostic] = mhe_output_schema("encode", estimate, meta, ...
                mcfg.stateCount);
            decoded = mhe_output_schema("decode", y, diagnostic, ...
                mcfg.stateCount);
            schema = mhe_output_schema("schema", mcfg.stateCount);

            testCase.verifySize(y, [schema.estimateWidth, 1]);
            testCase.verifySize(diagnostic, [schema.diagnosticWidth, 1]);
            testCase.verifyEqual(decoded.valid, estimate.valid);
            testCase.verifyEqual(decoded.theta, mcfg.theta0, AbsTol=0);
            testCase.verifyEqual(decoded.publishedMode, "M0");
            testCase.verifyEqual(decoded.runtimeStatus, ...
                "STARTUP_ACCUMULATING");
        end

        function deadlineFieldRecordsOverrunWithoutChangingBudget(testCase)
            [mcfg, scfg] = configurations();
            [estimate, meta] = startupEstimateAndMeta(mcfg, scfg);
            estimate.solveTimeMs = mcfg.runtime.deadlineMs + 0.01;
            estimate.deadlineExceeded = true;

            [~, diagnostic] = mhe_output_schema("encode", estimate, meta, ...
                mcfg.stateCount);
            schema = mhe_output_schema("schema", mcfg.stateCount);

            testCase.verifyEqual(mcfg.runtime.deadlineMs, 80, AbsTol=0);
            testCase.verifyEqual( ...
                diagnostic(schema.diagnostic.solveTimeMs), ...
                mcfg.runtime.deadlineMs + 0.01, ...
                AbsTol=1e-12);
            testCase.verifyEqual( ...
                diagnostic(schema.diagnostic.deadlineExceeded), 1);
        end

        function decoderRejectsUnknownOutputSchema(testCase)
            [mcfg, scfg] = configurations();
            [estimate, meta] = startupEstimateAndMeta(mcfg, scfg);
            [y, diagnostic] = mhe_output_schema("encode", estimate, meta, ...
                mcfg.stateCount);
            y(1) = 999;

            testCase.verifyError( ...
                @() mhe_output_schema("decode", y, diagnostic, ...
                mcfg.stateCount), 'PFCS:MHEOutput:SchemaCode');
        end
    end
end

function [mcfg, scfg] = configurations()
mcfg = mhe_config(init_pfcs18_params());
scfg = sensor_config("SENS-IDEAL-SYNC");
end

function streams = straightStreams(scfg, tEnd)
streams = sensor_stream_generate(@straightTruth, tEnd, scfg, 17);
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

function result = runSequence(streams, mcfg, scfg, packEachTick)
runtime = mhe_runtime_init(mcfg, scfg, "M0");
ticks = 0:scfg.Tsync:mcfg.runtime.windowLength;
estimate = [];
for tickIndex = 1:numel(ticks)
    tTick = ticks(tickIndex);
    row = sensor_mhe_batch_build(streams, tTick, ...
        tTick-scfg.Tsync, scfg);
    [runtime, estimate, meta] = mhe_runtime_step(runtime, row, 0, ...
        tTick, mcfg, scfg, "M0");
    if packEachTick
        packed = mhe_runtime_pack(runtime, mcfg, scfg);
        runtime = mhe_runtime_unpack(packed, mcfg, scfg);
    end
end
result.runtime = runtime;
result.estimate = estimate;
result.meta = meta;
end

function result = runFailureSequence(streams, mcfg, scfg)
runtime = mhe_runtime_init(mcfg, scfg, "M0");
ticks = (0:scfg.Tsync:(mcfg.runtime.windowLength+scfg.Tsync)).';
for tickIndex = 1:numel(ticks)
    tTick = ticks(tickIndex);
    row = sensor_mhe_batch_build(streams, tTick, ...
        tTick-scfg.Tsync, scfg);
    [runtime, estimate, meta] = mhe_runtime_step(runtime, row, 0, ...
        tTick, mcfg, scfg, "M0");
end
result.runtime = runtime;
result.estimate = estimate;
result.meta = meta;
end

function [rows, commands] = batchSequence(streams, mcfg, scfg)
schema = sensor_mhe_batch_schema(scfg);
ticks = (0:scfg.Tsync:mcfg.runtime.windowLength).';
rows = nan(numel(ticks), schema.width);
commands = zeros(numel(ticks), 1);
for tickIndex = 1:numel(ticks)
    rows(tickIndex, :) = sensor_mhe_batch_build(streams, ...
        ticks(tickIndex), ticks(tickIndex)-scfg.Tsync, scfg).';
end
end

function result = runEncodedSequence(rows, commands, mcfg, scfg)
runtime = mhe_runtime_init(mcfg, scfg, "M0");
output = mhe_output_schema("schema", mcfg.stateCount);
result.estimateLog = nan(size(rows, 1), output.estimateWidth);
result.diagnosticLog = nan(size(rows, 1), output.diagnosticWidth);
for rowIndex = 1:size(rows, 1)
    tTick = rows(rowIndex, sensor_mhe_batch_schema(scfg).tTickIndex);
    [runtime, estimate, meta] = mhe_runtime_step(runtime, ...
        rows(rowIndex, :), commands(rowIndex), tTick, mcfg, scfg, "M0");
    [y, diagnostic] = mhe_output_schema("encode", estimate, meta, ...
        mcfg.stateCount);
    result.estimateLog(rowIndex, :) = y.';
    result.diagnosticLog(rowIndex, :) = diagnostic.';
    packed = mhe_runtime_pack(runtime, mcfg, scfg);
    runtime = mhe_runtime_unpack(packed, mcfg, scfg);
end
result.runtime = runtime;
end

function [estimate, meta] = startupEstimateAndMeta(mcfg, scfg)
streams = straightStreams(scfg, 0.2);
runtime = mhe_runtime_init(mcfg, scfg, "M0");
row = sensor_mhe_batch_build(streams, 0, -scfg.Tsync, scfg);
[~, estimate, meta] = mhe_runtime_step(runtime, row, 0, 0, ...
    mcfg, scfg, "M0");
end
