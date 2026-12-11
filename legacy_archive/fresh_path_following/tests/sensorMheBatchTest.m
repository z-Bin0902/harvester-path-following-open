classdef sensorMheBatchTest < matlab.unittest.TestCase
    %SENSORMHEBATCHTEST Arrived-only online measurement interface tests.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function synchronizedProfileEmitsOnlyAuthorizedArrivals(testCase)
            scfg = quietConfig("SENS-DELAYED");
            ts = scfg.Tsync;
            streams = sensor_stream_generate(@syntheticTruth, ...
                2*ts + 0.1, scfg, 7);
            rows = [sensor_mhe_batch_build(streams, 0.0, -ts, scfg).'; ...
                sensor_mhe_batch_build(streams, ts, 0.0, scfg).'; ...
                sensor_mhe_batch_build(streams, 2*ts, ts, scfg).'];

            [decoded, meta] = sensor_mhe_batch_decode(rows, scfg);

            testCase.verifyEqual(meta.totalCount, [0 4 4]);
            testCase.verifyTrue(all(cellfun(@(v) all(v), arrayfun( ...
                @(s) s.tSample <= s.tAvail + 1e-12, decoded, ...
                'UniformOutput', false))));
            testCase.verifyTrue(all(cellfun(@(v) all(v), arrayfun( ...
                @(s) s.tAvail <= 2*ts + 1e-12, decoded, ...
                'UniformOutput', false))));
            testCase.verifyTrue(all(meta.channelCount(:, 2:3) <= 1, 'all'));
        end

        function multirateProfileEmitsEveryArrivalInInterval(testCase)
            scfg = quietConfig("SENS-MULTIRATE");
            ts = scfg.Tsync;
            streams = sensor_stream_generate(@syntheticTruth, ...
                ts + 0.1, scfg, 7);
            row = sensor_mhe_batch_build(streams, ts, 0.0, scfg);

            [decoded, meta] = sensor_mhe_batch_decode(row, scfg);

            testCase.verifyEqual(meta.channelCount(:, 1), ones(4, 1));
            testCase.verifyEqual(meta.totalCount, 4);
            for channelIndex = 1:4
                testCase.verifyTrue(all(decoded(channelIndex).tAvail > 0));
                testCase.verifyTrue(all(decoded(channelIndex).tAvail <= ...
                    ts + 1e-12));
            end
        end

        function futureTailCannotChangeCurrentBatch(testCase)
            scfg = quietConfig("SENS-MULTIRATE");
            ts = scfg.Tsync;
            streams = sensor_stream_generate(@syntheticTruth, ...
                ts + 0.1, scfg, 7);
            expected = sensor_mhe_batch_build(streams, ts, 0.0, scfg);
            % A longer independently generated future tail retains the
            % complete declared cadence; no missing-ID corruption is used.
            tailed = sensor_stream_generate(@syntheticTruth, ...
                2*ts + 0.1, scfg, 7);
            for channelIndex = 1:4
                future = tailed(channelIndex).tSample > ts + 0.1;
                tailed(channelIndex).values(:, future) = 1e9;
            end

            actual = sensor_mhe_batch_build(tailed, ts, 0.0, scfg);

            testCase.verifyEqual(actual, expected);
        end

        function decoderRejectsUnarrivedActiveEvent(testCase)
            scfg = quietConfig("SENS-MULTIRATE");
            ts = scfg.Tsync;
            streams = sensor_stream_generate(@syntheticTruth, ...
                ts + 0.1, scfg, 7);
            row = sensor_mhe_batch_build(streams, ts, 0.0, scfg);
            schema = sensor_mhe_batch_schema(scfg);
            slot = schema.channels(1).slotIndices{1};
            row(slot.tAvailIndex) = ts + 0.01;

            testCase.verifyError(@() sensor_mhe_batch_decode(row, scfg), ...
                'PFCS:SensorMheBatch:ActiveSlot');
        end

        function decoderRejectsPayloadInInactiveSlot(testCase)
            scfg = quietConfig("SENS-MULTIRATE");
            ts = scfg.Tsync;
            streams = sensor_stream_generate(@syntheticTruth, ...
                ts + 0.1, scfg, 7);
            row = sensor_mhe_batch_build(streams, ts, 0.0, scfg);
            schema = sensor_mhe_batch_schema(scfg);
            slot = schema.channels(1).slotIndices{2};
            row(slot.valueIndices(1)) = Inf;

            testCase.verifyError(@() sensor_mhe_batch_decode(row, scfg), ...
                'PFCS:SensorMheBatch:InactiveSlot');
        end
    end
end

function scfg = quietConfig(profile)
scfg = sensor_config(profile);
scfg.applyNoise = false;
scfg.applyQuant = false;
for channelIndex = 1:4
    scfg.channels(channelIndex).sigma(:) = 0;
    scfg.channels(channelIndex).quant(:) = 0;
end
end

function truth = syntheticTruth(t)
truth.X = 2 + 1.2*t;
truth.Y = -0.4 + 0.1*t;
truth.psi = 0.08*t;
truth.vx = 1.2;
truth.vy = 0.05;
truth.r = 0.08;
truth.ax = 0;
truth.ay = truth.vx * truth.r;
truth.delta = 0.04*sin(t);
truth.omegaMot = 80;
truth.cgFromRear = 1.4;
end
