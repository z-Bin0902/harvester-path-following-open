classdef sensorProvenanceFailClosedTest < matlab.unittest.TestCase
    %SENSORPROVENANCEFAILCLOSEDTEST Malformed-log rejection contracts.

    methods (TestClassSetup)
        function addSourceDirectory(testCase)
            projectRoot = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(projectRoot, 'src')));
        end
    end

    methods (Test)
        function validIndependentFixtureReconstructs(testCase)
            scfg = sensor_config("SENS-DELAYED");
            provenance = independentGoodProvenance(scfg);

            [streams, metadata] = sensor_provenance_reconstruct( ...
                provenance, scfg);

            testCase.verifyTrue(metadata.complete_base_grid);
            % 统一 5 Hz 后各通道 1.0 s 内 6 个样本（由配置速率推导）。
            expectedCounts = round(1.0 * [scfg.channels.rate]).' + 1;
            testCase.verifyEqual(metadata.sample_counts, expectedCounts);
            testCase.verifyEqual(streams(1).sampleId, ...
                (1:expectedCounts(1)).');
            testCase.verifyEqual(streams(2).sampleId, ...
                (1:expectedCounts(2)).');
        end

        function nanRateMetadataIsRejected(testCase)
            [scfg, provenance, schema] = fixture();
            provenance.values(2, schema.channels(1).rateIndex) = NaN;
            testCase.verifyError(@() reconstruct(provenance, scfg), ...
                'PFCS:SensorProvenance:ChannelMeta');
        end

        function infiniteDelayMetadataIsRejected(testCase)
            [scfg, provenance, schema] = fixture();
            provenance.values(2, schema.channels(2).delayIndex) = Inf;
            testCase.verifyError(@() reconstruct(provenance, scfg), ...
                'PFCS:SensorProvenance:ChannelMeta');
        end

        function infiniteHoldSentinelIsRejected(testCase)
            % 统一 5 Hz 后基拍=采样拍、正常配置无保持行；用仅测试夹具内
            % 更快的 IMU 通道构造 GNSS 保持行，覆盖同一失败关闭路径。
            scfg = sensor_config("SENS-DELAYED");
            scfg.channels(2).rate = 4 * scfg.channels(2).rate;
            schema = sensor_provenance_schema(scfg);
            provenance = independentGoodProvenance(scfg);
            % Row two is not a GNSS sample tick. A hold must use NaN,
            % never +/-Inf, for both event times and all values.
            provenance.values(2, schema.channels(1).tAvailIndex) = Inf;
            testCase.verifyError(@() reconstruct(provenance, scfg), ...
                'PFCS:SensorProvenance:HoldRow');
        end

        function infiniteSampleArrivalIsRejected(testCase)
            [scfg, provenance, schema] = fixture();
            provenance.values(1, schema.channels(2).tAvailIndex) = Inf;
            testCase.verifyError(@() reconstruct(provenance, scfg), ...
                'PFCS:SensorProvenance:SampleIdRange');
        end

        function infiniteSampleValueIsRejected(testCase)
            [scfg, provenance, schema] = fixture();
            provenance.values(1, schema.channels(3).valueIndices(1)) = Inf;
            testCase.verifyError(@() reconstruct(provenance, scfg), ...
                'PFCS:SensorProvenance:ValuesFinite');
        end

        function missingBaseGridRowIsRejected(testCase)
            [scfg, provenance] = fixture();
            provenance.t(3) = [];
            provenance.values(3, :) = [];
            testCase.verifyError(@() reconstruct(provenance, scfg), ...
                'PFCS:SensorProvenance:LogTimeOrder');
        end

        function duplicateBaseGridRowIsRejected(testCase)
            [scfg, provenance] = fixture();
            provenance.t = [provenance.t(1:3); provenance.t(3); ...
                provenance.t(4:end)];
            provenance.values = [provenance.values(1:3, :); ...
                provenance.values(3, :); provenance.values(4:end, :)];
            testCase.verifyError(@() reconstruct(provenance, scfg), ...
                'PFCS:SensorProvenance:LogTimeOrder');
        end

        function offGridLogTimeIsRejected(testCase)
            [scfg, provenance] = fixture();
            provenance.t(3) = provenance.t(3) + 1e-3;
            testCase.verifyError(@() reconstruct(provenance, scfg), ...
                'PFCS:SensorProvenance:LogTimeOrder');
        end

        function jumpedSampleIdentityIsRejected(testCase)
            [scfg, provenance, schema] = fixture();
            provenance.values(3, schema.channels(1).sampleIdIndex) = 5;
            testCase.verifyError(@() reconstruct(provenance, scfg), ...
                'PFCS:SensorProvenance:SampleIdRange');
        end

        function fractionalSampleIdentityIsRejected(testCase)
            [scfg, provenance, schema] = fixture();
            provenance.values(3, schema.channels(1).sampleIdIndex) = 1.5;
            testCase.verifyError(@() reconstruct(provenance, scfg), ...
                'PFCS:SensorProvenance:SampleIdRange');
        end

        function samplingRowTimeMismatchIsRejected(testCase)
            [scfg, provenance, schema] = fixture();
            provenance.values(3, schema.channels(1).tSampleIndex) = ...
                provenance.values(3, schema.channels(1).tSampleIndex) + 1e-3;
            testCase.verifyError(@() reconstruct(provenance, scfg), ...
                'PFCS:SensorProvenance:SampleTimeGrid');
        end

        function rebuildRejectsDuplicateTick(testCase)
            scfg = sensor_config("SENS-DELAYED");
            streams = repmat(struct(), 4, 1);
            ticks = [0; 0.01; 0.01; 0.02];
            testCase.verifyError( ...
                @() sensor_synchronizer_rebuild(streams, ticks, scfg), ...
                'PFCS:SensorProvenanceRebuild:Ticks');
        end

        function rebuildRejectsOffGridTick(testCase)
            scfg = sensor_config("SENS-DELAYED");
            streams = repmat(struct(), 4, 1);
            ticks = [0; 0.01; 0.021; 0.03];
            testCase.verifyError( ...
                @() sensor_synchronizer_rebuild(streams, ticks, scfg), ...
                'PFCS:SensorProvenanceRebuild:Ticks');
        end
    end
end

function [scfg, provenance, schema] = fixture()
scfg = sensor_config("SENS-DELAYED");
schema = sensor_provenance_schema(scfg);
provenance = independentGoodProvenance(scfg);
end

function streams = reconstruct(provenance, scfg)
streams = sensor_provenance_reconstruct(provenance, scfg);
end

function provenance = independentGoodProvenance(scfg)
% Hand-built oracle fixture: it does not call sensor_provenance_build or
% sensor_sfun, so encoder and decoder cannot share the same defect here.
% Duration 1.0 s gives six base-grid rows at the uniform 5 Hz rate.
schema = sensor_provenance_schema(scfg);
baseTs = 1 / max([scfg.channels.rate]);
provenance.t = (0:baseTs:1.0).';
rowCount = numel(provenance.t);
provenance.values = nan(rowCount, schema.width);
provenance.values(:, 1) = schema.schema_code;

for channelIndex = 1:4
    channelSchema = schema.channels(channelIndex);
    channel = scfg.channels(channelIndex);
    provenance.values(:, channelSchema.rateIndex) = channel.rate;
    provenance.values(:, channelSchema.delayIndex) = channel.delay;
    provenance.values(:, channelSchema.ageMaxIndex) = channel.ageMax;

    decimation = round((1 / channel.rate) / baseTs);
    sampleRows = find(mod((0:(rowCount - 1)).', decimation) == 0);
    holdRows = setdiff((1:rowCount).', sampleRows);
    provenance.values(holdRows, channelSchema.sampleIdIndex) = 0;
    for sampleNumber = 1:numel(sampleRows)
        row = sampleRows(sampleNumber);
        sampleTime = provenance.t(row);
        provenance.values(row, channelSchema.sampleIdIndex) = sampleNumber;
        provenance.values(row, channelSchema.tSampleIndex) = sampleTime;
        provenance.values(row, channelSchema.tAvailIndex) = ...
            sampleTime + channel.delay;
        provenance.values(row, channelSchema.valueIndices) = ...
            sampleNumber + (1:channel.dim) / 100;
    end
end
end
