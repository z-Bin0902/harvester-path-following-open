function tests = test_sensor_provenance
%TEST_SENSOR_PROVENANCE 溯源日志 schema/构建/重建与失败关闭回归。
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

function testSchemaLayoutForDelayedProfile(testCase)
scfg = sensor_config("SENS-DELAYED");
schema = sensor_provenance_schema(scfg);
verifyEqual(testCase, schema.schema_version, "PFCS_SENSOR_PROVENANCE_V1");
verifyEqual(testCase, schema.schema_code, 1);
verifyEqual(testCase, schema.channelOrder, ["gnss", "imu", "steer", "motor"]);
% 宽度 = 1 + (6+5) + (6+3) + (6+1) + (6+1) = 1 + 11 + 9 + 7 + 7 = 35
verifyEqual(testCase, schema.width, 35);
verifyEqual(testCase, schema.channels(1).dim, 5);
verifyEqual(testCase, schema.channels(2).dim, 3);
verifyEqual(testCase, schema.channels(3).dim, 1);
verifyEqual(testCase, schema.channels(4).dim, 1);
% 通道块位置连续且互不重叠。
for c = 1:4
    block = [schema.channels(c).sampleIdIndex, ...
        schema.channels(c).tSampleIndex, ...
        schema.channels(c).tAvailIndex, ...
        schema.channels(c).rateIndex, ...
        schema.channels(c).delayIndex, ...
        schema.channels(c).ageMaxIndex, ...
        schema.channels(c).valueIndices];
    verifyEqual(testCase, block, ...
        (schema.channels(c).sampleIdIndex):(schema.channels(c).blockLength - 1 + schema.channels(c).sampleIdIndex));
end
end

function testSchemaRejectsWrongChannelOrder(testCase)
scfg = sensor_config("SENS-DELAYED");
scfg.channels = scfg.channels([2 1 3 4]);
verifyError(testCase, @() sensor_provenance_schema(scfg), ...
    'PFCS:SensorProvenance:ChannelOrder');
end

function testBuildAndReconstructRoundTrip(testCase)
scfg = sensor_config("SENS-DELAYED");
schema = sensor_provenance_schema(scfg);
% 溯源日志基础拍 = 1/最大通道频率（2026-08-22 统一 5 Hz 后为 0.2 s），
% 由配置推导，不再硬编码 0.01 s 网格。
baseTs = 1 / max([scfg.channels.rate]);
n = round(1.0 / baseTs) + 1;
t = (0:(n - 1)).' * baseTs;
logValues = nan(n, schema.width);
for c = 1:4
    ch = schema.channels(c);
    sc = scfg.channels(c);
    decim = round((1 / sc.rate) / baseTs);
    sampleIndex = 1;
    for i = 1:n
        logValues(i, ch.rateIndex) = sc.rate;
        logValues(i, ch.delayIndex) = sc.delay;
        logValues(i, ch.ageMaxIndex) = sc.ageMax;
        if mod(i - 1, decim) == 0
            logValues(i, ch.sampleIdIndex) = sampleIndex;
            logValues(i, ch.tSampleIndex) = (sampleIndex - 1) / sc.rate;
            logValues(i, ch.tAvailIndex) = ...
                (sampleIndex - 1) / sc.rate + sc.delay;
            logValues(i, ch.valueIndices) = (1:sc.dim) * sampleIndex;
            sampleIndex = sampleIndex + 1;
        else
            logValues(i, ch.sampleIdIndex) = 0;  % 保持行 sampleId 必须为 0
        end
    end
end
logValues(:, 1) = schema.schema_code;
provLog = struct('t', t, 'values', logValues);

[streams, meta] = sensor_provenance_reconstruct(provLog, scfg);
verifyEqual(testCase, meta.schema_version, "PFCS_SENSOR_PROVENANCE_V1");
verifyEqual(testCase, meta.width, schema.width);
expectedCounts = round(1.0 * [scfg.channels.rate]).' + 1;
verifyEqual(testCase, meta.sample_counts, expectedCounts);
for c = 1:4
    sc = scfg.channels(c);
    verifyEqual(testCase, streams(c).name, string(sc.name));
    verifyEqual(testCase, numel(streams(c).sampleId), expectedCounts(c));
    verifyEqual(testCase, all(diff(streams(c).sampleId) > 0), true);
    verifyEqual(testCase, all(diff(streams(c).tSample) > 0), true);
    verifyEqual(testCase, size(streams(c).values, 1), sc.dim);
    verifyLessThanOrEqual(testCase, max(abs(streams(c).tAvail - ...
        streams(c).tSample - sc.delay)), 1e-12);
end
end

function testBuildRejectsWrongValuesLength(testCase)
scfg = sensor_config("SENS-DELAYED");
records = repmat(struct('name', "", 'sampleId', 0, 'tSample', nan, ...
    'tAvail', nan, 'values', []), 4, 1);
for c = 1:4
    records(c).name = scfg.channels(c).name;
    records(c).values = zeros(scfg.channels(c).dim + 1, 1);
end
verifyError(testCase, @() sensor_provenance_build(scfg, records), ...
    'PFCS:SensorProvenance:ValueWidth');
end

function testReconstructRejectsFutureEvent(testCase)
scfg = sensor_config("SENS-DELAYED");
good = goodProvenance(scfg);
% gnss 采样行（第 2 行 tSample=baseTs）注入 tAvail < tSample 的未来事件。
good.values(2, 4) = good.values(2, 3) - 0.01;
verifyError(testCase, @() sensor_provenance_reconstruct(good, scfg), ...
    'PFCS:SensorProvenance:FutureEvent');
end

function testReconstructRejectsDuplicateSample(testCase)
scfg = sensor_config("SENS-DELAYED");
good = goodProvenance(scfg);
good.values(2, 2) = good.values(1, 2);  % 重复 gnss sampleId
verifyError(testCase, @() sensor_provenance_reconstruct(good, scfg), ...
    'PFCS:SensorProvenance:SampleIdRange');
end

function testReconstructRejectsScrambledTime(testCase)
scfg = sensor_config("SENS-DELAYED");
good = goodProvenance(scfg);
good.values(2, 3) = good.values(4, 3);  % gnss tSample 错乱（0.6 早于 0.4）
verifyError(testCase, @() sensor_provenance_reconstruct(good, scfg), ...
    'PFCS:SensorProvenance:SampleTimeGrid');
end

function testReconstructRejectsWidthMismatch(testCase)
scfg = sensor_config("SENS-DELAYED");
good = goodProvenance(scfg);
good.values = good.values(:, 1:end - 1);
verifyError(testCase, @() sensor_provenance_reconstruct(good, scfg), ...
    'PFCS:SensorProvenance:Width');
end

function testReconstructRejectsSchemaCode(testCase)
scfg = sensor_config("SENS-DELAYED");
good = goodProvenance(scfg);
good.values(1, 1) = 99;
verifyError(testCase, @() sensor_provenance_reconstruct(good, scfg), ...
    'PFCS:SensorProvenance:SchemaCode');
end

function testReconstructRejectsHoldRowWithData(testCase)
% 统一 5 Hz 后基拍=同步拍，正常配置不存在保持行；用仅测试夹具内的更快
% IMU 通道（4 倍频）构造 gnss 保持行，覆盖同一失败关闭路径。
scfg = sensor_config("SENS-DELAYED");
scfg.channels(2).rate = 4 * scfg.channels(2).rate;   % fixture-only
good = goodProvenance(scfg);
% 找一行 gnss 未采样的保持行，注入有限 tAvail。
holdRow = find(good.values(:, 2) == 0, 1, 'first');
good.values(holdRow, 4) = 0.5;
verifyError(testCase, @() sensor_provenance_reconstruct(good, scfg), ...
    'PFCS:SensorProvenance:HoldRow');
end

function testSynchronizerRebuildMatchesHoldMapping(testCase)
scfg = sensor_config("SENS-DELAYED");
for c = 1:4
    scfg.channels(c).sigma(:) = 0;
    scfg.channels(c).quant(:) = 0;
end
scfg.applyNoise = false;
scfg.applyQuant = false;
P = struct('X0', 12.0, 'Y0', -3.0, 'psi0', 0.3, 'vx', 1.25, ...
    'vy', 0.08, 'r', 0.12, 'lr', 1.40);
truthFcn = @(t) analyticTruth(t, P);
streams = sensor_stream_generate(truthFcn, 5.0, scfg, 1);

% 全基速刻度（含非同步拍），验证保持语义与运行时 hold12 完全一致。
% 统一 5 Hz 后基拍 = 同步拍（0.2 s），刻度网格由配置推导。
baseTs = 1 / max([scfg.channels.rate]);
ticks = (0:baseTs:5.0).';
rebuilt = sensor_synchronizer_rebuild(streams, ticks, scfg);
verifyEqual(testCase, size(rebuilt, 1), numel(ticks));
verifyEqual(testCase, size(rebuilt, 2), 12);
iG = find([streams.name] == "gnss", 1);
syncDecim = round(scfg.Tsync / baseTs);
for i = 1:numel(ticks)
    if mod(round(ticks(i) / baseTs), syncDecim) == 0
        snap = sensor_synchronizer(streams, ticks(i), scfg);
        expected = [double(snap.enable); snap.Xc; snap.Yc; snap.psi; ...
            snap.vx; snap.vy; snap.r; snap.deltaCal; snap.gnssVX; ...
            snap.gnssVY; snap.omegaMot; snap.age(iG)];
        expected(~isfinite(expected)) = 0;
        expected(1) = double(snap.enable && all(isfinite([snap.Xc, snap.Yc, ...
            snap.psi, snap.vx, snap.vy, snap.r, snap.deltaCal])));
        verifyEqual(testCase, rebuilt(i, :), expected(:).');
    end
end

% 保持语义：统一 5 Hz 下不存在非同步拍，用仅测试夹具内的更快 IMU 通道
% （基拍 0.05 s < Tsync 0.2 s）验证非同步拍的重建值等于上一同步拍。
scfgH = sensor_config("SENS-DELAYED");
for c = 1:4
    scfgH.channels(c).sigma(:) = 0;
    scfgH.channels(c).quant(:) = 0;
end
scfgH.applyNoise = false;
scfgH.applyQuant = false;
scfgH.channels(2).rate = 4 * scfgH.channels(2).rate;   % fixture-only
streamsH = sensor_stream_generate(truthFcn, 5.0, scfgH, 1);
baseH = 1 / max([scfgH.channels.rate]);
ticksH = (0:baseH:5.0).';
rebuiltH = sensor_synchronizer_rebuild(streamsH, ticksH, scfgH);
syncIndex = find(abs(ticksH - 0.4) < 1e-12, 1);
holdIndex = find(abs(ticksH - 0.55) < 1e-12, 1);
verifyEqual(testCase, rebuiltH(holdIndex, :), rebuiltH(syncIndex, :));
end

function truth = analyticTruth(t, P)
psi = P.psi0 + P.r * t;
truth.psi = psi;
truth.X = P.X0 + (P.vx * (sin(psi) - sin(P.psi0)) + ...
    P.vy * (cos(psi) - cos(P.psi0))) / P.r;
truth.Y = P.Y0 + (-P.vx * (cos(psi) - cos(P.psi0)) + ...
    P.vy * (sin(psi) - sin(P.psi0))) / P.r;
truth.vx = P.vx;
truth.vy = P.vy;
truth.r = P.r;
truth.ax = -P.r * P.vy;
truth.ay = P.r * P.vx;
truth.delta = deg2rad(-12) + deg2rad(5) * sin(0.8 * t);
truth.omegaMot = 83.0 + 1.5 * sin(0.5 * t);
truth.cgFromRear = P.lr;
end

function good = goodProvenance(scfg)
schema = sensor_provenance_schema(scfg);
baseTs = 1 / max([scfg.channels.rate]);
n = round(1.0 / baseTs) + 1;
t = (0:(n - 1)).' * baseTs;
good.t = t;
good.values = nan(n, schema.width);
good.values(:, 1) = schema.schema_code;
for c = 1:4
    ch = schema.channels(c);
    sc = scfg.channels(c);
    decim = round((1 / sc.rate) / baseTs);
    sampleIndex = 1;
    for i = 1:n
        good.values(i, ch.rateIndex) = sc.rate;
        good.values(i, ch.delayIndex) = sc.delay;
        good.values(i, ch.ageMaxIndex) = sc.ageMax;
        if mod(i - 1, decim) == 0
            good.values(i, ch.sampleIdIndex) = sampleIndex;
            good.values(i, ch.tSampleIndex) = (sampleIndex - 1) / sc.rate;
            good.values(i, ch.tAvailIndex) = ...
                (sampleIndex - 1) / sc.rate + sc.delay;
            good.values(i, ch.valueIndices) = zeros(1, sc.dim);
            sampleIndex = sampleIndex + 1;
        else
            good.values(i, ch.sampleIdIndex) = 0;  % 保持行 sampleId 必须为 0
        end
    end
end
end
