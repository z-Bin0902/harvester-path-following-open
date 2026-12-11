function runtime_exit_sensor(block)
%SENSOR_SFUN Runtime Plant-Known sensor stack (G07 semantics, G08 wiring).
%
% Discrete Level-2 S-function at the 0.01 s base rate. Every channel is
% sampled by decimation of the base rate (gnss 10 Hz, imu 100 Hz, steer
% and motor 50 Hz), passed through sensor_measurement_model, the
% pregenerated seeded noise sequence and the declared quantization; on the
% 10 Hz sync ticks the buffered streams are fed to the SAME verified
% sensor_synchronizer used by the G07 audit, so the runtime tick semantics
% are the declared ones. Outputs computes the current snapshot and pending
% buffers; Update commits them exactly once per base-rate major hit.
%
% Dialog parameters: 1 scfg (sensor_config struct), 2 seed, 3 tEnd.
%
% Output 1 (12): [enable; Xc; Yc; psi; vx; vy; r; deltaCal; gnssVX;
%              gnssVY; omegaMot; gnssAge] -- unchanged controller-visible
%              synchronized vector.
%
% Output 2 (Analysis-only provenance row): one fixed-width row per base
% tick carrying the raw per-channel sample record written by that tick
% (sampleId, tSample, tAvail, values) plus the declared rate/delay/ageMax
% echoes, in the layout declared by sensor_provenance_schema
% (PFCS_SENSOR_PROVENANCE_V1). Channels that do not sample on a tick emit
% hold rows (sampleId = 0, NaN timestamps). Port 2 is NEVER wired to the
% Controller; sensor_provenance_isolation_audit fails closed on any
% mis-wiring, and the Analysis side rebuilds the raw streams with
% sensor_provenance_reconstruct.
%
% Output 3 (MHE causal batch): a fixed-width, self-describing batch on each
% 10 Hz synchronization tick. Ordinary profiles contain only the newly
% selected synchronized raw sample per channel; SENS-MULTIRATE contains all
% raw arrivals in the preceding control interval. Every active event obeys
% tSample <= tAvail <= current tick. This port contains measurements only,
% never Plant Truth, and changing it does not alter outputs 1 or 2.
%
% Truth input: the 43-signal Plant-Known output. Only physical sensor
% locations are read; the SensorBus fields are the only controller-visible
% quantities (leakage is audited structurally on the model).

setup(block);
end

function setup(block)
block.NumDialogPrms = 3;
block.DialogPrmsTunable = repmat({'Nontunable'}, 1, 3);
scfg = block.DialogPrm(1).Data;
seed = block.DialogPrm(2).Data;
tEnd = block.DialogPrm(3).Data;
validateRuntimeConfiguration(scfg, seed, tEnd);
baseTs = 1 / max([scfg.channels.rate]);

block.NumInputPorts = 1;
block.NumOutputPorts = 3;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions = 43;
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode = 'Sample';
block.OutputPort(1).Dimensions = 12;
block.OutputPort(1).SamplingMode = 'Sample';
% Analysis-only provenance exit; layout is the declared single source.
block.OutputPort(2).Dimensions = sensor_provenance_schema(scfg).width;
block.OutputPort(2).SamplingMode = 'Sample';
% Arrived-only runtime measurement interface for the shadow MHE.
block.OutputPort(3).Dimensions = sensor_mhe_batch_schema(scfg).width;
block.OutputPort(3).SamplingMode = 'Sample';
block.SampleTimes = [baseTs 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('PostPropagationSetup', @doPostPropSetup);
block.RegBlockMethod('InitializeConditions', @doInitializeConditions);
block.RegBlockMethod('Outputs', @doOutputs);
block.RegBlockMethod('Update', @doUpdate);
block.RegBlockMethod('Terminate', @(~) []);
end

function doPostPropSetup(block)
scfg = block.DialogPrm(1).Data;
tEnd = block.DialogPrm(3).Data;
block.NumDworks = 24;
idx = 1;
block.Dwork(idx).Name = 'counts';
block.Dwork(idx).Dimensions = 4;
idx = idx + 1;
for c = 1:4
    n = numel(0:1/scfg.channels(c).rate:tEnd) + 2;
    d = scfg.channels(c).dim;
    block.Dwork(idx).Name = ['t' num2str(c)];
    block.Dwork(idx).Dimensions = n;
    idx = idx + 1;
    block.Dwork(idx).Name = ['v' num2str(c)];
    block.Dwork(idx).Dimensions = n * d;
    idx = idx + 1;
    block.Dwork(idx).Name = ['n' num2str(c)];
    block.Dwork(idx).Dimensions = n * d;
    idx = idx + 1;
end
block.Dwork(14).Name = 'snap';
block.Dwork(14).Dimensions = 12;

block.Dwork(15).Name = 'countsPending';
block.Dwork(15).Dimensions = 4;
for c = 1:4
    n = block.Dwork(3*c - 1).Dimensions;
    d = scfg.channels(c).dim;
    block.Dwork(14 + 2*c).Name = ['tPending' num2str(c)];
    block.Dwork(14 + 2*c).Dimensions = n;
    block.Dwork(15 + 2*c).Name = ['vPending' num2str(c)];
    block.Dwork(15 + 2*c).Dimensions = n * d;
end
block.Dwork(24).Name = 'snapPending';
block.Dwork(24).Dimensions = 12;

currentState = [1, 2, 3, 5, 6, 8, 9, 11, 12, 14];
for k = 1:24
    block.Dwork(k).DatatypeID = 0;
    block.Dwork(k).Complexity = 'Real';
    block.Dwork(k).UsedAsDiscState = ismember(k, currentState);
end
end

function doInitializeConditions(block)
scfg = block.DialogPrm(1).Data;
seed = block.DialogPrm(2).Data;
tEnd = block.DialogPrm(3).Data;
block.Dwork(1).Data = zeros(4, 1);
block.Dwork(15).Data = zeros(4, 1);
for c = 1:4
    ch = scfg.channels(c);
    nGrid = numel(0:1/ch.rate:tEnd);
    nBuf = nGrid + 2;
    noise = zeros(ch.dim, nBuf);
    if scfg.applyNoise
        rs = RandStream('threefry', 'Seed', seed);
        rs.Substream = c;
        noise(:, 1:nGrid) = ch.sigma .* randn(rs, ch.dim, nGrid);
    end
    block.Dwork(3*c).Data = zeros(nBuf * ch.dim, 1);
    block.Dwork(3*c - 1).Data = nan(nBuf, 1);
    block.Dwork(3*c + 1).Data = noise(:);
    block.Dwork(14 + 2*c).Data = nan(nBuf, 1);
    block.Dwork(15 + 2*c).Data = zeros(nBuf * ch.dim, 1);
end
block.Dwork(14).Data = zeros(12, 1);
block.Dwork(24).Data = zeros(12, 1);
% Restore the last committed buffers BEFORE the first straight control tick, using absolute sample IDs.
stored=scfg.exit_checkpoint;
assert(~scfg.applyNoise && ~scfg.applyDelay && ~scfg.applyQuant);
n=zeros(4,1);
for c=1:4
    stream=stored.streams(c); n(c)=numel(stream.sampleId);
    assert(isequal(stream.sampleId(:),(1:n(c)).'));
    tBuf=block.Dwork(3*c-1).Data; vBuf=reshape(block.Dwork(3*c).Data,scfg.channels(c).dim,[]);
    tBuf(1:n(c))=stream.tSample; vBuf(:,1:n(c))=stream.values;
    block.Dwork(3*c-1).Data=tBuf;block.Dwork(14+2*c).Data=tBuf;
    block.Dwork(3*c).Data=vBuf(:);block.Dwork(15+2*c).Data=vBuf(:);
end
block.Dwork(1).Data=n; block.Dwork(15).Data=n;
block.Dwork(14).Data=stored.last_snapshot;block.Dwork(24).Data=stored.last_snapshot;
end

function doOutputs(block)
scfg = block.DialogPrm(1).Data;
t = block.CurrentTime;
baseTs = 1 / max([scfg.channels.rate]);
baseIdx = round(t / baseTs);
canonicalTime = baseIdx * baseTs;
y = block.InputPort(1).Data;

truth.X = y(1); truth.Y = y(2); truth.psi = y(3);
truth.vx = y(4); truth.vy = y(5); truth.r = y(6);
truth.delta = y(7);
truth.ax = y(29); truth.ay = y(30);
truth.cgFromRear = y(40);
truth.omegaMot = scfg.motorRatioNominal * (y(9) + y(10)) / 2;

counts = block.Dwork(1).Data;
rates = [scfg.channels.rate];
decims = round((1 ./ rates) / baseTs);
for c = 1:4
    if mod(baseIdx, decims(c)) == 0
        ch = scfg.channels(c);
        nBuf = block.Dwork(3*c - 1).Dimensions;
        % Slot index is derived from the tick, not from a counter, so a
        % repeated Outputs call at the same time overwrites its own slot
        % instead of appending a duplicate timestamp.
        k = baseIdx / decims(c) + 1;
        if k > nBuf
            error('PFCS:SensorSfun:BufferHorizon', ...
                ['Runtime time %.9g s exceeds the declared sensor ' ...
                'buffer horizon %.9g s.'], t, block.DialogPrm(3).Data);
        end
        v = sensor_measurement_model(truth, scfg, ch.name);
        noise = reshape(block.Dwork(3*c + 1).Data, ch.dim, nBuf);
        v = v + noise(:, k);
        if scfg.applyQuant
            for d = 1:ch.dim
                if ch.quant(d) > 0
                    v(d) = ch.quant(d) * round(v(d) / ch.quant(d));
                end
            end
        end
        tBuf = block.Dwork(3*c - 1).Data;
        tBuf(k) = canonicalTime;
        vBuf = reshape(block.Dwork(3*c).Data, ch.dim, nBuf);
        vBuf(:, k) = v;
        counts(c) = max(counts(c), k);
    else
        tBuf = block.Dwork(3*c - 1).Data;
        vBuf = reshape(block.Dwork(3*c).Data, ...
            scfg.channels(c).dim, block.Dwork(3*c - 1).Dimensions);
    end
    block.Dwork(14 + 2*c).Data = tBuf;
    block.Dwork(15 + 2*c).Data = vBuf(:);
end
block.Dwork(15).Data = counts;

% Analysis-only provenance row (output port 2). For every base-rate tick
% the row carries the raw sample record written by THAT tick per channel;
% channels that did not sample on this tick are hold rows (sampleId = 0,
% NaN timestamps and NaN values), so a consumer can identify kept samples
% and de-duplicate by the stable sampleId. Port 2 is never wired to the
% Controller (sensor_provenance_isolation_audit fails closed otherwise).
records = repmat(struct('name', "", 'sampleId', 0, 'tSample', nan, ...
    'tAvail', nan, 'values', []), 4, 1);
for c = 1:4
    ch = scfg.channels(c);
    nBuf = block.Dwork(3*c - 1).Dimensions;
    tBuf = block.Dwork(14 + 2*c).Data;
    vBuf = reshape(block.Dwork(15 + 2*c).Data, ch.dim, nBuf);
    records(c).name = ch.name;
    if mod(baseIdx, decims(c)) == 0 && counts(c) >= 1
        records(c).sampleId = counts(c);
        records(c).tSample = tBuf(counts(c));
        records(c).tAvail = tBuf(counts(c)) + ch.delay;
        records(c).values = vBuf(:, counts(c));
    end
end
block.OutputPort(2).Data = sensor_provenance_build(scfg, records);
% Port 3 is defined only on synchronization ticks. A consumer runs at the
% same 10 Hz rate and therefore never observes the NaN inter-tick marker.
block.OutputPort(3).Data = nan(sensor_mhe_batch_schema(scfg).width, 1);

hold12 = block.Dwork(14).Data;
syncDecim = round(scfg.Tsync / baseTs);
if mod(baseIdx, syncDecim) == 0
    streams = repmat(struct('name', "", 'sampleId', [], 'tSample', [], ...
        'tAvail', [], 'values', [], 'rate', 0, 'delay', 0, ...
        'ageMax', 0), 4, 1);
    for c = 1:4
        ch = scfg.channels(c);
        nBuf = block.Dwork(3*c - 1).Dimensions;
        k = counts(c);
        tBuf = block.Dwork(14 + 2*c).Data;
        vBuf = reshape(block.Dwork(15 + 2*c).Data, ch.dim, nBuf);
        valid = isfinite(tBuf(1:k));
        streams(c).name = ch.name;
        streams(c).sampleId = find(valid).';
        streams(c).tSample = tBuf(valid).';
        streams(c).tAvail = tBuf(valid).' + ch.delay;
        streams(c).values = vBuf(:, valid);
        streams(c).rate = ch.rate;
        streams(c).delay = ch.delay;
        streams(c).ageMax = ch.ageMax;
    end
    previousTick = canonicalTime - scfg.Tsync;
    block.OutputPort(3).Data = sensor_mhe_batch_build( ...
        streams, canonicalTime, previousTick, scfg);
    snap = sensor_synchronizer(streams, t, scfg);
    iG = find([scfg.channels.name] == "gnss", 1);
    hold12 = [double(snap.enable); snap.Xc; snap.Yc; snap.psi; ...
        snap.vx; snap.vy; snap.r; snap.deltaCal; snap.gnssVX; ...
        snap.gnssVY; snap.omegaMot; snap.age(iG)];
    hold12(~isfinite(hold12)) = 0;
    hold12(1) = double(snap.enable && all(isfinite([snap.Xc, snap.Yc, ...
        snap.psi, snap.vx, snap.vy, snap.r, snap.deltaCal])));
end

block.Dwork(24).Data = hold12;
block.OutputPort(1).Data = hold12;
end

function doUpdate(block)
block.Dwork(1).Data = block.Dwork(15).Data;
for c = 1:4
    block.Dwork(3*c - 1).Data = block.Dwork(14 + 2*c).Data;
    block.Dwork(3*c).Data = block.Dwork(15 + 2*c).Data;
end
block.Dwork(14).Data = block.Dwork(24).Data;
end

function validateRuntimeConfiguration(scfg, seed, tEnd)
if ~isstruct(scfg) || ~isfield(scfg, 'channels') || ...
        numel(scfg.channels) ~= 4
    error('PFCS:SensorSfun:Configuration', ...
        'scfg.channels must contain the four declared G07 channels.');
end
if ~isnumeric(seed) || ~isreal(seed) || ~isscalar(seed) || ...
        ~isfinite(seed) || seed < 0 || seed ~= floor(seed) || seed > 2^32-1
    error('PFCS:SensorSfun:Seed', ...
        'The sensor seed must be an integer in [0, 2^32-1].');
end
if ~isnumeric(tEnd) || ~isreal(tEnd) || ~isscalar(tEnd) || ...
        ~isfinite(tEnd) || tEnd < 0
    error('PFCS:SensorSfun:BufferHorizon', ...
        'The declared sensor buffer horizon must be finite and nonnegative.');
end
requiredCfg = {'Tsync', 'applyNoise', 'applyQuant', ...
    'motorRatioNominal'};
for k = 1:numel(requiredCfg)
    if ~isfield(scfg, requiredCfg{k})
        error('PFCS:SensorSfun:Configuration', ...
            'scfg.%s is required.', requiredCfg{k});
    end
end
names = string({scfg.channels.name});
if ~isequal(names, ["gnss", "imu", "steer", "motor"])
    error('PFCS:SensorSfun:ChannelOrder', ...
        'Runtime channel order must be gnss, imu, steer, motor.');
end
rates = [scfg.channels.rate];
if any(~isfinite(rates)) || any(rates <= 0)
    error('PFCS:SensorSfun:ChannelRate', ...
        'Every runtime channel rate must be finite and positive.');
end
for c = 1:4
    ch = scfg.channels(c);
    requiredChannel = {'dim', 'delay', 'sigma', 'quant', ...
        'critical', 'ageMax'};
    for k = 1:numel(requiredChannel)
        if ~isfield(ch, requiredChannel{k})
            error('PFCS:SensorSfun:ChannelField', ...
                'Channel %s is missing field %s.', ...
                ch.name, requiredChannel{k});
        end
    end
    if ~isscalar(ch.dim) || ~isfinite(ch.dim) || ch.dim < 1 || ...
            ch.dim ~= floor(ch.dim)
        error('PFCS:SensorSfun:ChannelDimension', ...
            'Channel %s must have a positive integer dimension.', ch.name);
    end
    if numel(ch.sigma) ~= ch.dim || numel(ch.quant) ~= ch.dim || ...
            any(~isfinite(ch.sigma(:))) || any(ch.sigma(:) < 0) || ...
            any(~isfinite(ch.quant(:))) || any(ch.quant(:) < 0)
        error('PFCS:SensorSfun:ChannelNoise', ...
            'Channel %s sigma/quant declarations are invalid.', ch.name);
    end
    if ~isscalar(ch.delay) || ~isfinite(ch.delay) || ch.delay < 0 || ...
            ~isscalar(ch.ageMax) || ~isfinite(ch.ageMax) || ...
            ch.ageMax < ch.delay
        error('PFCS:SensorSfun:ChannelTiming', ...
            'Channel %s delay/ageMax declarations are invalid.', ch.name);
    end
end
baseTs = 1 / max(rates);
decims = round((1 ./ rates) / baseTs);
if any(abs(decims*baseTs - 1./rates) > 1e-12) || any(decims < 1)
    error('PFCS:SensorSfun:NonintegralRate', ...
        'Every channel period must be an integer multiple of the base rate.');
end
syncDecim = round(scfg.Tsync / baseTs);
if syncDecim < 1 || abs(syncDecim*baseTs - scfg.Tsync) > 1e-12
    error('PFCS:SensorSfun:NonintegralSyncRate', ...
        'scfg.Tsync must be an integer multiple of the base rate.');
end
end
