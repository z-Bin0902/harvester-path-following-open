function [streams, meta] = sensor_provenance_reconstruct(provLog, scfg)
%SENSOR_PROVENANCE_RECONSTRUCT Analysis-side causal raw-sample reconstruction.
%
%   [streams, meta] = SENSOR_PROVENANCE_RECONSTRUCT(provLog, scfg)
%
% provLog is the base-rate provenance log captured from the Analysis-only
% second output port of sensor_sfun (runner field run.logs.provenance, a
% Structure-With-Time channel with fields t and values, width
% sensor_provenance_schema(scfg).width). Each row is one
% PFCS_SENSOR_PROVENANCE_V1 record; channels that did not sample at that
% base tick carry sampleId = 0 and NaN tSample/tAvail/values.
%
% The function rebuilds the full per-channel raw-sample streams exactly as
% sensor_sfun committed them and FAILS CLOSED on every declared causal
% contract violation:
%   * logged width / schema code mismatch;
%   * non-ticked rows that carry a finite sampleId or finite tAvail;
%   * sampleId or tSample sequences that are not strictly increasing
%     (duplicate or reordered raw samples);
%   * an event whose tAvail is not tSample + declared delay (an event that
%     would arrive before its own sample time is a future/negative-delay
%     corruption);
%   * echoed rate/delay/ageMax that disagree with the declared sensor
%     configuration;
%   * non-finite values in a kept sample.
%
% The returned streams(c) carry name, tSample, tAvail, values (dim x n),
% sampleId (slot index, identical to sensor_synchronizer's selectedIndex),
% rate, delay and ageMax, so a consumer can re-check causality and de-
% duplicate samples itself instead of trusting that this filter was applied.
%
% meta carries the schema version, declared width, channel order and the
% observed per-channel sample counts and min/max arrival delays.

schema = sensor_provenance_schema(scfg);
width = schema.width;
expectedNames = schema.channelOrder;

if ~isstruct(provLog) || ~isscalar(provLog) || ...
        ~isfield(provLog, 't') || ~isfield(provLog, 'values')
    error('PFCS:SensorProvenance:LogType', ...
        'provLog must be a scalar struct with t and values.');
end
if ~isnumeric(provLog.t) || ~isreal(provLog.t) || ...
        isempty(provLog.t) || any(~isfinite(provLog.t(:)))
    error('PFCS:SensorProvenance:LogTime', ...
        'The provenance log time vector must be nonempty and finite.');
end
if ~isnumeric(provLog.values) || ~isreal(provLog.values) || ...
        isempty(provLog.values)
    error('PFCS:SensorProvenance:LogValues', ...
        'The provenance log value matrix must be nonempty and numeric.');
end
t = double(provLog.t(:));
values = double(provLog.values);
if numel(t) ~= size(values, 1)
    error('PFCS:SensorProvenance:LogLength', ...
        'The provenance log time and value lengths disagree.');
end
baseTs = 1 / max([scfg.channels.rate]);
gridTol = 1e-9 * max(1, max(abs(t)));
if abs(t(1)) > gridTol || any(abs(diff(t) - baseTs) > gridTol)
    error('PFCS:SensorProvenance:LogTimeOrder', ...
        ['The provenance log must start at zero and contain exactly one ' ...
         'strictly consecutive row per %.9g s base-rate tick.'], baseTs);
end
if size(values, 2) ~= width
    error('PFCS:SensorProvenance:Width', ...
        ['The logged provenance width is %d but the declared ' ...
         'PFCS_SENSOR_PROVENANCE_V1 width for this configuration is %d.'], ...
        size(values, 2), width);
end
if any(values(:, 1) ~= schema.schema_code)
    error('PFCS:SensorProvenance:SchemaCode', ...
        'The provenance log does not carry the declared schema code.');
end

streams = repmat(struct('name', "", 'tSample', [], 'tAvail', [], ...
    'values', [], 'sampleId', [], 'rate', 0, 'delay', 0, 'ageMax', 0), ...
    4, 1);

for c = 1:4
    channel = schema.channels(c);
    sc = scfg.channels(c);
    sampleId = values(:, channel.sampleIdIndex);
    tSample = values(:, channel.tSampleIndex);
    tAvail = values(:, channel.tAvailIndex);
    rate = values(:, channel.rateIndex);
    delay = values(:, channel.delayIndex);
    ageMax = values(:, channel.ageMaxIndex);
    valueBlock = values(:, channel.valueIndices);

    if any(~isfinite(rate)) || any(~isfinite(delay)) || ...
            any(~isfinite(ageMax)) || ...
            any(rate ~= double(sc.rate)) || ...
            any(delay ~= double(sc.delay)) || ...
            any(ageMax ~= double(sc.ageMax))
        error('PFCS:SensorProvenance:ChannelMeta', ...
            ['Channel %s must echo finite rate/delay/ageMax metadata on ' ...
             'every base-rate row, and it must equal sensor_config.'], ...
            sc.name);
    end

    decim = round((1 / double(sc.rate)) / baseTs);
    if decim < 1 || abs(decim * baseTs - 1 / double(sc.rate)) > gridTol
        error('PFCS:SensorProvenance:SampleGrid', ...
            'Channel %s rate is not commensurate with the base-rate grid.', ...
            sc.name);
    end
    expectedSample = mod((0:numel(t)-1).', decim) == 0;
    strictHold = isnan(tSample) & isnan(tAvail) & sampleId == 0 & ...
        all(isnan(valueBlock), 2);
    if any(~expectedSample & ~strictHold)
        error('PFCS:SensorProvenance:HoldRow', ...
            ['Channel %s non-sampling rows must use the exact sentinel ' ...
             'sampleId=0 and NaN tSample/tAvail/values.'], sc.name);
    end
    keep = expectedSample;
    if any(~isfinite(tSample(keep))) || any(~isfinite(tAvail(keep))) || ...
            any(~isfinite(sampleId(keep))) || ...
            any(sampleId(keep) ~= round(sampleId(keep))) || ...
            any(sampleId(keep) ~= (1:nnz(keep)).')
        error('PFCS:SensorProvenance:SampleIdRange', ...
            ['Channel %s sample rows must carry the exact consecutive ' ...
             'integer identity 1:N.'], ...
            sc.name);
    end

    ids = sampleId(keep);
    ts = tSample(keep);
    ta = tAvail(keep);
    vv = valueBlock(keep, :).';
    if any(abs(ts - t(keep)) > gridTol)
        error('PFCS:SensorProvenance:SampleTimeGrid', ...
            ['Channel %s tSample must equal the base-rate row time on ' ...
             'every declared sample tick.'], sc.name);
    end
    if ~all(isfinite(ta))
        error('PFCS:SensorProvenance:ArrivalFinite', ...
            'Channel %s availability times must be finite.', sc.name);
    end
    if any(ta < ts)
        error('PFCS:SensorProvenance:FutureEvent', ...
            ['Channel %s has an event that would become available before ' ...
             'it was sampled; future/negative-delay events are rejected.'], ...
            sc.name);
    end
    declaredDelay = double(sc.delay);
    if any(abs((ta - ts) - declaredDelay) > gridTol)
        error('PFCS:SensorProvenance:DelayMismatch', ...
            ['Channel %s arrival delays do not match the declared %g s ' ...
             'configuration.'], sc.name, declaredDelay);
    end
    if ~all(isfinite(vv(:)))
        error('PFCS:SensorProvenance:ValuesFinite', ...
            'Channel %s kept samples must be finite.', sc.name);
    end
    if size(vv, 1) ~= sc.dim
        error('PFCS:SensorProvenance:ValueWidth', ...
            ['Channel %s value arrays must have exactly %d rows to match ' ...
             'the declared dimension.'], sc.name, sc.dim);
    end

    streams(c).name = string(sc.name);
    streams(c).tSample = ts;
    streams(c).tAvail = ta;
    streams(c).values = vv;
    streams(c).sampleId = ids;
    streams(c).rate = sc.rate;
    streams(c).delay = declaredDelay;
    streams(c).ageMax = sc.ageMax;
end

meta.schema_version = schema.schema_version;
meta.width = width;
meta.channel_order = expectedNames;
meta.sample_counts = cell2mat(arrayfun(@(s) numel(s.tSample), ...
    reshape(streams, [], 1), 'UniformOutput', false));
meta.min_arrival_delay_s = cell2mat(arrayfun( ...
    @(s) min(s.tAvail - s.tSample), reshape(streams, [], 1), ...
    'UniformOutput', false));
meta.max_arrival_delay_s = cell2mat(arrayfun( ...
    @(s) max(s.tAvail - s.tSample), reshape(streams, [], 1), ...
    'UniformOutput', false));
meta.baseTs = baseTs;
meta.complete_base_grid = true;
end
