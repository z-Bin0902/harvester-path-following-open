function schema = sensor_mhe_batch_schema(scfg)
%SENSOR_MHE_BATCH_SCHEMA Fixed-width causal measurement batch for MHE.
%
%   schema = SENSOR_MHE_BATCH_SCHEMA(scfg)
%
% This schema describes sensor_sfun output port 3.  Unlike provenance port
% 2, port 3 is a runtime estimator interface: a batch is meaningful on the
% 10 Hz synchronization ticks and contains only measurements whose declared
% availability time has already arrived.  It contains measured values and
% timing/provenance metadata only; no Plant Truth field is present.
%
% Row layout (PFCS_SENSOR_MHE_BATCH_V1):
%   schemaCode, tPrevious, tTick, multirate, totalCount,
%   then, for each channel in order gnss/imu/steer/motor:
%     rate, delay, ageMax, maxSlots, count,
%     maxSlots repetitions of
%       sampleId, tSample, tAvail, values(dim).
%
% Unused slots are all NaN.  maxSlots is sized for the largest possible raw
% arrival count in one synchronization interval (plus one defensive slot),
% so the width stays fixed for the entire simulation and for both the
% synchronized and multirate information-set policies.

validateConfiguration(scfg);

schema.schema_version = "PFCS_SENSOR_MHE_BATCH_V1";
schema.schema_code = 1;
schema.schemaCodeIndex = 1;
schema.tPreviousIndex = 2;
schema.tTickIndex = 3;
schema.multirateIndex = 4;
schema.totalCountIndex = 5;

width = 5;
for c = 1:4
    ch = scfg.channels(c);
    maxSlots = max(1, ceil(ch.rate * scfg.Tsync - 1e-12) + 1);
    slotWidth = 3 + ch.dim;

    item.name = string(ch.name);
    item.dim = ch.dim;
    item.maxSlots = maxSlots;
    item.slotWidth = slotWidth;
    item.rateIndex = width + 1;
    item.delayIndex = width + 2;
    item.ageMaxIndex = width + 3;
    item.maxSlotsIndex = width + 4;
    item.countIndex = width + 5;
    item.slotIndices = cell(1, maxSlots);
    for k = 1:maxSlots
        first = width + 5 + (k - 1) * slotWidth + 1;
        slot.sampleIdIndex = first;
        slot.tSampleIndex = first + 1;
        slot.tAvailIndex = first + 2;
        slot.valueIndices = first + (3:(2 + ch.dim));
        item.slotIndices{k} = slot;
    end
    item.blockLength = 5 + maxSlots * slotWidth;
    schema.channels(c) = item;
    width = width + item.blockLength;
end
schema.width = width;
schema.channelOrder = string({scfg.channels.name});
end

function validateConfiguration(scfg)
if ~isstruct(scfg) || ~isfield(scfg, 'channels') || ...
        ~isstruct(scfg.channels) || numel(scfg.channels) ~= 4 || ...
        ~isfield(scfg, 'Tsync') || ~isfield(scfg, 'multirate')
    error('PFCS:SensorMheBatch:Configuration', ...
        'scfg must declare four channels, Tsync and multirate.');
end
if ~isequal(string({scfg.channels.name}), ...
        ["gnss", "imu", "steer", "motor"])
    error('PFCS:SensorMheBatch:ChannelOrder', ...
        'Channel order must be gnss, imu, steer, motor.');
end
if ~isscalar(scfg.Tsync) || ~isfinite(scfg.Tsync) || scfg.Tsync <= 0 || ...
        ~isscalar(scfg.multirate) || ...
        ~(islogical(scfg.multirate) || isnumeric(scfg.multirate)) || ...
        ~isfinite(double(scfg.multirate)) || ...
        ~ismember(double(scfg.multirate), [0, 1])
    error('PFCS:SensorMheBatch:Configuration', ...
        'Tsync must be positive and multirate must be a scalar logical flag.');
end
for c = 1:4
    ch = scfg.channels(c);
    required = {'dim', 'rate', 'delay', 'ageMax'};
    if ~all(isfield(ch, required))
        error('PFCS:SensorMheBatch:ChannelField', ...
            'Channel %s is missing batch metadata.', ch.name);
    end
    if ~isscalar(ch.dim) || ~isfinite(ch.dim) || ch.dim < 1 || ...
            ch.dim ~= floor(ch.dim) || ...
            ~isscalar(ch.rate) || ~isfinite(ch.rate) || ch.rate <= 0 || ...
            ~isscalar(ch.delay) || ~isfinite(ch.delay) || ch.delay < 0 || ...
            ~isscalar(ch.ageMax) || ~isfinite(ch.ageMax) || ...
            ch.ageMax < ch.delay
        error('PFCS:SensorMheBatch:ChannelMetadata', ...
            'Channel %s has invalid dimension/rate/timing metadata.', ch.name);
    end
end
end
