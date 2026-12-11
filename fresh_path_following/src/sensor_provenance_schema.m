function schema = sensor_provenance_schema(scfg)
%SENSOR_PROVENANCE_SCHEMA Declared Analysis-only provenance log layout.
%
%   schema = SENSOR_PROVENANCE_SCHEMA(scfg)
%
% The provenance exit is a SECOND output port on sensor_sfun (port 2). The
% controller-visible first port and its 12-dimensional synchronized vector
% are untouched; port 2 is Analysis-only and is deliberately never wired to
% the Controller (enforced by sensor_provenance_isolation_audit). Port 2
% emits one fixed-width row per base-rate tick. The row carries the raw
% per-channel sample record written at that tick plus the declared
% per-channel rate/delay/ageMax echoes, so the Analysis-side reconstruction
% (sensor_provenance_reconstruct) is self-contained and versioned and does
% not need to re-derive any sensor sampling, noise or quantization.
%
% Row layout (PFCS_SENSOR_PROVENANCE_V1):
%   element 1: schema code (1.0)
%   then one block per channel in the fixed order gnss, imu, steer, motor:
%     sampleId  tSample  tAvail  rate  delay  ageMax  values(dim)
% For channels that do not sample at the current base tick the row carries
% sampleId = 0, tSample = tAvail = NaN and NaN values; rate/delay/ageMax are
% always emitted. The declared width is 1 + sum(6 + dim) over the channels.
%
% sampleId is the raw-sample slot index inside sensor_sfun (the same index
% the verified sensor_synchronizer reports as snap.selectedIndex), so a held
% sample keeps a stable identity across ticks and sensor_history can de-
% duplicate by it. tSample is the canonical base-rate grid time of the slot,
% tAvail = tSample + declared delay.
%
% The layout declared here is the single source of truth for sensor_sfun
% (port 2 width), sensor_provenance_build (row packing) and
% sensor_provenance_reconstruct (row parsing + validation).

channels = scfg.channels;
if ~isstruct(channels) || numel(channels) ~= 4 || ...
        ~isequal(string({channels.name}), ["gnss", "imu", "steer", "motor"])
    error('PFCS:SensorProvenance:ChannelOrder', ...
        ['The provenance layout requires the fixed runtime channel order ' ...
         'gnss, imu, steer, motor.']);
end

schema.schema_version = "PFCS_SENSOR_PROVENANCE_V1";
schema.schema_code = 1;

width = 1;
for c = 1:4
    channel = channels(c);
    dimension = channel.dim;
    if ~isscalar(dimension) || ~isfinite(dimension) || ...
            dimension < 1 || dimension ~= floor(dimension)
        error('PFCS:SensorProvenance:ChannelDimension', ...
            'Channel %s must have a positive integer dimension.', ...
            channel.name);
    end
    schema.channels(c).name = string(channel.name);
    schema.channels(c).dim = dimension;
    schema.channels(c).sampleIdIndex = width + 1;
    schema.channels(c).tSampleIndex = width + 2;
    schema.channels(c).tAvailIndex = width + 3;
    schema.channels(c).rateIndex = width + 4;
    schema.channels(c).delayIndex = width + 5;
    schema.channels(c).ageMaxIndex = width + 6;
    schema.channels(c).valueIndices = width + (7:(6 + dimension));
    schema.channels(c).blockLength = 6 + dimension;
    width = width + schema.channels(c).blockLength;
end
schema.width = width;
schema.channelOrder = string({channels.name});
end
