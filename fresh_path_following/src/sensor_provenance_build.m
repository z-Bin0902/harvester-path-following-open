function row = sensor_provenance_build(scfg, records)
%SENSOR_PROVENANCE_BUILD Pack per-channel records into one provenance row.
%
%   row = SENSOR_PROVENANCE_BUILD(scfg, records)
%
% records is a 4-by-1 struct array with fields name, sampleId, tSample,
% tAvail and values, one entry per runtime channel in the fixed order gnss,
% imu, steer, motor. Channels that did not sample at the current base tick
% carry sampleId = 0, tSample = tAvail = NaN and NaN values; the declared
% rate/delay/ageMax are echoed from scfg so every row is self-describing.
%
% The returned column vector follows the layout declared by
% sensor_provenance_schema (PFCS_SENSOR_PROVENANCE_V1) and is emitted by
% sensor_sfun on its Analysis-only second output port.

schema = sensor_provenance_schema(scfg);
if ~isstruct(records) || numel(records) ~= 4
    error('PFCS:SensorProvenance:RecordShape', ...
        'records must be a 4-element struct array, one entry per channel.');
end
records = reshape(records(:), 4, 1);
expectedNames = string({scfg.channels.name});
for c = 1:4
    if ~isequal(string(records(c).name), expectedNames(c))
        error('PFCS:SensorProvenance:RecordChannel', ...
            'Provenance record %d must be channel %s.', c, expectedNames(c));
    end
end

row = nan(schema.width, 1);
row(1) = schema.schema_code;
for c = 1:4
    channel = schema.channels(c);
    record = records(c);
    sc = scfg.channels(c);
    row(channel.sampleIdIndex) = double(record.sampleId);
    row(channel.tSampleIndex) = record.tSample;
    row(channel.tAvailIndex) = record.tAvail;
    row(channel.rateIndex) = sc.rate;
    row(channel.delayIndex) = sc.delay;
    row(channel.ageMaxIndex) = sc.ageMax;
    values = record.values;
    if isempty(values)
        values = nan(sc.dim, 1);
    end
    if ~isnumeric(values) || numel(values) ~= sc.dim
        error('PFCS:SensorProvenance:ValueWidth', ...
            'Channel %s provenance values must contain exactly %d entries.', ...
            sc.name, sc.dim);
    end
    row(channel.valueIndices) = reshape(values, [], 1);
end
end
