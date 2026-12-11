function row = sensor_mhe_batch_build(streams, tTick, tPrevious, scfg)
%SENSOR_MHE_BATCH_BUILD Build one arrived-only batch for online MHE.
%
%   row = SENSOR_MHE_BATCH_BUILD(streams,tTick,tPrevious,scfg)
%
% For ordinary synchronized profiles, each channel contributes at most the
% raw sample newly selected by sensor_synchronizer at tTick; a sample already
% selected at tPrevious is omitted by stable sampleId.  Only
% SENS-MULTIRATE (scfg.multirate=true) contributes every raw sample whose
% availability time lies in (tPrevious,tTick].  In both cases every emitted
% event satisfies tSample <= tAvail <= tTick.

schema = sensor_mhe_batch_schema(scfg);
validateTimes(tTick, tPrevious, scfg.Tsync);
streams = validateStreams(streams, scfg);

selected = cell(1, 4);
if logical(scfg.multirate)
    tol = timeTolerance(tTick);
    for c = 1:4
        s = streams(c);
        selected{c} = find(s.tAvail > tPrevious + tol & ...
            s.tAvail <= tTick + tol);
    end
else
    current = sensor_synchronizer(streams, tTick, scfg);
    previous = sensor_synchronizer(streams, tPrevious, scfg);
    for c = 1:4
        if ~current.valid(c)
            selected{c} = zeros(1, 0);
            continue;
        end
        currentId = current.selectedIndex(c);
        previouslyEmitted = previous.valid(c) && ...
            previous.selectedIndex(c) == currentId;
        if previouslyEmitted
            selected{c} = zeros(1, 0);
        else
            selected{c} = current.selectedPosition(c);
        end
    end
end

row = nan(schema.width, 1);
row(schema.schemaCodeIndex) = schema.schema_code;
row(schema.tPreviousIndex) = tPrevious;
row(schema.tTickIndex) = tTick;
row(schema.multirateIndex) = double(logical(scfg.multirate));
totalCount = 0;

for c = 1:4
    chSchema = schema.channels(c);
    chCfg = scfg.channels(c);
    positions = reshape(selected{c}, 1, []);
    if numel(positions) > chSchema.maxSlots
        error('PFCS:SensorMheBatch:SlotOverflow', ...
            ['Channel %s produced %d arrivals in one %.9g s interval; ' ...
             'the fixed batch permits %d.'], chCfg.name, numel(positions), ...
            scfg.Tsync, chSchema.maxSlots);
    end

    row(chSchema.rateIndex) = chCfg.rate;
    row(chSchema.delayIndex) = chCfg.delay;
    row(chSchema.ageMaxIndex) = chCfg.ageMax;
    row(chSchema.maxSlotsIndex) = chSchema.maxSlots;
    row(chSchema.countIndex) = numel(positions);
    totalCount = totalCount + numel(positions);

    lastAvail = -inf;
    lastId = -inf;
    for k = 1:numel(positions)
        p = positions(k);
        s = streams(c);
        sampleId = s.sampleId(p);
        tSample = s.tSample(p);
        tAvail = s.tAvail(p);
        values = s.values(:, p);
        assertCausalEvent(sampleId, tSample, tAvail, values, tTick, ...
            tPrevious, logical(scfg.multirate), chCfg, lastAvail, lastId);

        slot = chSchema.slotIndices{k};
        row(slot.sampleIdIndex) = sampleId;
        row(slot.tSampleIndex) = tSample;
        row(slot.tAvailIndex) = tAvail;
        row(slot.valueIndices) = values;
        lastAvail = tAvail;
        lastId = sampleId;
    end
end
row(schema.totalCountIndex) = totalCount;
end

function validateTimes(tTick, tPrevious, Tsync)
if ~isnumeric(tTick) || ~isreal(tTick) || ~isscalar(tTick) || ...
        ~isfinite(tTick) || ~isnumeric(tPrevious) || ~isreal(tPrevious) || ...
        ~isscalar(tPrevious) || ~isfinite(tPrevious)
    error('PFCS:SensorMheBatch:BatchTime', ...
        'tTick and tPrevious must be finite real scalars.');
end
tol = timeTolerance(tTick);
isInitial = abs(tTick) <= tol && abs(tPrevious + Tsync) <= tol;
if tTick < -tol || tPrevious >= tTick - tol || ...
        abs((tTick - tPrevious) - Tsync) > tol || ...
        abs(tTick / Tsync - round(tTick / Tsync)) > tol || ...
        abs(tPrevious / Tsync - round(tPrevious / Tsync)) > tol || ...
        (tPrevious < -tol && ~isInitial)
    error('PFCS:SensorMheBatch:BatchInterval', ...
        'A batch must cover exactly one positive Tsync interval.');
end
end

function streams = validateStreams(streams, scfg)
if ~isstruct(streams) || numel(streams) ~= 4
    error('PFCS:SensorMheBatch:StreamShape', ...
        'streams must contain exactly four channel streams.');
end
streams = reshape(streams, 1, 4);
if ~isequal(string({streams.name}), string({scfg.channels.name}))
    error('PFCS:SensorMheBatch:StreamOrder', ...
        'Stream order must match the configured channel order.');
end
for c = 1:4
    s = streams(c);
    ch = scfg.channels(c);
    required = {'sampleId', 'tSample', 'tAvail', 'values', ...
        'rate', 'delay', 'ageMax'};
    if ~all(isfield(s, required))
        error('PFCS:SensorMheBatch:StreamField', ...
            'Stream %s is missing timing, identity or value fields.', ch.name);
    end
    n = numel(s.tSample);
    if numel(s.sampleId) ~= n || numel(s.tAvail) ~= n || ...
            ~isnumeric(s.values) || ~isequal(size(s.values), [ch.dim, n])
        error('PFCS:SensorMheBatch:StreamDimensions', ...
            'Stream %s fields have inconsistent dimensions.', ch.name);
    end
    ids = reshape(s.sampleId, 1, []);
    ts = reshape(s.tSample, 1, []);
    ta = reshape(s.tAvail, 1, []);
    tol = timeTolerance(max([0, ts, ta]));
    expectedIds = 1:n;
    expectedTimes = (expectedIds - 1) / ch.rate;
    if any(~isfinite(ids)) || any(ids <= 0) || any(ids ~= floor(ids)) || ...
            ~isequal(ids, expectedIds) || ...
            any(diff(ids) <= 0) || any(~isfinite(ts)) || ...
            any(diff(ts) <= 0) || any(~isfinite(ta)) || ...
            any(abs(ts - expectedTimes) > tol) || ...
            any(diff(ta) < -tol) || any(ts > ta + tol) || ...
            any(abs((ta - ts) - ch.delay) > tol) || ...
            any(~isfinite(s.values(:)))
        error('PFCS:SensorMheBatch:StreamContent', ...
            'Stream %s violates sample identity, timing or finite-value rules.', ...
            ch.name);
    end
    if ~isscalar(s.rate) || ~isscalar(s.delay) || ~isscalar(s.ageMax) || ...
            any(~isfinite([s.rate, s.delay, s.ageMax])) || ...
            abs(s.rate - ch.rate) > tol || ...
            abs(s.delay - ch.delay) > tol || ...
            abs(s.ageMax - ch.ageMax) > tol
        error('PFCS:SensorMheBatch:StreamMetadata', ...
            'Stream %s metadata does not match scfg.', ch.name);
    end
    streams(c).sampleId = ids;
    streams(c).tSample = ts;
    streams(c).tAvail = ta;
end
end

function assertCausalEvent(sampleId, tSample, tAvail, values, tTick, ...
        tPrevious, multirate, chCfg, lastAvail, lastId)
tol = timeTolerance(tTick);
if ~isscalar(sampleId) || ~isfinite(sampleId) || sampleId <= 0 || ...
        sampleId ~= floor(sampleId) || ~isscalar(tSample) || ...
        ~isfinite(tSample) || ~isscalar(tAvail) || ~isfinite(tAvail) || ...
        numel(values) ~= chCfg.dim || any(~isfinite(values(:))) || ...
        tSample > tAvail + tol || ...
        (tPrevious >= -tol && tAvail <= tPrevious + tol) || ...
        tAvail > tTick + tol || ...
        abs((tAvail - tSample) - chCfg.delay) > tol || ...
        sampleId <= lastId || tAvail < lastAvail - tol
    error('PFCS:SensorMheBatch:NoncausalEvent', ...
        'Channel %s contains an invalid, unordered or unarrived event.', ...
        chCfg.name);
end
if ~multirate && tTick - tSample > chCfg.ageMax + tol
    error('PFCS:SensorMheBatch:StaleSynchronizedEvent', ...
        'Synchronized channel %s selected a stale event.', chCfg.name);
end
end

function tol = timeTolerance(value)
if isempty(value)
    scale = 1;
else
    scale = max(1, max(abs(value(:))));
end
tol = 1e-10 * scale;
end
