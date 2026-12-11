function [streams, meta] = sensor_mhe_batch_decode(rows, scfg)
%SENSOR_MHE_BATCH_DECODE Validate and unpack causal online MHE batches.
%
%   [streams,meta] = SENSOR_MHE_BATCH_DECODE(rows,scfg)
%
% rows may be one batch vector, an N-by-width log, or a width-by-N matrix.
% The decoder fails closed on malformed metadata, duplicate/out-of-order
% identities, inactive-slot payloads, missing/nonconsecutive batch ticks,
% NaN/Inf active data, or any tSample > tAvail > tTick condition.  Returned
% streams contain only the arrived measurement events encoded by the input.

schema = sensor_mhe_batch_schema(scfg);
rows = normalizeRows(rows, schema.width);
nRows = size(rows, 1);
tol = timeTolerance(rows(:, schema.tTickIndex));

streams = repmat(struct('name', "", 'sampleId', [], 'tSample', [], ...
    'tAvail', [], 'values', [], 'rate', 0, 'delay', 0, 'ageMax', 0), 1, 4);
for c = 1:4
    streams(c).name = string(scfg.channels(c).name);
    streams(c).values = zeros(scfg.channels(c).dim, 0);
    streams(c).rate = scfg.channels(c).rate;
    streams(c).delay = scfg.channels(c).delay;
    streams(c).ageMax = scfg.channels(c).ageMax;
end

meta.schema_version = schema.schema_version;
meta.tPrevious = rows(:, schema.tPreviousIndex).';
meta.tTick = rows(:, schema.tTickIndex).';
meta.multirate = logical(rows(:, schema.multirateIndex).');
meta.totalCount = rows(:, schema.totalCountIndex).';

validateHeaders(rows, schema, scfg, tol);
if nRows > 1
    if any(abs(meta.tPrevious(2:end) - meta.tTick(1:end-1)) > tol) || ...
            any(abs(diff(meta.tTick) - scfg.Tsync) > tol)
        error('PFCS:SensorMheBatch:BatchSequence', ...
            'Batch rows must form one consecutive Tsync sequence.');
    end
end

decodedTotal = zeros(1, nRows);
lastId = -inf(1, 4);
lastSample = -inf(1, 4);
for r = 1:nRows
    tPrevious = meta.tPrevious(r);
    tTick = meta.tTick(r);
    for c = 1:4
        item = schema.channels(c);
        ch = scfg.channels(c);
        count = rows(r, item.countIndex);
        decodedTotal(r) = decodedTotal(r) + count;
        for k = 1:item.maxSlots
            slot = item.slotIndices{k};
            payload = rows(r, [slot.sampleIdIndex, slot.tSampleIndex, ...
                slot.tAvailIndex, slot.valueIndices]);
            if k > count
                if any(~isnan(payload))
                    error('PFCS:SensorMheBatch:InactiveSlot', ...
                        'Unused %s slot %d must be entirely NaN.', ch.name, k);
                end
                continue;
            end

            sampleId = payload(1);
            tSample = payload(2);
            tAvail = payload(3);
            values = payload(4:end).';
            if any(~isfinite(payload)) || sampleId <= 0 || ...
                    sampleId ~= floor(sampleId) || ...
                    sampleId <= lastId(c) || tSample <= lastSample(c) || ...
                    abs(tSample * ch.rate - round(tSample * ch.rate)) > tol || ...
                    sampleId ~= round(tSample * ch.rate) + 1 || ...
                    tSample > tAvail + tol || ...
                    (tPrevious >= -tol && tAvail <= tPrevious + tol) || ...
                    tAvail > tTick + tol || ...
                    abs((tAvail - tSample) - ch.delay) > tol
                error('PFCS:SensorMheBatch:ActiveSlot', ...
                    ['Active %s slot violates finite data, identity order, ' ...
                     'or causal timing.'], ch.name);
            end
            if ~logical(scfg.multirate) && ...
                    tTick - tSample > ch.ageMax + tol
                error('PFCS:SensorMheBatch:StaleSynchronizedEvent', ...
                    'Synchronized %s event is stale at the batch tick.', ch.name);
            end

            streams(c).sampleId(end + 1) = sampleId;
            streams(c).tSample(end + 1) = tSample;
            streams(c).tAvail(end + 1) = tAvail;
            streams(c).values(:, end + 1) = values;
            lastId(c) = sampleId;
            lastSample(c) = tSample;
        end
    end
end
if logical(scfg.multirate)
    for c = 1:4
        ids = streams(c).sampleId;
        if numel(ids) > 1 && any(diff(ids) ~= 1)
            error('PFCS:SensorMheBatch:MissingMultirateSample', ...
                'Multirate channel %s has a missing sample identity.', ...
                streams(c).name);
        end
    end
end
if any(decodedTotal ~= meta.totalCount)
    error('PFCS:SensorMheBatch:TotalCount', ...
        'Batch totalCount does not equal the sum of channel counts.');
end
meta.channelCount = zeros(4, nRows);
for c = 1:4
    meta.channelCount(c, :) = rows(:, schema.channels(c).countIndex).';
end
end

function rows = normalizeRows(rows, width)
if ~isnumeric(rows) || ~isreal(rows) || isempty(rows) || ~ismatrix(rows)
    error('PFCS:SensorMheBatch:InputShape', ...
        'Batch input must be a nonempty real numeric vector or matrix.');
end
if isvector(rows)
    if numel(rows) ~= width
        error('PFCS:SensorMheBatch:InputWidth', ...
            'A batch vector must contain exactly %d elements.', width);
    end
    rows = reshape(rows, 1, width);
elseif size(rows, 2) == width
    % Already N-by-width.
elseif size(rows, 1) == width
    rows = rows.';
else
    error('PFCS:SensorMheBatch:InputWidth', ...
        'Batch matrix must have one dimension equal to %d.', width);
end
end

function validateHeaders(rows, schema, scfg, tol)
if any(~isfinite(rows(:, schema.schemaCodeIndex))) || ...
        any(rows(:, schema.schemaCodeIndex) ~= schema.schema_code) || ...
        any(~isfinite(rows(:, schema.tPreviousIndex))) || ...
        any(~isfinite(rows(:, schema.tTickIndex))) || ...
        any(rows(:, schema.tTickIndex) < -tol) || ...
        any(abs((rows(:, schema.tTickIndex) - ...
        rows(:, schema.tPreviousIndex)) - scfg.Tsync) > tol) || ...
        any(abs(rows(:, schema.tTickIndex) / scfg.Tsync - ...
        round(rows(:, schema.tTickIndex) / scfg.Tsync)) > tol) || ...
        any(abs(rows(:, schema.tPreviousIndex) / scfg.Tsync - ...
        round(rows(:, schema.tPreviousIndex) / scfg.Tsync)) > tol) || ...
        any(~isfinite(rows(:, schema.multirateIndex))) || ...
        any(rows(:, schema.multirateIndex) ~= double(logical(scfg.multirate))) || ...
        any(~isfinite(rows(:, schema.totalCountIndex))) || ...
        any(rows(:, schema.totalCountIndex) < 0) || ...
        any(rows(:, schema.totalCountIndex) ~= ...
        floor(rows(:, schema.totalCountIndex)))
    error('PFCS:SensorMheBatch:Header', ...
        'Batch header is malformed or does not match scfg.');
end
for c = 1:4
    item = schema.channels(c);
    ch = scfg.channels(c);
    expected = [ch.rate, ch.delay, ch.ageMax, item.maxSlots];
    actual = rows(:, [item.rateIndex, item.delayIndex, ...
        item.ageMaxIndex, item.maxSlotsIndex]);
    if any(~isfinite(actual(:))) || ...
            any(any(abs(actual - expected) > tol)) || ...
            any(~isfinite(rows(:, item.countIndex))) || ...
            any(rows(:, item.countIndex) < 0) || ...
            any(rows(:, item.countIndex) > item.maxSlots) || ...
            any(rows(:, item.countIndex) ~= floor(rows(:, item.countIndex))) || ...
            (~logical(scfg.multirate) && any(rows(:, item.countIndex) > 1))
        error('PFCS:SensorMheBatch:ChannelHeader', ...
            'Batch metadata/count for channel %s is malformed.', ch.name);
    end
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
