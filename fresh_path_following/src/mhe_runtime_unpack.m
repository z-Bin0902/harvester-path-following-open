function runtime = mhe_runtime_unpack(packed, mcfg, scfg)
%MHE_RUNTIME_UNPACK Restore fixed DWork storage to shared runtime state.

template = mhe_runtime_init(mcfg, scfg, mcfg.runtime.defaultMode);
[~, schema] = mhe_runtime_pack(template, mcfg, scfg);
if ~isnumeric(packed) || ~isreal(packed) || numel(packed) ~= schema.width
    error('PFCS:MHERuntimeStorage:Width', ...
        'Packed runtime state has the wrong numeric width.');
end
packed = packed(:);
h = schema.header;
if packed(h.schemaCode) ~= schema.schemaCode || ...
        packed(h.batchWidth) ~= schema.batchWidth || ...
        packed(h.maxRows) ~= schema.maxRows
    error('PFCS:MHERuntimeStorage:Header', ...
        'Packed runtime header does not match the active configuration.');
end
rowCount = packed(h.rowCount);
if ~isscalar(rowCount) || ~isfinite(rowCount) || rowCount < 0 || ...
        rowCount > schema.maxRows || rowCount ~= floor(rowCount)
    error('PFCS:MHERuntimeStorage:RowCount', ...
        'Packed runtime row count is invalid.');
end

runtime = template;
runtime.mode = modeName(packed(h.modeCode));
runtime.lastTick = packed(h.lastTick);
runtime.stepCount = packed(h.stepCount);
runtime.failCount = packed(h.failCount);
runtime.runtimeStatus = runtimeStatusName(packed(h.runtimeStatusCode));
if any(~isfinite([runtime.lastTick, runtime.stepCount, ...
        runtime.failCount])) || runtime.stepCount < 0 || ...
        runtime.stepCount ~= floor(runtime.stepCount) || ...
        runtime.failCount < 0 || runtime.failCount ~= floor(runtime.failCount)
    error('PFCS:MHERuntimeStorage:HeaderValues', ...
        'Packed runtime counters or clock are invalid.');
end

batchStorage = reshape(packed(schema.batch), ...
    schema.maxRows, schema.batchWidth);
commandStorage = packed(schema.commands);
if rowCount > 0
    runtime.batchRows = batchStorage(1:rowCount, :);
    runtime.commands = commandStorage(1:rowCount);
    if any(~isfinite(runtime.commands))
        error('PFCS:MHERuntimeStorage:Commands', ...
            'Active packed command entries must be finite.');
    end
    sensor_mhe_batch_decode(runtime.batchRows, scfg);
else
    runtime.batchRows = nan(0, schema.batchWidth);
    runtime.commands = zeros(0, 1);
end
if any(~isnan(batchStorage(rowCount + 1:end, :)), 'all') || ...
        any(~isnan(commandStorage(rowCount + 1:end)))
    error('PFCS:MHERuntimeStorage:InactiveRows', ...
        'Inactive packed rows and commands must remain NaN.');
end

runtime.arrival = unpackArrival(packed(schema.arrival), schema.stateCount);
runtime.warm = unpackWarm(packed(schema.warm));
lastFlag = logicalFlag(packed(h.lastEstimateValid), 'lastEstimateValid');
if lastFlag
    x = packed(h.lastX);
    if any(~isfinite(x))
        error('PFCS:MHERuntimeStorage:LastEstimate', ...
            'A valid stored estimate must contain a finite state.');
    end
    runtime.lastEstimate = struct('xHat', x);
else
    if any(~isnan(packed(h.lastX)))
        error('PFCS:MHERuntimeStorage:LastEstimate', ...
            'An inactive stored estimate must have NaN state entries.');
    end
    runtime.lastEstimate = [];
end
end

function arrival = unpackArrival(v, stateCount)
if logicalFlag(v(1), 'arrivalInitialized') == false
    if any(~isnan(v(2:end)))
        error('PFCS:MHERuntimeStorage:InactiveArrival', ...
            'Inactive arrival payload must remain NaN.');
    end
    arrival = [];
    return;
end
xIdx = 3:(2 + stateCount);
xVarIdx = (3 + stateCount):(2 + 2 * stateCount);
rhoIdx = xVarIdx(end) + (1:4);
rhoVarIdx = rhoIdx(end) + (1:4);
dIdx = rhoVarIdx(end) + (1:3);
dVarIdx = dIdx(end) + (1:3);
streakIdx = dVarIdx(end) + 1;
if any(~isfinite(v)) || any(v(xVarIdx) <= 0) || ...
        any(v(rhoVarIdx) <= 0) || any(v(dVarIdx) <= 0) || ...
        v(streakIdx) < 0 || v(streakIdx) ~= floor(v(streakIdx))
    error('PFCS:MHERuntimeStorage:ArrivalValue', ...
        'Stored arrival cost contains an invalid value.');
end
arrival.initialized = true;
arrival.t = v(2);
arrival.x = v(xIdx);
arrival.xVariance = v(xVarIdx);
arrival.rho = v(rhoIdx);
arrival.rhoVariance = v(rhoVarIdx);
arrival.d = v(dIdx);
arrival.dVariance = v(dVarIdx);
arrival.parameterGateStreak = v(streakIdx);
arrival.source = "PACKED_RUNTIME_ARRIVAL";
end

function warm = unpackWarm(v)
valid = logicalFlag(v(1), 'warmValid');
mode = modeName(v(2));
n = v(3);
if ~isfinite(n) || n < 0 || n > 15 || n ~= floor(n)
    error('PFCS:MHERuntimeStorage:WarmLength', ...
        'Stored warm-start length is invalid.');
end
if any(~isnan(v(4 + n:end)))
    error('PFCS:MHERuntimeStorage:InactiveWarm', ...
        'Inactive warm-start entries must remain NaN.');
end
if n == 0
    w = zeros(0, 1);
else
    w = v(4:3 + n);
end
if valid && any(~isfinite(w))
    error('PFCS:MHERuntimeStorage:WarmValue', ...
        'A valid warm start must be finite.');
end
warm.valid = valid;
warm.mode = mode;
warm.w = w;
end

function flag = logicalFlag(value, name)
if ~isscalar(value) || ~isfinite(value) || ~ismember(value, [0, 1])
    error('PFCS:MHERuntimeStorage:LogicalFlag', ...
        '%s must be encoded as zero or one.', name);
end
flag = logical(value);
end

function mode = modeName(code)
names = ["M0", "M1", "M2", "M4"];
if ~isscalar(code) || ~isfinite(code) || code ~= floor(code) || ...
        code < 0 || code >= numel(names)
    error('PFCS:MHERuntimeStorage:Mode', 'Unknown MHE mode code.');
end
mode = names(code + 1);
end

function status = runtimeStatusName(code)
names = ["INITIALIZED", "STARTUP_ACCUMULATING", "SOLVED", ...
    "CORE_REJECTED", "WINDOW_EMPTY"];
if ~isscalar(code) || ~isfinite(code) || code ~= floor(code) || ...
        code < 0 || code >= numel(names)
    error('PFCS:MHERuntimeStorage:RuntimeStatus', ...
        'Unknown MHE runtime status code.');
end
status = names(code + 1);
end
