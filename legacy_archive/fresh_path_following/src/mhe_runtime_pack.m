function [packed, schema] = mhe_runtime_pack(runtime, mcfg, scfg)
%MHE_RUNTIME_PACK Pack shared runtime state into fixed-width numeric storage.
%
% The codec exists so the Level-2 S-function can use DWork only.  It does
% not use a persistent registry, workspace variable or handle object, and
% therefore preserves clean-session reproducibility and repeated-Outputs
% semantics.

schema = storageSchema(mcfg, scfg);
validateRuntime(runtime, schema, scfg);
packed = nan(schema.width, 1);
h = schema.header;
packed(h.schemaCode) = schema.schemaCode;
packed(h.rowCount) = size(runtime.batchRows, 1);
packed(h.batchWidth) = runtime.batchWidth;
packed(h.maxRows) = runtime.maxRows;
packed(h.modeCode) = modeCode(runtime.mode);
packed(h.lastTick) = runtime.lastTick;
packed(h.stepCount) = runtime.stepCount;
packed(h.failCount) = runtime.failCount;
packed(h.runtimeStatusCode) = runtimeStatusCode(runtime.runtimeStatus);

lastValid = ~isempty(runtime.lastEstimate) && ...
    isstruct(runtime.lastEstimate) && ...
    isfield(runtime.lastEstimate, 'xHat') && ...
    numel(runtime.lastEstimate.xHat) == mcfg.stateCount;
packed(h.lastEstimateValid) = double(lastValid);
if lastValid
    lastX = runtime.lastEstimate.xHat(:);
    if any(~isfinite(lastX))
        packed(h.lastEstimateValid) = 0;
    else
        packed(h.lastX) = lastX;
    end
end

nRows = size(runtime.batchRows, 1);
batchStorage = nan(runtime.maxRows, runtime.batchWidth);
commandStorage = nan(runtime.maxRows, 1);
if nRows > 0
    batchStorage(1:nRows, :) = runtime.batchRows;
    commandStorage(1:nRows) = runtime.commands(:);
end
packed(schema.batch) = batchStorage(:);
packed(schema.commands) = commandStorage;
packed(schema.arrival) = packArrival(runtime.arrival, mcfg.stateCount);
packed(schema.warm) = packWarm(runtime.warm, runtime.mode);
end

function schema = storageSchema(mcfg, scfg)
batch = sensor_mhe_batch_schema(scfg);
maxRows = ceil(mcfg.runtime.windowLength / scfg.Tsync) + 2;
stateCount = mcfg.stateCount;
arrivalLength = 17 + 2 * stateCount;   % init + t + 2*(x, xVar) + 8 + 6 + 1
schema.schemaVersion = "PFCS_MHE_RUNTIME_STORAGE_V1";
schema.schemaCode = 1;
schema.maxRows = maxRows;
schema.batchWidth = batch.width;
schema.stateCount = stateCount;
schema.header.schemaCode = 1;
schema.header.rowCount = 2;
schema.header.batchWidth = 3;
schema.header.maxRows = 4;
schema.header.modeCode = 5;
schema.header.lastTick = 6;
schema.header.stepCount = 7;
schema.header.failCount = 8;
schema.header.runtimeStatusCode = 9;
schema.header.lastEstimateValid = 10;
schema.header.lastX = 11:(10 + stateCount);
cursor = 10 + stateCount;
schema.batch = cursor + (1:maxRows * batch.width);
cursor = schema.batch(end);
schema.commands = cursor + (1:maxRows);
cursor = schema.commands(end);
schema.arrival = cursor + (1:arrivalLength);
cursor = schema.arrival(end);
schema.warm = cursor + (1:18);
schema.width = schema.warm(end);
end

function validateRuntime(runtime, schema, scfg)
required = {'schemaVersion', 'mode', 'batchWidth', 'maxRows', ...
    'batchRows', 'commands', 'lastTick', 'stepCount', 'failCount', ...
    'arrival', 'warm', 'runtimeStatus', 'lastEstimate'};
if ~isstruct(runtime) || ~all(isfield(runtime, required)) || ...
        string(runtime.schemaVersion) ~= "PFCS_MHE_RUNTIME_STATE_V1" || ...
        runtime.batchWidth ~= schema.batchWidth || ...
        runtime.maxRows ~= schema.maxRows || ...
        ~isnumeric(runtime.batchRows) || ~isreal(runtime.batchRows) || ...
        size(runtime.batchRows, 2) ~= schema.batchWidth || ...
        size(runtime.batchRows, 1) > schema.maxRows || ...
        ~isnumeric(runtime.commands) || ~isreal(runtime.commands) || ...
        numel(runtime.commands) ~= size(runtime.batchRows, 1) || ...
        any(~isfinite(runtime.commands(:))) || ...
        ~isscalar(runtime.lastTick) || ~isfinite(runtime.lastTick) || ...
        ~isscalar(runtime.stepCount) || ~isfinite(runtime.stepCount) || ...
        runtime.stepCount < 0 || runtime.stepCount ~= floor(runtime.stepCount) || ...
        ~isscalar(runtime.failCount) || ~isfinite(runtime.failCount) || ...
        runtime.failCount < 0 || runtime.failCount ~= floor(runtime.failCount)
    error('PFCS:MHERuntimeStorage:State', ...
        'Runtime state cannot be represented by the fixed storage schema.');
end
if ~isempty(runtime.batchRows)
        sensor_mhe_batch_decode(runtime.batchRows, scfg);
end
end

function vector = packArrival(arrival, stateCount)
vector = nan(17 + 2 * stateCount, 1);
if isempty(arrival)
    vector(1) = 0;
    return;
end
required = {'initialized', 't', 'x', 'xVariance', 'rho', ...
    'rhoVariance', 'd', 'dVariance', 'parameterGateStreak'};
if ~isstruct(arrival) || ~all(isfield(arrival, required))
    error('PFCS:MHERuntimeStorage:ArrivalContract', ...
        'Arrival state does not satisfy the shared core contract.');
end
xIdx = 3:(2 + stateCount);
xVarIdx = (3 + stateCount):(2 + 2 * stateCount);
rhoIdx = xVarIdx(end) + (1:4);
rhoVarIdx = rhoIdx(end) + (1:4);
dIdx = rhoVarIdx(end) + (1:3);
dVarIdx = dIdx(end) + (1:3);
streakIdx = dVarIdx(end) + 1;
vector(1) = double(logical(arrival.initialized));
vector(2) = arrival.t;
vector(xIdx) = arrival.x(:);
vector(xVarIdx) = arrival.xVariance(:);
vector(rhoIdx) = arrival.rho(:);
vector(rhoVarIdx) = arrival.rhoVariance(:);
vector(dIdx) = arrival.d(:);
vector(dVarIdx) = arrival.dVariance(:);
vector(streakIdx) = arrival.parameterGateStreak;
if numel(arrival.x) ~= stateCount || ...
        numel(arrival.xVariance) ~= stateCount || ...
        numel(arrival.rho) ~= 4 || numel(arrival.rhoVariance) ~= 4 || ...
        numel(arrival.d) ~= 3 || numel(arrival.dVariance) ~= 3 || ...
        any(~isfinite(vector)) || any(vector(xVarIdx) <= 0) || ...
        any(vector(rhoVarIdx) <= 0) || any(vector(dVarIdx) <= 0) || ...
        vector(streakIdx) < 0 || vector(streakIdx) ~= floor(vector(streakIdx))
    error('PFCS:MHERuntimeStorage:ArrivalValue', ...
        'Arrival state contains invalid dimensions or values.');
end
end

function vector = packWarm(warm, runtimeMode)
vector = nan(18, 1);
if isempty(warm)
    vector(1) = 0;
    vector(2) = modeCode(runtimeMode);
    vector(3) = 0;
    return;
end
if ~isstruct(warm) || ~all(isfield(warm, {'valid', 'mode', 'w'}))
    error('PFCS:MHERuntimeStorage:WarmContract', ...
        'Warm start does not satisfy the shared core contract.');
end
w = warm.w(:);
if numel(w) > 15 || (logical(warm.valid) && any(~isfinite(w)))
    error('PFCS:MHERuntimeStorage:WarmValue', ...
        'Warm-start decision is too long or nonfinite.');
end
vector(1) = double(logical(warm.valid));
vector(2) = modeCode(warm.mode);
vector(3) = numel(w);
vector(3 + (1:numel(w))) = w;
end

function code = modeCode(mode)
names = ["M0", "M1", "M2", "M4"];
idx = find(names == string(mode), 1);
if isempty(idx)
    error('PFCS:MHERuntimeStorage:Mode', 'Unknown MHE mode.');
end
code = idx - 1;
end

function code = runtimeStatusCode(status)
names = ["INITIALIZED", "STARTUP_ACCUMULATING", "SOLVED", ...
    "CORE_REJECTED", "WINDOW_EMPTY"];
idx = find(names == string(status), 1);
if isempty(idx)
    error('PFCS:MHERuntimeStorage:RuntimeStatus', ...
        'Unknown MHE runtime status.');
end
code = idx - 1;
end
