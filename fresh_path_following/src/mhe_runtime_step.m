function [runtime, estimate, meta] = mhe_runtime_step(runtime, batchRow, ...
    appliedCommand, tTick, mcfg, scfg, mode)
%MHE_RUNTIME_STEP One and only online/offline MHE state transition.
%
% The input batch has already crossed the causal Sensor boundary: it can
% contain only events with tAvail <= tTick.  This function validates that
% contract again, accumulates exactly the authorized information set,
% builds the moving window, and calls the shared numerical core.  Offline
% replay and mhe_sfun both call this function one time per 10 Hz tick.

if nargin < 7 || strlength(string(mode)) == 0
    mode = runtime.mode;
end
mode = validateRuntimeAndInputs(runtime, batchRow, appliedCommand, ...
    tTick, mcfg, scfg, mode);
schema = sensor_mhe_batch_schema(scfg);
row = reshape(batchRow, 1, []);

% Validate this row in isolation before it can mutate runtime state.
[~, batchMeta] = sensor_mhe_batch_decode(row, scfg);
tol = timeTolerance(tTick);
if abs(batchMeta.tTick - tTick) > tol || ...
        abs(batchMeta.tPrevious - runtime.lastTick) > tol
    error('PFCS:MHERuntime:BatchClock', ...
        'Batch timing does not match the runtime transition clock.');
end

runtime.mode = mode;
runtime.batchRows(end + 1, :) = row;
runtime.commands(end + 1, 1) = appliedCommand;
runtime.lastTick = tTick;
runtime.stepCount = runtime.stepCount + 1;

% Keep one complete predecessor interval beyond the MHE window.  It is
% needed to establish the ZOH command at the moving window boundary and to
% carry a synchronized sample that was sampled in-window but arrived later.
cutoff = tTick - mcfg.runtime.windowLength - scfg.Tsync;
ticks = runtime.batchRows(:, schema.tTickIndex);
keep = ticks >= cutoff - tol;
runtime.batchRows = runtime.batchRows(keep, :);
runtime.commands = runtime.commands(keep);

batchEventCount = row(schema.totalCountIndex);
if tTick < mcfg.runtime.windowLength - tol
    estimate = startupEstimate(mcfg, mode);
    runtime.runtimeStatus = "STARTUP_ACCUMULATING";
    runtime.failCount = runtime.failCount + 1;
    runtime.lastEstimate = estimate;
    meta = makeMeta(runtime, tTick, 0, batchEventCount);
    return;
end

% Decoding the retained sequence repeats the fail-closed timing, identity,
% metadata and inactive-slot checks over the whole causal history.
[streams, ~] = sensor_mhe_batch_decode(runtime.batchRows, scfg);
commandTicks = runtime.batchRows(:, schema.tTickIndex);
useMeasuredSteer = isfield(mcfg, 'runtime') && ...
    isfield(mcfg.runtime, 'steeringModelId') && ...
    string(mcfg.runtime.steeringModelId) == "STEER_MEASUREMENT_INPUT";
if useMeasuredSteer
    % The calibrated measured steering angle is the causal input (ZOH at
    % tSample): the estimator never sees the applied command or the Plant's
    % unvalidated play state.  The synchronizer's declared calibration
    % semantics divide the raw stream value by steerCalibApplied.
    steerStream = streams([streams.name] == "steer");
    steerHistory.t = steerStream.tSample(:);
    steerHistory.u = steerStream.values(:) / scfg.steerCalibApplied;
    steerHistory.sourceId = "STEER_MEASUREMENT_CAUSAL_ZOH";
else
    steerHistory.t = commandTicks(:);
    steerHistory.u = runtime.commands(:);
    steerHistory.sourceId = "COMMAND_LOG_APPLIED_ZOH";
end

% A window whose start precedes the first available input sample cannot be
% integrated causally: back-filling with a FUTURE input is forbidden, so the
% first full solve waits until the input history covers the window start.
if isempty(steerHistory.t) || ...
        tTick - mcfg.runtime.windowLength < steerHistory.t(1) - tol
    estimate = startupEstimate(mcfg, mode);
    runtime.runtimeStatus = "STARTUP_ACCUMULATING";
    runtime.failCount = runtime.failCount + 1;
    runtime.lastEstimate = estimate;
    meta = makeMeta(runtime, tTick, 0, batchEventCount);
    return;
end

try
    win = mhe_window_build(streams, tTick, ...
        mcfg.runtime.windowLength, steerHistory, mcfg, scfg);
catch ME
    if strcmp(ME.identifier, 'PFCS:G09AWindowBuild:Empty')
        estimate = emptyWindowEstimate(runtime, mcfg, mode);
        runtime.runtimeStatus = "WINDOW_EMPTY";
        runtime.failCount = runtime.failCount + 1;
        runtime.lastEstimate = estimate;
        meta = makeMeta(runtime, tTick, mcfg.runtime.windowLength, ...
            batchEventCount);
        return;
    end
    rethrow(ME);
end

if ~isempty(runtime.arrival) && isfield(runtime.arrival, 'initialized') && ...
        runtime.arrival.initialized && ...
        abs(runtime.arrival.t - win.tStart) > tol
    error('PFCS:MHERuntime:ArrivalClock', ...
        ['Arrival cost belongs to %.17g s but the new window starts at ' ...
         '%.17g s.'], runtime.arrival.t, win.tStart);
end

[estimate, next] = mhe_core_solve(win, runtime.arrival, runtime.warm, ...
    mcfg, scfg, mode);
validateCoreNext(next);
runtime.arrival = next.arrival;
runtime.warm = next.warm;
runtime.lastEstimate = estimate;
if estimate.valid
    runtime.failCount = 0;
    runtime.runtimeStatus = "SOLVED";
else
    runtime.failCount = runtime.failCount + 1;
    runtime.runtimeStatus = "CORE_REJECTED";
end
meta = makeMeta(runtime, tTick, win.tWindow, batchEventCount);
end

function mode = validateRuntimeAndInputs(runtime, row, command, tTick, ...
        mcfg, scfg, mode)
required = {'schemaVersion', 'mode', 'batchWidth', 'maxRows', ...
    'batchRows', 'commands', 'lastTick', 'stepCount', 'failCount', ...
    'arrival', 'warm'};
if ~isstruct(runtime) || ~all(isfield(runtime, required)) || ...
        string(runtime.schemaVersion) ~= "PFCS_MHE_RUNTIME_STATE_V1"
    error('PFCS:MHERuntime:StateContract', ...
        'runtime does not satisfy PFCS_MHE_RUNTIME_STATE_V1.');
end
schema = sensor_mhe_batch_schema(scfg);
if runtime.batchWidth ~= schema.width || ~isnumeric(row) || ...
        ~isreal(row) || numel(row) ~= schema.width
    error('PFCS:MHERuntime:BatchWidth', ...
        'The causal batch width does not match the sensor configuration.');
end
if ~isscalar(command) || ~isnumeric(command) || ~isreal(command) || ...
        ~isfinite(command)
    error('PFCS:MHERuntime:AppliedCommand', ...
        'The applied steering command must be a finite real scalar.');
end
if ~isscalar(tTick) || ~isnumeric(tTick) || ~isreal(tTick) || ...
        ~isfinite(tTick) || tTick < 0
    error('PFCS:MHERuntime:Tick', ...
        'The MHE tick must be a finite nonnegative scalar.');
end
expected = runtime.lastTick + scfg.Tsync;
if abs(tTick - expected) > timeTolerance(tTick) || ...
        abs(tTick / scfg.Tsync - round(tTick / scfg.Tsync)) > ...
        timeTolerance(tTick)
    error('PFCS:MHERuntime:TickSequence', ...
        'MHE runtime ticks must be consecutive on the Tsync grid.');
end
mode = string(mode);
if ~isscalar(mode) || ~any(mode == ["M0", "M1", "M2", "M4"]) || ...
        string(runtime.mode) ~= mode
    error('PFCS:MHERuntime:Mode', ...
        'Runtime mode is immutable and must be M0, M1, M2 or M4.');
end
if ~isfield(mcfg, 'runtime') || ...
        mcfg.runtime.windowLength <= 0 || scfg.Tsync <= 0
    error('PFCS:MHERuntime:Configuration', ...
        'MHE/sensor runtime configuration is incomplete.');
end
end

function validateCoreNext(next)
if ~isstruct(next) || ~all(isfield(next, {'arrival', 'warm'}))
    error('PFCS:MHERuntime:CoreNext', ...
        'mhe_core_solve must return next.arrival and next.warm.');
end
end

function estimate = startupEstimate(mcfg, mode)
estimate = baseInvalidEstimate(mcfg, mode);
estimate.solverStatus = "NOT_RUN";
estimate.fallbackReason = "NONE";
end

function estimate = emptyWindowEstimate(runtime, mcfg, mode)
estimate = baseInvalidEstimate(mcfg, mode);
estimate.solverStatus = "WINDOW_EMPTY";
estimate.fallbackUsed = true;
estimate.fallbackReason = "WINDOW_EMPTY";
if ~isempty(runtime.lastEstimate) && ...
        isfield(runtime.lastEstimate, 'xHat') && ...
        numel(runtime.lastEstimate.xHat) == mcfg.stateCount
    estimate.xHat = runtime.lastEstimate.xHat(:);
end
end

function estimate = baseInvalidEstimate(mcfg, mode)
estimate.valid = false;
estimate.xHat = nan(mcfg.stateCount, 1);
estimate.xStart = nan(mcfg.stateCount, 1);
estimate.theta = mcfg.theta0(:);
estimate.rho = zeros(4, 1);
estimate.d = zeros(3, 1);
estimate.requestedMode = string(mode);
estimate.publishedMode = "M0";
estimate.solverExitFlag = 0;
estimate.solverStatus = "NOT_RUN";
estimate.solveTimeMs = 0;
estimate.deadlineExceeded = false;
estimate.objective = NaN;
estimate.firstOrderOptimality = NaN;
estimate.iterations = 0;
estimate.functionCount = 0;
estimate.measurementRows = 0;
estimate.fallbackUsed = false;
estimate.fallbackReason = "NONE";
estimate.parameterGate = emptyGate();
estimate.trajectoryBoundsPassed = false;
end

function gate = emptyGate()
gate.passed = false;
gate.reason = "NOT_RUN";
gate.streak = 0;
gate.informationRank = 0;
gate.conditionNumber = Inf;
gate.marginalStd = [];
gate.evidencePassed = false;
gate.boundsInterior = false;
gate.dataRows = 0;
end

function meta = makeMeta(runtime, tTick, tWindow, batchEventCount)
meta.tTick = tTick;
meta.tWindow = tWindow;
meta.failCount = runtime.failCount;
meta.batchEventCount = batchEventCount;
meta.runtimeStatus = runtime.runtimeStatus;
end

function tol = timeTolerance(value)
tol = 1e-10 * max(1, abs(value));
end
