function mhe_sfun(block)
%MHE_SFUN Online shadow wrapper for the shared causal MHE runtime.
%
% Dialog parameters are mcfg, scfg and mode. Input 1 is the arrived-only
% Sensor MHE batch, input 2 is the actually applied steering command.
% Outputs follow PFCS_MHE_OUTPUT_V1. This block has no control output.

setup(block);
end

function setup(block)
block.NumDialogPrms = 3;
block.DialogPrmsTunable = repmat({'Nontunable'}, 1, 3);
mcfg = block.DialogPrm(1).Data;
scfg = block.DialogPrm(2).Data;
mode = block.DialogPrm(3).Data;
runtime = mhe_runtime_init(mcfg, scfg, mode); %#ok<NASGU>
batch = sensor_mhe_batch_schema(scfg);
output = mhe_output_schema("schema", mcfg.stateCount);

block.NumInputPorts = 2;
block.NumOutputPorts = 2;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions = batch.width;
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(2).Dimensions = 1;
block.InputPort(2).DirectFeedthrough = true;
block.OutputPort(1).Dimensions = output.estimateWidth;
block.OutputPort(2).Dimensions = output.diagnosticWidth;
block.SampleTimes = [scfg.Tsync 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('PostPropagationSetup', @doPostPropSetup);
block.RegBlockMethod('InitializeConditions', @doInitializeConditions);
block.RegBlockMethod('Outputs', @doOutputs);
block.RegBlockMethod('Update', @doUpdate);
block.RegBlockMethod('Terminate', @(~) []);
end

function doPostPropSetup(block)
mcfg = block.DialogPrm(1).Data;
scfg = block.DialogPrm(2).Data;
mode = block.DialogPrm(3).Data;
runtime = mhe_runtime_init(mcfg, scfg, mode);
[packed, ~] = mhe_runtime_pack(runtime, mcfg, scfg);
output = mhe_output_schema("schema", mcfg.stateCount);
batch = sensor_mhe_batch_schema(scfg);
widths = [numel(packed), numel(packed), output.estimateWidth, ...
    output.diagnosticWidth, output.estimateWidth, output.diagnosticWidth, ...
    batch.width, 1, 1];
names = {'runtime', 'runtimePending', 'estimate', 'diagnostic', ...
    'estimatePending', 'diagnosticPending', 'batchPending', ...
    'commandPending', 'pendingValid'};
block.NumDworks = numel(widths);
for k = 1:numel(widths)
    block.Dwork(k).Name = names{k};
    block.Dwork(k).Dimensions = widths(k);
    block.Dwork(k).DatatypeID = 0;
    block.Dwork(k).Complexity = 'Real';
    block.Dwork(k).UsedAsDiscState = ismember(k, [1, 3, 4]);
end
end

function doInitializeConditions(block)
mcfg = block.DialogPrm(1).Data;
scfg = block.DialogPrm(2).Data;
mode = block.DialogPrm(3).Data;
runtime = mhe_runtime_init(mcfg, scfg, mode);
batch = sensor_mhe_batch_schema(scfg);
[packed, ~] = mhe_runtime_pack(runtime, mcfg, scfg);
[estimate, meta] = initialEstimate(mcfg, mode);
[y, diagnostic] = mhe_output_schema("encode", estimate, meta, ...
    mcfg.stateCount);
block.Dwork(1).Data = packed;
block.Dwork(2).Data = packed;
block.Dwork(3).Data = y;
block.Dwork(4).Data = diagnostic;
block.Dwork(5).Data = y;
block.Dwork(6).Data = diagnostic;
block.Dwork(7).Data = nan(batch.width, 1);
block.Dwork(8).Data = NaN;
block.Dwork(9).Data = 0;
% One-time JIT warmup of the hot estimation path (synthetic window, before
% the control loop starts).  This keeps the first real post-window solve
% free of compilation cost so the declared 20 ms deadline measures the
% steady-state solve itself.
warmupSolver(mcfg, scfg);
end

function warmupSolver(mcfg, scfg)
% Run one complete synthetic M0 solve at initialization.  The result is
% discarded; the point is to compile the sensitive objective and the
% bounded least-squares path before any timed post-window attempt.  The
% synthetic window spans exactly one synchronizer tick at the declared
% rate (2026-08-22 5 Hz re-scope: derived from mcfg.Tsync, no hard-coded
% 0.15 s span).
sampleTimes = 0:mcfg.Tsync/4:mcfg.Tsync;
events = struct('name', {}, 't', {}, 'tAvail', {}, 'sampleId', {}, ...
    'components', {}, 'value', {});
for k = 1:numel(sampleTimes)
    t = sampleTimes(k);
    events(end + 1) = struct('name', "gnss", 't', t, 'tAvail', t, ... %#ok<AGROW>
        'sampleId', k, 'components', 1:5, ...
        'value', [0.8*t; 0; 0; 0.8; 0]);
    events(end + 1) = struct('name', "imu", 't', t, 'tAvail', t, ... %#ok<AGROW>
        'sampleId', k, 'components', 1, 'value', 0);
end
win.tStart = 0;
win.tTick = mcfg.Tsync;
win.tWindow = mcfg.Tsync;
win.events = events;
win.totalComponents = sum(arrayfun(@(event) ...
    numel(event.components), events));
win.dtIntegrate = min(0.02, mcfg.Tsync / 5);
win.steerHistory = struct('t', [0; mcfg.Tsync], 'u', [0; 0], ...
    'sourceId', "DECLARED_SYNTHETIC_PROFILE");
win.assumptions.massCgQuasiStatic = true;
win.assumptions.evidenceRequiredFrom = "IV1d";
win.assumptions.deltaEMeasured = NaN;
win.assumptions.eDotMeasured = NaN;
mhe_core_solve(win, [], [], mcfg, scfg, "M0"); %#ok<NASGU>
end

function doOutputs(block)
mcfg = block.DialogPrm(1).Data;
scfg = block.DialogPrm(2).Data;
mode = block.DialogPrm(3).Data;
runtime = mhe_runtime_unpack(block.Dwork(1).Data, mcfg, scfg);
[batchInput, tTick] = currentInputSnapshot(block, scfg);
commandInput = block.InputPort(2).Data;

% Simulink can ask for Outputs more than once at one major time step. If
% Update already committed this tick, return the committed output without
% repeating the state transition or numerical solve.
if sameTick(runtime.lastTick, tTick)
    block.OutputPort(1).Data = block.Dwork(3).Data;
    block.OutputPort(2).Data = block.Dwork(4).Data;
    return;
end

% Reuse a pending transition only when it was produced from this exact
% current state, tick and input snapshot. Exact isequaln comparisons are
% deliberate: an algebraic-loop input change must recompute the candidate
% from the still-uncommitted current state.
if block.Dwork(9).Data == 1
    pendingRuntime = mhe_runtime_unpack(block.Dwork(2).Data, mcfg, scfg);
    cacheHit = sameTick(runtime.lastTick + scfg.Tsync, tTick) && ...
        sameTick(pendingRuntime.lastTick, tTick) && ...
        pendingRuntime.stepCount == runtime.stepCount + 1 && ...
        isequaln(block.Dwork(7).Data(:), batchInput) && ...
        isequaln(block.Dwork(8).Data, commandInput);
    if cacheHit
        block.OutputPort(1).Data = block.Dwork(5).Data;
        block.OutputPort(2).Data = block.Dwork(6).Data;
        return;
    end
end

[nextRuntime, estimate, meta] = mhe_runtime_step(runtime, ...
    batchInput, commandInput, tTick, mcfg, scfg, mode);
[packed, ~] = mhe_runtime_pack(nextRuntime, mcfg, scfg);
[y, diagnostic] = mhe_output_schema("encode", estimate, meta, ...
    mcfg.stateCount);
block.Dwork(2).Data = packed;
block.Dwork(5).Data = y;
block.Dwork(6).Data = diagnostic;
block.Dwork(7).Data = batchInput;
block.Dwork(8).Data = commandInput;
block.Dwork(9).Data = 1;
block.OutputPort(1).Data = y;
block.OutputPort(2).Data = diagnostic;
end

function doUpdate(block)
mcfg = block.DialogPrm(1).Data;
scfg = block.DialogPrm(2).Data;
runtime = mhe_runtime_unpack(block.Dwork(1).Data, mcfg, scfg);
[batchInput, tTick] = currentInputSnapshot(block, scfg);

% A repeated Update at an already committed time is a no-op. In the usual
% path, commit only the candidate generated by the final exact input
% snapshot visible at Update. This fails closed if Outputs was skipped or
% an input changed after the last Outputs evaluation.
if sameTick(runtime.lastTick, tTick)
    return;
end
if block.Dwork(9).Data ~= 1
    error('PFCS:MHESfun:PendingMissing', ...
        'Update has no validated pending MHE transition to commit.');
end
pendingRuntime = mhe_runtime_unpack(block.Dwork(2).Data, mcfg, scfg);
commandInput = block.InputPort(2).Data;
validPending = sameTick(runtime.lastTick + scfg.Tsync, tTick) && ...
    sameTick(pendingRuntime.lastTick, tTick) && ...
    pendingRuntime.stepCount == runtime.stepCount + 1 && ...
    isequaln(block.Dwork(7).Data(:), batchInput) && ...
    isequaln(block.Dwork(8).Data, commandInput);
if ~validPending
    error('PFCS:MHESfun:PendingMismatch', ...
        ['Update inputs or clock do not match the final pending MHE ' ...
         'transition produced by Outputs.']);
end
block.Dwork(1).Data = block.Dwork(2).Data;
block.Dwork(3).Data = block.Dwork(5).Data;
block.Dwork(4).Data = block.Dwork(6).Data;
end

function [batchInput, tTick] = currentInputSnapshot(block, scfg)
batchInput = block.InputPort(1).Data(:);
[~, batchMeta] = sensor_mhe_batch_decode(batchInput.', scfg);
tTick = batchMeta.tTick;
tol = 1e-10 * max([1, abs(block.CurrentTime), abs(tTick)]);
if ~isfinite(block.CurrentTime) || abs(block.CurrentTime-tTick) > tol
    error('PFCS:MHESfun:SimulationClock', ...
        ['The decoded causal-batch tick does not match the current ' ...
         'Simulink major time step.']);
end
end
function tf = sameTick(left, right)
tol = 1e-10 * max([1, abs(left), abs(right)]);
tf = isfinite(left) && isfinite(right) && abs(left-right) <= tol;
end
function [estimate, meta] = initialEstimate(mcfg, mode)
estimate.valid = false;
estimate.xHat = nan(mcfg.stateCount, 1);
estimate.theta = mcfg.theta0(:);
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
meta.tTick = 0;
meta.tWindow = 0;
meta.failCount = 0;
meta.batchEventCount = 0;
meta.runtimeStatus = "INITIALIZED";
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
end
