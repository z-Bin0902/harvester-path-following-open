function controller_sfun(block)
%CONTROLLER_SFUN Fixed-MPC wrapper of its independent controller core.
%
% Discrete Level-2 S-function at the configured controller tick. Chain per
% tick: SensorBus snapshot -> controller_preprocess (declared latency
% push + steer-rate difference, identical for both chains) ->
% reference_error/reference_preview (G06) -> controller_core_step with
% the Plant-t=0 parameter snapshot of the Fixed-MPC comparison baseline
% (nom.modelGain).  nom is a non-tunable dialog parameter; this runtime has
% no Plant-parameter or Truth input.  MHE-ANMPC uses separate anmpc_* code.
%
% Dialog parameters: 1 path struct, 2 ccfg, 3 refCfg, 4 scfg, 5 nom.
% Input (12): sensor_sfun output. Outputs: 1 delta_cmd, 2 diag (30):
% [ey, ePsi, sStar, kappaRef, refValid, nlMode, exitflag, solveTime,
%  failCount, fault, sensorEnable, cost, deltaCmd,
%  predictionBuildTime, terminalPairTime, terminalWeightTime,
%  terminalCacheStatus, terminalIterations, qpAssemblyTime, quadprogTime,
%  qpTotalTime, qpIterations, terminalVxKey, warmStartBuildTime,
%  warmStartCold, warmStartFeasible, warmStartMaxViolation,
%  warmStartCommandInfNorm, iterationLimitHit, fallbackCode]

% Study-only FG variant; scalar discrete disturbance in the measured lateral velocity.
setup(block);
end

function setup(block)
block.NumDialogPrms = 5;
block.DialogPrmsTunable = repmat({'Nontunable'}, 1, 5);
ccfg = block.DialogPrm(2).Data;
refCfg = block.DialogPrm(3).Data;
scfg = block.DialogPrm(4).Data;
if ~isscalar(ccfg.Ts) || ~isfinite(ccfg.Ts) || ccfg.Ts <= 0
    error('PFCS:ControllerSfun:SampleTime', ...
        'ccfg.Ts must be a finite positive scalar.');
end
if abs(refCfg.Ts - ccfg.Ts) > 1e-12 || ...
        abs(scfg.Tsync - ccfg.Ts) > 1e-12
    error('PFCS:ControllerSfun:RateMismatch', ...
        'Controller, Reference and Sensor sync sample times must agree.');
end

block.NumInputPorts = 1;
block.NumOutputPorts = 2;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions = 12;
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode = 'Sample';
block.OutputPort(1).Dimensions = 1;
block.OutputPort(1).SamplingMode = 'Sample';
block.OutputPort(2).Dimensions = 30;
block.OutputPort(2).SamplingMode = 'Sample';
block.SampleTimes = [ccfg.Ts 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('PostPropagationSetup', @doPostPropSetup);
block.RegBlockMethod('InitializeConditions', @doInitializeConditions);
block.RegBlockMethod('Outputs', @doOutputs);
block.RegBlockMethod('Update', @doUpdate);
block.RegBlockMethod('Terminate', @doTerminate);
end

function doPostPropSetup(block)
ccfg = block.DialogPrm(2).Data;
block.NumDworks = 11;
block.Dwork(1).Name = 'refState';
block.Dwork(1).Dimensions = 6;
% [init, sPrev, suspect, latched, prevDelta, previousSensorEnable]
block.Dwork(2).Name = 'plan';
block.Dwork(2).Dimensions = ccfg.Np;
block.Dwork(3).Name = 'misc';
block.Dwork(3).Dimensions = 4;   % [lastU, failCount, fault, zValid]
block.Dwork(4).Name = 'z0';
block.Dwork(4).Dimensions = ccfg.Nc + 3;
block.Dwork(5).Name = 'refStatePending';
block.Dwork(5).Dimensions = 6;
block.Dwork(6).Name = 'planPending';
block.Dwork(6).Dimensions = ccfg.Np;
block.Dwork(7).Name = 'miscPending';
block.Dwork(7).Dimensions = 4;
block.Dwork(8).Name = 'z0Pending';
block.Dwork(8).Dimensions = ccfg.Nc + 3;
% [nominal forecast available, previous nominal vy forecast, filtered disturbance]
block.Dwork(9).Name = 'observer';
block.Dwork(9).Dimensions = 3;
block.Dwork(10).Name = 'observerPending';
block.Dwork(10).Dimensions = 3;
block.Dwork(11).Name = 'observerLogPending';
block.Dwork(11).Dimensions = 7;
for k = 1:11
    block.Dwork(k).DatatypeID = 0;
    block.Dwork(k).Complexity = 'Real';
    block.Dwork(k).UsedAsDiscState = (k <= 4 || k == 9);
end
end

function doInitializeConditions(block)
for k = 1:11
    block.Dwork(k).Data = zeros(block.Dwork(k).Dimensions, 1);
end
end

function doOutputs(block)
path = block.DialogPrm(1).Data;
ccfg = block.DialogPrm(2).Data;
refCfg = block.DialogPrm(3).Data;
scfg = block.DialogPrm(4).Data;
nom = block.DialogPrm(5).Data;

u = block.InputPort(1).Data;
meas.enable = u(1) > 0.5;
meas.Xc = u(2); meas.Yc = u(3); meas.psi = u(4);
meas.vx = u(5); meas.vy = u(6); meas.r = u(7);
meas.deltaCal = u(8);
meas.VX = u(9); meas.VY = u(10);

rs = block.Dwork(1).Data;
misc = block.Dwork(3).Data;

if ~meas.enable
    % Hold the demanded command at zero and clear optimizer memory. Keep
    % the Reference progress/latch itself: silently reinitializing it after
    % a dropout would violate G06's no-relocation rule.
    rs(6) = 0;
    block.Dwork(10).Data = zeros(3,1);
    block.Dwork(11).Data = [block.CurrentTime;0;NaN;NaN;NaN;0;NaN];
    block.Dwork(5).Data = rs;
    block.Dwork(6).Data = zeros(block.Dwork(6).Dimensions, 1);
    block.Dwork(7).Data = zeros(4, 1);
    block.Dwork(8).Data = zeros(block.Dwork(8).Dimensions, 1);
    diagOut = zeros(30, 1);
    diagOut(17) = -1;
    diagOut(23) = NaN;
    diagOut(27) = NaN;
    diagOut(28) = NaN;
    block.OutputPort(1).Data = 0;
    block.OutputPort(2).Data = diagOut;
    stageSnapshot(block, ccfg, false, struct());
    return;
end

% Do not form a one-tick finite difference across a sensor outage.
if rs(6) < 0.5
    previousDelta = meas.deltaCal;
else
    previousDelta = rs(5);
end
fb0 = controller_preprocess(meas, previousDelta, scfg, ccfg);

if rs(1) < 0.5
    refState = [];
else
    refState = struct('initialized', true, 'sPrev', rs(2), ...
        'suspectCount', rs(3), 'latchedInvalid', rs(4) > 0.5);
end
[refOut, refState] = reference_error(path, ...
    [fb0.Xc, fb0.Yc, fb0.psi], fb0.vx, refState, refCfg);
prev = reference_preview(path, refOut.sStar, fb0.vx, ccfg.Np, refCfg);

fb.e_y = refOut.ey;
fb.e_psi = refOut.ePsi;
fb.vy = fb0.vy;
fb.r = fb0.r;
fb.delta = fb0.delta;
fb.deltaDot = fb0.deltaDot;
fb.vx = fb0.vx;
fb.kappaPrev = prev.kappa;
fb.enable = refOut.refValid > 0.5;

mem = struct('plan', block.Dwork(2).Data, 'lastU', misc(1), ...
    'failCount', misc(2), 'z0', [], 'fault', misc(3) > 0.5);
if misc(4) > 0.5
    mem.z0 = block.Dwork(4).Data;
end

% Forecast was made at k-1 with only the feedback and command available then.
observer = block.Dwork(9).Data;
innovation = NaN;
disturbance = 0;
if fb.enable && observer(1) > 0.5
    innovation = fb.vy - observer(2);
    alpha = 1-exp(-ccfg.Ts/0.4);
    disturbance = (1-alpha)*observer(3) + alpha*innovation;
    disturbance = min(max(disturbance,-0.05),0.05);
end
fb.vyStepDisturbance = disturbance;
[u0, out, mem] = controller_core_step(fb, nom.modelGain, mem, nom, ccfg);
if fb.enable
    x = [fb.e_y;fb.e_psi;fb.vy;fb.r;fb.delta];
    if isfield(ccfg,'actuatorModel') && string(ccfg.actuatorModel)=="second"
        x = [x;fb.deltaDot];
    end
    nextNominal = controller_prediction_step(x,u0,fb.kappaPrev(1), ...
        nom.modelGain,max(fb.vx,ccfg.vxFloor),nom,ccfg);
    block.Dwork(10).Data = [1;nextNominal(3);disturbance];
    nominalForecast = NaN;
    if observer(1)>0.5, nominalForecast=observer(2); end
    block.Dwork(11).Data = [block.CurrentTime;1;fb.vy;nominalForecast; ...
        innovation;disturbance;nextNominal(3)];
else
    block.Dwork(10).Data = zeros(3,1);
    block.Dwork(11).Data = [block.CurrentTime;0;fb.vy;NaN;NaN;0;NaN];
end

% Audit-only capture happens after controller_core_step has finished and
% after its wall-clock diagnostic is frozen. Every Outputs evaluation
% stages a record or a tombstone; Update commits only the final evaluation
% for this physical tick.
captureEnabled = isfield(ccfg, 'captureQpSnapshots') && ...
    ccfg.captureQpSnapshots;
qualified = captureEnabled && (out.exitflag <= 0 || ...
    out.timing.quadprog > ccfg.qpSnapshotSlowSeconds || ...
    out.solveTime > ccfg.budgetSeconds);
snapshot = struct();
if qualified
    snapshot.trigger.failure = out.exitflag <= 0;
    snapshot.trigger.qpSlow = ...
        out.timing.quadprog > ccfg.qpSnapshotSlowSeconds;
    snapshot.trigger.coreSlow = out.solveTime > ccfg.budgetSeconds;
    snapshot.nlMode = out.nlMode;
    snapshot.status = out.status;
    snapshot.feedback = fb;
    snapshot.theta = nom.modelGain;
    snapshot.command = u0;
    snapshot.timing = out.timing;
    snapshot.solverOptions = ccfg.solverOptions;
    snapshot.qp = out.qpSnapshot;
end
stageSnapshot(block, ccfg, qualified, snapshot);

block.Dwork(5).Data = [1; refState.sPrev; refState.suspectCount; ...
    double(refState.latchedInvalid); meas.deltaCal; 1];
block.Dwork(6).Data = mem.plan;
if isempty(mem.z0)
    block.Dwork(7).Data = [mem.lastU; mem.failCount; ...
        double(mem.fault); 0];
    block.Dwork(8).Data = zeros(block.Dwork(8).Dimensions, 1);
else
    block.Dwork(7).Data = [mem.lastU; mem.failCount; ...
        double(mem.fault); 1];
    block.Dwork(8).Data = mem.z0;
end

costOut = out.cost;
if ~isfinite(costOut)
    costOut = 0;
end
diagOut = [refOut.ey; refOut.ePsi; refOut.sStar; ...
    refOut.kappaRef; refOut.refValid; out.nlMode; out.exitflag; ...
    out.solveTime; out.failCount; double(out.fault); ...
    double(meas.enable); costOut; u0; ...
    out.timing.predictionBuild; out.timing.terminalPair; ...
    out.timing.terminalWeight; out.timing.terminalCacheStatus; ...
    out.timing.terminalIterations; out.timing.qpAssembly; ...
    out.timing.quadprog; out.timing.qpTotal; ...
    out.timing.qpIterations; out.timing.terminalVxKey; ...
    out.timing.warmStartBuild; double(out.warmStart.coldStart); ...
    double(out.warmStart.feasible); out.warmStart.maxViolation; ...
    out.warmStart.commandInfNorm; double(out.iterationLimitHit); ...
    out.fallbackCode];
block.OutputPort(1).Data = u0;
block.OutputPort(2).Data = diagOut;
end

function doUpdate(block)
% Commit exactly one controller transition per major 10 Hz sample hit.
% Repeated Outputs calls only overwrite the pending buffers.
block.Dwork(1).Data = block.Dwork(5).Data;
block.Dwork(2).Data = block.Dwork(6).Data;
block.Dwork(3).Data = block.Dwork(7).Data;
block.Dwork(4).Data = block.Dwork(8).Data;
block.Dwork(9).Data = block.Dwork(10).Data;
observer_trace("commit",block.Dwork(11).Data);
ccfg = block.DialogPrm(2).Data;
if isfield(ccfg, 'captureQpSnapshots') && ccfg.captureQpSnapshots
    controller_qp_snapshot_log("commit");
end
end

function doTerminate(block)
ccfg = block.DialogPrm(2).Data;
if isfield(ccfg, 'captureQpSnapshots') && ccfg.captureQpSnapshots
    controller_qp_snapshot_log("flush");
end
end

function stageSnapshot(block, ccfg, qualified, snapshot)
if ~(isfield(ccfg, 'captureQpSnapshots') && ccfg.captureQpSnapshots)
    return;
end
staged.time = block.CurrentTime;
staged.tick = round(block.CurrentTime / ccfg.Ts);
staged.qualified = qualified;
staged.snapshot = snapshot;
controller_qp_snapshot_log("stage", staged);
end
