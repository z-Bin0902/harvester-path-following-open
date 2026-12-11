function fusion13_candidate_sfun(block)
%ANMPC_SFUN Independent MHE-ANMPC controller wrapper.
%
% The prediction, linearisation, discretisation, terminal-weight, QP,
% warm-start and fallback implementations in this chain are all ANMPC-
% owned functions. The current finite, constrained MHE parameter estimate
% updates the nominal prediction/control model directly. A rejected or
% unavailable solve holds the last finite estimate; theta0 is used only
% before the first usable estimate.
%
% Dialog parameters: 1 path, 2 acfg, 3 refCfg, 4 scfg, 5 nom, 6 mcfg.
% Inputs: 1 fused sensor vector (12), 2 MHE estimate vector.
% Opt-in (2026-10-23): acfg.actuatorModel=="second" selects the six-state
% second-order actuator; acfg.actuatorSource=="mhe" adds input 3, the MHE
% actuator estimate (mhe_actuator_output_schema), holding the last valid
% in-bound estimate and falling back to acfg.actuatorNominal; with
% acfg.useMheEstimate==false the MHE state and theta are ignored (theta0
% and measured state), which is the fixed-parameter A-prime arm.
% E2 diagnostic (default-off, 2026-11-04): acfg.actuatorHold (tStart, tEnd,
% fields) holds the MPC-side actuator over [tStart, tEnd); see holdActuator.
% Opt-in (RL-S stage S1, 2026-10-27): acfg.weightSchedule adds the Dworks
% weightScale/weightScalePending carrying the aggressiveness g across ticks
% (0 = not yet computed); without it the Dwork layout is unchanged.
% Outputs: 1 delta_cmd, 2 controller diagnostic (the same 30-field shape
% as Fixed-MPC so Analysis can compare the independent stacks).

setup(block);
end

function setup(block)
block.NumDialogPrms = 6;
block.DialogPrmsTunable = repmat({'Nontunable'}, 1, 6);
acfg = block.DialogPrm(2).Data;
refCfg = block.DialogPrm(3).Data;
scfg = block.DialogPrm(4).Data;
mcfg = block.DialogPrm(6).Data;
if ~isscalar(acfg.Ts) || ~isfinite(acfg.Ts) || acfg.Ts <= 0
    error('PFCS:ANMPCSfun:SampleTime', ...
        'acfg.Ts must be a finite positive scalar.');
end
if abs(refCfg.Ts-acfg.Ts) > 1e-12 || ...
        abs(scfg.Tsync-acfg.Ts) > 1e-12 || ...
        abs(mcfg.Tsync-acfg.Ts) > 1e-12
    error('PFCS:ANMPCSfun:RateMismatch', ...
        'ANMPC, Reference, Sensor and MHE sample times must agree.');
end
if isfield(mcfg,'profile') && string(mcfg.profile)=="JOINT_PAPER"
    schema = mhe_joint_output_schema();
else
    schema = mhe_output_schema("schema", mcfg.stateCount);
end

assert(actuatorFromMhe(acfg));
block.NumInputPorts = 4;
block.NumOutputPorts = 2;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions = 12;
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode = 'Sample';
block.InputPort(2).Dimensions = schema.estimateWidth;
block.InputPort(2).DirectFeedthrough = true;
block.InputPort(2).SamplingMode = 'Sample';
if actuatorFromMhe(acfg)
    block.InputPort(3).Dimensions = mhe_actuator_output_schema().estimateWidth;
    block.InputPort(3).DirectFeedthrough = true;
    block.InputPort(3).SamplingMode = 'Sample';
end
block.InputPort(4).Dimensions=1;
block.InputPort(4).DirectFeedthrough=true;
block.InputPort(4).SamplingMode='Sample';
block.OutputPort(1).Dimensions = 1;
block.OutputPort(1).SamplingMode = 'Sample';
block.OutputPort(2).Dimensions = 30;
block.OutputPort(2).SamplingMode = 'Sample';
block.SampleTimes = [acfg.Ts 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('PostPropagationSetup', @doPostPropSetup);
block.RegBlockMethod('InitializeConditions', @doInitializeConditions);
block.RegBlockMethod('Outputs', @doOutputs);
block.RegBlockMethod('Update', @doUpdate);
block.RegBlockMethod('Terminate', @doTerminate);
end

function doPostPropSetup(block)
acfg = block.DialogPrm(2).Data;
names = {'refState','plan','misc','z0','refStatePending', ...
    'planPending','miscPending','z0Pending','thetaLast','thetaHas', ...
    'thetaLastPending','thetaHasPending'};
dimensions = [6, acfg.Np, 4, acfg.Nc+3, 6, acfg.Np, 4, ...
    acfg.Nc+3, 4, 1, 4, 1];
stateIndices = [1:4, 9:10];
if actuatorFromMhe(acfg)
    names = [names, {'actuatorLast', 'actuatorHas', ...
        'actuatorLastPending', 'actuatorHasPending'}];
    dimensions = [dimensions, 4, 1, 4, 1];
    stateIndices = [stateIndices, 13:14];
end
if weightScheduleOn(acfg)
    names = [names, {'weightScale', 'weightScalePending'}];
    dimensions = [dimensions, 1, 1];
    stateIndices = [stateIndices, weightScaleIndex(acfg)];
end
block.NumDworks = numel(names);
for k = 1:numel(names)
    block.Dwork(k).Name = names{k};
    block.Dwork(k).Dimensions = dimensions(k);
    block.Dwork(k).DatatypeID = 0;
    block.Dwork(k).Complexity = 'Real';
    block.Dwork(k).UsedAsDiscState = ismember(k, stateIndices);
end
end

function doInitializeConditions(block)
for k = 1:block.NumDworks
    block.Dwork(k).Data = zeros(block.Dwork(k).Dimensions, 1);
end
theta0 = block.DialogPrm(5).Data.modelGain(:);
block.Dwork(9).Data = theta0;
block.Dwork(11).Data = theta0;
acfg = block.DialogPrm(2).Data;
if actuatorFromMhe(acfg)
    nominal = actuatorVector(acfg.actuatorNominal);
    block.Dwork(13).Data = nominal;
    block.Dwork(15).Data = nominal;
end
end

function doOutputs(block)
path = block.DialogPrm(1).Data;
acfg = block.DialogPrm(2).Data;
refCfg = block.DialogPrm(3).Data;
scfg = block.DialogPrm(4).Data;
nom = block.DialogPrm(5).Data;
mcfg = block.DialogPrm(6).Data;

u = block.InputPort(1).Data;
meas.enable = u(1) > 0.5;
meas.Xc = u(2); meas.Yc = u(3); meas.psi = u(4);
meas.vx = u(5); meas.vy = u(6); meas.r = u(7);
meas.deltaCal = u(8);
meas.VX = u(9); meas.VY = u(10);

rs = block.Dwork(1).Data;
misc = block.Dwork(3).Data;
% Both candidates receive the previous command sent to the vehicle.
misc(1) = block.InputPort(4).Data;
if weightScheduleOn(acfg)
    block.Dwork(weightScaleIndex(acfg) + 1).Data = block.Dwork(weightScaleIndex(acfg)).Data;
end
useMhe = ~isfield(acfg, 'useMheEstimate') || acfg.useMheEstimate;
if useMhe
    [theta, thetaPending, thetaHasPending, thetaInfo] = ...
        anmpc_parameter_input(block.InputPort(2).Data, mcfg, ...
        block.Dwork(9).Data, block.Dwork(10).Data > 0.5, nom.modelGain);
else
    theta = nom.modelGain(:); thetaPending = theta; thetaHasPending = false;
    thetaInfo = struct('source', "NOMINAL_THETA0_MHE_IGNORED");
end
block.Dwork(11).Data = thetaPending;
block.Dwork(12).Data = double(thetaHasPending);
if isfield(acfg, 'actuatorModel') && string(acfg.actuatorModel) == "second"
    if actuatorFromMhe(acfg)
        [actuator, block.Dwork(15).Data, hasPending] = actuatorInput( ...
            block.InputPort(3).Data, acfg, block.Dwork(13).Data, ...
            block.Dwork(14).Data > 0.5);
        block.Dwork(16).Data = double(hasPending);
        if isfield(acfg, 'actuatorHold')
            [actuator, block.Dwork(15).Data] = holdActuator(actuator, ...
                acfg.actuatorHold, block.CurrentTime, block.Dwork(13).Data, ...
                block.Dwork(14).Data > 0.5);
        end
    else
        actuator = acfg.actuatorNominal;
    end
    nom.actuator = actuator;
end

if ~meas.enable
    rs(6) = 0;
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
    stageSnapshot(block, acfg, false, struct());
    return;
end

if rs(6) < 0.5
    previousDelta = meas.deltaCal;
else
    previousDelta = rs(5);
end
fb0 = anmpc_preprocess(meas, previousDelta, scfg, acfg);

if rs(1) < 0.5
    refState = [];
else
    refState = struct('initialized', true, 'sPrev', rs(2), ...
        'suspectCount', rs(3), 'latchedInvalid', rs(4) > 0.5);
end
[refOut, refState] = reference_error(path, ...
    [fb0.Xc, fb0.Yc, fb0.psi], fb0.vx, refState, refCfg);
prev = reference_preview(path, refOut.sStar, fb0.vx, acfg.Np, refCfg);

fb.e_y = refOut.ey;
fb.e_psi = refOut.ePsi;
fb.vy = fb0.vy;
fb.r = fb0.r;
fb.delta = fb0.delta;
fb.deltaDot = fb0.deltaDot;
fb.vx = fb0.vx;
fb.kappaPrev = prev.kappa;
fb.enable = refOut.refValid > 0.5;

% Joint xi is supplied directly in the same measured Frenet frame.
if isfield(mcfg,'profile') && string(mcfg.profile)=="JOINT_PAPER"
    estimate=block.InputPort(2).Data;
    if abs(estimate(12)-refOut.sStar)>1e-8 || estimate(14)~=refOut.refValid
        error('PFCS:JointMHE:ReferenceFrame','Estimator and controller reference frames disagree.');
    end
    if estimate(2)>.5 && useMhe
        fb.e_y=estimate(3); fb.e_psi=estimate(4);
        fb.vy=estimate(5); fb.r=estimate(6);
    end
end

mem = struct('plan', block.Dwork(2).Data, 'lastU', misc(1), ...
    'failCount', misc(2), 'z0', [], 'fault', misc(3) > 0.5);
if misc(4) > 0.5
    mem.z0 = block.Dwork(4).Data;
end
if weightScheduleOn(acfg)
    mem.weightScale = block.Dwork(weightScaleIndex(acfg)).Data;
end

[u0, out, mem] = anmpc_core_step(fb, theta, mem, nom, acfg);
if weightScheduleOn(acfg)
    block.Dwork(weightScaleIndex(acfg) + 1).Data = mem.weightScale;
end

captureEnabled = isfield(acfg, 'captureQpSnapshots') && ...
    acfg.captureQpSnapshots;
qualified = captureEnabled && (out.exitflag <= 0 || ...
    out.timing.quadprog > acfg.qpSnapshotSlowSeconds || ...
    out.solveTime > acfg.budgetSeconds);
snapshot = struct();
if qualified
    snapshot.trigger.failure = out.exitflag <= 0;
    snapshot.trigger.qpSlow = ...
        out.timing.quadprog > acfg.qpSnapshotSlowSeconds;
    snapshot.trigger.coreSlow = out.solveTime > acfg.budgetSeconds;
    snapshot.nlMode = out.nlMode;
    snapshot.status = out.status;
    snapshot.feedback = fb;
    snapshot.theta = theta;
    snapshot.thetaSource = thetaInfo.source;
    snapshot.command = u0;
    snapshot.timing = out.timing;
    snapshot.solverOptions = acfg.solverOptions;
    snapshot.qp = out.qpSnapshot;
end
stageSnapshot(block, acfg, qualified, snapshot);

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
block.Dwork(1).Data = block.Dwork(5).Data;
block.Dwork(2).Data = block.Dwork(6).Data;
block.Dwork(3).Data = block.Dwork(7).Data;
block.Dwork(4).Data = block.Dwork(8).Data;
block.Dwork(9).Data = block.Dwork(11).Data;
block.Dwork(10).Data = block.Dwork(12).Data;
acfg = block.DialogPrm(2).Data;
if actuatorFromMhe(acfg)
    block.Dwork(13).Data = block.Dwork(15).Data;
    block.Dwork(14).Data = block.Dwork(16).Data;
end
if weightScheduleOn(acfg)
    block.Dwork(weightScaleIndex(acfg)).Data = block.Dwork(weightScaleIndex(acfg) + 1).Data;
end
if isfield(acfg, 'captureQpSnapshots') && acfg.captureQpSnapshots
    anmpc_qp_snapshot_log("commit");
end
end

function doTerminate(block)
acfg = block.DialogPrm(2).Data;
if isfield(acfg, 'captureQpSnapshots') && acfg.captureQpSnapshots
    anmpc_qp_snapshot_log("flush");
end
end

function stageSnapshot(block, acfg, qualified, snapshot)
if ~(isfield(acfg, 'captureQpSnapshots') && acfg.captureQpSnapshots)
    return;
end
staged.time = block.CurrentTime;
staged.tick = round(block.CurrentTime/acfg.Ts);
staged.qualified = qualified;
staged.snapshot = snapshot;
anmpc_qp_snapshot_log("stage", staged);
end

function tf = actuatorFromMhe(acfg)
tf = isfield(acfg, 'actuatorModel') && string(acfg.actuatorModel) == "second" && ...
    isfield(acfg, 'actuatorSource') && string(acfg.actuatorSource) == "mhe";
end

function tf = weightScheduleOn(acfg)
tf = isfield(acfg, 'weightSchedule');
end

function k = weightScaleIndex(acfg)
% Committed weightScale Dwork; weightScalePending follows it.
k = 13 + 4 * double(actuatorFromMhe(acfg));
end

function v = actuatorVector(a)
v = [a.wn; a.zeta; a.offset; a.rate];
end

function [actuator, lastPending, hasPending] = actuatorInput(estimate, acfg, last, hasLast)
% Current valid, finite, in-bound MHE estimate; else the last accepted one;
% else the declared nominal (2025-10-30 identification).
s = mhe_actuator_output_schema(); b = acfg.actuatorBounds;
candidate = [estimate(s.estimate.wn); estimate(s.estimate.zeta); ...
    estimate(s.estimate.offset); estimate(s.estimate.rate)];
usable = estimate(s.estimate.schemaCode) == s.schema_code && estimate(s.estimate.valid) > .5 && ...
    all(isfinite(candidate)) && all(candidate(1:3) >= b.lower(:) & candidate(1:3) <= b.upper(:)) && ...
    candidate(4) > 0;
if usable
    v = candidate; hasPending = true;
elseif hasLast
    v = last; hasPending = true;
else
    v = actuatorVector(acfg.actuatorNominal); hasPending = false;
end
lastPending = v;
actuator = struct('wn', v(1), 'zeta', v(2), 'offset', v(3), 'rate', v(4));
end

function [actuator, lastPending] = holdActuator(actuator, h, t, last, hasLast)
% E2 diagnostic hold (default-off, 2026-11-04): for tStart <= t < tEnd the
% MPC keeps the committed actuator of the previous tick ("wn": wn only,
% "all": wn, zeta and offset); the MHE identification itself is unchanged.
v = actuatorVector(actuator);
if hasLast && t >= h.tStart - 1e-9 && t < h.tEnd - 1e-9
    if string(h.fields) == "wn"
        v(1) = last(1);
    else
        v(1:3) = last(1:3);
    end
end
lastPending = v;
actuator = struct('wn', v(1), 'zeta', v(2), 'offset', v(3), 'rate', v(4));
end
