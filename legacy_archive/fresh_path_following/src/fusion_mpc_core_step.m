function [u0, out, mem] = fusion_mpc_core_step(fb, theta, mem, nom, ccfg)
%FUSION_MPC_CORE_STEP One tick of the independent ANMPC prediction/control core.
%
% fb: e_y, e_psi, vy, r, delta, vx, kappaPrev (1 x >= Np+1),
%     enable; deltaDot with the opt-in second-order actuator
% theta: 4x1 lumped parameters (negative, C_alpha < 0)
% mem: [] on the first call; carries warm start, last command, fail count
%
% Mode select (declared hard switch): max |kappa_ref| over the lookahead
% window > kappaSwitch -> RTI mode (successive linearization about the
% rolled-out trajectory), else LTV mode (linearization about the
% reference). The trigger uses path data only, so paired controllers
% switch on the same road section.
%
% Fallback (declared): disabled sensor -> u = 0; QP failure -> shifted
% previous plan for at most failMax ticks, then ramp to zero at the slew
% limit with the fault flag raised.

tStart = tic;
timing = emptyTiming();
if isempty(mem)
    mem = struct('plan', zeros(ccfg.Np, 1), 'lastU', 0, ...
        'failCount', 0, 'z0', [], 'fault', false);
end

if ~fb.enable
    u0 = 0;
    mem.plan = zeros(ccfg.Np, 1);
    mem.lastU = 0;
    mem.z0 = [];
    timing.coreTotal = toc(tStart);
    out = diagOut("disabled", 0, NaN, NaN, mem, timing);
    return;
end

Np = ccfg.Np;
kap = fb.kappaPrev(:).';
if numel(kap) < Np + 1
    kap = [kap, repmat(kap(end), 1, Np + 1 - numel(kap))];
end
nLook = min(round(ccfg.lookaheadTime / ccfg.Ts) + 1, numel(kap));
if max(abs(kap(1:nLook))) > ccfg.kappaSwitch
    mode = "nl";
else
    mode = "ltv";
end

x0 = [fb.e_y; fb.e_psi; fb.vy; fb.r; fb.delta];
% Opt-in second-order actuator (2026-10-24): sixth state deltaDot, taken from
% the backward-difference steer-rate estimate of the preprocessing.
second = isfield(ccfg, 'actuatorModel') && string(ccfg.actuatorModel) == "second";
if second
    x0 = [x0; fb.deltaDot];
end
n = numel(x0);
vx = max(fb.vx, ccfg.vxFloor);

% Per-step affine ZOH models.
tPrediction = tic;
Ad = zeros(n, n, Np);
Bd = zeros(n, Np);
wd = zeros(n, Np);
if mode == "ltv"
    % Linearize about the reference (zero error, zero command) at each
    % step's curvature; A weakly depends on kappa, so linearizing per k
    % keeps the model exact at the operating point rather than reusing the
    % kappa = 0 pair.
    for k = 1:Np
        [Ad(:,:,k), Bd(:,k), wd(:,k)] = ...
            fusion_mpc_prediction_linearize(zeros(n,1),0,kap(k), ...
                theta,vx,nom,ccfg);
    end
else
    % RTI rollout along the previous plan (shifted), then linearize.
    uBar = [mem.plan(2:end); mem.plan(end)];
    xBar = x0;
    for k = 1:Np
        [Ad(:,:,k), Bd(:,k), wd(:,k)] = ...
            fusion_mpc_prediction_linearize(xBar,uBar(k),kap(k), ...
                theta,vx,nom,ccfg);
        xBar = fusion_mpc_prediction_step(xBar,uBar(k),kap(k),theta,vx,nom,ccfg);
    end
end
timing.predictionBuild = toc(tPrediction);

% State reference: track the path yaw rate r_ref = vx*kappa.
xref = zeros(n, Np);
xref(4, :) = vx * kap(1:Np);
% Opt-in steady-state reference (B1, 2026-10-25): every predicted step
% tracks the model's steady cornering state at its preview curvature instead
% of a zero heading error. Unsolvable steps keep the yaw-rate-only reference.
% Opt-in "steady_state_blend" (B1, 2026-10-25) weights the steady
% reference by w = clamp((v2 - vx)/(v2 - v1), 0, 1), v = referenceBlendSpeeds,
% blending towards the yaw-rate-only reference at higher speed.
referenceWeight = 0;
if isfield(ccfg, 'referenceModel')
    if string(ccfg.referenceModel) == "steady_state"
        referenceWeight = 1;
    elseif string(ccfg.referenceModel) == "steady_state_blend"
        blendSpeeds = ccfg.referenceBlendSpeeds;
        referenceWeight = min(max((blendSpeeds(2) - vx) / (blendSpeeds(2) - blendSpeeds(1)), 0), 1);
    end
end
if referenceWeight > 0
    [kapUnique, ~, group] = unique(kap(1:Np));
    for j = 1:numel(kapUnique)
        [xs, ok] = fusion_mpc_steady_reference(kapUnique(j), theta, vx, nom, ccfg, n);
        if ok
            cols = group == j;
            if referenceWeight == 1
                xref(:, cols) = repmat(xs, 1, nnz(cols));
            else
                xref(:, cols) = referenceWeight * repmat(xs, 1, nnz(cols)) + ...
                    (1 - referenceWeight) * xref(:, cols);
            end
        end
    end
end

% Terminal weight from the LTV pair, built on the declared speed grid so
% the Riccati solve is cached across ticks instead of re-run on every
% noisy vx sample (it is the dominant per-tick cost otherwise).
vxP = max(round(vx / ccfg.terminalSpeedQuantum) * ...
    ccfg.terminalSpeedQuantum, ccfg.vxFloor);
tTerminalPair = tic;
[AdT, BdT] = fusion_mpc_prediction_linearize(zeros(n,1),0,0, ...
    theta,vxP,nom,ccfg);
timing.terminalPair = toc(tTerminalPair);
Q = diag([ccfg.qEy, ccfg.qEpsi, ccfg.qVy, ccfg.qR, ...
    ccfg.qDelta]);
terminalKey = [vxP; theta(:)];
if second
    % deltaDot carries no state weight (the QP already prices the
    % interval-average steering rate); actuator values join the cache key.
    Q = blkdiag(Q, 0);
    terminalKey = [terminalKey; nom.actuator.wn; nom.actuator.zeta; ...
        nom.actuator.offset; nom.actuator.rate];
end
[P, terminalInfo] = fusion_mpc_terminal_weight( ...
    AdT, BdT, Q, ccfg.rTerminalInput, ...
    terminalKey);
timing.terminalWeight = terminalInfo.seconds;
timing.terminalCacheStatus = terminalInfo.cacheStatus;
timing.terminalIterations = terminalInfo.iterations;
timing.terminalVxKey = vxP;

sol = fusion_mpc_qp(x0, Ad, Bd, wd, xref, P, mem.lastU, mem.z0, ccfg);
timing.qpAssembly = sol.qpAssemblyTime;
timing.quadprog = sol.quadprogTime;
timing.qpTotal = sol.qpTotalTime;
timing.qpIterations = sol.iterations;
timing.warmStartBuild = sol.warmStartBuildTime;

if sol.success
    u0 = sol.u0;
    mem.plan = sol.uSeq;
    mem.z0 = sol.z;
    mem.failCount = 0;
    mem.fault = false;
    status = mode;
else
    mem.failCount = mem.failCount + 1;
    if mem.failCount <= ccfg.failMax
        % Shift once, then project from the actual previously sent command.
        mem.plan = projectPlan([mem.plan(2:end);mem.plan(end)],mem.lastU,ccfg);
        u0 = mem.plan(1);
        status = "fallback_shift";
    else
        step = ccfg.rateMax * ccfg.Ts;
        u0 = mem.lastU - sign(mem.lastU) * min(abs(mem.lastU), step);
        mem.plan = projectPlan(u0*ones(ccfg.Np,1),mem.lastU,ccfg);
        u0 = mem.plan(1);
        mem.fault = true;
        status = "fallback_ramp";
    end
    % Keep optimizer history synchronized with the actually committed
    % fallback plan. The next ANMPC warm-start call shifts this plan and
    % recomputes all three slacks against the new QP.
    mem.z0 = [mem.plan; zeros(3, 1)];
end
% Remove only solver-tolerance-scale command overshoots on accepted QPs.
rawU = u0;
lower = max(-ccfg.uMax,mem.lastU-ccfg.rateMax*ccfg.Ts);
upper = min(ccfg.uMax,mem.lastU+ccfg.rateMax*ccfg.Ts);
assert(lower<=upper,'PFCS:FusionMPC:EmptyInterval','No admissible base command.');
u0 = min(max(u0,lower),upper);
assert(~sol.success || abs(u0-rawU)<=ccfg.solverConstraintTolerance, ...
    'PFCS:FusionMPC:UnsafeSolution','Accepted QP command violates its declared tolerance.');
mem.plan(1)=u0;
if ~isempty(mem.z0), mem.z0(1)=u0; end
mem.lastU = u0;

timing.coreTotal = toc(tStart);
out = diagOut(status, double(mode == "nl"), sol.cost, sol.exitflag, ...
    mem, timing);
out.slack = sol.slack;
out.warmStart = sol.warmStartInfo;
out.iterationLimitHit = sol.iterationLimitHit;
out.fallbackCode = double(status == "fallback_shift") + ...
    2 * double(status == "fallback_ramp");
out.baseProjectionRad = u0-rawU;
if isfield(ccfg, 'captureQpSnapshots') && ccfg.captureQpSnapshots
    out.qpSnapshot = sol;
end
end

function plan=projectPlan(candidate,lastApplied,cfg)
plan=zeros(size(candidate)); predecessor=lastApplied;
for k=1:numel(candidate)
    lower=max(-cfg.uMax,predecessor-cfg.rateMax*cfg.Ts);
    upper=min(cfg.uMax,predecessor+cfg.rateMax*cfg.Ts);
    assert(lower<=upper,'PFCS:FusionMPC:EmptyInterval','No admissible fallback plan.');
    plan(k)=min(max(candidate(k),lower),upper);
    predecessor=plan(k);
end
end

function timing = emptyTiming()
timing.coreTotal = 0;
timing.predictionBuild = 0;
timing.terminalPair = 0;
timing.terminalWeight = 0;
timing.terminalCacheStatus = -1;
timing.terminalIterations = 0;
timing.qpAssembly = 0;
timing.quadprog = 0;
timing.qpTotal = 0;
timing.qpIterations = 0;
timing.terminalVxKey = NaN;
timing.warmStartBuild = 0;
end

function out = diagOut(status, nlMode, cost, exitflag, mem, timing)
out.status = string(status);
out.nlMode = nlMode;
out.cost = cost;
out.exitflag = exitflag;
out.failCount = mem.failCount;
out.fault = mem.fault;
out.solveTime = timing.coreTotal;
out.timing = timing;
out.slack = nan(3, 1);
out.warmStart = struct('previousValid', false, 'coldStart', false, ...
    'shiftApplied', false, 'maxViolation', NaN, ...
    'hardMaxViolation', NaN, 'feasible', false, ...
    'commandInfNorm', NaN, 'ruleId', "");
out.iterationLimitHit = false;
out.fallbackCode = 0;
out.baseProjectionRad = 0;
end
