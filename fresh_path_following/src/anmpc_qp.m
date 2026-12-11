function sol = anmpc_qp(x0, Ad, Bd, wd, xref, P, lastU, z0, ccfg)
%ANMPC_QP Independent five-state RTI quadratic subproblem.
% Decision [U; sDelta; sRate; sEy]; first two slots are fixed at zero
% for existing S-function/log shape compatibility. Only e_y is softened.
% Hard: command angle/increment, predicted angle and interval-average rate.
% Instantaneous rate is hard-saturated in the underlying nonlinear RK4 map.
% E1 (default-off, 2026-11-04): ccfg.rateSoftRetry true re-solves a hard QP
% that was not accepted once with the interval-average rate slack opened;
% sol.exitflag/iterations keep the hard solve, see sol.rateSoftRetry.

tTotal = tic;
Np = ccfg.Np;
Nc = ccfg.Nc;
n = numel(x0);   % five, or six with the opt-in second-order actuator

% G08 explicitly forbids move blocking: one independent command is planned
% for every physical controller interval. Fail loudly if a future config
% silently restores blocking and thereby shortens the reachable steering
% travel under the strict per-tick slew constraint.
if Nc ~= Np || numel(ccfg.moveBlocks) ~= Np || ...
        any(~isfinite(ccfg.moveBlocks)) || ...
        any(ccfg.moveBlocks(:) ~= 1)
    error('PFCS:G08QP:MoveBlockingForbidden', ...
        'G08 requires Nc=Np and moveBlocks=ones(1,Np).');
end
Mmap = eye(Np);

% Stacked prediction X = Phi x0 + G u_seq + W.
Phi = zeros(n * Np, n);
G = zeros(n * Np, Np);
W = zeros(n * Np, 1);
prevRows = [];
for k = 1:Np
    rows = (k - 1) * n + 1:k * n;
    if k == 1
        Phi(rows, :) = Ad(:, :, 1);
        W(rows) = wd(:, 1);
    else
        Phi(rows, :) = Ad(:, :, k) * Phi(prevRows, :);
        G(rows, :) = Ad(:, :, k) * G(prevRows, :);
        W(rows) = Ad(:, :, k) * W(prevRows) + wd(:, k);
    end
    G(rows, k) = Bd(:, k);
    prevRows = rows;
end
Gu = G * Mmap;
c0 = Phi * x0 + W;

% Block-diagonal state weights (terminal P on the last step).
Q = diag([ccfg.qEy, ccfg.qEpsi, ccfg.qVy, ccfg.qR, ...
    ccfg.qDelta]);
if n > 5
    Q = blkdiag(Q, zeros(n - 5));   % deltaDot unweighted
end
Qblk = kron(eye(Np), Q);
Qblk((Np - 1) * n + 1:end, (Np - 1) * n + 1:end) = P;

xrefStack = xref(:);
HU = Gu.' * Qblk * Gu;
fU = Gu.' * Qblk * (c0 - xrefStack);

% Move-transition penalty and hard rate rows.
T = eye(Nc) - diag(ones(Nc - 1, 1), -1);
b0 = zeros(Nc, 1);
b0(1) = lastU;
HU = HU + ccfg.rDu * (T.' * T);
fU = fU + ccfg.rDu * (T.' * (-b0));

% Every predicted ZOH transition is one controller tick apart, so the
% command may move at most rateMax*Ts per transition no matter how long the
% preceding block was held. Scaling the bound by the previous block length
% (the pre-2026-07-25 form) licensed up to 4x the physical slew inside the
% horizon, which the prediction model -- a pure second-order actuator with
% no rate saturation -- would then wrongly assume the actuator can follow.
rateBound = ccfg.rateMax * ccfg.Ts * ones(Nc, 1);

nz = Nc + 3;
H = zeros(nz);
H(1:Nc, 1:Nc) = HU;
H = (H + H.') / 2;
f = [fU; ccfg.slackWeight * ones(3, 1)];

% Rate is derived from adjacent predicted angles, not a sixth state.
selDelta = kron(eye(Np), [0 0 0 0 1 zeros(1, n - 5)]);
angleDifference = eye(Np)-diag(ones(Np-1,1),-1);
selDDot = angleDifference*selDelta/ccfg.Ts;
initialRateOffset = zeros(Np,1);
initialRateOffset(1) = -x0(5)/ccfg.Ts;
selEy = kron(eye(Np), [1 0 0 0 0 zeros(1, n - 5)]);
softSel = {selDelta, selDDot, selEy};
softLim = [ccfg.deltaSoftMax; ccfg.rateMax; ccfg.eySoftMax];
% Preserve the numerical steering-rate weight on the derived average rate.
rateG = selDDot*Gu;
rateOffset = selDDot*c0+initialRateOffset;
H(1:Nc,1:Nc) = H(1:Nc,1:Nc)+ccfg.qDeltaDot*(rateG.'*rateG);
f(1:Nc) = f(1:Nc)+ccfg.qDeltaDot*(rateG.'*rateOffset);

nSoftRows = 2 * 3 * Np;
Aineq = zeros(2 * Nc + nSoftRows, nz);
bineq = zeros(2 * Nc + nSoftRows, 1);
Aineq(1:Nc, 1:Nc) = T;
bineq(1:Nc) = b0 + rateBound;
Aineq(Nc + 1:2 * Nc, 1:Nc) = -T;
bineq(Nc + 1:2 * Nc) = -b0 + rateBound;
row = 2 * Nc;
for i = 1:3
    S = softSel{i} * Gu;
    off = softSel{i} * c0;
    if i == 2
        off = off+initialRateOffset;
    end
    rows = row + 1:row + Np;
    Aineq(rows, 1:Nc) = S;
    Aineq(rows, Nc + i) = -1;
    bineq(rows) = softLim(i) - off;
    rows2 = rows + Np;
    Aineq(rows2, 1:Nc) = -S;
    Aineq(rows2, Nc + i) = -1;
    bineq(rows2) = softLim(i) + off;
    row = row + 2 * Np;
end

lb = [-ccfg.uMax * ones(Nc, 1); zeros(3, 1)];
ub = [ccfg.uMax * ones(Nc, 1); 0; 0; inf];
initialGuessRaw = z0;
initialGuessProvided = ~isempty(z0) && numel(z0) == nz;
tWarmStart = tic;
[initialGuess, warmStartInfo] = anmpc_warm_start( ...
    z0, lastU, Aineq, bineq, lb, ub, rateBound, Nc);
warmStartBuildTime = toc(tWarmStart);

assemblyTime = toc(tTotal);
solverTimer = tic;
[z, cost, exitflag, output, lambda] = quadprog(H, f, Aineq, bineq, ...
    [], [], lb, ub, initialGuess, ccfg.solverOptions);
quadprogTime = toc(solverTimer);

% Preserve the solver's raw return even on failure. The live controller
% still rejects it below; the audit-only replay needs it to diagnose a
% deterministic iteration-limit exit without reconstructing the QP.
sol.rawZ = z;
sol.rawCost = cost;
sol.rawLambda = lambda;
sol.lambda = lambda;
sol.rawExitflag = exitflag;
sol.iterations = NaN;
if isfield(output, 'iterations')
    sol.iterations = output.iterations;
end
sol.iterationLimitHit = isfinite(sol.iterations) && ...
    sol.iterations >= ccfg.solverMaxIterations;
if sol.iterationLimitHit
    sol.exitflag = 0;
else
    sol.exitflag = exitflag;
end
% Exactly exitflag==1 below the declared iteration ceiling is accepted.
% Reaching MaxIterations is normalized to effective exitflag==0 and enters
% the declared fallback; the last iterate is never used as a command.
if sol.exitflag == 1 && ~isempty(z) && all(isfinite(z))
    sol.U = z(1:Nc);
    sol.slack = z(Nc + 1:end);
    sol.uSeq = Mmap * sol.U;
    sol.u0 = sol.uSeq(1);
    sol.cost = cost;
    sol.z = z;
    sol.success = true;
else
    sol.U = [];
    sol.slack = nan(3, 1);
    sol.uSeq = [];
    sol.u0 = NaN;
    sol.cost = NaN;
    sol.z = [];
    sol.success = false;
end
% E1 opt-in retry. The predicted rate clamp equals the hard rate bound, so a
% steering reversal at the slew limit can leave a zero-width feasible set
% that rounding turns infeasible. Only then, re-solve once with the rate
% slack ub opened (same linear price, same rows); command increment and
% magnitude stay hard. Accepted under the same rule as the hard solve.
if isfield(ccfg, 'rateSoftRetry') && ccfg.rateSoftRetry
    retry = struct('used', false, 'hardExitflag', sol.exitflag, ...
        'exitflag', NaN, 'rawExitflag', NaN, 'iterations', NaN, ...
        'iterationLimitHit', false, 'accepted', false, 'rateSlack', NaN, ...
        'quadprogTime', 0);
    if ~sol.success
        ubSoft = ub;
        ubSoft(Nc + 2) = inf;
        softGuess = anmpc_warm_start(z0, lastU, Aineq, bineq, lb, ubSoft, ...
            rateBound, Nc);
        softTimer = tic;
        [zSoft, costSoft, flagSoft, outSoft] = quadprog(H, f, Aineq, ...
            bineq, [], [], lb, ubSoft, softGuess, ccfg.solverOptions);
        retry.quadprogTime = toc(softTimer);
        retry.used = true;
        retry.rawExitflag = flagSoft;
        if isfield(outSoft, 'iterations')
            retry.iterations = outSoft.iterations;
        end
        retry.iterationLimitHit = isfinite(retry.iterations) && ...
            retry.iterations >= ccfg.solverMaxIterations;
        retry.exitflag = flagSoft;
        if retry.iterationLimitHit
            retry.exitflag = 0;
        end
        if retry.exitflag == 1 && ~isempty(zSoft) && all(isfinite(zSoft))
            sol.U = zSoft(1:Nc);
            sol.slack = zSoft(Nc + 1:end);
            sol.uSeq = Mmap * sol.U;
            sol.u0 = sol.uSeq(1);
            sol.cost = costSoft;
            sol.z = zSoft;
            sol.success = true;
            retry.accepted = true;
            retry.rateSlack = zSoft(Nc + 2);
        end
    end
    sol.rateSoftRetry = retry;
end
sol.H = H;
sol.f = f;
sol.Aineq = Aineq;
sol.bineq = bineq;
sol.lb = lb;
sol.ub = ub;
sol.Gu = Gu;
sol.c0 = c0;
sol.P = P;
sol.initialGuess = initialGuess;
sol.initialGuessRaw = initialGuessRaw;
sol.initialGuessProvided = initialGuessProvided;
sol.warmStartInfo = warmStartInfo;
sol.warmStartBuildTime = warmStartBuildTime;
sol.lastU = lastU;
sol.x0 = x0;
sol.xref = xref;
sol.solverOutput = output;
sol.Mmap = Mmap;
sol.rateBound = rateBound;
sol.predictionModelId = ccfg.predictionModelId;
sol.rateStateDefinition = "INTERVAL_AVERAGE_FROM_PREDICTED_ANGLE";
sol.qpAssemblyTime = assemblyTime;
sol.quadprogTime = quadprogTime;
sol.qpTotalTime = toc(tTotal);
end

