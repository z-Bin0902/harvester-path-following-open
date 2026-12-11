function [zWarm, info] = controller_warm_start( ...
        previousZ, lastU, Aineq, bineq, lb, ub, rateBound, Nc)
%CONTROLLER_WARM_START Shared deterministic feasible QP initial guess.
%
% This function is part of the shared G08 controller core. Fixed-MPC and
% MHE-ANMPC must call the same implementation; their feedback state and
% theta are the only permitted differences.
%
% Rule WS_SHIFT_PROJECT_SLACK_V1:
%   1. Cold start: U candidate is identically zero.
%   2. Warm start: shift the previous command sequence one sample and hold
%      its terminal value.
%   3. Project U1...UN sequentially onto command magnitude and strict
%      per-tick rate bounds, starting from the last applied command.
%   4. Recompute the minimum nonnegative shared epigraph slack for each of
%      the three soft-constraint classes using the CURRENT Aineq/bineq.
%
% The returned point is a numeric primal warm start. It deliberately does
% not use an optimwarmstart object, so Simulink state remains deterministic
% numeric DWork and identical in both controller chains.

nz = numel(lb);
if numel(ub) ~= nz || size(Aineq, 2) ~= nz || ...
        size(Aineq, 1) ~= numel(bineq)
    error('PFCS:G08WarmStart:Dimensions', ...
        'QP bounds and inequality dimensions are inconsistent.');
end
if Nc < 1 || Nc >= nz || numel(rateBound) ~= Nc
    error('PFCS:G08WarmStart:CommandDimensions', ...
        'Nc/rateBound are inconsistent with the QP decision vector.');
end
nSlack = nz - Nc;
if nSlack ~= 3
    error('PFCS:G08WarmStart:SlackCount', ...
        'G08 requires exactly three classwise shared slacks.');
end
if ~isscalar(lastU) || ~isfinite(lastU) || ...
        any(~isfinite(rateBound)) || any(rateBound < 0)
    error('PFCS:G08WarmStart:FiniteInput', ...
        'lastU and rateBound must be finite, with nonnegative bounds.');
end

previousValid = numel(previousZ) == nz && all(isfinite(previousZ(:)));
if previousValid
    previousZ = previousZ(:);
    candidate = [previousZ(2:Nc); previousZ(Nc)];
else
    candidate = zeros(Nc, 1);
end

% The order is part of the solver profile: U1 -> UN. Each projected value
% becomes the predecessor for the next strict per-tick rate constraint.
U = zeros(Nc, 1);
predecessor = lastU;
for k = 1:Nc
    lower = max(lb(k), predecessor - rateBound(k));
    upper = min(ub(k), predecessor + rateBound(k));
    if lower > upper
        error('PFCS:G08WarmStart:EmptyHardInterval', ...
            'Command magnitude/rate constraints have an empty interval.');
    end
    U(k) = min(max(candidate(k), lower), upper);
    predecessor = U(k);
end

zWarm = [U; zeros(nSlack, 1)];
for j = 1:nSlack
    slackColumn = Aineq(:, Nc + j);
    rows = find(slackColumn < 0);
    if isempty(rows) || any(slackColumn > 0)
        error('PFCS:G08WarmStart:SlackEpigraph', ...
            'Each shared slack must enter its epigraph rows negatively.');
    end
    required = (Aineq(rows, 1:Nc) * U - bineq(rows)) ./ ...
        (-slackColumn(rows));
    zWarm(Nc + j) = max([lb(Nc + j); required]);
    zWarm(Nc + j) = min(zWarm(Nc + j), ub(Nc + j));
end

lowerViolation = lb - zWarm;
upperViolation = zWarm - ub;
ineqViolation = Aineq * zWarm - bineq;
info.previousValid = previousValid;
info.coldStart = ~previousValid;
info.shiftApplied = previousValid;
info.maxViolation = max([0; ineqViolation; ...
    lowerViolation(isfinite(lowerViolation)); ...
    upperViolation(isfinite(upperViolation))]);
info.hardMaxViolation = max([0; ineqViolation(1:min(2*Nc, end))]);
info.feasible = info.maxViolation <= 1e-10;
info.commandInfNorm = norm(U, inf);
info.ruleId = "WS_SHIFT_PROJECT_SLACK_V1";
end
