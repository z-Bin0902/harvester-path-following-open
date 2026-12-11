function [estimate, next] = mhe_core_solve(win, arrival, warm, mcfg, ...
    scfg, mode)
%MHE_CORE_SOLVE Shared offline/online causal moving-horizon solve.
%
% A single bounded, deterministic, single-shooting least-squares core is
% used for every runtime mode. M1/M2/M4 differ only through a declared
% linear decision map. For adaptive modes, every finite solver iterate
% satisfying the declared decision and trajectory bounds is
% published directly. The former information/evidence publication gate is
% retained as an Analysis diagnostic only and never blocks control use.

if nargin < 6 || strlength(string(mode)) == 0
    mode = mcfg.runtime.defaultMode;
end
mode = upper(string(mode));
if nargin < 2 || isempty(arrival)
    arrival = mhe_arrival_init(win, mcfg, scfg);
end
if nargin < 3 || isempty(warm)
    warm = struct('valid', false, 'mode', "M0", 'w', zeros(0, 1));
end
validateTopLevel(win, arrival, mcfg);
rows = mhe_measurement_rows(win, scfg, mcfg);

if numel(rows.value) < mcfg.runtime.minimumMeasurementRows
    estimate = invalidEstimate(win, arrival, mcfg, mode, ...
        "INSUFFICIENT_ROWS", 0, 0);
    estimate.measurementRows = numel(rows.value);
    next = failureAdvance(win, arrival, mcfg);
    return;
end

candidate = solveOne(mode, win, arrival, warm, rows, mcfg, scfg);
candidate.requestedMode = mode;
if mode == "M0"
    estimate = candidate;
    if estimate.valid
        [next.arrival, next.warm] = mhe_arrival_advance(estimate, win, ...
            arrival, mcfg);
    else
        next = failureAdvance(win, arrival, mcfg);
    end
    return;
end

if candidate.valid
    gate = mhe_parameter_gate(mode, candidate.decisionMap, ...
        candidate.dataJacobian, candidate.decision, win, arrival, mcfg);
else
    gate = unassessedGate(numel(rows.value), candidate.solverStatus);
end
candidate.parameterGate = gate;
if candidate.valid
    estimate = candidate;
    estimate.publishedMode = mode;
    [next.arrival, next.warm] = mhe_arrival_advance(estimate, win, ...
        arrival, mcfg);
    next.arrival.parameterGateStreak = gate.streak;
    return;
end

% An unusable adaptive solve is published as invalid. The ANMPC parameter
% input then holds its last finite estimate (or theta0 before the first
% valid solve), while state fusion falls back to the synchronized sensor
% vector. Do not run M0 and disguise a failed adaptive solve as a fresh
% nominal-parameter estimate.
estimate = candidate;
estimate.parameterGate = gate;
estimate.publishedMode = mode;
estimate.candidateRho = candidate.rho;
estimate.candidateTheta = candidate.theta;
estimate.candidateSolverStatus = candidate.solverStatus;
next = failureAdvance(win, arrival, mcfg);
next.arrival.parameterGateStreak = 0;
end

function out = solveOne(mode, win, arrival, warm, rows, mcfg, scfg)
map = mhe_decision_map(mode, mcfg, arrival, warm);
out = invalidEstimate(win, arrival, mcfg, mode, ...
    "SOLVER_UNAVAILABLE", 0, 0);
out.decisionMap = map;
out.decision = map.initial;
out.measurementRows = numel(rows.value);
out.parameterGate = unassessedGate(numel(rows.value), "NOT_EVALUATED");

r = mcfg.runtime;
useSensitivity = strcmp(r.jacobianMethod, "FORWARD_SENSITIVITY");
if useSensitivity
    % Exact forward-sensitivity Jacobian, declared only with the
    % measurement-smoothed steering model (validated by mhe_config).
    objectiveHandle = @(value) mhe_sensitive_objective(value, map, win, ...
        arrival, rows, mcfg, scfg);
else
    objectiveHandle = @(value) objective(value, map, win, arrival, rows, ...
        mcfg, scfg);
end

% Run once before entering the optimizer.  This makes malformed causal
% windows, command underruns and non-finite measurement models fail loudly
% instead of being disguised as an ordinary solver fallback.
    if useSensitivity
        [~, ~, seedRollout] = mhe_sensitive_objective(map.initial, map, ...
            win, arrival, rows, mcfg, scfg, false);
    else
        [~, ~, seedRollout] = objectiveHandle(map.initial);
    end
if ~trajectoryWithinBounds(map.initial(map.xIndex), seedRollout, ...
        mcfg.runtime)
    % A poor seed is allowed; only non-finiteness is rejected here.
    if any(~isfinite([seedRollout.eventStates(:); seedRollout.xTick(:)]))
        error('PFCS:MHECore:SeedTrajectory', ...
            'The deterministic initialization produces a non-finite rollout.');
    end
end

if exist('lsqnonlin', 'file') ~= 2
    out.solverStatus = "SOLVER_UNAVAILABLE";
    out.fallbackReason = out.solverStatus;
    return;
end
    options = solverOptions(r, useSensitivity);

clockStart = tic;
try
    [w, resnorm, ~, exitflag, solverOutput, ~, jacobian] = ...
        lsqnonlin(objectiveHandle, map.initial, map.lower, map.upper, ...
        options);
catch exception
    out.solveTimeMs = 1e3*toc(clockStart);
    out.deadlineExceeded = out.solveTimeMs > r.deadlineMs;
    out.solverStatus = "NONFINITE_SOLUTION";
    out.fallbackReason = out.solverStatus;
    out.solverMessage = string(exception.identifier) + ": " + ...
        string(exception.message);
    return;
end
solveTimeMs = 1e3*toc(clockStart);
    if useSensitivity
        [~, ~, rollout] = mhe_sensitive_objective(w, map, win, arrival, ...
            rows, mcfg, scfg, false);
    else
        [~, ~, rollout] = objectiveHandle(w);
    end

out.decision = w(:);
out.objective = resnorm;
out.solverExitFlag = exitflag;
out.solveTimeMs = solveTimeMs;
out.deadlineExceeded = solveTimeMs > r.deadlineMs;
out.firstOrderOptimality = outputField(solverOutput, ...
    'firstorderopt', inf);
out.iterations = outputField(solverOutput, 'iterations', 0);
out.functionCount = outputField(solverOutput, 'funcCount', 0);
out.trajectoryBoundsPassed = trajectoryWithinBounds(w(map.xIndex), ...
    rollout, r);
out.decisionBoundsPassed = all(w >= map.lower-r.constraintTolerance) && ...
    all(w <= map.upper+r.constraintTolerance);
out.xStart = w(map.xIndex);
out.xHat = rollout.xTick;
eta = w(map.etaIndex);
out.eta = eta;
out.rho = map.T*eta;
if mode == "M0"
    % Deliberately assign the declared vector, not an arithmetically
    % reconstructed equivalent, so M0 is bit-exact by construction.
    out.rho = zeros(4, 1);
    out.theta = mcfg.theta0;
else
    out.theta = mcfg.theta0 + diag(abs(mcfg.theta0))*out.rho;
end
out.d = w(map.dIndex);
out.publishedMode = mode;
out.dataJacobian = extractDataJacobian(jacobian, ...
    numel(rows.value), map.decisionLength);
[out.decisionVariance, out.xStartVariance, out.rhoVariance, ...
    out.dVariance] = posteriorVariances(jacobian, map, mcfg.runtime);

if any(~isfinite([w(:); out.xHat(:); out.theta(:); out.d(:); resnorm]))
    out.solverStatus = "NONFINITE_SOLUTION";
elseif ~out.decisionBoundsPassed
    out.solverStatus = "DECISION_BOUNDS_REJECTED";
elseif ~out.trajectoryBoundsPassed
    out.solverStatus = "TRAJECTORY_BOUNDS_REJECTED";
else
    out.valid = true;
    out.solverStatus = "ACCEPTED";
    out.fallbackUsed = false;
    out.fallbackReason = "NONE";
end
if ~out.valid
    % Keep the public diagnostics internally consistent. invalidEstimate
    % supplies a structural default before the solver runs, but once the
    % final rejection class is known it is also the fallback reason.
    out.fallbackUsed = true;
    out.fallbackReason = out.solverStatus;
end
end

function options = solverOptions(runtime, useSensitivity)
%SOLVEROPTIONS Cache immutable lsqnonlin options inside one MATLAB process.
% The signature includes every declared option field, so a changed runtime
% configuration rebuilds the object rather than silently reusing it.
persistent cachedSignature cachedOptions
signature = [runtime.maxIterations, runtime.maxFunctionEvaluations, ...
    runtime.functionTolerance, runtime.stepTolerance, ...
    runtime.optimalityTolerance, runtime.fdStep, double(useSensitivity)];
if isempty(cachedSignature) || ~isequal(cachedSignature, signature)
    cachedOptions = optimoptions('lsqnonlin', ...
        'Algorithm', 'trust-region-reflective', ...
        'Display', 'off', ...
        'MaxIterations', runtime.maxIterations, ...
        'MaxFunctionEvaluations', runtime.maxFunctionEvaluations, ...
        'FunctionTolerance', runtime.functionTolerance, ...
        'StepTolerance', runtime.stepTolerance, ...
        'OptimalityTolerance', runtime.optimalityTolerance, ...
        'FiniteDifferenceType', 'forward', ...
        'FiniteDifferenceStepSize', runtime.fdStep);
    if useSensitivity
        cachedOptions.SpecifyObjectiveGradient = true;
    end
    cachedSignature = signature;
end
options = cachedOptions;
end

function [residual, dataResidual, rollout] = objective(w, map, win, ...
    arrival, rows, mcfg, scfg)
x0 = w(map.xIndex);
eta = w(map.etaIndex);
rho = map.T*eta;
d = w(map.dIndex);
z = [x0; rho; d];
[predicted, ~, rollout] = mhe_window_measurements(z, win, mcfg, scfg);
difference = predicted - rows.value;
difference(rows.isAngle) = atan2(sin(difference(rows.isAngle)), ...
    cos(difference(rows.isAngle)));
dataResidual = difference ./ rows.sigma;

if arrival.initialized
    priorResidual = (w-map.prior) ./ sqrt(map.priorVariance);
else
    % The first seed is computed from measurements inside this same window;
    % treating it as an arrival residual would count those data twice.
    priorIndex = [map.etaIndex; map.dIndex];
    priorResidual = (w(priorIndex)-map.prior(priorIndex)) ./ ...
        sqrt(map.priorVariance(priorIndex));
end
residual = [dataResidual; priorResidual];
if any(~isfinite(residual))
    error('PFCS:MHECore:ResidualFinite', ...
        'The MHE residual contains NaN or Inf.');
end
end

function J = extractDataJacobian(jacobian, nData, nDecision)
if isempty(jacobian) || size(jacobian, 1) < nData || ...
        size(jacobian, 2) ~= nDecision
    J = nan(nData, nDecision);
else
    J = full(jacobian(1:nData, :));
end
end
function [decisionVariance, xVariance, rhoVariance, dVariance] = ...
        posteriorVariances(jacobian, map, runtime)
decisionVariance = map.priorVariance;
if ~isempty(jacobian) && all(isfinite(jacobian(:))) && ...
        size(jacobian, 2) == map.decisionLength
    information = full(jacobian.'*jacobian);
    information = (information+information.')/2;
    [V, D] = eig(information, 'vector');
    scale = max([abs(D); realmin]);
    keep = D > runtime.parameterGate.rankTolerance*scale;
    if all(keep)
        covariance = V*diag(1./D)*V.';
        diagonal = real(diag(covariance));
        if all(isfinite(diagonal)) && all(diagonal > 0)
            decisionVariance = max(diagonal, runtime.covarianceFloor);
        end
    end
end
xVariance = decisionVariance(map.xIndex);
if isempty(map.etaIndex)
    rhoVariance = runtime.arrivalSigmaParameter(:).^2;
else
    etaCovariance = diag(decisionVariance(map.etaIndex));
    rhoVariance = max(diag(map.T*etaCovariance*map.T.'), ...
        runtime.covarianceFloor);
end
dVariance = decisionVariance(map.dIndex);
end


function passed = trajectoryWithinBounds(xStart, rollout, r)
states = [xStart(:), rollout.eventStates, rollout.xTick(:)];
tolerance = r.constraintTolerance;
passed = all(isfinite(states(:))) && ...
    all(all(states >= r.xLower(:)-tolerance)) && ...
    all(all(states <= r.xUpper(:)+tolerance));
end

function value = outputField(output, name, default)
if isstruct(output) && isfield(output, name) && ...
        isscalar(output.(name)) && isfinite(output.(name))
    value = output.(name);
else
    value = default;
end
end

function estimate = invalidEstimate(win, arrival, mcfg, requestedMode, ...
    status, solveTimeMs, exitflag)
estimate.valid = false;
estimate.xStart = arrival.x(:);
estimate.xHat = fallbackState(win, arrival, mcfg);
estimate.theta = mcfg.theta0;
estimate.rho = zeros(4, 1);
estimate.eta = zeros(0, 1);
estimate.d = arrival.d(:);
estimate.requestedMode = upper(string(requestedMode));
estimate.publishedMode = "M0";
estimate.solverExitFlag = exitflag;
estimate.solverStatus = string(status);
estimate.solveTimeMs = solveTimeMs;
estimate.deadlineExceeded = solveTimeMs > mcfg.runtime.deadlineMs;
estimate.objective = inf;
estimate.firstOrderOptimality = inf;
estimate.iterations = 0;
estimate.functionCount = 0;
estimate.measurementRows = 0;
estimate.fallbackUsed = true;
estimate.fallbackReason = string(status);
estimate.parameterGate = unassessedGate(0, status);
estimate.trajectoryBoundsPassed = false;
estimate.decisionBoundsPassed = false;
estimate.decision = zeros(0, 1);
estimate.decisionMap = struct();
estimate.dataJacobian = zeros(0, 0);
estimate.candidateRho = zeros(4, 1);
estimate.candidateTheta = mcfg.theta0;
estimate.candidateSolverStatus = string(status);
estimate.solverMessage = "";
estimate.decisionVariance = zeros(0, 1);
estimate.xStartVariance = arrival.xVariance(:);
estimate.rhoVariance = arrival.rhoVariance(:);
estimate.dVariance = arrival.dVariance(:);
end

function x = fallbackState(win, arrival, mcfg)
x = arrival.x(:);
start = max(arrival.t, win.tStart);
if start <= win.tTick + 1e-12
    x = mhe_state_propagate(x, start, win.tTick, ...
        win.steerHistory, mcfg.theta0, arrival.d(:), mcfg, ...
        win.dtIntegrate);
end
end

function gate = unassessedGate(rows, reason)
gate.passed = false;
gate.reason = string(reason);
gate.streak = 0;
gate.informationRank = 0;
gate.conditionNumber = inf;
gate.marginalStd = zeros(0, 1);
gate.evidencePassed = false;
gate.boundsInterior = false;
gate.dataRows = rows;
end

function next = failureAdvance(win, arrival, mcfg)
% Shift a rejected solve's finite causal prior so the next window remains
% time-aligned. Invalid estimates never update parameters or warm starts.
nextTime = win.tStart + mcfg.Tsync;
if nextTime > win.tTick + 1e-12
    error('PFCS:MHECore:FailureAdvanceShortWindow', ...
        'A rejected full window is shorter than one synchronizer tick.');
end
x = mhe_state_propagate(arrival.x(:), win.tStart, nextTime, ...
    win.steerHistory, mcfg.theta0, arrival.d(:), mcfg, win.dtIntegrate);
r = mcfg.runtime;
next.arrival = arrival;
next.arrival.initialized = true;
next.arrival.t = nextTime;
next.arrival.x = x;
next.arrival.xVariance = max(arrival.xVariance(:) + ...
    r.processSigmaX(:).^2*mcfg.Tsync, r.covarianceFloor);
next.arrival.rho = zeros(4, 1);
next.arrival.rhoVariance = max(arrival.rhoVariance(:) + ...
    r.processSigmaParameter(:).^2*mcfg.Tsync, r.covarianceFloor);
next.arrival.d = arrival.d(:);
next.arrival.dVariance = max(arrival.dVariance(:) + ...
    r.processSigmaDisturbance(:).^2*mcfg.Tsync, r.covarianceFloor);
next.arrival.parameterGateStreak = 0;
next.arrival.source = "REJECTED_MHE_CAUSAL_ONE_TICK_SHIFT";
next.warm = struct('valid', false, 'mode', "M0", 'w', zeros(0, 1));
end

function validateTopLevel(win, arrival, mcfg)
if ~isstruct(win) || ~isfield(win, 'tStart') || ...
        ~isfield(win, 'tTick') || ~isfield(win, 'steerHistory') || ...
        ~isscalar(win.tStart) || ~isfinite(win.tStart) || ...
        ~isscalar(win.tTick) || ~isfinite(win.tTick) || ...
        win.tTick < win.tStart
    error('PFCS:MHECore:Window', 'The runtime MHE window is malformed.');
end
if logical(arrival.initialized) && ...
        abs(arrival.t-win.tStart) > 1e-9
    error('PFCS:MHECore:ArrivalTime', ...
        'Arrival cost time %.17g does not match window start %.17g.', ...
        arrival.t, win.tStart);
end
if mcfg.nuisanceCount ~= 3
    error('PFCS:MHECore:NuisanceCount', ...
        'The runtime MHE requires three declared disturbances.');
end
end
