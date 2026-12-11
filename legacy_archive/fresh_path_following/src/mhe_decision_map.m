function map = mhe_decision_map(mode, mcfg, arrival, warm)
%MHE_DECISION_MAP Build the bounded reduced MHE decision vector.
%
% The single shooting decision is w = [x0(8); eta(np); d(3)], where
% rho = T*eta and theta = theta0 + diag(abs(theta0))*rho.  M0 therefore
% contains no parameter coordinate at all; its theta output cannot drift
% through a nominally fixed optimization variable.

mode = upper(string(mode));
maps = mhe_reduction_maps();
if ~isfield(maps, char(mode))
    error('PFCS:MHEDecision:Mode', ...
        'Unknown runtime MHE mode "%s".', mode);
end
entry = maps.(char(mode));
r = mcfg.runtime;
validateArrival(arrival, mcfg);

map.mode = mode;
map.T = entry.T;
map.parameterDimension = entry.dimension;
stateCount = mcfg.stateCount;
map.decisionLength = stateCount + entry.dimension + mcfg.nuisanceCount;
map.xIndex = (1:stateCount).';
map.etaIndex = ((stateCount + 1):stateCount + entry.dimension).';
map.dIndex = ((stateCount + 1 + entry.dimension):map.decisionLength).';

[etaPrior, etaVariance] = reducePrior(entry.T, arrival);
[etaLower, etaUpper] = reducedBounds(entry.T, ...
    r.parameterLower(:), r.parameterUpper(:));

map.etaPrior = etaPrior;
map.etaVariance = etaVariance;
map.lower = [r.xLower(:); etaLower; r.disturbanceLower(:)];
map.upper = [r.xUpper(:); etaUpper; r.disturbanceUpper(:)];
map.prior = [arrival.x(:); etaPrior; arrival.d(:)];
map.priorVariance = [arrival.xVariance(:); etaVariance; ...
    arrival.dVariance(:)];
map.initial = map.prior;

if nargin >= 4 && isstruct(warm) && isfield(warm, 'valid') && ...
        logical(warm.valid) && isfield(warm, 'mode') && ...
        upper(string(warm.mode)) == mode && isfield(warm, 'w') && ...
        isnumeric(warm.w) && numel(warm.w) == map.decisionLength && ...
        all(isfinite(warm.w(:)))
    map.initial = warm.w(:);
end
map.initial = max(map.lower, min(map.upper, map.initial));
end

function [eta, variance] = reducePrior(T, arrival)
np = size(T, 2);
if np == 0
    eta = zeros(0, 1);
    variance = zeros(0, 1);
    return;
end
rho = arrival.rho(:);
rhoVariance = max(arrival.rhoVariance(:), realmin);
W = diag(1 ./ rhoVariance);
information = T.' * W * T;
if rcond(information) <= eps
    error('PFCS:MHEDecision:PriorRank', ...
        'The reduced parameter prior is rank deficient.');
end
varianceMatrix = information \ eye(np);
eta = varianceMatrix * T.' * W * rho;
variance = max(diag(varianceMatrix), realmin);
end

function [lower, upper] = reducedBounds(T, rhoLower, rhoUpper)
np = size(T, 2);
lower = -inf(np, 1);
upper = inf(np, 1);
for row = 1:size(T, 1)
    active = find(abs(T(row, :)) > 0);
    if isempty(active)
        continue;
    end
    if numel(active) ~= 1
        error('PFCS:MHEDecision:NonBoxReduction', ...
            'The declared reduction cannot be represented by box bounds.');
    end
    j = active(1);
    coefficient = T(row, j);
    bounds = sort([rhoLower(row), rhoUpper(row)] / coefficient);
    lower(j) = max(lower(j), bounds(1));
    upper(j) = min(upper(j), bounds(2));
end
if any(~isfinite(lower)) || any(~isfinite(upper)) || any(lower >= upper)
    error('PFCS:MHEDecision:ReducedBounds', ...
        'The reduced parameter bounds are empty or unbounded.');
end
end

function validateArrival(arrival, mcfg)
required = {'initialized','t','x','xVariance','rho','rhoVariance', ...
    'd','dVariance','parameterGateStreak'};
if ~isstruct(arrival) || ~all(isfield(arrival, required))
    error('PFCS:MHEDecision:Arrival', ...
        'Arrival memory does not follow the runtime MHE contract.');
end
vectors = {arrival.x, arrival.xVariance, arrival.rho, ...
    arrival.rhoVariance, arrival.d, arrival.dVariance};
sizes = [mcfg.stateCount, mcfg.stateCount, 4, 4, ...
    mcfg.nuisanceCount, mcfg.nuisanceCount];
for i = 1:numel(vectors)
    if ~isnumeric(vectors{i}) || numel(vectors{i}) ~= sizes(i) || ...
            any(~isfinite(vectors{i}(:)))
        error('PFCS:MHEDecision:ArrivalValue', ...
            'Arrival vector %d is non-finite or has the wrong size.', i);
    end
end
if any(arrival.xVariance(:) <= 0) || ...
        any(arrival.rhoVariance(:) <= 0) || ...
        any(arrival.dVariance(:) <= 0)
    error('PFCS:MHEDecision:ArrivalVariance', ...
        'Arrival variances must be strictly positive.');
end
end
