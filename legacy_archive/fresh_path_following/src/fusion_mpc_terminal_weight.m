function [P, info] = fusion_mpc_terminal_weight(Ad, Bd, Q, R, key)
%FUSION_MPC_TERMINAL_WEIGHT Terminal cost from the discrete Riccati equation.
%
% Solves the DARE by value iteration
%   P <- Q + Ad'P Ad - Ad'P Bd (R + Bd'P Bd)^-1 Bd'P Ad
% starting from P = Q. This deliberately avoids dlqr (Control System
% Toolbox): the project's only toolbox dependencies proven to run are
% Optimization (quadprog) and Statistics (prctile), and the formal results
% must reproduce from a clean MATLAB session. Q is strictly positive
% definite here, so (Ad, Q^1/2) is detectable and the iteration converges
% whenever (Ad, Bd) is stabilizable; failure to converge is raised loudly
% rather than returning a silently wrong terminal weight.
%
% The error chain contains integrator-like modes, so the iteration can be
% material at the configured control rate. With a nonempty optional key, solutions
% are retained in a bounded 64-entry LRU cache. The lookup key contains both
% the caller's declared operating-point key (quantized vx plus theta) AND
% the complete numerical (Ad,Bd,Q,R) tuple. The latter prevents a stale P
% after Ts, weights, geometry or actuator parameters change in the same
% MATLAB session. Omitting key forces a fresh, uncached solve.
%
% Diagnostic control calls:
%   fusion_mpc_terminal_weight("reset")       clears cache and counters
%   [~,s] = fusion_mpc_terminal_weight("stats") returns cache counters

persistent cacheKeys cacheValues cacheAges ageCounter cacheStats

maxEntries = 64;
if isempty(cacheStats)
    cacheKeys = cell(0, 1);
    cacheValues = cell(0, 1);
    cacheAges = zeros(0, 1);
    ageCounter = 0;
    cacheStats = emptyStats();
end

if nargin >= 1 && (ischar(Ad) || (isstring(Ad) && isscalar(Ad)))
    action = lower(string(Ad));
    switch action
        case "reset"
            cacheKeys = cell(0, 1);
            cacheValues = cell(0, 1);
            cacheAges = zeros(0, 1);
            ageCounter = 0;
            cacheStats = emptyStats();
            P = [];
            info = statsSnapshot(cacheStats, 0, maxEntries);
        case "stats"
            P = [];
            info = statsSnapshot(cacheStats, numel(cacheKeys), maxEntries);
        otherwise
            error('PFCS:G08TerminalWeight:UnknownAction', ...
                'Unknown cache action "%s".', action);
    end
    return;
end

if nargin < 4
    error('PFCS:G08TerminalWeight:MissingInputs', ...
        'Ad, Bd, Q and R are required for a terminal-weight solve.');
end

maxIterations = 5000;
tolerance = 1e-12;
callTimer = tic;

useCache = nargin >= 5 && ~isempty(key);
info.cacheStatus = -1;  % -1 uncached, 0 miss, 1 hit
info.iterations = 0;
info.seconds = 0;
info.solveSeconds = 0;
info.cacheEntries = numel(cacheKeys);

if useCache
    % Exact matrices are deliberately part of the key. They are generated
    % deterministically at the quantized terminal speed, so equal operating
    % points compare exactly while any model/weight edit forces a miss.
    lookupKey = [key(:); Ad(:); Bd(:); Q(:); R(:)];
    hitIndex = 0;
    for i = 1:numel(cacheKeys)
        if isequal(cacheKeys{i}, lookupKey)
            hitIndex = i;
            break;
        end
    end
    if hitIndex > 0
        P = cacheValues{hitIndex};
        ageCounter = ageCounter + 1;
        cacheAges(hitIndex) = ageCounter;
        info.cacheStatus = 1;
        info.seconds = toc(callTimer);
        info.cacheEntries = numel(cacheKeys);

        cacheStats.queries = cacheStats.queries + 1;
        cacheStats.hits = cacheStats.hits + 1;
        cacheStats.totalSeconds = cacheStats.totalSeconds + info.seconds;
        cacheStats.hitSeconds(end + 1, 1) = info.seconds;
        return;
    end
end

solveTimer = tic;
P = Q;
converged = false;
for k = 1:maxIterations
    BtP = Bd.' * P;
    S = R + BtP * Bd;
    K = S \ (BtP * Ad);
    Pnext = Q + Ad.' * P * Ad - (Ad.' * P * Bd) * K;
    Pnext = (Pnext + Pnext.') / 2;
    delta = max(abs(Pnext - P), [], 'all');
    scale = max(max(abs(P), [], 'all'), 1);
    P = Pnext;
    if delta / scale < tolerance
        converged = true;
        break;
    end
end
info.solveSeconds = toc(solveTimer);
info.iterations = k;

if ~converged || ~all(isfinite(P), 'all')
    error('PFCS:G08TerminalWeight:NoConvergence', ...
        ['The discrete Riccati iteration did not converge; the ' ...
        'prediction pair may not be stabilizable at this operating ' ...
        'point.']);
end

if useCache
    info.cacheStatus = 0;
    ageCounter = ageCounter + 1;
    if numel(cacheKeys) < maxEntries
        cacheIndex = numel(cacheKeys) + 1;
    else
        [~, cacheIndex] = min(cacheAges);
    end
    cacheKeys{cacheIndex, 1} = lookupKey;
    cacheValues{cacheIndex, 1} = P;
    cacheAges(cacheIndex, 1) = ageCounter;

    cacheStats.queries = cacheStats.queries + 1;
    cacheStats.misses = cacheStats.misses + 1;
    cacheStats.missSeconds(end + 1, 1) = info.solveSeconds;
    cacheStats.missIterations(end + 1, 1) = info.iterations;
else
    cacheStats.uncachedCalls = cacheStats.uncachedCalls + 1;
end

info.seconds = toc(callTimer);
info.cacheEntries = numel(cacheKeys);
cacheStats.totalSeconds = cacheStats.totalSeconds + info.seconds;
cacheStats.totalSolveSeconds = ...
    cacheStats.totalSolveSeconds + info.solveSeconds;
end

function stats = emptyStats()
stats.queries = 0;
stats.hits = 0;
stats.misses = 0;
stats.uncachedCalls = 0;
stats.totalSeconds = 0;
stats.totalSolveSeconds = 0;
stats.hitSeconds = zeros(0, 1);
stats.missSeconds = zeros(0, 1);
stats.missIterations = zeros(0, 1);
end

function snapshot = statsSnapshot(stats, entries, capacity)
snapshot = stats;
snapshot.entries = entries;
snapshot.capacity = capacity;
if stats.queries > 0
    snapshot.hitRatio = stats.hits / stats.queries;
else
    snapshot.hitRatio = NaN;
end
end



