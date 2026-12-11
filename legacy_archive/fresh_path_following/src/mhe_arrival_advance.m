function [arrivalNext, warmNext] = mhe_arrival_advance(estimate, win, ...
    arrival, mcfg)
%MHE_ARRIVAL_ADVANCE Shift accepted state and priors by one control tick.
%
% The same causal model propagation used inside the objective advances the
% accepted xStart to the next window start.  Covariance is inflated by the
% declared continuous process scales.  No Truth, future measurement or
% future command is consulted.

if ~isstruct(estimate) || ~isfield(estimate, 'valid') || ...
        ~logical(estimate.valid)
    error('PFCS:MHEArrivalAdvance:Estimate', ...
        'Only an accepted MHE estimate may advance arrival memory.');
end
nextTime = win.tStart + mcfg.Tsync;
if nextTime > win.tTick + 1e-12
    error('PFCS:MHEArrivalAdvance:ShortWindow', ...
        'The accepted window is shorter than one synchronizer tick.');
end
xNext = mhe_state_propagate(estimate.xStart(:), win.tStart, nextTime, ...
    win.steerHistory, estimate.theta(:), estimate.d(:), mcfg, ...
    win.dtIntegrate);
r = mcfg.runtime;

arrivalNext = arrival;
arrivalNext.initialized = true;
arrivalNext.t = nextTime;
arrivalNext.x = xNext;
arrivalNext.xVariance = max(estimate.xStartVariance(:) + ...
    r.processSigmaX(:).^2*mcfg.Tsync, r.covarianceFloor);
arrivalNext.rho = estimate.rho(:);
arrivalNext.rhoVariance = max(estimate.rhoVariance(:) + ...
    r.processSigmaParameter(:).^2*mcfg.Tsync, r.covarianceFloor);
arrivalNext.d = estimate.d(:);
arrivalNext.dVariance = max(estimate.dVariance(:) + ...
    r.processSigmaDisturbance(:).^2*mcfg.Tsync, r.covarianceFloor);
arrivalNext.parameterGateStreak = estimate.parameterGate.streak;
arrivalNext.source = "ACCEPTED_MHE_CAUSAL_ONE_TICK_SHIFT";

map = mhe_decision_map(estimate.publishedMode, mcfg, arrivalNext, ...
    struct('valid', false, 'mode', "M0", 'w', zeros(0, 1)));
if isempty(map.etaIndex)
    eta = zeros(0, 1);
else
    eta = map.T \ estimate.rho(:);
end
warmNext.valid = true;
warmNext.mode = estimate.publishedMode;
warmNext.w = [xNext; eta; estimate.d(:)];
end
