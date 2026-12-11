function [x, trace] = mhe_state_propagate(x, tStart, tEnd, history, ...
    theta, d, mcfg, dt)
%MHE_STATE_PROPAGATE Causal nominal-model rollout under recorded ZOH steer.
%
% This is the single propagation implementation shared by prediction,
% arrival recursion, warm-start shifting and fallback. It refuses future
% command back-fill and clips RK4 steps at every recorded command change.

if nargin < 8 || isempty(dt)
    dt = mcfg.runtime.integratorStep;
end
x = x(:); theta = theta(:); d = d(:);
if isfield(mcfg, 'runtime') && isfield(mcfg.runtime, 'steeringModelId') && ...
        string(mcfg.runtime.steeringModelId) == "STEER_MEASUREMENT_INPUT"
    expectedStates = 6;
else
    expectedStates = 8;
end
if numel(x) ~= expectedStates || any(~isfinite(x)) || ...
        numel(theta) ~= 4 || any(~isfinite(theta)) || any(~isfinite(d))
    error('PFCS:MHEPropagate:Inputs', ...
        'State, theta and disturbance must be finite with declared sizes.');
end
if ~(isscalar(tStart) && isfinite(tStart) && isscalar(tEnd) && ...
        isfinite(tEnd) && tEnd >= tStart) || ...
        ~(isscalar(dt) && isfinite(dt) && dt > 0)
    error('PFCS:MHEPropagate:Time', ...
        'Propagation times and integration step are invalid.');
end
validateHistory(history, tStart);

t = tStart;
trace.t = t;
trace.x = x;
while t < tEnd - 1e-12
    h = min(dt, tEnd - t);
    next = find(history.t(:) > t + 1e-12, 1, 'first');
    if ~isempty(next)
        h = min(h, history.t(next) - t);
    end
    if ~(h > 0)
        error('PFCS:MHEPropagate:StepCollapse', ...
            'Integration step collapsed at t=%.17g.', t);
    end
    u = commandAt(history, t);
    k1 = mhe_model_rhs(x, u, theta, d, mcfg);
    k2 = mhe_model_rhs(x + h/2*k1, u, theta, d, mcfg);
    k3 = mhe_model_rhs(x + h/2*k2, u, theta, d, mcfg);
    k4 = mhe_model_rhs(x + h*k3, u, theta, d, mcfg);
    x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
    % Only the legacy command-line actuator model carries the known hard-state
    % projection invariant: Plant-Known projects the two actuator states
    % after every solver step, and the legacy MHE rollout must not integrate
    % through the same mechanical angle/rate limits.  The measurement-smoothed
    % steering model (2026-08-15) has no such invariant; its trajectory bounds
    % are enforced only as the final trajectory check in the solve core.
    if isfield(mcfg, 'runtime') && isfield(mcfg.runtime, 'steeringModelId') && ...
            string(mcfg.runtime.steeringModelId) == "ACTUATOR_CMDLINE"
        x(7) = min(max(x(7), -mcfg.deltaMax), mcfg.deltaMax);
        x(8) = min(max(x(8), -mcfg.deltaRateMax), mcfg.deltaRateMax);
    end
    t = t + h;
    trace.t(end + 1, 1) = t;
    trace.x(:, end + 1) = x;
end
end

function validateHistory(history, tStart)
if ~isstruct(history) || ~isfield(history, 't') || ...
        ~isfield(history, 'u') || ~isfield(history, 'sourceId') || ...
        isa(history.t, 'function_handle') || isa(history.u, 'function_handle')
    error('PFCS:MHEPropagate:SteerHistory', ...
        'A numeric recorded steer history with provenance is required.');
end
t = history.t(:); u = history.u(:);
if isempty(t) || numel(t) ~= numel(u) || any(~isfinite(t)) || ...
        any(~isfinite(u)) || any(diff(t) <= 0)
    error('PFCS:MHEPropagate:SteerHistory', ...
        'Steer history must be finite, nonempty and strictly ordered.');
end
if tStart < t(1) - 1e-12
    error('PFCS:MHEPropagate:SteerUnderrun', ...
        'The requested interval begins before the first recorded command.');
end
allowed = ["COMMAND_LOG_APPLIED_ZOH", "DECLARED_SYNTHETIC_PROFILE", ...
    "STEER_MEASUREMENT_CAUSAL_ZOH"];
if ~any(string(history.sourceId) == allowed)
    error('PFCS:MHEPropagate:SteerSource', ...
        'The steer history source is not an allowed non-Truth source.');
end
end

function u = commandAt(history, t)
k = find(history.t(:) <= t + 1e-12, 1, 'last');
if isempty(k)
    error('PFCS:MHEPropagate:SteerUnderrun', ...
        'No applied command exists at the requested time.');
end
u = history.u(k);
end
