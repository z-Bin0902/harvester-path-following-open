function [appliedAction, wasLimited] = rl_td3_limit_action( ...
        requestedAction, previousAction, cfg)
%RL_TD3_LIMIT_ACTION Apply the shared TD3 amplitude and slew-rate limits.

if iscell(requestedAction) && isscalar(requestedAction)
    requestedAction = requestedAction{1};
end
if ~isnumeric(requestedAction) || ~isreal(requestedAction) || ...
        ~isscalar(requestedAction) || ~isfinite(requestedAction)
    error('PFCS:RLTD3:ActionLimitRequested', ...
        'requestedAction must be one finite real scalar.');
end
if ~isnumeric(previousAction) || ~isreal(previousAction) || ...
        ~isscalar(previousAction) || ~isfinite(previousAction)
    error('PFCS:RLTD3:ActionLimitPrevious', ...
        'previousAction must be one finite real scalar.');
end
required = {'action_lower_rad', 'action_upper_rad', ...
    'action_rate_limit_rad_s', 'Ts'};
if ~isstruct(cfg) || ~isscalar(cfg) || ...
        ~all(isfield(cfg, required))
    error('PFCS:RLTD3:ActionLimitConfig', ...
        'cfg must declare action bounds, rate limit and sample time.');
end

lower = double(cfg.action_lower_rad);
upper = double(cfg.action_upper_rad);
rate = double(cfg.action_rate_limit_rad_s);
sampleTime = double(cfg.Ts);
if ~(isscalar(lower) && isfinite(lower) && isscalar(upper) && ...
        isfinite(upper) && lower < upper && isscalar(rate) && ...
        isfinite(rate) && rate > 0 && isscalar(sampleTime) && ...
        isfinite(sampleTime) && sampleTime > 0)
    error('PFCS:RLTD3:ActionLimitConfig', ...
        'TD3 action-limit configuration is invalid.');
end

requestedAction = double(requestedAction);
previousAction = min(max(double(previousAction), lower), upper);
amplitudeLimited = min(max(requestedAction, lower), upper);
maximumStep = rate * sampleTime;
increment = min(max(amplitudeLimited - previousAction, ...
    -maximumStep), maximumStep);
appliedAction = min(max(previousAction + increment, lower), upper);
wasLimited = appliedAction ~= requestedAction;
end
