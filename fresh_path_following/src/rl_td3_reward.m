function [reward, isDone, reason] = rl_td3_reward(observation, refOut, ...
        enabled, action, previousAction, cfg)
%RL_TD3_REWARD Evaluate one causal TD3 reward and termination decision.

if ~isnumeric(observation) || ~isreal(observation) || ...
        numel(observation) ~= cfg.observation_dimension || ...
        any(~isfinite(observation(:)))
    error('PFCS:RLTD3:RewardObservation', ...
        'observation must be a finite declared TD3 observation vector.');
end
if ~isscalar(action) || ~isreal(action) || ~isfinite(action) || ...
        ~isscalar(previousAction) || ~isreal(previousAction) || ...
        ~isfinite(previousAction)
    error('PFCS:RLTD3:RewardAction', ...
        'action and previousAction must be finite real scalars.');
end

if ~enabled
    reward = 0.0;
    isDone = false;
    reason = "SENSOR_WARMUP";
    return;
end
if refOut.refValid <= 0.5
    reward = -cfg.reward.reference_invalid_penalty;
    isDone = true;
    reason = "REFERENCE_INVALID";
    return;
end

trackingCost = cfg.reward.ey * observation(1)^2 + ...
    cfg.reward.epsi * observation(2)^2 + ...
    cfg.reward.vy * observation(4)^2 + ...
    cfg.reward.yaw_rate * observation(5)^2;
controlCost = cfg.reward.action * ...
    (action / cfg.action_upper_rad)^2 + ...
    cfg.reward.action_rate * ...
    ((action - previousAction) / ...
    (cfg.action_rate_limit_rad_s * cfg.Ts))^2;
reward = cfg.reward.alive - trackingCost - controlCost;
if refOut.pathEnd
    reward = reward + cfg.reward.completion_bonus;
    isDone = true;
    reason = "PATH_COMPLETE";
else
    isDone = false;
    reason = "RUNNING";
end
end
