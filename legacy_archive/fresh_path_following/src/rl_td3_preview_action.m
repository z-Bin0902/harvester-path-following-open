function [u, a] = rl_td3_preview_action(request, previousU, cfg)
%RL_TD3_PREVIEW_ACTION Preserve requested action separately from applied u.
validateattributes(request, {'numeric'}, {'real','finite','scalar'});
validateattributes(previousU, {'numeric'}, {'real','finite','scalar'});
a = min(max(double(request), -1), 1);
u = min(max(previousU + cfg.action_step_rad * a, ...
    cfg.action_lower_rad), cfg.action_upper_rad);
end
