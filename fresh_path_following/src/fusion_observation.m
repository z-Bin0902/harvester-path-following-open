function [observation,nextFilter,detail] = fusion_observation(xi,theta,history,filter,cfg)
%FUSION_OBSERVATION Paper obs10 from already selected causal MHE feedback.
% xi=[ey;ePsi;vy;r] in the estimator's model reference coordinates.
% history contains the previous two ACTUALLY SENT target commands in radians.
% This kernel does not decode a bus or select a fallback MHE estimate.
validateattributes(xi,{'double'},{'real','finite','vector','numel',4});
validateattributes(theta,{'double'},{'real','finite','vector','numel',4});
validateattributes(history,{'double'},{'real','finite','vector','numel',2});
assert(all(abs(history) <= cfg.command_max_rad+1e-12), ...
    'PFCS:Fusion:History','Command history must contain admissible applied commands.');
xi = xi(:); theta = theta(:); history = history(:);
normalized = (theta-cfg.theta_center)./cfg.theta_scale;
if isempty(filter)
    nextFilter = normalized;
else
    validateattributes(filter,{'double'},{'real','finite','vector','numel',4});
    if cfg.theta_filter_tau_s == 0
        beta = 1;
    else
        beta = -expm1(-cfg.Ts/cfg.theta_filter_tau_s);
    end
    nextFilter = filter(:)+beta*(normalized-filter(:));
end
observation = [xi./cfg.state_scale;nextFilter;history/cfg.history_scale_rad];
assert(all(isfinite(observation)), 'PFCS:Fusion:Observation', ...
    'Normalization produced a nonfinite observation.');
detail = struct('state_for_mpc',xi,'theta_for_mpc',theta, ...
    'theta_normalized_unfiltered',normalized,'theta_normalized_for_rl',nextFilter, ...
    'applied_command_history_rad',history);
end
