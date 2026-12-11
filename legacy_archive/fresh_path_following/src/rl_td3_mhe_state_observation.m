function [observation,used] = rl_td3_mhe_state_observation(raw,estimate,cfg,mheCfg)
%RL_TD3_MHE_STATE_OBSERVATION Change four state slots, preserving Actor semantics.
% MHE vy refers to its nominal CG. RL vy refers to the fixed sensor reference.
% Parameters, process residuals, progress and curvature are NOT Actor inputs.
validateattributes(raw,{'numeric'},{'real','finite','size',[12 1]});
validateattributes(estimate,{'numeric'},{'real','size',[15 1]});
assert(estimate(1)==4101,'PFCS:RLMHE:Schema','Unexpected joint-MHE schema.');
observation=raw;
used=estimate(2)>.5 && estimate(14)>.5 && all(isfinite(estimate(3:6)));
if used
    vy=estimate(5)-mheCfg.velocityLever*estimate(6);
    observation([1 2 4 5])=[estimate(3)/cfg.scale.ey_m; ...
        estimate(4)/cfg.scale.epsi_rad;vy/cfg.scale.vy_m_s; ...
        estimate(6)/cfg.scale.yaw_rate_rad_s];
end
end
