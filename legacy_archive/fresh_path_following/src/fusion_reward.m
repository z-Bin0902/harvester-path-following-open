function [reward,terms] = fusion_reward(ey,ePsi,r,vx,kappa,residual,nearBoundary,cfg)
%FUSION_REWARD Paper reward; residual is the admissible PRE-TRUST angle.
% The caller must separately declare the near-boundary criterion and the
% transition timing. This is neither TD3 loss nor an inferred action delta.
values = {ey,ePsi,r,vx,kappa,residual};
for k = 1:numel(values)
    validateattributes(values{k},{'double'},{'real','finite','scalar'});
end
assert(vx > 0, 'PFCS:Fusion:Reward','The paper model requires positive speed.');
assert(abs(residual) <= cfg.residual_max_rad+1e-12, ...
    'PFCS:Fusion:Reward','Residual exceeds its declared amplitude.');
assert(isscalar(nearBoundary) && (islogical(nearBoundary) || ...
    (isnumeric(nearBoundary) && isreal(nearBoundary) && ...
    isfinite(nearBoundary) && any(nearBoundary==[0,1]))), ...
    'PFCS:Fusion:Reward','Boundary flag must be explicitly binary.');
penalties = cfg.reward_weights.*[ey^2;ePsi^2;(r-vx*kappa)^2;residual^2];
terms = struct('lateral',-penalties(1),'heading',-penalties(2), ...
    'yaw_tracking',-penalties(3),'residual',-penalties(4), ...
    'boundary',-cfg.violation_penalty*double(nearBoundary));
reward = -sum(penalties)+terms.boundary;
assert(isfinite(reward),'PFCS:Fusion:Reward','Reward overflow.');
end
