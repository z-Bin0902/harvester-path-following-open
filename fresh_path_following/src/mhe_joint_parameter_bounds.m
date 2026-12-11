function [lower,upper] = mhe_joint_parameter_bounds(cfg,publishedRho,dt)
%MHE_JOINT_PARAMETER_BOUNDS Empirical bounds intersected with an opt-in rate box.
% rho=(theta-theta0)./abs(theta0); rates are normalized rho units per second.
% The arrival mean/covariance and the objective are deliberately untouched.
lower=cfg.runtime.parameterLower;
upper=cfg.runtime.parameterUpper;
if ~isfield(cfg.runtime,'parameterRateLimitPerS') || ...
        isempty(cfg.runtime.parameterRateLimitPerS)
    return
end
rate=cfg.runtime.parameterRateLimitPerS;
if ~isnumeric(rate) || ~isreal(rate) || numel(rate)~=4 || ...
        any(~isfinite(rate(:))) || any(rate(:)<0)
    error('PFCS:JointMHE:ParameterRate','Rate limits must be four finite nonnegative values.');
end
if ~isnumeric(dt) || ~isreal(dt) || ~isscalar(dt) || ~isfinite(dt) || dt<=0
    error('PFCS:JointMHE:ParameterRateTime','The rate interval must be finite and positive.');
end
if ~isnumeric(publishedRho) || ~isreal(publishedRho) || numel(publishedRho)~=4 || ...
        any(~isfinite(publishedRho(:)))
    error('PFCS:JointMHE:ParameterRateAnchor','The published rho must have four finite values.');
end
rho=publishedRho(:); rate=rate(:);
if any(rho<lower-cfg.runtime.constraintTolerance) || ...
        any(rho>upper+cfg.runtime.constraintTolerance)
    error('PFCS:JointMHE:ParameterRateAnchor','Published rho is outside the empirical bounds.');
end
lower=max(lower,rho-rate*dt);
upper=min(upper,rho+rate*dt);
if any(lower>upper)
    error('PFCS:JointMHE:ParameterRateIntersection','The parameter bound intersection is empty.');
end
end
