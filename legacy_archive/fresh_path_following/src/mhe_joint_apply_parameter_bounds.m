function cfg = mhe_joint_apply_parameter_bounds(cfg,bounds)
%MHE_JOINT_APPLY_PARAMETER_BOUNDS Explicit opt-in narrowing of normalized rho.
% Empty keeps the current configuration exactly. Columns are [lower upper].
% The nominal initialization rho=0 must remain feasible. This changes only
% the parameter box shared by MHE optimization and MPC input validation.
if ~isnumeric(bounds) || ~isreal(bounds) || (~isempty(bounds) && ~isequal(size(bounds),[4,2])) || ...
        any(~isfinite(bounds(:)))
    error('PFCS:JointMHE:ParameterBounds', ...
        'Bounds must be a finite real 4-by-2 [lower upper] matrix.');
end
if isempty(bounds)
    return
end
lower=bounds(:,1); upper=bounds(:,2);
if any(lower>=upper) || any(lower>0) || any(upper<0) || ...
        any(lower<cfg.runtime.parameterLower) || any(upper>cfg.runtime.parameterUpper)
    error('PFCS:JointMHE:ParameterBounds', ...
        'Bounds must narrow the current box, have positive widths, and contain nominal rho=0.');
end
cfg.runtime.parameterLower=lower;
cfg.runtime.parameterUpper=upper;
end
