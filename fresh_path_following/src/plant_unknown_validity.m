function [valid, reasons] = plant_unknown_validity(states, wheelLoads, ...
    slipAngles, PU)
%PLANT_UNKNOWN_VALIDITY PU operating-domain validity gate (G05 section 7).
%
%   [valid, reasons] = PLANT_UNKNOWN_VALIDITY(states, wheelLoads, ...
%       slipAngles, PU)
%
% Independent implementation of the PU validity check; no Plant-Known latch
% code is reused. A state is valid only when ALL of the following hold:
%   * every state, wheel load and slip angle is finite (NONFINITE);
%   * every wheel load is at least PU.domain.min_wheel_load_n
%     (WHEEL_LOAD);
%   * every slip-angle magnitude is within
%     PU.domain.slip_angle_valid_max_rad (SLIP_ANGLE).
%
% reasons is a string array; it is empty when valid.

if ~isstruct(PU) || ~isscalar(PU) || ~isfield(PU, 'domain')
    error('PFCS:PlantUnknownValidity:Params', ...
        'PU must be a scalar plant_unknown_params struct with a domain block.');
end
requiredDomain = {'min_wheel_load_n', 'slip_angle_valid_max_rad'};
for k = 1:numel(requiredDomain)
    if ~isfield(PU.domain, requiredDomain{k})
        error('PFCS:PlantUnknownValidity:Params', ...
            'PU.domain.%s is required.', requiredDomain{k});
    end
end

reasons = strings(0, 1);

if ~all(isfinite(states(:))) || ~all(isfinite(wheelLoads(:))) || ...
        ~all(isfinite(slipAngles(:)))
    reasons(end + 1) = "NONFINITE";
end
if any(wheelLoads(:) < PU.domain.min_wheel_load_n)
    reasons(end + 1) = "WHEEL_LOAD";
end
if any(abs(slipAngles(:)) > PU.domain.slip_angle_valid_max_rad + 1.0e-9)
    reasons(end + 1) = "SLIP_ANGLE";
end

valid = isempty(reasons);
end
