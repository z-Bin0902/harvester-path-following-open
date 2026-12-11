function out = plant_unknown_speed_loop(vx, xi, vxRef, PU, dt)
%PLANT_UNKNOWN_SPEED_LOOP Independent PU low-level longitudinal speed loop.
%
%   out = PLANT_UNKNOWN_SPEED_LOOP(vx, xi, vxRef, PU, dt)
%
% PI speed controller with back-calculation anti-windup (G05 D7). The gains
% come from plant_unknown_params.speed_loop and are derived from the PU OWN
% equivalent mass; no implementation code is shared with Plant-Known's
% speedPI. The output is the front wheel-end torque (D6), saturated to the
% declared drive envelope.
%
% State: xi (1) = PI integral state with back-calculation anti-windup.
%
% out.torque_nm       : saturated front wheel-end torque [N.m]
% out.unsat_torque_nm : pre-saturation PI output [N.m]
% out.xi_new          : next integral state
% out.saturated       : true when the torque envelope is active
%
% Local ASSUMED_UNVALIDATED constants (registered for later parameter
% hardening; they do NOT edit plant_unknown_params):
%   back-calculation time constant = PU.speed_loop.design_time_constant_s;
%   integral clamp = +/-1.0e3 N.m.s.

validateInputs(vx, xi, vxRef, PU, dt);

kp = PU.speed_loop.kp;
ki = PU.speed_loop.ki;
torqueMax = PU.drive.max_traction_torque_nm;
torqueMin = PU.drive.max_braking_torque_nm;
backCalcTime = PU.speed_loop.design_time_constant_s;   % anti-windup constant
integratorLimit = 1.0e3;   % ASSUMED_UNVALIDATED integral clamp

err = vxRef - vx;
u = kp * err + ki * xi;
uSat = clampValue(u, torqueMin, torqueMax);
saturated = abs(uSat - u) > 1.0e-12 * max(1, abs(u));

% Back-calculation anti-windup: when the torque saturates, the integrator
% is wound back at rate (u - uSat)/backCalcTime instead of integrating the
% raw error forever. With u > uSat (top saturation) the correction is
% negative and the integral unwinds; with u < uSat (bottom saturation) it
% winds the other way.
xiDot = err - (u - uSat) / backCalcTime;
xiNew = clampValue(xi + xiDot * dt, -integratorLimit, integratorLimit);

out.torque_nm = uSat;
out.unsat_torque_nm = u;
out.xi_new = xiNew;
out.saturated = saturated;
end

function validateInputs(vx, xi, vxRef, PU, dt)
if ~isnumeric(vx) || ~isreal(vx) || ~isscalar(vx) || ~isfinite(vx)
    error('PFCS:PlantUnknownSpeedLoop:Speed', ...
        'vx must be a finite real scalar.');
end
if ~isnumeric(xi) || ~isreal(xi) || ~isscalar(xi) || ~isfinite(xi)
    error('PFCS:PlantUnknownSpeedLoop:Integral', ...
        'xi must be a finite real scalar.');
end
if ~isnumeric(vxRef) || ~isreal(vxRef) || ~isscalar(vxRef) || ...
        ~isfinite(vxRef) || vxRef < 0
    error('PFCS:PlantUnknownSpeedLoop:Reference', ...
        'vxRef must be a finite nonnegative scalar.');
end
if ~isstruct(PU) || ~isscalar(PU) || ~isfield(PU, 'speed_loop') || ...
        ~isfield(PU, 'drive')
    error('PFCS:PlantUnknownSpeedLoop:Params', ...
        'PU must provide speed_loop and drive blocks.');
end
requiredSpeed = {'kp', 'ki', 'design_time_constant_s'};
for k = 1:numel(requiredSpeed)
    if ~isfield(PU.speed_loop, requiredSpeed{k})
        error('PFCS:PlantUnknownSpeedLoop:Params', ...
            'PU.speed_loop.%s is required.', requiredSpeed{k});
    end
end
if ~isfield(PU.drive, 'max_traction_torque_nm') || ...
        ~isfield(PU.drive, 'max_braking_torque_nm')
    error('PFCS:PlantUnknownSpeedLoop:Params', ...
        'PU.drive torque limits are required.');
end
if ~isnumeric(dt) || ~isreal(dt) || ~isscalar(dt) || ~isfinite(dt) || ...
        dt <= 0
    error('PFCS:PlantUnknownSpeedLoop:Step', ...
        'dt must be a finite positive scalar.');
end
end

function value = clampValue(value, lower, upper)
value = min(max(value, lower), upper);
end
