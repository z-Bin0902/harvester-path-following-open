function out = plant_unknown_steering_actuator(x, deltaCmd, PU, dt)
%PLANT_UNKNOWN_STEERING_ACTUATOR Independent PU rear-steer actuator (U2 core).
%
%   out = PLANT_UNKNOWN_STEERING_ACTUATOR(x, deltaCmd, PU, dt)
%
% One-step propagation of the PU steering actuator implementing the U1
% declared chain
%
%   delta_cmd -> deadband -> play/backlash -> 2nd-order actuator dynamics
%              -> rate limit (angular velocity) -> angle saturation
%              -> delta_virtual
%
% Gate G05 D5: the actuator shares the identified physical parameters and
% semantics with Plant-Known but is an INDEPENDENT implementation; it
% contains no reference to any plant_known_* file. It follows the U1 state
% accounting: 2nd-order actuator (2 states) + rate-independent backlash
% memory (1 state) = 3 states.
%
% State vector x = [delta; deltaDot; playMem]
%   delta, deltaDot : continuous 2nd-order actuator states [rad], [rad/s]
%   playMem         : rate-independent backlash memory [rad]
%
% out.x                 : new state after one step of length dt
% out.delta_virtual_rad : rate-limited, saturated actuator output (virtual
%                         rear wheel angle) [rad]
% out.play_out_rad      : play operator output fed to the actuator [rad]
% out.cmd_dead_rad      : deadband-shaped command [rad]
% out.rate_limited      : true when the angular-velocity limit was active
% out.in_saturation     : true when the angle saturation clamps the state
%
% The function is a pure function (no persistent state): identical inputs
% produce identical outputs, so redundant calls never advance hidden state.

validateInputs(x, deltaCmd, PU, dt);

wn = PU.steering.natural_frequency_rad_s;
zeta = PU.steering.damping_ratio;
rateLimit = PU.steering.rate_limit_rad_s;
limit = PU.steering.virtual_wheel_limit_rad;
deadband = PU.steering.deadband_rad;
halfGap = 0.5 * PU.steering.backlash_rad;

delta = x(1);
deltaDot = x(2);
playMem = x(3);

% Deadband: a symmetric band of total width deadband around zero. Inside the
% band the command is zeroed; outside it the band is subtracted.
if abs(deltaCmd) <= 0.5 * deadband
    cmdDead = 0.0;
else
    cmdDead = deltaCmd - sign(deltaCmd) * 0.5 * deadband;
end

% Rate-independent backlash (play) operator with memory playMem. The output
% only moves when the command exits the dead zone around the remembered
% value, which is exactly the declared direction-switch hysteresis.
if cmdDead > playMem + halfGap
    playOut = cmdDead - halfGap;
elseif cmdDead < playMem - halfGap
    playOut = cmdDead + halfGap;
else
    playOut = playMem;
end

% Second-order actuator dynamics. The angular-velocity rate limit and the
% angle saturation are applied as projections, so the chain order of the U1
% declaration is preserved.
xddot = wn^2 * (playOut - delta) - 2 * zeta * wn * deltaDot;
deltaDotNew = deltaDot + xddot * dt;

rateLimited = abs(deltaDotNew) > rateLimit;
if rateLimited
    deltaDotNew = rateLimit * sign(deltaDotNew);
end

deltaNew = delta + deltaDotNew * dt;

% Angle saturation with boundary direction logic: once the state is at the
% limit, a velocity that would push it further out is zeroed.
tol = 1.0e-9;
inSaturation = false;
if deltaNew >= limit - tol && deltaDotNew > 0
    deltaDotNew = 0;
    inSaturation = true;
elseif deltaNew <= -limit + tol && deltaDotNew < 0
    deltaDotNew = 0;
    inSaturation = true;
end
deltaNew = clampValue(deltaNew, -limit, limit);
deltaDotNew = clampValue(deltaDotNew, -rateLimit, rateLimit);

out.x = [deltaNew; deltaDotNew; playOut];
out.delta_virtual_rad = deltaNew;
out.play_out_rad = playOut;
out.cmd_dead_rad = cmdDead;
out.rate_limited = rateLimited;
out.in_saturation = inSaturation;
end

function validateInputs(x, deltaCmd, PU, dt)
if ~isnumeric(x) || ~isreal(x) || numel(x) ~= 3 || any(~isfinite(x(:)))
    error('PFCS:PlantUnknownSteering:State', ...
        'x must be a finite real 3-vector [delta; deltaDot; playMem].');
end
if ~isnumeric(deltaCmd) || ~isreal(deltaCmd) || ~isscalar(deltaCmd) || ...
        ~isfinite(deltaCmd)
    error('PFCS:PlantUnknownSteering:Command', ...
        'deltaCmd must be a finite real scalar in radians.');
end
if ~isstruct(PU) || ~isscalar(PU) || ~isfield(PU, 'steering')
    error('PFCS:PlantUnknownSteering:Params', ...
        'PU must be a scalar plant_unknown_params struct with a steering block.');
end
requiredSteering = {'natural_frequency_rad_s', 'damping_ratio', ...
    'rate_limit_rad_s', 'virtual_wheel_limit_rad', 'deadband_rad', ...
    'backlash_rad'};
for k = 1:numel(requiredSteering)
    if ~isfield(PU.steering, requiredSteering{k})
        error('PFCS:PlantUnknownSteering:Params', ...
            'PU.steering.%s is required.', requiredSteering{k});
    end
end
if ~isnumeric(dt) || ~isreal(dt) || ~isscalar(dt) || ~isfinite(dt) || ...
        dt <= 0
    error('PFCS:PlantUnknownSteering:Step', ...
        'dt must be a finite positive scalar.');
end
end

function value = clampValue(value, lower, upper)
value = min(max(value, lower), upper);
end
