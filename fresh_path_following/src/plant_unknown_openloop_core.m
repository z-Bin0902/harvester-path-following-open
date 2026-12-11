function log = plant_unknown_openloop_core(PU, opts)
%PLANT_UNKNOWN_OPENLOOP_CORE PU open-loop core (U3 measurement-chain smoke).
%
%   log = PLANT_UNKNOWN_OPENLOOP_CORE(PU, opts)
%
% Short open-loop propagation that exercises the U2 core modules end to end
% and produces the PU Truth log consumed by the independent measurement
% chain:
%
%   steering actuator (step command) -> Ackermann map
%   speed loop (vxRef) -> front wheel-end torque -> longitudinal balance
%   kinematic rear-steer bicycle body (G01 sign) -> X/Y/psi/vx/vy/r
%   load schedule -> cgFromRear -> truth layer -> common-subset Truth
%
% The body is a SMOKE kinematic bicycle (r = -vx*tan(delta)/L, vy = -r*lr);
% it exists solely to exercise the measurement chain causally. It is NOT the
% VDB 14DOF body, which remains a separate U3 sub-step, and it must not be
% quoted as vehicle dynamics acceptance (that is U4's scope).
%
% opts fields:
%   dt             core step [s] (must divide every channel period; 1e-3)
%   duration       horizon [s]
%   vxRef          longitudinal setpoint [m/s]
%   steerStepRad   rear-steer step amplitude [rad]
%   steerStepTime  time of the step [s]
%   loadStation    travelled-distance station for the load schedule [m]
%
% log.t        : n x 1 time
% log.common   : n x 14 truth-layer input rows
%                [X;Y;psi;vx;vy;r;delta;deltaDot;omega(4);valid;cgFromRear]
% log.valid    : n x 1 validity trace
% log.delta_virtual_rad : n x 1 actuator output
% log.ackermann.delta_left_rad / delta_right_rad : n x 1

validateOptions(PU, opts);

dt = opts.dt;
duration = opts.duration;
vxRef = opts.vxRef;
steerStep = opts.steerStepRad;
steerTime = opts.steerStepTime;
loadStation = opts.loadStation;

n = round(duration / dt) + 1;
t = (0:(n - 1)).' * dt;

% ----- Initial state -----------------------------------------------------
vx0 = 0.0;
L = PU.geometry.wheelbase_m;

X = 0; Y = 0; psi = 0;
vx = vx0;
delta = 0; deltaDot = 0;
playMem = 0;
xi = 0;
latched = false;

log.t = t;
log.common = zeros(n, 14);
log.valid = false(n, 1);
log.delta_virtual_rad = zeros(n, 1);
log.ackermann.delta_left_rad = zeros(n, 1);
log.ackermann.delta_right_rad = zeros(n, 1);

loadPrev = plant_unknown_load_schedule(loadStation, PU);
m = loadPrev.total_mass_kg;
cg = loadPrev.cg_from_rear_m;
radius = PU.geometry.wheel_radius_front_m;
rollResistance = m * PU.environment.gravity_m_s2 * ...
    PU.tyre_longitudinal.rolling_resistance_coefficient;

for k = 1:n
    % Steering actuator (step command).
    cmd = 0;
    if t(k) >= steerTime
        cmd = steerStep;
    end
    steerOut = plant_unknown_steering_actuator( ...
        [delta; deltaDot; playMem], cmd, PU, dt);
    delta = steerOut.x(1);
    deltaDot = steerOut.x(2);
    playMem = steerOut.x(3);

    % Ackermann map (kinematics only).
    ack = plant_unknown_rear_steer_map(delta, PU);

    % Speed loop -> front wheel-end torque -> longitudinal balance.
    speedOut = plant_unknown_speed_loop(vx, xi, vxRef, PU, dt);
    xi = speedOut.xi_new;
    dvx = (speedOut.torque_nm / radius - rollResistance) / m;
    vx = vx + dvx * dt;
    vx = max(vx, 0);

    % Kinematic rear-steer bicycle body (G01 sign: delta>0 -> right turn).
    r = -vx * tan(delta) / L;
    vy = -r * cg;
    psi = psi + r * dt;
    X = X + (vx * cos(psi) - vy * sin(psi)) * dt;
    Y = Y + (vx * sin(psi) + vy * cos(psi)) * dt;

    % Wheels roll without slip in the smoke body.
    omega = vx / radius * ones(4, 1);

    % Validity gate + fail latch.
    [validNow, ~] = plant_unknown_validity( ...
        [X; Y; psi; vx; vy; r; delta; deltaDot; omega], ...
        [loadPrev.front_load_per_wheel_n; loadPrev.front_load_per_wheel_n; ...
         loadPrev.rear_load_per_wheel_n; loadPrev.rear_load_per_wheel_n], ...
        zeros(4, 1), PU);
    latched = plant_unknown_fault_latch(validNow, latched);
    valid = ~latched;

    % Truth-layer input row (14 elements).
    common = [X; Y; psi; vx; vy; r; delta; deltaDot; omega; ...
        valid; cg];

    log.common(k, :) = common(:).';
    log.valid(k) = valid;
    log.delta_virtual_rad(k) = delta;
    log.ackermann.delta_left_rad(k) = ack.delta_left_rad;
    log.ackermann.delta_right_rad(k) = ack.delta_right_rad;
end
end

function validateOptions(PU, opts)
if ~isstruct(PU) || ~isscalar(PU)
    error('PFCS:PlantUnknownOpenLoop:Params', ...
        'PU must be a scalar plant_unknown_params struct.');
end
required = {'dt', 'duration', 'vxRef', 'steerStepRad', 'steerStepTime', ...
    'loadStation'};
for k = 1:numel(required)
    if ~isfield(opts, required{k})
        error('PFCS:PlantUnknownOpenLoop:Options', ...
            'opts.%s is required.', required{k});
    end
end
if ~isnumeric(opts.dt) || ~isscalar(opts.dt) || ~isfinite(opts.dt) || ...
        opts.dt <= 0
    error('PFCS:PlantUnknownOpenLoop:Options', ...
        'opts.dt must be a finite positive scalar.');
end
if ~isnumeric(opts.duration) || ~isscalar(opts.duration) || ...
        ~isfinite(opts.duration) || opts.duration <= 0
    error('PFCS:PlantUnknownOpenLoop:Options', ...
        'opts.duration must be a finite positive scalar.');
end
if ~isnumeric(opts.vxRef) || ~isscalar(opts.vxRef) || ~isfinite(opts.vxRef) ...
        || opts.vxRef < 0
    error('PFCS:PlantUnknownOpenLoop:Options', ...
        'opts.vxRef must be a finite nonnegative scalar.');
end
% Every channel period must be an integer multiple of dt so the sample
% times fall exactly on the core grid (no interpolation error).
dt = opts.dt;
for rate = [10.0, 100.0, 50.0]
    period = 1 / rate;
    if abs(period / dt - round(period / dt)) > 1e-9
        error('PFCS:PlantUnknownOpenLoop:Options', ...
            'opts.dt must divide every sensor channel period.');
    end
end
end
