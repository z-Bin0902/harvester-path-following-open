function value = sensor_measurement_model(truth, scfg, channelName)
%SENSOR_MEASUREMENT_MODEL Exact (noise-free) physical measurement (G07).
%
% Maps the true rigid-body state to the physical quantity each sensor
% observes, BEFORE noise, quantization and delay. Planar (G01 axes).
%
% truth fields (all at the true CG unless stated):
%   X, Y, psi      inertial CG position and heading
%   vx, vy, r      body velocities and yaw rate
%   ax, ay         body planar accelerations (for the logged IMU channels)
%   delta          true rear-steer angle
%   omegaMot       true drive-motor speed [rad/s]
%   cgFromRear     true CG station from the rear axle [m] (Truth-side
%                  knowledge; the sensor hardware location is structural)
%
% Channels:
%   "gnss"  [X_a; Y_a; psi; VX; VY] at the configured cab-centre output
%           point (USER: lever arm pre-configured to 3.2 m ahead of the
%           rear axle, centreline). Dual-antenna heading is a direct psi
%           measurement. Ground velocity is the inertial velocity of that
%           structural point.
%   "imu"   [r; ax; ay]
%   "steer" steerGainApplied * delta (the +9% gain per profile)
%   "motor" omegaMot

switch string(channelName)
    case "gnss"
        dxA = scfg.antennaX - truth.cgFromRear;   % antenna offset from CG
        cpsi = cos(truth.psi);
        spsi = sin(truth.psi);
        Xa = truth.X + dxA * cpsi - scfg.antennaY * spsi;
        Ya = truth.Y + dxA * spsi + scfg.antennaY * cpsi;
        % Rigid-body velocity at the antenna point, then to inertial axes.
        vxA = truth.vx - truth.r * scfg.antennaY;
        vyA = truth.vy + truth.r * dxA;
        VX = vxA * cpsi - vyA * spsi;
        VY = vxA * spsi + vyA * cpsi;
        value = [Xa; Ya; truth.psi; VX; VY];
    case "imu"
        value = [truth.r; truth.ax; truth.ay];
    case "steer"
        value = scfg.steerGainApplied * truth.delta;
    case "motor"
        value = truth.omegaMot;
    otherwise
        error('PFCS:G07SensorModel:Channel', ...
            'Unknown sensor channel "%s".', string(channelName));
end
end
