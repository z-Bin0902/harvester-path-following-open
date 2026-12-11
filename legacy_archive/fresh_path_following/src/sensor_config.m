function scfg = sensor_config(profileName)
%SENSOR_CONFIG Declared Sensor (G07) channels, error models and profiles.
%
% Hardware facts marked USER were provided/confirmed by the user on
% 2026-07-24 for G07: dual-antenna RTK with the receiver lever arm
% pre-configured so its output pose lands at the cab centre (3.2 m ahead of
% the rear axle, on the centreline); a 6-axis IMU (yaw gyro used;
% accelerometers logged for G09); a rear-steer angle sensor with 0.01 deg
% resolution (USER 2026-07-27, superseding the earlier 0.1 deg) and the
% +9% gain identified in G04 (baseline profiles apply
% the identified calibration equally to both control chains, and the
% uncalibrated case is a G11 mismatch scenario); no rear wheel-speed
% sensors; the front wheel speed is NOT available (exact reduction ratio
% unknown) but the drive-motor speed IS available (nominal 40:1 ratio is
% UNVALIDATED). Noise, delay and quantization are typical values
% registered as UNVALIDATED (user-approved 2026-07-24); the measured
% steering resolution is a USER fact.
%
% Rate re-scope (user decision 2026-08-22): ALL acquisition channels and
% the synchronizer run uniformly at 5 Hz (was: GNSS 10 Hz USER, IMU/steer/
% motor at typical UNVALIDATED rates). With every channel at the sync rate,
% the SENS-MULTIRATE profile degenerates to the DELAYED profile plus raw
% stream exposure; this is recorded and is not silently hidden.
%
% Profiles (EXPERIMENT_MATRIX section 7):
%   SENS-IDEAL-SYNC  exact channels, no noise/quant/delay, unit steer gain
%   SENS-NOISY-SYNC  noise + quantization, no delay (baseline)
%   SENS-DELAYED     noise + quantization + per-channel delays
%   SENS-MULTIRATE   as DELAYED, and the raw streams are exposed to the
%                    MHE history (otherwise MHE history is limited to the
%                    5 Hz synchronized snapshots; with all channels at 5 Hz
%                    since 2026-08-22 this profile differs from DELAYED
%                    only by the raw-stream exposure)

if nargin < 1 || isempty(profileName)
    profileName = "SENS-NOISY-SYNC";
end
profileName = string(profileName);

scfg.meta.gate = "G07";
scfg.meta.parameter_source = ...
    "USER_CONFIRMED_G07_2026_07_24;TYPICAL_UNVALIDATED_NOISE_DELAY_RATES";
scfg.meta.conclusion_allowed = false;
scfg.profile = profileName;

% Geometry (rear-axle x=0 frame, G01 body axes). The control-point offset
% is taken from the G06 single source so the two gates cannot diverge.
refCfg = reference_config();
scfg.antennaX = 3.2;    % USER: receiver output at cab centre [m]
scfg.antennaY = 0.0;    % USER: on the centreline [m]
scfg.xRef = 1.40;       % USER-accepted structural reference point for
                        % vx/vy (nominal empty CG station) [m]
scfg.controlPointOffset = refCfg.controlPointX - scfg.antennaX;  % 0.8 m
scfg.Tsync = refCfg.Ts; % synchronizer tick = G06/controller 5 Hz [s]

% Identified steering-sensor gain (G04, measured 2025-10-30): the sensor
% reads 9% high. Baseline profiles apply this gain in the measurement AND
% hand the identified calibration 1/gain to both chains equally.
scfg.steerGainTrue = 1.09;

% Drive-motor speed channel: the exact reduction ratio is unknown (USER);
% the nominal value is registered for downstream use and is UNVALIDATED.
scfg.motorRatioNominal = 40.0;   % UNVALIDATED nominal motor:wheel ratio

% Per-channel declarations. sigma entries are per value component.
% gnss values: [X_a, Y_a, psi, VX, VY] (pose + heading + inertial ground
%              velocity at the configured cab-centre output point)
% imu values:  [r, ax, ay] (yaw gyro + planar accelerometers, logged)
% steer values:[delta_m] (raw, gain applied per profile)
% motor values:[omega_motor]
chan = struct('name', {}, 'dim', {}, 'rate', {}, 'delay', {}, ...
    'sigma', {}, 'quant', {}, 'critical', {});
chan(1) = struct('name', "gnss", 'dim', 5, 'rate', 5.0, ...    % USER 5 Hz (2026-08-22)
    'delay', 0.08, ...                                % UNVALIDATED typical
    'sigma', [0.015; 0.015; deg2rad(0.15); 0.03; 0.03], ...  % UNVALIDATED
    'quant', zeros(5, 1), 'critical', true);
chan(2) = struct('name', "imu", 'dim', 3, 'rate', 5.0, ...     % 5 Hz uniform (2026-08-22)
    'delay', 0.01, ...                                % UNVALIDATED typical
    'sigma', [deg2rad(0.2); 0.05; 0.05], ...          % UNVALIDATED typical
    'quant', zeros(3, 1), 'critical', true);
chan(3) = struct('name', "steer", 'dim', 1, 'rate', 5.0, ...   % 5 Hz uniform (2026-08-22)
    'delay', 0.01, ...                                % UNVALIDATED typical
    'sigma', deg2rad(0.05), ...                       % UNVALIDATED typical
    'quant', deg2rad(0.01), 'critical', true);        % USER 0.01 deg
chan(4) = struct('name', "motor", 'dim', 1, 'rate', 5.0, ...   % 5 Hz uniform (2026-08-22)
    'delay', 0.01, ...                                % UNVALIDATED typical
    'sigma', 0.5, ...                                 % UNVALIDATED typical
    'quant', 0, 'critical', false);
scfg.channels = chan;

% Latest-valid age threshold per channel (algorithmic constant).
for i = 1:numel(scfg.channels)
    scfg.channels(i).ageMax = 2.0 / scfg.channels(i).rate + ...
        scfg.channels(i).delay;
end

switch profileName
    case "SENS-IDEAL-SYNC"
        scfg.applyNoise = false;
        scfg.applyQuant = false;
        scfg.applyDelay = false;
        scfg.steerGainApplied = 1.0;
        scfg.steerCalibApplied = 1.0;
        scfg.multirate = false;
    case "SENS-NOISY-SYNC"
        scfg.applyNoise = true;
        scfg.applyQuant = true;
        scfg.applyDelay = false;
        scfg.steerGainApplied = scfg.steerGainTrue;
        scfg.steerCalibApplied = scfg.steerGainTrue;
        scfg.multirate = false;
    case "SENS-DELAYED"
        scfg.applyNoise = true;
        scfg.applyQuant = true;
        scfg.applyDelay = true;
        scfg.steerGainApplied = scfg.steerGainTrue;
        scfg.steerCalibApplied = scfg.steerGainTrue;
        scfg.multirate = false;
    case "SENS-MULTIRATE"
        scfg.applyNoise = true;
        scfg.applyQuant = true;
        scfg.applyDelay = true;
        scfg.steerGainApplied = scfg.steerGainTrue;
        scfg.steerCalibApplied = scfg.steerGainTrue;
        scfg.multirate = true;
    otherwise
        error('PFCS:G07SensorConfig:Profile', ...
            'Unknown sensor profile "%s".', profileName);
end

if ~scfg.applyDelay
    for i = 1:numel(scfg.channels)
        scfg.channels(i).delay = 0;
        scfg.channels(i).ageMax = 2.0 / scfg.channels(i).rate;
    end
end
end
