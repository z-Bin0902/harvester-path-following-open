function value = plant_unknown_measurement_model(puTruth, scfg, channelName)
%PLANT_UNKNOWN_MEASUREMENT_MODEL PU exact (noise-free) measurement model.
%
%   value = PLANT_UNKNOWN_MEASUREMENT_MODEL(puTruth, scfg, channelName)
%
% PU-side independent implementation of the G07 measurement semantics
% (G05 section 6: "PU 侧的传感器代码必须独立实现"). Same physical facts,
% re-declared in the PU namespace, never imported from sensor_measurement_model
% or Plant-Known.
%
% puTruth : scalar struct from plant_unknown_truth_layer; truth.common is the
%           18-element compact common-subset vector
%           [X;Y;psi;vx;vy;r;delta;deltaDot;omega(4);ax;ay;valid;residual;
%            iterations;cgFromRear].
% scfg    : shared sensor_config (hardware specification, allowed external
%           protocol); only rate/delay/sigma/quant geometry and the steer
%           gain are read.
%
% Channels (identical semantics to G07):
%   "gnss"  [X_a; Y_a; psi; VX; VY] at the cab-centre output point, 3.2 m
%           ahead of the rear axle, centreline (re-declared PU geometry).
%   "imu"   [r; ax; ay]
%   "steer" steerGainApplied * delta  (+9% gain per profile)
%   "motor" nominal 40:1 ratio * mean(front wheel speed)

validateInputs(puTruth, scfg, channelName);

% Re-declared measurement-point geometry (same machine, PU namespace).
antennaX = 3.2;
antennaY = 0.0;
motorRatioNominal = 40.0;   % G04 identified drive ratio, PU re-declaration

common = puTruth.common;
X = common(1); Y = common(2); psi = common(3);
vx = common(4); vy = common(5); r = common(6);
delta = common(7);
omegaFront = [common(9); common(10)];
ax = common(13); ay = common(14);
cgFromRear = common(18);

switch string(channelName)
    case "gnss"
        dxA = antennaX - cgFromRear;
        cpsi = cos(psi);
        spsi = sin(psi);
        Xa = X + dxA * cpsi - antennaY * spsi;
        Ya = Y + dxA * spsi + antennaY * cpsi;
        vxA = vx - r * antennaY;
        vyA = vy + r * dxA;
        VX = vxA * cpsi - vyA * spsi;
        VY = vxA * spsi + vyA * cpsi;
        value = [Xa; Ya; psi; VX; VY];
    case "imu"
        value = [r; ax; ay];
    case "steer"
        value = scfg.steerGainApplied * delta;
    case "motor"
        value = motorRatioNominal * 0.5 * (omegaFront(1) + omegaFront(2));
    otherwise
        error('PFCS:PlantUnknownMeasurement:Channel', ...
            'Unknown sensor channel "%s".', string(channelName));
end
end

function validateInputs(puTruth, scfg, channelName)
if ~isstruct(puTruth) || ~isscalar(puTruth) || ~isfield(puTruth, 'common') ...
        || ~isnumeric(puTruth.common) || numel(puTruth.common) < 18
    error('PFCS:PlantUnknownMeasurement:Truth', ...
        ['puTruth must be a plant_unknown_truth_layer struct with an ' ...
         '18-entry common vector.']);
end
if ~isstruct(scfg) || ~isscalar(scfg) || ~isfield(scfg, 'channels') || ...
        ~isfield(scfg, 'steerGainApplied')
    error('PFCS:PlantUnknownMeasurement:Config', ...
        'scfg must be a sensor_config struct.');
end
if ~(ischar(channelName) && isrow(channelName)) && ...
        ~(isstring(channelName) && isscalar(channelName))
    error('PFCS:PlantUnknownMeasurement:ChannelName', ...
        'channelName must be a text scalar.');
end
end
