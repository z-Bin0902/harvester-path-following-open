function truth = plant_unknown_truth_layer(x, PU)
%PLANT_UNKNOWN_TRUTH_LAYER PU physical truth -> common-subset Truth layer.
%
%   truth = PLANT_UNKNOWN_TRUTH_LAYER(x, PU)
%
% x is the PU open-loop core state produced by the U2 modules:
%   [X; Y; psi; vx; vy; r; delta; deltaDot; omegaFL; omegaFR; omegaRL;
%    omegaRR; valid; cgFromRear]
% The layer maps it to (a) the common-subset Truth fields that the shared
% Sensor contract reads (positions 1:6, delta=7, omega(4)=9:12, ax/ay=29:30,
% cgFromRear=40 of the 43-channel layout), re-declaring the kinematics and
% measurement-point geometry independently, and (b) the PU-only extension
% channels carried as Analysis-only fields.
%
% The lever arm and measurement-point facts are RE-DECLARED here from the
% same physical record (G07 semantics, PU implementation), never imported
% from Plant-Known or from sensor_config.
%
% truth.common.x         : 40-element common-subset column vector laid out
%                          exactly as sensor_sfun reads it
%                          [X;Y;psi;vx;vy;r;delta;deltaDot;omega(4);...
%                           ax;ay;valid;residual;iterations;cgFromRear]
% truth.pu_only          : PU-only Analysis channels (roll/pitch omitted
%                          until the VDB model exists; placeholders NaN)
% truth.cg_from_rear_m   : from the load schedule result passed in x(15)
% truth.valid            : U2 validity gate outcome

validateInputs(x, PU);

% ----- Re-declared geometry (same machine, independent namespace) -----
antennaX = 3.2;      % GNSS output point at cab centre, 3.2 m ahead of rear
antennaY = 0.0;      % on the centreline
xRef = 1.40;         % structural reference station for vx/vy

X = x(1); Y = x(2); psi = x(3);
vx = x(4); vy = x(5); r = x(6);
delta = x(7); deltaDot = x(8);
omega = x(9:12);
ax = -r * vy;             % planar kinematic accelerations (PU core)
ay = r * vx;
valid = x(13) > 0.5;      % from plant_unknown_validity
residual = 0.0;           % PU core is explicit, no implicit closure
iterations = 0.0;
cgFromRear = x(14);       % from plant_unknown_load_schedule

truth.common = [X; Y; psi; vx; vy; r; delta; deltaDot; omega; ax; ay; ...
    valid; residual; iterations; cgFromRear];
truth.cg_from_rear_m = cgFromRear;
truth.antenna_output_point_m = [antennaX; antennaY];
truth.vxvy_station_m = xRef;
truth.valid = valid;

% PU-only Analysis channels. Roll/pitch and wheel verticals are NaN
% placeholders until the VDB model exists; the fields themselves are part of
% the declared Truth schema so the Analysis layer has a stable contract.
truth.pu_only.roll_rad = NaN;
truth.pu_only.pitch_rad = NaN;
truth.pu_only.z_body_m = NaN;
truth.pu_only.wheel_vertical_m = nan(4, 1);
truth.pu_only.wheel_vertical_dot_m_s = nan(4, 1);
end

function validateInputs(x, PU)
if ~isnumeric(x) || ~isreal(x) || numel(x) ~= 14 || ...
        any(~isfinite(x(1:12)))
    error('PFCS:PlantUnknownTruth:State', ...
        ['x must be a finite real 14-vector ' ...
         '[X;Y;psi;vx;vy;r;delta;deltaDot;omega(4);valid;cgFromRear].']);
end
if ~isstruct(PU) || ~isscalar(PU)
    error('PFCS:PlantUnknownTruth:Params', ...
        'PU must be a scalar plant_unknown_params struct.');
end
end
