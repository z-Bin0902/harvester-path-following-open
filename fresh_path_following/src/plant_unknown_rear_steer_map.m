function out = plant_unknown_rear_steer_map(deltaVirtual, PU)
%PLANT_UNKNOWN_REAR_STEER_MAP Virtual rear wheel angle to left/right angles.
%
% Gate: G05, decision D5a. Independent implementation; shares no code with
% Plant-Known, only the G01 sign convention and the G04 measured limits.
%
%   out = PLANT_UNKNOWN_REAR_STEER_MAP(deltaVirtual, PU)
%
% deltaVirtual : virtual (bicycle) rear wheel angle [rad], already produced
%                by the rear-steer actuator, i.e. this map is kinematics
%                only and applies no dynamics, rate limit or deadband.
% PU           : plant_unknown_params struct.
%
% Sign convention (G01, LOCKED): a positive rear wheel angle turns the wheel
% towards +y (vehicle left), and for a rear-steered vehicle a positive rear
% angle produces a NEGATIVE yaw curvature, i.e. delta_r > 0 turns the
% machine RIGHT. This function does not re-derive that convention; it only
% preserves it, and verify_plant_unknown_implementation asserts it.
%
% Ackermann for a rear-steered axle: the instantaneous centre lies on the
% extended FRONT axle line, at a signed lateral distance R_ic from the
% vehicle centreline, where
%
%       R_ic = L / tan(delta_virtual)
%
% with L the wheelbase. The inner rear wheel must turn more than the virtual
% wheel and the outer rear wheel less:
%
%       delta_inner = atan( L / (|R_ic| - t_r/2) )
%       delta_outer = atan( L / (|R_ic| + t_r/2) )
%
% Which physical wheel is inner depends on the sign of delta_virtual. The
% 2026-07-25 erratum recorded a measured left-rear angle of +/-36.3 deg
% while the virtual wheel limit is 33 deg; that inner-wheel overshoot is a
% direct consequence of this geometry and is expected, not a fault.

validateInputs(deltaVirtual, PU);

L = PU.geometry.wheelbase_m;
halfTrack = 0.5 * PU.geometry.track_rear_m;
straightThreshold = 1.0e-9;

out = struct();
out.delta_virtual_rad = deltaVirtual;
out.wheelbase_m = L;
out.half_track_rear_m = halfTrack;

if ~PU.steering.ackermann_enabled || abs(deltaVirtual) < straightThreshold
    out.delta_left_rad = deltaVirtual;
    out.delta_right_rad = deltaVirtual;
    out.turn_centre_lateral_offset_m = Inf;
    out.inner_wheel = "none";
    out.ackermann_applied = false;
    out.geometry_singular = false;
    return;
end

radiusToCentreline = L / tan(deltaVirtual);
absRadius = abs(radiusToCentreline);

% Guard the geometric singularity: the instantaneous centre must lie outside
% the rear track, otherwise the inner-wheel angle is undefined. At the
% declared 33 deg limit the centre sits at L/tan(33 deg) = 4.54 m, far
% outside the 1.04 m half track, so this guard should never fire inside the
% declared domain. It is a fail-loud check, not a clamp.
if absRadius <= halfTrack + straightThreshold
    error('PFCS:PlantUnknownRearSteerMap:Singular', ...
        ['The Ackermann instantaneous centre falls inside the rear ' ...
         'track (|R| = %.6g m, half track = %.6g m); the rear steer ' ...
         'angle %.6g rad is outside the declared geometric domain.'], ...
        absRadius, halfTrack, deltaVirtual);
end

innerMagnitude = atan(L / (absRadius - halfTrack));
outerMagnitude = atan(L / (absRadius + halfTrack));
turnSign = sign(deltaVirtual);

% A positive virtual rear angle turns the machine right, so the machine's
% right-hand side is the inside of the turn and the RIGHT rear wheel is the
% inner wheel. The angles keep the sign of the virtual angle.
if turnSign > 0
    out.delta_right_rad = turnSign * innerMagnitude;
    out.delta_left_rad = turnSign * outerMagnitude;
    out.inner_wheel = "right";
else
    out.delta_left_rad = turnSign * innerMagnitude;
    out.delta_right_rad = turnSign * outerMagnitude;
    out.inner_wheel = "left";
end

out.turn_centre_lateral_offset_m = radiusToCentreline;
out.ackermann_applied = true;
out.geometry_singular = false;
end

function validateInputs(deltaVirtual, PU)
if ~isnumeric(deltaVirtual) || ~isreal(deltaVirtual) || ...
        ~isscalar(deltaVirtual) || ~isfinite(deltaVirtual)
    error('PFCS:PlantUnknownRearSteerMap:Angle', ...
        'deltaVirtual must be a finite real scalar in radians.');
end
if ~isstruct(PU) || ~isscalar(PU) || ~isfield(PU, 'geometry') || ...
        ~isfield(PU, 'steering')
    error('PFCS:PlantUnknownRearSteerMap:Params', ...
        'PU must be a scalar plant_unknown_params struct.');
end
if ~isfield(PU.geometry, 'wheelbase_m') || ...
        ~isfield(PU.geometry, 'track_rear_m')
    error('PFCS:PlantUnknownRearSteerMap:Geometry', ...
        'PU.geometry must provide wheelbase_m and track_rear_m.');
end
if PU.geometry.wheelbase_m <= 0 || PU.geometry.track_rear_m <= 0
    error('PFCS:PlantUnknownRearSteerMap:GeometrySign', ...
        'Wheelbase and rear track must be strictly positive.');
end
end
