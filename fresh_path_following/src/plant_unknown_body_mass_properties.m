function body = plant_unknown_body_mass_properties(loadState, PU)
%PLANT_UNKNOWN_BODY_MASS_PROPERTIES Split PU total mass into body + wheels.
%
%   body = PLANT_UNKNOWN_BODY_MASS_PROPERTIES(PU)
%   body = PLANT_UNKNOWN_BODY_MASS_PROPERTIES(loadState, PU)
%
% The Vehicle Body 6DOF block represents the frame/sprung body, while the
% four Combined Slip Wheel 2DOF blocks already carry their declared wheel
% masses.  This PU-local helper removes four point masses at the axle lines
% and wheel-centre heights from the load-schedule total, then shifts the
% remaining full inertia tensor to the resulting body CG.  It does not read
% Plant-Known code or add a mechanical state.

if nargin == 1
    PU = loadState;
    loadState = plant_unknown_load_schedule(0, PU);
elseif nargin ~= 2
    error('PFCS:PlantUnknownBodyMassProperties:Inputs', ...
        'Call with PU, or with a loadState and PU.');
end
validateInputs(loadState, PU);

wheelbase = PU.geometry.wheelbase_m;
wheelMass = [PU.axle.unsprung_mass_front_kg; ...
    PU.axle.unsprung_mass_front_kg; ...
    PU.axle.unsprung_mass_rear_kg; ...
    PU.axle.unsprung_mass_rear_kg];
wheelX = [wheelbase; wheelbase; 0; 0];
wheelY = [-PU.geometry.track_front_m / 2; ...
    +PU.geometry.track_front_m / 2; ...
    -PU.geometry.track_rear_m / 2; ...
    +PU.geometry.track_rear_m / 2];
wheelZ = [PU.geometry.wheel_radius_front_m; ...
    PU.geometry.wheel_radius_front_m; ...
    PU.geometry.wheel_radius_rear_m; ...
    PU.geometry.wheel_radius_rear_m];

totalMass = loadState.total_mass_kg;
bodyMass = totalMass - sum(wheelMass);
if ~(isfinite(bodyMass) && bodyMass > 0)
    error('PFCS:PlantUnknownBodyMassProperties:BodyMass', ...
        'The total mass must exceed the four declared wheel masses.');
end

totalX = loadState.cg_from_rear_m;
totalZ = loadState.cg_height_m;
bodyX = (totalMass * totalX - sum(wheelMass .* wheelX)) / bodyMass;
bodyZ = (totalMass * totalZ - sum(wheelMass .* wheelZ)) / bodyMass;
if bodyX < 0 || bodyX > wheelbase || bodyZ <= 0
    error('PFCS:PlantUnknownBodyMassProperties:BodyCg', ...
        'The derived body CG lies outside the declared physical domain.');
end

% All vectors below use the locked project frame G01: x forward, y left,
% z up. The load schedule's complete tensor is authoritative; the scalar
% fields are compatibility projections checked in validateInputs.
totalInertia = loadState.inertia_g01_kg_m2;
wheelPosition = [wheelX - totalX, wheelY, wheelZ - totalZ];
wheelInertiaAtTotal = zeros(3);
for k = 1:4
    r = wheelPosition(k, :).';
    wheelInertiaAtTotal = wheelInertiaAtTotal + wheelMass(k) * ...
        ((r.' * r) * eye(3) - r * r.');
end
bodyOffsetFromTotal = [bodyX - totalX; 0; bodyZ - totalZ];
bodyShiftAtTotal = bodyMass * ...
    ((bodyOffsetFromTotal.' * bodyOffsetFromTotal) * eye(3) - ...
    bodyOffsetFromTotal * bodyOffsetFromTotal.');
bodyInertia = totalInertia - wheelInertiaAtTotal - bodyShiftAtTotal;
bodyInertia = 0.5 * (bodyInertia + bodyInertia.');
if any(eig(bodyInertia) <= 0)
    error('PFCS:PlantUnknownBodyMassProperties:Inertia', ...
        'The derived body inertia tensor must be positive definite.');
end

reconstructedMass = bodyMass + sum(wheelMass);
reconstructedXMoment = bodyMass * bodyX + sum(wheelMass .* wheelX);
reconstructedZMoment = bodyMass * bodyZ + sum(wheelMass .* wheelZ);
reconstructedInertia = bodyInertia + bodyShiftAtTotal + ...
    wheelInertiaAtTotal;

body.schema_version = "PFCS_PLANT_UNKNOWN_BODY_MASS_PROPERTIES_V2";
body.mass_kg = bodyMass;
body.cg_from_rear_m = bodyX;
body.lf_m = wheelbase - bodyX;
body.cg_height_m = bodyZ;
body.inertia_g01_kg_m2 = bodyInertia;
body.ixx_kg_m2 = bodyInertia(1, 1);
body.iyy_kg_m2 = bodyInertia(2, 2);
body.izz_kg_m2 = bodyInertia(3, 3);
body.ixz_g01_kg_m2 = bodyInertia(1, 3);
body.body_cg_offset_from_total_g01_m = bodyOffsetFromTotal;
body.body_to_total_cg_g01_m = -bodyOffsetFromTotal;
body.wheel_mass_assumption = ...
    "FOUR_POINT_MASSES_AT_AXLE_LINES_AND_WHEEL_CENTRE_HEIGHTS";
body.reconstruction.mass_residual_kg = reconstructedMass - totalMass;
body.reconstruction.cg_x_first_moment_residual_kg_m = ...
    reconstructedXMoment - totalMass * totalX;
body.reconstruction.cg_z_first_moment_residual_kg_m = ...
    reconstructedZMoment - totalMass * totalZ;
body.reconstruction.inertia_residual_kg_m2 = ...
    reconstructedInertia - totalInertia;
body.reconstruction.inertia_max_abs_residual_kg_m2 = ...
    max(abs(body.reconstruction.inertia_residual_kg_m2), [], 'all');
end

function validateInputs(loadState, PU)
if ~isstruct(loadState) || ~isscalar(loadState) || ...
        ~isstruct(PU) || ~isscalar(PU)
    error('PFCS:PlantUnknownBodyMassProperties:Inputs', ...
        'loadState and PU must be scalar structures.');
end
requiredLoad = {'total_mass_kg', 'cg_from_rear_m', 'cg_height_m', ...
    'ixx_kg_m2', 'iyy_kg_m2', 'izz_kg_m2'};
for k = 1:numel(requiredLoad)
    name = requiredLoad{k};
    if ~isfield(loadState, name)
        error('PFCS:PlantUnknownBodyMassProperties:LoadState', ...
            'loadState.%s is required.', name);
    end
    value = loadState.(name);
    if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ...
            ~isfinite(value)
        error('PFCS:PlantUnknownBodyMassProperties:LoadState', ...
            'loadState.%s must be a finite real scalar.', name);
    end
end
if ~isfield(loadState, 'inertia_g01_kg_m2') || ...
        ~isnumeric(loadState.inertia_g01_kg_m2) || ...
        ~isreal(loadState.inertia_g01_kg_m2) || ...
        ~isequal(size(loadState.inertia_g01_kg_m2), [3, 3]) || ...
        any(~isfinite(loadState.inertia_g01_kg_m2), 'all')
    error('PFCS:PlantUnknownBodyMassProperties:LoadState', ...
        'loadState.inertia_g01_kg_m2 must be a finite real 3-by-3 tensor.');
end
totalInertia = loadState.inertia_g01_kg_m2;
scale = max(1, max(abs(totalInertia), [], 'all'));
tensorTolerance = 64 * eps(scale);
if max(abs(totalInertia - totalInertia.'), [], 'all') > tensorTolerance || ...
        any(eig(0.5 * (totalInertia + totalInertia.')) <= 0)
    error('PFCS:PlantUnknownBodyMassProperties:LoadState', ...
        'loadState.inertia_g01_kg_m2 must be symmetric positive definite.');
end
compatibility = [loadState.ixx_kg_m2, loadState.iyy_kg_m2, ...
    loadState.izz_kg_m2];
if max(abs(compatibility - diag(totalInertia).')) > tensorTolerance
    error('PFCS:PlantUnknownBodyMassProperties:LoadState', ...
        'The scalar inertia fields must match the full G01 tensor diagonal.');
end
ixzNames = {'ixz_g01_kg_m2', 'ixz_kg_m2'};
for k = 1:numel(ixzNames)
    if isfield(loadState, ixzNames{k})
        value = loadState.(ixzNames{k});
        if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ...
                ~isfinite(value) || ...
                abs(value - totalInertia(1, 3)) > tensorTolerance
            error('PFCS:PlantUnknownBodyMassProperties:LoadState', ...
                'loadState.%s must match the full G01 tensor Ixz.', ...
                ixzNames{k});
        end
    end
end
requiredBlocks = {'geometry', 'axle'};
if ~all(isfield(PU, requiredBlocks))
    error('PFCS:PlantUnknownBodyMassProperties:Params', ...
        'PU must provide geometry and axle parameter blocks.');
end
requiredGeometry = {'wheelbase_m', 'track_front_m', 'track_rear_m', ...
    'wheel_radius_front_m', 'wheel_radius_rear_m'};
requiredAxle = {'unsprung_mass_front_kg', 'unsprung_mass_rear_kg'};
if ~all(isfield(PU.geometry, requiredGeometry)) || ...
        ~all(isfield(PU.axle, requiredAxle))
    error('PFCS:PlantUnknownBodyMassProperties:Params', ...
        'PU geometry/axle fields needed by the mass split are missing.');
end
end
