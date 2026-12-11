function load = plant_unknown_load_schedule(s, PU)
%PLANT_UNKNOWN_LOAD_SCHEDULE PU quasi-static 7 kg/m harvest loading (D9).
%
%   load = PLANT_UNKNOWN_LOAD_SCHEDULE(s, PU)
%
% s : travelled distance [m] (>= 0) along the declared 7 kg/m loading
% schedule. Returns the resulting total mass, CG position, inertia about
% the current CG (parallel-axis from the chassis box and the payload cell)
% and the static axle loads per wheel.
%
% Gate G05 D9: the schedule semantics match Plant-Known's 7 kg/m loading
% (same physical meaning, independent code and parameter namespace).
%
% Local ASSUMED_UNVALIDATED constants (registered for later parameter
% hardening; they do NOT edit plant_unknown_params):
%   payload_cg_height_m = 2.20  grain-tank CG above ground [m]; chassis CG
%                                is 1.70 m, the tank floor is taken about
%                                0.5 m above it.

validateInputs(s, PU);

g = PU.environment.gravity_m_s2;
chassis = PU.mass.chassis_kg;
capacity = PU.mass.grain_capacity_kg;
rate = PU.mass.loading_rate_kg_per_m;
xChassis = PU.mass.chassis_cg_from_rear_axle_m;
hChassis = PU.mass.chassis_cg_height_m;
xPayload = PU.mass.payload_cg_from_rear_axle_m;
hPayload = 2.20;   % ASSUMED_UNVALIDATED, see header
payloadInertiaPerMass = PU.inertia.payload_inertia_per_mass_m2;
wheelbase = PU.geometry.wheelbase_m;

payload = min(rate * s, capacity);
totalMass = chassis + payload;
xcg = (chassis * xChassis + payload * xPayload) / totalMass;
hcg = (chassis * hChassis + payload * hPayload) / totalMass;

% Full inertia tensor about the current CG in locked frame G01 (x forward,
% y left, z up). The chassis box and payload cell have principal tensors at
% their own centres. Their different longitudinal AND vertical stations
% make the combined vehicle's Ixz nonzero whenever payload is present.
chassisInertia = diag([PU.inertia.ixx_kg_m2, ...
    PU.inertia.iyy_kg_m2, PU.inertia.izz_kg_m2]);
payloadInertia = payload * payloadInertiaPerMass * eye(3);
chassisOffset = [xChassis - xcg; 0; hChassis - hcg];
payloadOffset = [xPayload - xcg; 0; hPayload - hcg];
inertiaG01 = chassisInertia + ...
    parallelAxisPointMass(chassis, chassisOffset) + payloadInertia + ...
    parallelAxisPointMass(payload, payloadOffset);
inertiaG01 = 0.5 * (inertiaG01 + inertiaG01.');

totalWeight = totalMass * g;
frontAxleLoad = totalWeight * xcg / wheelbase;
rearAxleLoad = totalWeight - frontAxleLoad;

load.s = s;
load.payload_kg = payload;
load.total_mass_kg = totalMass;
load.cg_from_rear_m = xcg;
load.cg_height_m = hcg;
load.inertia_g01_kg_m2 = inertiaG01;
load.ixx_kg_m2 = inertiaG01(1, 1);
load.iyy_kg_m2 = inertiaG01(2, 2);
load.izz_kg_m2 = inertiaG01(3, 3);
load.ixz_g01_kg_m2 = inertiaG01(1, 3);
load.ixz_kg_m2 = inertiaG01(1, 3);
load.total_weight_n = totalWeight;
load.front_axle_load_n = frontAxleLoad;
load.rear_axle_load_n = rearAxleLoad;
load.front_load_per_wheel_n = 0.5 * frontAxleLoad;
load.rear_load_per_wheel_n = 0.5 * rearAxleLoad;
end

function inertia = parallelAxisPointMass(mass, offset)
inertia = mass * ((offset.' * offset) * eye(3) - offset * offset.');
end

function validateInputs(s, PU)
if ~isnumeric(s) || ~isreal(s) || ~isscalar(s) || ~isfinite(s) || s < 0
    error('PFCS:PlantUnknownLoadSchedule:Station', ...
        's must be a finite nonnegative scalar distance in metres.');
end
if ~isstruct(PU) || ~isscalar(PU) || ~isfield(PU, 'mass') || ...
        ~isfield(PU, 'inertia') || ~isfield(PU, 'geometry') || ...
        ~isfield(PU, 'environment')
    error('PFCS:PlantUnknownLoadSchedule:Params', ...
        'PU must provide mass, inertia, geometry and environment blocks.');
end
requiredMass = {'chassis_kg', 'grain_capacity_kg', ...
    'loading_rate_kg_per_m', 'chassis_cg_from_rear_axle_m', ...
    'chassis_cg_height_m', 'payload_cg_from_rear_axle_m'};
for k = 1:numel(requiredMass)
    if ~isfield(PU.mass, requiredMass{k})
        error('PFCS:PlantUnknownLoadSchedule:Params', ...
            'PU.mass.%s is required.', requiredMass{k});
    end
end
if ~isfield(PU.inertia, 'payload_inertia_per_mass_m2') || ...
        ~isfield(PU.inertia, 'ixx_kg_m2') || ...
        ~isfield(PU.inertia, 'iyy_kg_m2') || ...
        ~isfield(PU.inertia, 'izz_kg_m2')
    error('PFCS:PlantUnknownLoadSchedule:Params', ...
        'PU.inertia must provide the box inertias and payload inertia per mass.');
end
if ~isfield(PU.geometry, 'wheelbase_m') || ~isfield(PU.environment, 'gravity_m_s2')
    error('PFCS:PlantUnknownLoadSchedule:Params', ...
        'PU.geometry.wheelbase_m and PU.environment.gravity_m_s2 are required.');
end
end
