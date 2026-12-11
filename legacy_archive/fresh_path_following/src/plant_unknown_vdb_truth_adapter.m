function [truth43, puOnly] = plant_unknown_vdb_truth_adapter(sample, load, PU)
%PLANT_UNKNOWN_VDB_TRUTH_ADAPTER Map one VDB sample to the public Truth43.
%
%   [truth43, puOnly] = PLANT_UNKNOWN_VDB_TRUTH_ADAPTER(sample, load, PU)
%
% Required sample fields are the builder's G01 BODY_CG outputs
% xe/euler/vb/pqr,
% delta_virtual, omega_wheels, fx_wheels, fy_wheels and fz_wheels plus the
% explicitly derived delta_dot, BODY_CG ax/ay, angular acceleration and
% validity flag.  Wheel-vector
% inputs use the VDB order [FR,FL,RR,RL].  LOAD is produced by
% plant_unknown_load_schedule.  This adapter performs only the rigid-point
% shift from BODY_CG to TOTAL_VEHICLE_CG; the builder alone owns the
% MathWorks SAE-to-G01 frame conversion.  The returned Truth43 uses the
% public order [FL,FR,RL,RR].  PU-only motion and force fields are returned
% separately and are marked Analysis-only.
%
% Unavailable Plant-Known-specific diagnostics remain NaN; they are never
% invented.  Every Truth43 field actually read by sensor_sfun is required
% to be finite before this function returns.

schema = plant_unknown_public_interface_schema();
validateInputs(sample, load, PU);

reorder = schema.wheels.vdb_to_truth43;
omega = columnFour(sample.omega_wheels, 'omega_wheels');
fx = columnFour(sample.fx_wheels, 'fx_wheels');
fy = columnFour(sample.fy_wheels, 'fy_wheels');
fz = columnFour(sample.fz_wheels, 'fz_wheels');

xe = columnThree(sample.xe, 'xe');
euler = columnThree(sample.euler, 'euler');
vb = columnThree(sample.vb, 'vb');
pqr = columnThree(sample.pqr, 'pqr');
alphaBody = columnThree(sample.angular_acceleration_body_rad_s2, ...
    'angular_acceleration_body_rad_s2');
body = plant_unknown_body_mass_properties(load, PU);
validateBodyReference(sample, body);
rhoBody = [load.cg_from_rear_m - body.cg_from_rear_m; 0; ...
    load.cg_height_m - body.cg_height_m];
aBody = [scalarFinite(sample.ax, 'ax'); ...
    scalarFinite(sample.ay, 'ay'); 0];
total = shiftBodyCgToTotalCg(xe, euler, vb, pqr, aBody, ...
    alphaBody, rhoBody);

truth43 = nan(schema.truth43.width, 1);
truth43(1:8) = [total.position_e_m(1); total.position_e_m(2); ...
    euler(3); total.velocity_b_m_s(1); total.velocity_b_m_s(2); pqr(3); ...
    scalarFinite(sample.delta_virtual, 'delta_virtual'); ...
    scalarFinite(sample.delta_dot, 'delta_dot')];
truth43(9:12) = omega(reorder);
truth43(17:20) = fz(reorder);
truth43(21:24) = fx(reorder);
truth43(25:28) = fy(reorder);
truth43(29:30) = total.acceleration_b_m_s2(1:2);
truth43(31) = double(logicalScalar(sample.valid, 'valid'));

if isfield(sample, 'axl_trq_front')
    % The public VDB port is the per-front-wheel HalfTorque signal.
    truth43(36) = 2 * scalarFinite(sample.axl_trq_front, ...
        'axl_trq_front');
end
truth43(38:43) = [load.total_mass_kg; ...
    PU.geometry.wheelbase_m - load.cg_from_rear_m; ...
    load.cg_from_rear_m; load.cg_height_m; load.izz_kg_m2; ...
    load.payload_kg];

required = schema.truth43.sensor_read_indices;
if any(~isfinite(truth43(required)))
    error('PFCS:PlantUnknownTruthAdapter:SensorField', ...
        'Every Truth43 field consumed by Sensor must be finite.');
end

puOnly.schema_version = schema.analysis.schema_version;
puOnly.truth_only = true;
puOnly.controller_visible = false;
puOnly.roll_rad = euler(1);
puOnly.pitch_rad = euler(2);
puOnly.z_body_m = xe(3);
puOnly.vb_m_s = vb;
puOnly.pqr_rad_s = pqr;
puOnly.state_reference_point = "BODY_CG";
puOnly.state_reference_x_from_rear_m = body.cg_from_rear_m;
puOnly.state_reference_height_m = body.cg_height_m;
puOnly.total_cg_offset_body_g01_m = rhoBody;
puOnly.wheel_order = schema.wheels.vdb_order;
puOnly.omega_vdb_order_rad_s = omega;
puOnly.fx_vdb_order_n = fx;
puOnly.fy_vdb_order_n = fy;
puOnly.fz_vdb_order_n = fz;
puOnly.delta_left_rad = optionalFinite(sample, 'delta_rl');
puOnly.delta_right_rad = optionalFinite(sample, 'delta_rr');
end

function validateInputs(sample, load, PU)
if ~isstruct(sample) || ~isscalar(sample)
    error('PFCS:PlantUnknownTruthAdapter:Sample', ...
        'sample must be a scalar structure.');
end
requiredSample = {'xe', 'euler', 'vb', 'pqr', 'delta_virtual', ...
    'delta_dot', 'omega_wheels', 'fx_wheels', 'fy_wheels', ...
    'fz_wheels', 'ax', 'ay', 'angular_acceleration_body_rad_s2', ...
    'valid'};
for k = 1:numel(requiredSample)
    if ~isfield(sample, requiredSample{k})
        error('PFCS:PlantUnknownTruthAdapter:SampleField', ...
            'sample.%s is required.', requiredSample{k});
    end
end

if ~isstruct(load) || ~isscalar(load)
    error('PFCS:PlantUnknownTruthAdapter:Load', ...
        'load must be a scalar plant_unknown_load_schedule structure.');
end
requiredLoad = {'total_mass_kg', 'cg_from_rear_m', 'cg_height_m', ...
    'izz_kg_m2', 'payload_kg'};
for k = 1:numel(requiredLoad)
    name = requiredLoad{k};
    if ~isfield(load, name) || ~isnumeric(load.(name)) || ...
            ~isscalar(load.(name)) || ~isfinite(load.(name))
        error('PFCS:PlantUnknownTruthAdapter:LoadField', ...
            'load.%s must be a finite numeric scalar.', name);
    end
end
if ~isstruct(PU) || ~isscalar(PU) || ~isfield(PU, 'geometry') || ...
        ~isfield(PU.geometry, 'wheelbase_m') || ...
        ~isfinite(PU.geometry.wheelbase_m) || ...
        load.cg_from_rear_m < 0 || ...
        load.cg_from_rear_m > PU.geometry.wheelbase_m
    error('PFCS:PlantUnknownTruthAdapter:Params', ...
        'PU geometry and load CG must define a valid wheelbase interval.');
end
end

function validateBodyReference(sample, body)
requiredBody = {'cg_from_rear_m', 'cg_height_m'};
for k = 1:numel(requiredBody)
    name = requiredBody{k};
    if ~isfield(body, name) || ~isnumeric(body.(name)) || ...
            ~isscalar(body.(name)) || ~isfinite(body.(name))
        error('PFCS:PlantUnknownTruthAdapter:BodyReference', ...
            'Body mass properties must provide finite scalar %s.', name);
    end
end
requiredSample = {'state_reference_x_from_rear_m', ...
    'state_reference_height_m'};
for k = 1:numel(requiredSample)
    if ~isfield(sample, requiredSample{k})
        error('PFCS:PlantUnknownTruthAdapter:BodyReference', ...
            'sample.%s is required for the BODY_CG reference.', ...
            requiredSample{k});
    end
end
statedX = scalarFinite(sample.state_reference_x_from_rear_m, ...
    'state_reference_x_from_rear_m');
statedZ = scalarFinite(sample.state_reference_height_m, ...
    'state_reference_height_m');
tolX = 1e-12 * max(1, abs(body.cg_from_rear_m));
tolZ = 1e-12 * max(1, abs(body.cg_height_m));
if abs(statedX - body.cg_from_rear_m) > tolX || ...
        abs(statedZ - body.cg_height_m) > tolZ
    error('PFCS:PlantUnknownTruthAdapter:BodyReferenceMismatch', ...
        'The sample reference point does not match the body CG.');
end
end

function total = shiftBodyCgToTotalCg(positionBody, euler, velocityBody, ...
        omegaBody, accelerationBody, alphaBody, rhoBody)
rotationEarthFromBody = eulerZyxDcm(euler);
total.position_e_m = positionBody + rotationEarthFromBody * rhoBody;
total.velocity_b_m_s = velocityBody + cross(omegaBody, rhoBody);
total.acceleration_b_m_s2 = accelerationBody + ...
    cross(alphaBody, rhoBody) + ...
    cross(omegaBody, cross(omegaBody, rhoBody));
end

function rotation = eulerZyxDcm(euler)
phi = euler(1);
theta = euler(2);
psi = euler(3);
cp = cos(phi); sp = sin(phi);
ct = cos(theta); st = sin(theta);
cs = cos(psi); ss = sin(psi);
rotation = [ ...
    cs * ct, cs * st * sp - ss * cp, cs * st * cp + ss * sp; ...
    ss * ct, ss * st * sp + cs * cp, ss * st * cp - cs * sp; ...
    -st, ct * sp, ct * cp];
end

function value = scalarFinite(value, name)
if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ...
        ~isfinite(value)
    error('PFCS:PlantUnknownTruthAdapter:SampleValue', ...
        'sample.%s must be a finite real scalar.', name);
end
value = double(value);
end

function value = logicalScalar(value, name)
if ~(islogical(value) || isnumeric(value)) || ~isreal(value) || ...
        ~isscalar(value) || ~isfinite(double(value)) || ...
        ~ismember(double(value), [0, 1])
    error('PFCS:PlantUnknownTruthAdapter:SampleValue', ...
        'sample.%s must be a scalar logical value.', name);
end
value = logical(value);
end

function value = columnThree(value, name)
if ~isnumeric(value) || ~isreal(value) || numel(value) ~= 3 || ...
        any(~isfinite(value(:)))
    error('PFCS:PlantUnknownTruthAdapter:SampleValue', ...
        'sample.%s must be a finite real three-vector.', name);
end
value = double(value(:));
end

function value = columnFour(value, name)
if ~isnumeric(value) || ~isreal(value) || numel(value) ~= 4 || ...
        any(~isfinite(value(:)))
    error('PFCS:PlantUnknownTruthAdapter:SampleValue', ...
        'sample.%s must be a finite real four-vector.', name);
end
value = double(value(:));
end

function value = optionalFinite(sample, name)
value = NaN;
if isfield(sample, name)
    value = scalarFinite(sample.(name), name);
end
end
