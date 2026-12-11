function tests = test_plant_unknown_dynamics_core
%TEST_PLANT_UNKNOWN_DYNAMICS_CORE U2 vehicle-dynamics-core unit tests.
%
% Pure-MATLAB regressions for the U2 modules (no Simulink dependency):
%   plant_unknown_steering_actuator   U1 section 5  (steering actuator)
%   plant_unknown_rear_steer_map      U1 section 6  (Ackermann, existing)
%   plant_unknown_speed_loop          U1 section 11 (longitudinal speed loop)
%   plant_unknown_load_schedule       U1 section 10 (7 kg/m load schedule)
%   plant_unknown_rear_force_routing  U1 section 10 (centre-pivot routing)
%   plant_unknown_validity/latch      G05 section 7 (validity + fail latch)
%
% Status: EXPLORATORY_NOT_OFFICIAL, conclusion_allowed=false. Passing only
% confirms the modules obey the declared U1 physical semantics; the
% PHYSICS_DERIVED_UNVALIDATED parameters remain unvalidated.

tests = functiontests(localfunctions);
end

function setupOnce(testCase)
projectRoot = fileparts(fileparts(mfilename('fullpath')));
sourceDirectory = fullfile(projectRoot, 'src');
addpath(sourceDirectory);
testCase.TestData.SourceDirectory = sourceDirectory;
testCase.TestData.PU = plant_unknown_params();
end

function teardownOnce(testCase)
rmpath(testCase.TestData.SourceDirectory);
end

% -------------------------------------------------------------------------
% Steering actuator (U1 section 5)

function testSteeringStepReachesSteadyState(testCase)
PU = testCase.TestData.PU;
x = [0; 0; 0];
cmd = 0.5;   % rad, well inside the 33 deg limit and far outside the deadband
dt = 1.0e-3;
halfGap = 0.5 * PU.steering.backlash_rad;
steadyExpected = cmd - halfGap;   % play output after the first push
maxDelta = 0;
for t = 0:dt:10
    out = plant_unknown_steering_actuator(x, cmd, PU, dt);
    x = out.x;
    maxDelta = max(maxDelta, x(1));
end
verifyEqual(testCase, x(1), steadyExpected, 'AbsTol', 1.0e-3);
overshoot = (maxDelta - steadyExpected) / steadyExpected;
% damping ratio 0.503 -> theoretical overshoot about 16 %
verifyGreaterThanOrEqual(testCase, overshoot, 0.03);
verifyLessThanOrEqual(testCase, overshoot, 0.35);
end

function testSteeringAngleSaturation(testCase)
PU = testCase.TestData.PU;
limit = PU.steering.virtual_wheel_limit_rad;
x = [0; 0; 0];
cmd = 2.0;   % rad, far beyond the 33 deg limit
dt = 1.0e-3;
for t = 0:dt:10
    out = plant_unknown_steering_actuator(x, cmd, PU, dt);
    x = out.x;
end
verifyEqual(testCase, x(1), limit, 'AbsTol', 1.0e-4);
verifyLessThanOrEqual(testCase, x(1), limit + 1.0e-9);
verifyTrue(testCase, out.in_saturation);
end

function testSteeringRateLimit(testCase)
PU = testCase.TestData.PU;
rateLimit = PU.steering.rate_limit_rad_s;
x = [0; 0; 0];
cmd = PU.steering.virtual_wheel_limit_rad;   % max step
dt = 1.0e-4;
maxRate = 0;
limitHit = false;
for t = 0:dt:5
    out = plant_unknown_steering_actuator(x, cmd, PU, dt);
    x = out.x;
    maxRate = max(maxRate, abs(x(2)));
    limitHit = limitHit || out.rate_limited;
end
verifyLessThanOrEqual(testCase, maxRate, rateLimit + 1.0e-9);
verifyTrue(testCase, limitHit);
end

function testSteeringDeadband(testCase)
PU = testCase.TestData.PU;
x = [0; 0; 0];
halfDeadband = 0.5 * PU.steering.deadband_rad;
cmd = 0.4 * halfDeadband;   % inside the deadband
dt = 1.0e-3;
for t = 0:dt:2
    out = plant_unknown_steering_actuator(x, cmd, PU, dt);
    x = out.x;
end
verifyEqual(testCase, out.cmd_dead_rad, 0.0);
verifyEqual(testCase, x(1), 0.0, 'AbsTol', 1.0e-12);
end

function testSteeringBacklashHysteresis(testCase)
PU = testCase.TestData.PU;
halfGap = 0.5 * PU.steering.backlash_rad;
x = [0; 0; 0];
dt = 1.0e-3;
cmdHigh = 0.5;
for t = 0:dt:10
    out = plant_unknown_steering_actuator(x, cmdHigh, PU, dt);
    x = out.x;
end
verifyEqual(testCase, x(1), cmdHigh - halfGap, 'AbsTol', 1.0e-3);
held = x(1);

% A command reduction smaller than the backlash gap must not move the
% actuator output (direction-switch hysteresis).
cmdSmallDrop = cmdHigh - 0.5 * halfGap;
for t = 0:dt:2
    out = plant_unknown_steering_actuator(x, cmdSmallDrop, PU, dt);
    x = out.x;
end
verifyEqual(testCase, x(1), held, 'AbsTol', 1.0e-6);

% A command reduction larger than the gap must re-engage the play operator.
cmdBigDrop = cmdHigh - 2 * halfGap;
for t = 0:dt:10
    out = plant_unknown_steering_actuator(x, cmdBigDrop, PU, dt);
    x = out.x;
end
verifyEqual(testCase, x(1), cmdBigDrop + halfGap, 'AbsTol', 1.0e-3);
end

function testSteeringIdempotent(testCase)
PU = testCase.TestData.PU;
x = [0.1; 0.05; 0.09];
cmd = 0.3;
dt = 1.0e-3;
out1 = plant_unknown_steering_actuator(x, cmd, PU, dt);
out2 = plant_unknown_steering_actuator(x, cmd, PU, dt);
verifyEqual(testCase, out1.x, out2.x);
verifyEqual(testCase, out1, out2);
end

function testSteeringSignConvention(testCase)
PU = testCase.TestData.PU;
x = [0; 0; 0];
cmd = deg2rad(5);
dt = 1.0e-3;
for t = 0:dt:5
    out = plant_unknown_steering_actuator(x, cmd, PU, dt);
    x = out.x;
end
% G01: a positive rear wheel angle turns the wheel towards +y (left) and
% steers the machine right, so the actuator output must follow the sign.
verifyGreaterThan(testCase, x(1), 0);
end

% -------------------------------------------------------------------------
% Ackermann map (U1 section 6, existing plant_unknown_rear_steer_map)

function testAckermannZeroAndMirror(testCase)
PU = testCase.TestData.PU;
zero = plant_unknown_rear_steer_map(0.0, PU);
verifyEqual(testCase, zero.delta_left_rad, 0.0);
verifyEqual(testCase, zero.delta_right_rad, 0.0);
verifyFalse(testCase, zero.ackermann_applied);

pos = plant_unknown_rear_steer_map(0.3, PU);
neg = plant_unknown_rear_steer_map(-0.3, PU);
verifyEqual(testCase, neg.delta_left_rad, -pos.delta_right_rad, 'AbsTol', 1.0e-12);
verifyEqual(testCase, neg.delta_right_rad, -pos.delta_left_rad, 'AbsTol', 1.0e-12);
end

function testAckermannInnerOuterRelation(testCase)
PU = testCase.TestData.PU;
out = plant_unknown_rear_steer_map(deg2rad(20), PU);
verifyEqual(testCase, out.inner_wheel, "right");
verifyGreaterThan(testCase, abs(out.delta_right_rad), abs(out.delta_left_rad));
verifyGreaterThan(testCase, out.delta_right_rad, out.delta_virtual_rad);
verifyLessThan(testCase, out.delta_left_rad, out.delta_virtual_rad);
end

function testAckermannSingularFailsClosed(testCase)
PU = testCase.TestData.PU;
% R_ic = L/tan(delta); the guard fires when |R| <= half track. At about
% 71 deg the centre approaches the rear track, outside the declared domain.
verifyError(testCase, @() plant_unknown_rear_steer_map(deg2rad(72), PU), ...
    'PFCS:PlantUnknownRearSteerMap:Singular');
end

% -------------------------------------------------------------------------
% Speed loop (U1 section 11 / G05 D7)

function testSpeedLoopConvergesToReference(testCase)
PU = testCase.TestData.PU;
vx = 0;
xi = 0;
vxRef = 0.8;
dt = 1.0e-3;
mEquivalent = PU.speed_loop.equivalent_mass_kg;
radius = PU.geometry.wheel_radius_front_m;
rollResistance = PU.mass.chassis_kg * PU.environment.gravity_m_s2 * ...
    PU.tyre_longitudinal.rolling_resistance_coefficient;
for t = 0:dt:100
    out = plant_unknown_speed_loop(vx, xi, vxRef, PU, dt);
    xi = out.xi_new;
    dvx = (out.torque_nm / radius - rollResistance) / mEquivalent;
    vx = vx + dvx * dt;
end
verifyEqual(testCase, vx, vxRef, 'AbsTol', 0.05);
end

function testSpeedLoopSaturationNoWindup(testCase)
PU = testCase.TestData.PU;
vx = 0;
xi = 0;
vxRef = 100.0;   % unreachable -> torque saturates
dt = 1.0e-3;
torqueMax = PU.drive.max_traction_torque_nm;
integratorLimit = 1.0e3;   % declared ASSUMED_UNVALIDATED clamp
maxAbsXi = 0;
saturatedSeen = false;
for t = 0:dt:100
    out = plant_unknown_speed_loop(vx, xi, vxRef, PU, dt);
    xi = out.xi_new;
    maxAbsXi = max(maxAbsXi, abs(xi));
    saturatedSeen = saturatedSeen || out.saturated;
    verifyLessThanOrEqual(testCase, abs(out.torque_nm), ...
        abs(torqueMax) + 1.0e-9);
end
verifyTrue(testCase, saturatedSeen);
% Back-calculation anti-windup must keep the integral state bounded by the
% declared clamp (no unbounded integrator growth under sustained saturation).
verifyLessThanOrEqual(testCase, maxAbsXi, integratorLimit + 1.0e-9);

% When the reference becomes reachable again, the saturated integral must
% wind back and the loop must recover to the new reference.
xi = min(xi, integratorLimit);
vxRef = 0.8;
for t = 0:dt:100
    out = plant_unknown_speed_loop(vx, xi, vxRef, PU, dt);
    xi = out.xi_new;
    mEquivalent = PU.speed_loop.equivalent_mass_kg;
    radius = PU.geometry.wheel_radius_front_m;
    rollResistance = PU.mass.chassis_kg * PU.environment.gravity_m_s2 * ...
        PU.tyre_longitudinal.rolling_resistance_coefficient;
    dvx = (out.torque_nm / radius - rollResistance) / mEquivalent;
    vx = vx + dvx * dt;
end
verifyEqual(testCase, vx, 0.8, 'AbsTol', 0.05);
end

function testSpeedLoopGainsFromParams(testCase)
PU = testCase.TestData.PU;
mEquivalent = PU.mass.chassis_kg + ...
    2 * PU.speed_loop.wheel_inertia_front_kg_m2 / ...
    PU.geometry.wheel_radius_front_m^2 + ...
    2 * PU.speed_loop.wheel_inertia_rear_kg_m2 / ...
    PU.geometry.wheel_radius_rear_m^2;
verifyEqual(testCase, PU.speed_loop.equivalent_mass_kg, mEquivalent, ...
    'RelTol', 1.0e-12);
verifyEqual(testCase, PU.speed_loop.kp, ...
    mEquivalent * PU.geometry.wheel_radius_front_m / ...
    PU.speed_loop.design_time_constant_s, 'RelTol', 1.0e-12);
verifyEqual(testCase, PU.speed_loop.ki, PU.speed_loop.kp / 3.0, ...
    'RelTol', 1.0e-12);
end

% -------------------------------------------------------------------------
% Load schedule (U1 section 10 / G05 D9)

function testLoadScheduleLinearThenCapacity(testCase)
PU = testCase.TestData.PU;
empty = plant_unknown_load_schedule(0.0, PU);
verifyEqual(testCase, empty.payload_kg, 0.0);
verifyEqual(testCase, empty.total_mass_kg, PU.mass.chassis_kg);

mid = plant_unknown_load_schedule(100.0, PU);
verifyEqual(testCase, mid.payload_kg, 700.0);
verifyEqual(testCase, mid.total_mass_kg, PU.mass.chassis_kg + 700.0);

full = plant_unknown_load_schedule(1000.0, PU);
verifyEqual(testCase, full.payload_kg, PU.mass.grain_capacity_kg);
verifyEqual(testCase, full.total_mass_kg, ...
    PU.mass.chassis_kg + PU.mass.grain_capacity_kg);
end

function testLoadScheduleMassAndCG(testCase)
PU = testCase.TestData.PU;
full = plant_unknown_load_schedule(1000.0, PU);
chassis = PU.mass.chassis_kg;
payload = PU.mass.grain_capacity_kg;
expectedMass = chassis + payload;
xcgExpected = (chassis * PU.mass.chassis_cg_from_rear_axle_m + ...
    payload * PU.mass.payload_cg_from_rear_axle_m) / expectedMass;
verifyEqual(testCase, full.total_mass_kg, expectedMass, 'RelTol', 1.0e-12);
verifyEqual(testCase, full.cg_from_rear_m, xcgExpected, 'RelTol', 1.0e-12);
% Loaded CG must shift towards the payload station behind the chassis CG.
verifyGreaterThan(testCase, full.cg_from_rear_m, ...
    PU.mass.chassis_cg_from_rear_axle_m);
end

function testLoadScheduleAxleLoadsSumToWeight(testCase)
PU = testCase.TestData.PU;
for s = [0, 50, 300, 1000]
    load = plant_unknown_load_schedule(s, PU);
    verifyEqual(testCase, load.front_axle_load_n + load.rear_axle_load_n, ...
        load.total_weight_n, 'RelTol', 1.0e-9);
    verifyEqual(testCase, load.front_axle_load_n, ...
        2 * load.front_load_per_wheel_n, 'RelTol', 1.0e-9);
    verifyEqual(testCase, load.rear_axle_load_n, ...
        2 * load.rear_load_per_wheel_n, 'RelTol', 1.0e-9);
end
end

function testLoadScheduleInertiaPositiveAndIncreasing(testCase)
PU = testCase.TestData.PU;
empty = plant_unknown_load_schedule(0.0, PU);
full = plant_unknown_load_schedule(1000.0, PU);
verifyEqual(testCase, empty.izz_kg_m2, PU.inertia.izz_kg_m2, 'RelTol', 1.0e-9);
for field = ["ixx_kg_m2", "iyy_kg_m2", "izz_kg_m2"]
    verifyGreaterThan(testCase, empty.(field), 0);
    verifyGreaterThan(testCase, full.(field), empty.(field));
end
end

% -------------------------------------------------------------------------
% Rear axle centre-pivot routing (U1 section 10 / G05 D3)

function testRearRoutingResultantAndZeroRollMoment(testCase)
PU = testCase.TestData.PU;
out = plant_unknown_rear_force_routing(20000.0, 18000.0, PU);
verifyEqual(testCase, out.resultant_vertical_n, 38000.0, 'RelTol', 1.0e-12);
verifyEqual(testCase, out.application_lateral_offset_m, 0.0);
verifyEqual(testCase, out.roll_moment_to_frame_nm, 0.0);
verifyEqual(testCase, out.left_fraction, 20000 / 38000, 'RelTol', 1.0e-12);
verifyEqual(testCase, out.right_fraction, 18000 / 38000, 'RelTol', 1.0e-12);
end

% -------------------------------------------------------------------------
% Validity and fail latch (G05 section 7)

function testValidityAcceptsNominal(testCase)
PU = testCase.TestData.PU;
[valid, reasons] = plant_unknown_validity(zeros(6, 1), ...
    [1e4; 1e4; 1e4; 1e4], zeros(4, 1), PU);
verifyTrue(testCase, valid);
verifyEmpty(testCase, reasons);
end

function testValidityRejectsNonfinite(testCase)
PU = testCase.TestData.PU;
[valid, reasons] = plant_unknown_validity([1; 2; nan; 4; 5; 6], ...
    [1e4; 1e4; 1e4; 1e4], zeros(4, 1), PU);
verifyFalse(testCase, valid);
verifyTrue(testCase, any(reasons == "NONFINITE"));
end

function testValidityRejectsLowWheelLoad(testCase)
PU = testCase.TestData.PU;
minLoad = PU.domain.min_wheel_load_n;
[valid, reasons] = plant_unknown_validity(zeros(6, 1), ...
    [1e4; 1e4; 0.5 * minLoad; 1e4], zeros(4, 1), PU);
verifyFalse(testCase, valid);
verifyTrue(testCase, any(reasons == "WHEEL_LOAD"));
end

function testValidityRejectsHighSlipAngle(testCase)
PU = testCase.TestData.PU;
[valid, reasons] = plant_unknown_validity(zeros(6, 1), ...
    [1e4; 1e4; 1e4; 1e4], [0.1; 0.1; 0.9; 0.1], PU);
verifyFalse(testCase, valid);
verifyTrue(testCase, any(reasons == "SLIP_ANGLE"));
end

function testFaultLatchStaysLatched(testCase)
verifyFalse(testCase, plant_unknown_fault_latch(true, false));
verifyTrue(testCase, plant_unknown_fault_latch(true, true));
% Once invalid, the latch stays on even when the domain becomes valid again.
verifyTrue(testCase, plant_unknown_fault_latch(false, false));
verifyTrue(testCase, plant_unknown_fault_latch(true, true));
end
