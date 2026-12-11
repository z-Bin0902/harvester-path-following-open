function PU = plant_unknown_params()
%PLANT_UNKNOWN_PARAMS Independent parameter namespace for Plant-Unknown.
%
% Gate: G05 (theory locked; base implementation unverified). Decisions
% D1-D12 were confirmed 2026-07-31; the D3 implementation interpretation
% was aligned with this code and confirmed 2026-08-01. Platform: Vehicle
% Dynamics Blockset 14 mechanical DOF.
%
% INDEPENDENCE CONTRACT (PROJECT_CONTRACT sections 5.2 and 5.3): this file
% must not call, read or otherwise depend on any Plant-Known implementation
% (init_pfcs18_params, plant_known_*, pfcs_mass_properties). Every shared
% physical fact below is RE-DECLARED here from the same measurement record,
% not imported. Cross-checking those re-declared values against Plant-Known
% is the job of verify_plant_unknown_implementation, which lives in the
% Analysis layer where such a comparison is allowed.
%
% Parameter classes, kept strictly separate:
%   MEASURED_2025_HARVEST_TRIAL   user-supplied measurements (G04)
%   IDENTIFIED_FROM_TEST_DATA     fitted from a real logged test (G04)
%   PHYSICS_DERIVED_UNVALIDATED   derived from physics/engineering practice
%                                 with an explicit derivation chain (G04-B)
%   SCENARIO_INPUT                supplied per scenario, not a plant constant
%
% The 14 mechanical DOF are: body 6 + four wheel blocks, each with spin 1
% and tyre/wheel vertical 1 = 8. There is no suspension block. The rear
% centre pivot is represented by force routing and adds no DOF. The rear-
% steer actuator is a further 1 DOF (2nd order) and is NOT counted in the
% 14, consistent with Plant-Known's steering-state convention.

PU = struct();

% ---------------------------------------------------------------- meta ---
PU.meta.gate = "G05";
PU.meta.plant_id = "PLANT_UNKNOWN_VDB_14DOF";
PU.meta.platform = "VehicleDynamicsBlockset";
PU.meta.decisions_confirmed = "D1-D12 2026-07-31";
PU.meta.parameter_status = "PARTIALLY_VALIDATED";
PU.meta.shares_implementation_with_plant_known = false;
PU.meta.mechanical_dof = 14;
PU.meta.rear_steer_dof = 1;
PU.meta.rear_steer_is_counted_in_mechanical_dof = false;
PU.meta.conclusion_allowed = false;

% Declared state accounting, asserted by verify_plant_unknown_implementation.
PU.meta.state_accounting.body_6dof = 12;          % 6 positions + 6 rates
PU.meta.state_accounting.wheel_spin = 4;          % omega only
PU.meta.state_accounting.front_tyre_vertical = 4; % 2 DOF, 2nd order
PU.meta.state_accounting.rear_tyre_vertical = 4;  % 2 DOF, 2nd order
PU.meta.state_accounting.steering_actuator = 3;   % 2nd order + backlash memory
PU.meta.state_accounting.speed_loop_integral = 1;
PU.meta.state_accounting.total = 28;

% Declared VDB block set. Recorded here so that the model builder and the
% audit cannot drift apart. NOTE: no suspension block appears. Vehicle
% Dynamics Blockset carries wheel vertical dynamics INSIDE the wheel block
% ("2DOF" = spin + vertical, with VERTICAL_STIFFNESS / VERTICAL_DAMPING and
% the zo / zdoto states), so the machine's tyre radial compliance is exactly
% what those four vertical DOF represent. Inserting a suspension block would
% add further DOF and break the locked 14.
PU.meta.vdb_blocks.body = "vehdynlibeom/Vehicle Body 6DOF";
PU.meta.vdb_blocks.wheel = "vehdynlibtire/Combined Slip Wheel 2DOF";
PU.meta.vdb_blocks.suspension = "NONE_BY_DESIGN_NO_SUSPENSION_ON_MACHINE";
PU.meta.vdb_blocks.steering = "OWN_IMPLEMENTATION_plant_unknown_rear_steer_map";

% ------------------------------------------------ shared physical facts ---
% Same machine as Plant-Known. Re-declared, never imported.
% Source: user 2025 maize harvest trial, registered under G04 2026-07-24.
PU.geometry.source = "MEASURED_2025_HARVEST_TRIAL";
PU.geometry.wheelbase_m = 2.95;
PU.geometry.track_front_m = 2.28;
PU.geometry.track_rear_m = 2.08;
PU.geometry.body_width_m = 2.50;
PU.geometry.wheel_radius_front_m = 0.60;
PU.geometry.wheel_radius_rear_m = 0.35;

PU.mass.source = "MEASURED_2025_HARVEST_TRIAL";
PU.mass.chassis_kg = 7800.0;
PU.mass.grain_capacity_kg = 2300.0;
PU.mass.chassis_cg_from_rear_axle_m = 1.40;
PU.mass.chassis_cg_height_m = 1.70;
PU.mass.payload_cg_from_rear_axle_m = 2.10;
PU.mass.loading_rate_kg_per_m = 7.0;   % D9: PU implements the same schedule

PU.drive.source = "MEASURED_2025_HARVEST_TRIAL";
PU.drive.applied_at = "FRONT_WHEEL_HUBS";   % D6: direct wheel-end torque
PU.drive.max_traction_torque_nm = 15200.0;  % 380 N.m x 40:1
PU.drive.max_braking_torque_nm = -14000.0;  % 350 N.m x 40:1

% Rear-steer actuator. D5b: parameters and physical semantics are shared
% because this is the SAME physical hardware; the implementation code is
% independent. Source: G04 identification from the 2025-10-30 PID steering
% test (desired -> left rear wheel), plus the 2026-07-25 erratum.
PU.steering.source = "IDENTIFIED_FROM_TEST_DATA";
PU.steering.natural_frequency_rad_s = 2.671;
PU.steering.damping_ratio = 0.503;
PU.steering.virtual_wheel_limit_rad = deg2rad(33.0);
PU.steering.rate_limit_rad_s = deg2rad(16.0);
PU.steering.deadband_rad = deg2rad(0.10);
PU.steering.backlash_rad = deg2rad(0.25);
PU.steering.ackermann_enabled = true;

% ------------------------------------- PHYSICS_DERIVED_UNVALIDATED block --
% Every entry below carries its derivation chain. None of these is a
% measurement, and none may be quoted as a validated vehicle property.

% Static axle split from the re-declared geometry, used only as the
% reference load for the derivations that follow.
lr = PU.mass.chassis_cg_from_rear_axle_m;
L = PU.geometry.wheelbase_m;
lf = L - lr;
g = 9.80665;
frontAxleMass = PU.mass.chassis_kg * lr / L;
rearAxleMass = PU.mass.chassis_kg * lf / L;
PU.reference_load.source = "PHYSICS_DERIVED_UNVALIDATED";
PU.reference_load.lf_m = lf;
PU.reference_load.lr_m = lr;
PU.reference_load.front_axle_mass_kg = frontAxleMass;
PU.reference_load.rear_axle_mass_kg = rearAxleMass;
PU.reference_load.fz0_front_n = 0.5 * frontAxleMass * g;
PU.reference_load.fz0_rear_n = 0.5 * rearAxleMass * g;

% --- Tyre radial compliance (D3: this is what carries the 4 vertical DOF).
% Derivation: the machine has no suspension. Static radial deflection of a
% large agricultural tyre at working pressure is taken as 5 % of the
% unloaded radius; radial stiffness follows as Fz0 / deflection. Damping is
% tyre hysteresis only, taken as zeta = 0.10 of the corner mode.
deflectionRatio = 0.05;
tyreDampingRatio = 0.10;
defFront = deflectionRatio * PU.geometry.wheel_radius_front_m;
defRear = deflectionRatio * PU.geometry.wheel_radius_rear_m;
kzFront = PU.reference_load.fz0_front_n / defFront;
kzRear = PU.reference_load.fz0_rear_n / defRear;
PU.tyre_vertical.source = "PHYSICS_DERIVED_UNVALIDATED";
PU.tyre_vertical.derivation = ...
    "static radial deflection = 5% of unloaded radius; zeta = 0.10";
PU.tyre_vertical.static_deflection_ratio = deflectionRatio;
PU.tyre_vertical.radial_stiffness_front_n_m = kzFront;
PU.tyre_vertical.radial_stiffness_rear_n_m = kzRear;
PU.tyre_vertical.radial_damping_front_ns_m = 2 * tyreDampingRatio * ...
    sqrt(kzFront * 0.5 * frontAxleMass);
PU.tyre_vertical.radial_damping_rear_ns_m = 2 * tyreDampingRatio * ...
    sqrt(kzRear * 0.5 * rearAxleMass);
% These values go straight into the wheel block's VERTICAL_STIFFNESS and
% VERTICAL_DAMPING. There is no separate suspension element to double count
% against, because the machine has none.
PU.tyre_vertical.enters_block_parameter = ...
    ["VERTICAL_STIFFNESS", "VERTICAL_DAMPING"];

% --- Magic Formula lateral tyre (D4).
% DELIBERATE DESIGN CHOICE, declared: the linear-range normalized cornering
% stiffness is matched to the Plant-Known nominal (4.0 / 3.2 rad^-1, inside
% the 3-6 rad^-1 public band for agricultural tyres on stubble), so that the
% Plant-Unknown holdout isolates STRUCTURAL mismatch. Parameter-level
% cornering-stiffness mismatch already has its own experiment axis
% (MIS-CA-* applied inside Plant-Known); duplicating it here would confound
% the two effects in E5 and make the holdout uninterpretable.
% Independence therefore comes from the model structure, not the value:
%   - saturation shape is Magic Formula, not Fiala;
%   - load dependence is the MF saturating form
%       K(Fz) = pKy1 * Fz0 * sin(2 * atan(Fz / (pKy2 * Fz0)))
%     instead of Plant-Known's power law (Fz/Fz0)^0.80, so the two agree at
%     the reference load and diverge away from it;
%   - combined slip is MF-internal, not a friction-ellipse rescaling;
%   - there is no separate relaxation state (Plant-Known carries alpha_e).
normalizedFront = 4.0;
normalizedRear = 3.2;
pKy2 = 2.0;
shapeGain = sin(2 * atan(1 / pKy2));   % = 0.8 for pKy2 = 2
PU.tyre_lateral.source = "PHYSICS_DERIVED_UNVALIDATED";
PU.tyre_lateral.model = "MAGIC_FORMULA";
PU.tyre_lateral.normalized_cornering_stiffness_front_per_rad = normalizedFront;
PU.tyre_lateral.normalized_cornering_stiffness_rear_per_rad = normalizedRear;
PU.tyre_lateral.public_band_per_rad = [3.0, 6.0];
PU.tyre_lateral.pKy1_front = normalizedFront / shapeGain;   % 5.0
PU.tyre_lateral.pKy1_rear = normalizedRear / shapeGain;     % 4.0
PU.tyre_lateral.pKy2 = pKy2;
PU.tyre_lateral.shape_factor_C = 1.30;
PU.tyre_lateral.curvature_factor_E = -0.50;
% Relaxation IS present in Magic Formula, but through carcass compliance
% (LONGITUDINAL_STIFFNESS / LATERAL_STIFFNESS) rather than through an
% explicit first-order lag on the slip angle as Plant-Known does with its
% alpha_e states. Structurally different, not absent.
PU.tyre_lateral.relaxation_model = "MF_CARCASS_COMPLIANCE";
PU.tyre_lateral.plant_known_relaxation_model = "EXPLICIT_FIRST_ORDER_ALPHA_E";
PU.tyre_lateral.combined_slip = "MAGIC_FORMULA_INTERNAL";

% --- Longitudinal tyre.
PU.tyre_longitudinal.source = "PHYSICS_DERIVED_UNVALIDATED";
PU.tyre_longitudinal.model = "MAGIC_FORMULA";
PU.tyre_longitudinal.peak_slip_ratio = 0.128;   % same soil band as G04-B
PU.tyre_longitudinal.rolling_resistance_coefficient = 0.07;  % stubble field

% --- Body inertia tensor.
% Plant-Known is planar and declares only Izz via a box with radius of
% gyration k_z = 1.72 m. The SAME box is used here to obtain Ixx and Iyy,
% which simply do not exist in Plant-Known and therefore cannot be mapped
% (D8). Box width is the measured 2.50 m; box length is solved so that the
% box reproduces k_z = 1.72 m exactly; box height is the body envelope.
kz = 1.72;
boxWidth = PU.geometry.body_width_m;
boxLength = sqrt(12 * kz^2 - boxWidth^2);
boxHeight = 3.40;
PU.inertia.source = "PHYSICS_DERIVED_UNVALIDATED";
PU.inertia.derivation = ...
    "uniform box reproducing the Plant-Known k_z = 1.72 m exactly";
PU.inertia.box_length_m = boxLength;
PU.inertia.box_width_m = boxWidth;
PU.inertia.box_height_m = boxHeight;
PU.inertia.ixx_kg_m2 = PU.mass.chassis_kg * (boxWidth^2 + boxHeight^2) / 12;
PU.inertia.iyy_kg_m2 = PU.mass.chassis_kg * (boxLength^2 + boxHeight^2) / 12;
PU.inertia.izz_kg_m2 = PU.mass.chassis_kg * (boxLength^2 + boxWidth^2) / 12;
PU.inertia.payload_inertia_per_mass_m2 = 0.92;   % 2.5 x 2.2 m grain tank

% --- Axle mounting and the rear centre pivot (D3).
% The machine has no suspension: the front axle is bolted to the frame and
% the rear axle oscillates about a longitudinal centre pivot.
%
% The pivot is NOT modelled as an extra degree of freedom. A pivot that is
% free in roll cannot transmit a roll moment to the frame, so its ONLY
% mechanically relevant consequence is where the two rear vertical tyre
% forces are applied: their resultant acts at the centreline pivot point
% instead of at the two wheel stations. That is implemented as force routing
% between the rear wheel blocks and the body's external force inputs, which
% adds no state and therefore keeps the locked 14 DOF intact.
%
% DECLARED APPROXIMATION: each rear wheel keeps its own vertical (hop) DOF,
% i.e. the rear beam is treated as light and not perfectly rigid in the
% vertical sense. A perfectly rigid massless beam would couple the two rear
% wheel heights and reduce the rear to a single DOF. The approximation is
% accepted because the consequence that matters for lateral tracking -- zero
% rear roll moment into the frame, hence lambda_f -> 1 -- is captured
% exactly, while the coupled-height refinement affects only the vertical
% response, which is weakly excited at the 0.77 m/s^2 lateral acceleration
% of the R = 5.2 m turn at 2.0 m/s.
PU.axle.source = "PHYSICS_DERIVED_UNVALIDATED";
PU.axle.front_mounting = "RIGID_TO_FRAME";
PU.axle.rear_mounting = "CENTRE_PIVOT_OSCILLATING";
PU.axle.rear_pivot_is_a_dof = false;
PU.axle.rear_pivot_implementation = "VERTICAL_FORCE_RESULTANT_AT_CENTRELINE";
PU.axle.rear_roll_moment_to_frame_nm = 0;
PU.axle.expected_front_lateral_load_transfer_fraction = 1.0;
PU.axle.plant_known_lambda_f_reference = 0.85;   % G04-B, cross-checked in E0
PU.axle.unsprung_mass_front_kg = 400.0;   % large drive wheel + final drive
PU.axle.unsprung_mass_rear_kg = 250.0;
PU.axle.rear_beam_mass_kg = 300.0;
PU.mass.sprung_kg = PU.mass.chassis_kg - ...
    2 * PU.axle.unsprung_mass_front_kg - ...
    2 * PU.axle.unsprung_mass_rear_kg - PU.axle.rear_beam_mass_kg;

% --- Independent low-level speed loop (D7).
% Same structure as Plant-Known (PI with back-calculation anti-windup) but
% the gains are derived from Plant-Unknown's OWN equivalent mass, and the
% implementation shares no code.
wheelInertiaFront = 130.0;
wheelInertiaRear = 9.0;
equivalentMass = PU.mass.chassis_kg + ...
    2 * wheelInertiaFront / PU.geometry.wheel_radius_front_m^2 + ...
    2 * wheelInertiaRear / PU.geometry.wheel_radius_rear_m^2;
designTimeConstant = 1.0;
PU.speed_loop.source = "PHYSICS_DERIVED_UNVALIDATED";
PU.speed_loop.structure = "PI_WITH_BACK_CALCULATION_ANTIWINDUP";
PU.speed_loop.shares_code_with_plant_known = false;
PU.speed_loop.wheel_inertia_front_kg_m2 = wheelInertiaFront;
PU.speed_loop.wheel_inertia_rear_kg_m2 = wheelInertiaRear;
PU.speed_loop.equivalent_mass_kg = equivalentMass;
PU.speed_loop.design_time_constant_s = designTimeConstant;
PU.speed_loop.kp = equivalentMass * PU.geometry.wheel_radius_front_m / ...
    designTimeConstant;
PU.speed_loop.ki = PU.speed_loop.kp / 3.0;

% --------------------------- Magic Formula block parameterisation (D4) ---
% The Combined Slip Wheel 2DOF block carries 154 Magic Formula coefficients.
% Deriving all of them for an unmeasured agricultural tyre from first
% principles is not possible, so the parameterisation is split EXPLICITLY:
%
%   MUST_OVERRIDE  every dimensional or vehicle-specific quantity. Leaving
%                  any of these at the shipped passenger-car value would
%                  silently turn Plant-Unknown into a passenger car. The
%                  audit asserts each one actually changed.
%   DECLARED_INHERITED  the remaining dimensionless shape coefficients, kept
%                  at the block defaults on purpose and declared as such.
%
% CONSEQUENCE THAT MUST BE REPORTED: Plant-Unknown's tyre is "Magic Formula
% structure with harvester-scaled principal coefficients and inherited
% passenger-car shape coefficients". It is NOT a validated agricultural tyre
% model. This is consistent with the project's standing position that the
% real tyre parameters are unobtainable (G04-B), and it is exactly why the
% whole tyre group stays PHYSICS_DERIVED_UNVALIDATED.
PU.tyre_block.source = "PHYSICS_DERIVED_UNVALIDATED";
PU.tyre_block.policy = "EXPLICIT_OVERRIDE_PLUS_DECLARED_INHERITANCE";
PU.tyre_block.inherited_coefficients_are_passenger_car = true;
PU.tyre_block.inherited_coefficient_class = ...
    "DIMENSIONLESS_MF_SHAPE_COEFFICIENTS";

% Section width and rim radius consistent with the measured rolling radii:
% a 1.20 m diameter drive wheel and a 0.70 m diameter steer wheel.
PU.tyre_block.front = struct( ...
    'FNOMIN', PU.reference_load.fz0_front_n, ...
    'UNLOADED_RADIUS', PU.geometry.wheel_radius_front_m, ...
    'WIDTH', 0.40, ...
    'RIM_RADIUS', 0.25, ...
    'MASS', PU.axle.unsprung_mass_front_kg, ...
    'IYY', PU.speed_loop.wheel_inertia_front_kg_m2, ...
    'VERTICAL_STIFFNESS', PU.tyre_vertical.radial_stiffness_front_n_m, ...
    'VERTICAL_DAMPING', PU.tyre_vertical.radial_damping_front_ns_m, ...
    'NOMPRES', 160000, ...
    'FZMAX', 3 * PU.reference_load.fz0_front_n, ...
    'FZMIN', 100, ...
    'LONGVL', 2.0, ...
    'PKY1_magnitude', PU.tyre_lateral.pKy1_front, ...
    'PKY2', PU.tyre_lateral.pKy2, ...
    'br', PU.tyre_longitudinal.rolling_resistance_coefficient);
PU.tyre_block.rear = struct( ...
    'FNOMIN', PU.reference_load.fz0_rear_n, ...
    'UNLOADED_RADIUS', PU.geometry.wheel_radius_rear_m, ...
    'WIDTH', 0.25, ...
    'RIM_RADIUS', 0.20, ...
    'MASS', PU.axle.unsprung_mass_rear_kg, ...
    'IYY', PU.speed_loop.wheel_inertia_rear_kg_m2, ...
    'VERTICAL_STIFFNESS', PU.tyre_vertical.radial_stiffness_rear_n_m, ...
    'VERTICAL_DAMPING', PU.tyre_vertical.radial_damping_rear_ns_m, ...
    'NOMPRES', 160000, ...
    'FZMAX', 3 * PU.reference_load.fz0_rear_n, ...
    'FZMIN', 100, ...
    'LONGVL', 2.0, ...
    'PKY1_magnitude', PU.tyre_lateral.pKy1_rear, ...
    'PKY2', PU.tyre_lateral.pKy2, ...
    'br', PU.tyre_longitudinal.rolling_resistance_coefficient);

% PKY1 sign: the builder must PRESERVE the sign of the block's own default
% and set only the magnitude. Hard-coding a sign here would risk flipping
% the lateral force direction, which the closed loop would then hide by
% steering the other way.
PU.tyre_block.pky1_sign_policy = "PRESERVE_BLOCK_DEFAULT_SIGN";
% Third class, kept separate from both of the above: quantities that are
% numerical guards rather than vehicle properties, and are therefore left at
% the shipped value ON PURPOSE. FZMIN is the vertical-load floor below which
% the tyre model clamps; 100 N is about 0.5 % of this machine's nominal
% wheel load and about 0.7 % of the passenger car's, so it is not a
% vehicle-specific quantity. The audit asserts these DO still equal the
% default, so the declaration cannot be used to hide a value that drifted.
PU.tyre_block.declared_same_as_default = "FZMIN";
PU.tyre_block.declared_same_as_default_reason = ...
    "numerical vertical-load floor, not a vehicle property";
% Friction is a scenario quantity (G11) and is applied at run time through
% the wheel block's ScaleFctrs input, not baked into PDY1.
PU.tyre_block.friction_applied_via = "SCALE_FACTORS_INPUT";

% ------------------------------------------------------ scenario inputs ---
PU.environment.source = "SCENARIO_INPUT";
PU.environment.mu_x = NaN;   % supplied per scenario (G11)
PU.environment.mu_y = NaN;
PU.environment.gravity_m_s2 = g;

% ----------------------------------------------------- numerics / domain --
PU.numerics.solver = "ode23t";
% Max step is set by the FASTEST declared mechanical mode, not copied from
% Plant-Known. That mode is the REAR WHEEL HOP: a light rear unsprung mass
% on a stiff small tyre puts it near 10 Hz, right at the 10 Hz controller
% tick. 0.005 s keeps every declared mode above the 15 samples-per-period
% floor asserted by the verification script; Plant-Known's 0.01 s would
% leave the rear hop at fewer than 10 samples per period.
PU.numerics.max_step_s = 0.005;
PU.numerics.min_samples_per_mode_period = 15;
PU.numerics.relative_tolerance = 1.0e-4;
PU.numerics.absolute_tolerance = 1.0e-6;

PU.domain.speed_max_m_s = 3.0;
PU.domain.slip_angle_valid_max_rad = deg2rad(32.0);
PU.domain.min_wheel_load_n = 0.05 * PU.reference_load.fz0_rear_n;
PU.domain.fault_policy = "LATCH_AND_FREEZE";  % own implementation, not PK's

% --------------------------------------------- derived mode diagnostics ---
% Reported so that verify_plant_unknown_implementation can assert the
% vertical modes stay inside the declared numerical domain.
% Body heave on the four tyre springs, and the two wheel-hop modes. The hop
% modes ride the UNSPRUNG masses, so the rear hop is the fastest mechanical
% mode in the model despite the rear tyre being the smaller one -- a light
% rear wheel on a stiff small tyre.
PU.modes.body_heave_hz = ...
    sqrt((2 * kzFront + 2 * kzRear) / PU.mass.sprung_kg) / (2 * pi);
PU.modes.front_wheel_hop_hz = ...
    sqrt(kzFront / PU.axle.unsprung_mass_front_kg) / (2 * pi);
PU.modes.rear_wheel_hop_hz = ...
    sqrt(kzRear / PU.axle.unsprung_mass_rear_kg) / (2 * pi);
PU.modes.steering_actuator_hz = ...
    PU.steering.natural_frequency_rad_s / (2 * pi);
end
