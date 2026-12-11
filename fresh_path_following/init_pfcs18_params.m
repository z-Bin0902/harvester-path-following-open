function PFCS = init_pfcs18_params()
%INIT_PFCS18_PARAMS Fresh parameters for the 18-state Plant implementation.
%
% Parameters fall into two clearly separated classes.
%
%   MEASURED           geometry, mass/CG, wheel radii, drive torque and the
%                      rear-steer actuator (2025 harvest tests; G04).
%   PHYSICS_DERIVED    the tire group, lambdaF, chassis Iz, wheel inertia
%   _UNVALIDATED       and the speed-loop gains (G04-B, 2026-07-27). These
%                      are derived from public physical laws and published
%                      engineering ranges, then cross-checked for internal
%                      consistency (critical speed, Fiala slide angle vs the
%                      declared validity envelope, peak longitudinal slip,
%                      rolling-resistance power, load transfer, yaw radius
%                      of gyration, speed-loop time constant, wheel-spin
%                      stiffness). Every derivation is recorded inline.
%
% PHYSICS_DERIVED_UNVALIDATED is NOT a validation claim: no value in this
% class comes from a calibrated measurement of this machine, so the G04
% scope-limited statement stands and no high-fidelity tire claim is
% permitted. The derivation basis only replaces arbitrary placeholders with
% values that obey physics and are mutually consistent. For this test
% machine the true tire/inertia parameters are not merely unmeasured but
% practically unobtainable (non-standard prototype parts, small-supplier
% tires without trustworthy data) -- which is precisely the situation the
% MHE parameter estimation in this study is meant to address.

PFCS.meta.name = "Path Following Control System — 18-State Plant";
PFCS.meta.status = "IMPLEMENTED_UNVERIFIED";
PFCS.meta.controller_status = "UNVALIDATED_SMOKE_TEST_ONLY";
PFCS.meta.parameter_status = "PARTIALLY_VALIDATED";
PFCS.meta.parameter_source = ...
    "MEASURED_GEOMETRY_MASS_RADII_DRIVE_ACTUATOR_2025_10_30;" + ...
    "PHYSICS_DERIVED_UNVALIDATED_TIRE_LAMBDAF_IZ_WHEELINERTIA_SPEEDLOOP_G04B";
PFCS.meta.conclusion_allowed = false;

% Ensure the shared parallel-axis mass helper is on the path when this
% configuration is loaded standalone; run scripts also add src/.
srcDir = fullfile(fileparts(mfilename('fullpath')), 'src');
if exist('pfcs_mass_properties', 'file') ~= 2
    addpath(srcDir);
end

PFCS.sim.stop_time = 42.0;
PFCS.sim.solver = "ode23t";
PFCS.sim.max_step = 0.01;

% Fixed geometry (measured, except body length used only for the box-inertia
% estimate).
p.L = 2.95;          % measured wheelbase [m]
p.tf = 2.28;         % measured front track [m]
p.tr = 2.08;         % measured rear track [m]
p.bodyLength = 5.40; % measured body length [m] (box Iz estimate only)
p.bodyWidth = 2.50;  % measured body width [m] (box Iz estimate only)
p.g = 9.80665;

% Explicit chassis + carried-load mass model. Coordinates are measured from
% the rear-axle center, positive forward, and from the ground, positive up.
% The Plant recomputes m, CG, hG, Iz, lf and lr from this primitive model by
% the parallel-axis law at every instant, so the schedule cannot become
% internally inconsistent (single source of truth: pfcs_mass_properties).
massModel.L = p.L;
massModel.chassisMass = 7800.0;   % measured empty chassis mass [kg]
massModel.chassisX = 1.40;        % measured chassis CG, from rear axle [m]
massModel.chassisH = 1.70;        % measured chassis CG height [m]
% Chassis yaw inertia: uniform-box estimate about the chassis CG, kept as a
% formula so it tracks the measured body dimensions. PHYSICS_DERIVED_
% UNVALIDATED: gives 23.0e3 kg m^2, radius of gyration k_z = 1.72 m and
% dynamic index k_z^2/(lf*lr) = 1.36. Cross-checked against a lumped
% component estimate (header ~1200 kg at 2.9 m from the CG, engine, body,
% frame) of ~20e3 kg m^2 -- same order, so the box form is retained.
massModel.chassisIz = massModel.chassisMass * ...
    (p.bodyLength^2 + p.bodyWidth^2) / 12.0;
massModel.loadX = 2.10;           % measured grain-tank CG, from rear axle [m]
massModel.loadH = 2.10;           % UNVALIDATED grain-tank CG height [m]
% Grain own inertia per unit mass about its CG: a ~2.5 x 2.2 m tank cross
% section gives (L^2+W^2)/12 = 0.92 m^2. PHYSICS_DERIVED_UNVALIDATED.
massModel.loadIzPerMass = 0.92;
% Smoke-default fill schedule (exercises variable mass in the short run).
% The formal fill is 7 kg per metre travelled (mdot = 7*vx) applied per
% scenario at G11; the Plant only consumes payload(t).
massModel.time = [0.0; 2.0; PFCS.sim.stop_time];
massModel.payload = [0.0; 0.0; 2300.0];   % measured full grain mass [kg]
p.massModel = massModel;

% Initial scalar aliases (payload at t=0) for controller configuration, Fz0
% and readable metadata. The Plant itself uses the complete mass model.
props0 = pfcs_mass_properties(massModel, 0.0);
p.m = props0.m;
p.lf = props0.lf;
p.lr = props0.lr;
p.hG = props0.hG;
p.Iz = props0.Iz;

p.wheelRadius = [0.60; 0.60; 0.35; 0.35];   % measured radius (front drive / rear steer)

% Static wheel loads at the EMPTY nominal load. These are the reference
% loads Fz0 of the tire load-sensitivity law, so they are computed before
% the tire group and the tire stiffnesses are derived from them: if the
% measured mass/CG ever change, the derived stiffnesses follow instead of
% silently going stale.
%   front axle = m g lr / L, rear axle = m g lf / L
% Empty: 36.30 kN front (18.15 kN/wheel), 40.19 kN rear (20.09 kN/wheel).
% The rear carries more because the CG sits 1.40 m ahead of the rear axle,
% i.e. behind the wheelbase midpoint.
frontStatic = p.m * p.g * p.lr / p.L;
rearStatic = p.m * p.g * p.lf / p.L;
p.Fz0 = [frontStatic/2; frontStatic/2; ...
    rearStatic/2; rearStatic/2];
p.FzMin = 0.08 * min(p.Fz0);

% ---- Tire group: PHYSICS_DERIVED_UNVALIDATED (G04-B, 2026-07-27) --------
% No measured tire data exists for this machine. The values below are
% derived from published engineering ranges for agricultural tires on a
% firm corn-stubble field and are mutually consistent (see the checks in
% docs/THEORY_GATES.md, G04-B). They are NOT a fidelity claim.
%
% Normalized cornering stiffness |C_alpha|/Fz [1/rad]. Published ranges for
% agricultural tires: 3-6 on firm stubble, 2-4 on tilled/soft soil, higher
% only on hard surfaces. The rear steer wheels are only 0.70 m in diameter
% yet carry ~2 t each, so their load per unit tread width is high and their
% normalized stiffness is lower than the large front drive tires.
kappaAlphaFront = 4.0;
kappaAlphaRear = 3.2;
% Signed small-angle derivative dFy/dalpha at the reference load; strictly
% negative by contract (Fiala uses K = -C_alpha > 0 internally).
p.Calpha0 = -[kappaAlphaFront * p.Fz0(1); kappaAlphaFront * p.Fz0(2); ...
    kappaAlphaRear * p.Fz0(3); kappaAlphaRear * p.Fz0(4)];
% Load sensitivity: C_alpha/Fz scales as (Fz/Fz0)^(loadExponent-1), so the
% normalized stiffness falls as the wheel is loaded. Agricultural tires on
% deformable ground are more load-sensitive than road tires (0.85-0.90).
p.loadExponent = 0.80;
% Normalized longitudinal slip stiffness C_kappa/Fz [-], set so that the
% linear candidate force meets the friction bound at mu/(C_kappa/Fz) =
% 12.8% slip with the nominal mu = 0.64, i.e. inside the 10-20% peak-slip
% band reported for driven tires on soil.
kappaLongitudinal = 5.0;
p.Ckappa = kappaLongitudinal * p.Fz0;
% Relaxation length ~0.9x tire radius (scales with carcass/contact length).
% At 1.25 m/s this gives tau = sigma/vx ~ 0.44 s, so relaxation dominates
% the lateral force build-up at working speed, as expected at low speed.
p.sigmaAlpha = [0.55; 0.55; 0.32; 0.32];
% Rolling resistance coefficient. The previous 0.017 was an asphalt value
% and is not defensible in a field: agricultural tires run 0.06-0.08 on
% firm stubble and 0.10-0.15 on soft soil. At 0.07 the resistance is
% 5.35 kN (6.7 kW at 1.25 m/s), 21% of the 25.3 kN maximum tractive force.
p.cRr = 0.07;
p.omegaRr = 0.35;   % declared tanh regularization scale [rad/s]
p.vEps = 0.12;      % declared slip regularization speed [m/s]

% Wheel rotational inertia [kg m^2], PHYSICS_DERIVED_UNVALIDATED.
% Front: tire+rim ~280 kg at k=0.65 -> 0.65*280*0.60^2 = 65, PLUS the
% drivetrain inertia reflected through the 40:1 reduction (motor rotor
% ~0.08 kg m^2 -> 0.08*40^2 = 128 at the wheel, shared by two wheels = 64).
% The model applies drive torque directly at the wheel, so the reflected
% term belongs here. Reflected inertia is the least certain component
% (plausible band 90-230 total per wheel).
% Rear: 0.70 m diameter tire+rim ~105 kg -> 0.6*105*0.35^2 = 7.7, plus hub.
p.wheelInertia = [130.0; 130.0; 9.0; 9.0];

% Front share of the lateral (roll) load transfer, lumped because the Plant
% has no roll DOF. ASSUMPTION: the rear steer axle is centre-pivoted
% (oscillating) for ground following, as is common on harvesters, so it
% transmits almost no roll moment and the front axle takes nearly all of
% the transfer. If the rear axle is instead RIGIDLY mounted, this value
% must be reset to ~0.55-0.65 (roll-stiffness distribution).
p.lambdaF = 0.85;

% Numerical closure and validity envelope.
p.implicitTolerance = 2.0e-7;
p.implicitMaxIterations = 40;
p.implicitRelaxation = 0.45;
p.implicitDifferenceStep = 1.0e-6;
p.implicitLineSearchSteps = 8;
p.alphaValidMax = deg2rad(32.0);
p.kappaValidMax = 0.65;
p.axValidMax = 0.45*p.g;
p.ayValidMax = 0.30*p.g;
p.vLongMin = 0.05;
p.muMin = 1.0e-4;
p.projectionTolerance = 1.0e-10;

% Rear-steering second-order actuator plus play-like command memory. Bandwidth
% and damping are identified from the 2025-10-30 real steering test
% (run_g04_actuator_id): the real actuator is slow (~0.43 Hz) and underdamped.
p.steerWn = 2.671;               % identified [rad/s] (~0.43 Hz)
p.steerZeta = 0.503;             % identified (underdamped, ~16% overshoot)
% Virtual-wheel physical steer limit (user 2026-07-25). The 2025-10-30 test
% logged the LEFT rear wheel: its true angle reached +/-36.3 deg (sensor
% /1.09), but the inner wheel exceeds the Ackermann virtual wheel, so the
% virtual-wheel mechanical envelope is smaller; the user sets 33 deg. The
% tested +/-31 deg saturation was the COMMAND limit (controller side, G08).
p.deltaMax = deg2rad(33.0);
% Effective rear-steer slew (user 2026-07-25): 16 deg/s from the identified
% 16.7 deg/s (run_g04_actuator_id). The earlier 22 deg/s verbal figure came
% from raw slope statistics that are noise-dominated (3.3 deg RMSE at
% 0.144 s sampling) and is superseded.
p.deltaRateMax = deg2rad(16.0);
p.hysteresisHalfWidth = deg2rad(0.30);  % UNVALIDATED (steering play; G04 pending)
p.hysteresisRate = 8.0;                 % UNVALIDATED

% Continuous low-level longitudinal speed PI inside the Plant wrapper.
% PHYSICS_DERIVED_UNVALIDATED, sized from a declared design target rather
% than guessed. The loop output Tdrive is the FRONT-AXLE TOTAL torque (the
% Plant splits it 0.5/0.5), so the tractive force is Tdrive/R_front and the
% proportional term alone gives a first-order speed response with
%   tau = m * R_front / Kp.
% Target tau = 1.0 s at a mid design mass of 9000 kg (empty 7800, full
% 10100) -> Kp = 9000 * 0.60 / 1.0 = 5.4e3 N*m per (m/s). Integral time
% Ti = 3 s -> Ki = Kp / Ti = 1.8e3. A ~1 s, non-overshooting speed loop is
% appropriate for a heavy machine and stays far slower than the lateral
% dynamics, so it does not contaminate the path-following comparison.
p.speedKp = 5.4e3;
p.speedKi = 1.8e3;
p.speedAntiWindupTime = 0.35;
p.driveTorqueMin = -1.4e4;   % motor -350 N*m x 40:1 gear (front axle, wheel side)
p.driveTorqueMax = 1.52e4;   % motor  380 N*m x 40:1 gear (front axle, wheel side)
p.speedIntegratorMin = -4.0;
p.speedIntegratorMax = 4.0;

% 18 states:
% [X Y psi vx vy r omega(4) alpha_e(4) delta deltaDot z_h xi_v].
p.x0 = zeros(18,1);
p.x0(1) = 0.0;
p.x0(2) = 0.55;
p.x0(3) = atan(0.90 * (2*pi/32.0));
p.x0(4) = 1.25;
p.x0(7:10) = p.x0(4) ./ p.wheelRadius;
p.x0(17) = 0.0;
p.x0(18) = 0.0;

PFCS.plant = p;
PFCS.mass_model = massModel;

% 43-output causal sensor initialization. Truth-only extensions remain in
% the same vector for this integration smoke test; G07 will split the
% physical Sensor and Truth buses before formal experiments.
measurementInitial = zeros(43,1);
measurementInitial(1:6) = p.x0(1:6);
measurementInitial(7:8) = p.x0(15:16);
measurementInitial(9:12) = p.x0(7:10);
measurementInitial(13:16) = p.x0(11:14);
measurementInitial(17:20) = p.Fz0;
measurementInitial(31) = 1;
measurementInitial(34) = p.x0(17);
measurementInitial(35) = p.x0(18);
measurementInitial(38) = p.m;
measurementInitial(39) = p.lf;
measurementInitial(40) = p.lr;
measurementInitial(41) = p.hG;
measurementInitial(42) = p.Iz;
measurementInitial(43) = massModel.payload(1);
PFCS.measurement.initial_output = measurementInitial;

PFCS.mission.vx_ref = 1.25;

% Disturbance application heights are explicit distances above ground.
% Forces are zero in the closed-loop smoke run, so these values do not
% affect its result.
PFCS.environment.Fd_x = 0.0;
PFCS.environment.Fd_y = 0.0;
PFCS.environment.Md = 0.0;
PFCS.environment.Fd_x_height = p.hG;
PFCS.environment.Fd_y_height = p.hG;
PFCS.environment.mu_x = 0.64;
PFCS.environment.mu_y = 0.64;

% Spatial smoke path; the formal cutter-head control point is handled in
% G02/G06 after the longitudinal layout supplies its numeric offset.
PFCS.path.amplitude = 0.90;
PFCS.path.wavelength = 32.0;
PFCS.path.wave_number = 2*pi/PFCS.path.wavelength;
PFCS.path.k = PFCS.path.wave_number;
PFCS.path.control_point_offset = p.lf;

% Kinematic smoke controller retained only to exercise the Plant.
c.Ts = 0.10;
c.prediction_horizon = 24;
c.N = c.prediction_horizon;
c.Q = diag([210.0, 130.0, 0.0, 0.0]);
c.R = 120.0;
c.Rdu = 320.0;
c.Rd = c.Rdu;
c.delta_min = -deg2rad(20.0);
c.delta_max = deg2rad(20.0);
c.delta_rate_max = deg2rad(12.0);
c.m = p.m;
c.lf = p.lf;
c.lr = p.lr;
c.Iz = p.Iz;
c.Cf = sum(p.Calpha0(1:2));
c.Cr = sum(p.Calpha0(3:4));
c.control_point_offset = p.lf;
c.vx_floor = 0.45;
c.vx_min = c.vx_floor;
c.fallback_decay = 0.85;
c.quadprog_max_iterations = 100;
PFCS.ctrl = c;

PFCS.acceptance.smoke_rmse_ey_max = 0.75;
PFCS.acceptance.smoke_peak_ey_max = 1.25;
PFCS.acceptance.min_valid_fraction = 0.995;
PFCS.acceptance.min_mpc_success_fraction = 0.98;
PFCS.acceptance.max_implicit_residual = 5.0e-7;
PFCS.acceptance.min_mass_gain = 1000.0;
end
