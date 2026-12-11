function PFCS = init_pfcs_params()
%INIT_PFCS_PARAMS Fresh parameters for the first Simulink smoke test.
%
% None of these values come from the previous project. They are synthetic,
% internally consistent placeholders used only to verify signal flow,
% equations, solver behavior, and closed-loop path following.

PFCS.meta.name = "Path Following Control System";
PFCS.meta.status = "UNVALIDATED_SMOKE_TEST_ONLY";
PFCS.meta.parameter_source = "FRESH_SYNTHETIC_DIMENSIONAL_ASSUMPTIONS";
PFCS.meta.conclusion_allowed = false;

PFCS.sim.stop_time = 42.0;
PFCS.sim.solver = "ode23t";
PFCS.sim.max_step = 0.01;

% Plant-Known: fixed payload for one run.
p.m = 9300.0;
p.L = 3.60;
p.lf = 1.55;
p.lr = p.L - p.lf;
p.tf = 2.28;
p.tr = 2.08;
p.hG = 1.30;
p.body_length = 5.40;
p.body_width = 2.35;
p.Iz = p.m * (p.body_length^2 + p.body_width^2) / 12.0;
p.g = 9.80665;

p.wheelRadius = [0.74; 0.74; 0.61; 0.61];
p.wheelInertia = [52.0; 52.0; 24.0; 24.0];
p.Ckappa = [1.05e5; 1.05e5; 8.5e4; 8.5e4];
p.Calpha0 = [-5.3e4; -5.3e4; -4.6e4; -4.6e4];
p.loadExponent = 0.88;
p.sigmaAlpha = [0.36; 0.36; 0.31; 0.31];
p.cRr = 0.017;
p.omegaRr = 0.35;
p.vEps = 0.12;
p.lambdaF = 0.56;

front_static = p.m * p.g * p.lr / p.L;
rear_static = p.m * p.g * p.lf / p.L;
p.Fz0 = [front_static/2; front_static/2; ...
         rear_static/2; rear_static/2];
p.FzMin = 0.08 * min(p.Fz0);

p.implicitTolerance = 2.0e-7;
p.implicitMaxIterations = 40;
p.implicitRelaxation = 0.45;

p.steerWn = 2*pi*1.15;
p.steerZeta = 0.88;
p.deltaMax = deg2rad(28.0);
p.deltaRateMax = deg2rad(18.0);
p.alphaValidMax = deg2rad(32.0);
p.vLongMin = 0.05;

p.x0 = zeros(16,1);
p.x0(1) = 0.0;
p.x0(2) = 0.55;
p.x0(3) = atan(0.90 * (2*pi/32.0));
p.x0(4) = 1.25;
p.x0(7:10) = p.x0(4) ./ p.wheelRadius;

PFCS.plant = p;

measurement_ic = zeros(33,1);
measurement_ic(1:6) = p.x0(1:6);
measurement_ic(7:8) = p.x0(15:16);
measurement_ic(9:12) = p.x0(7:10);
measurement_ic(13:16) = p.x0(11:14);
measurement_ic(17:20) = p.Fz0;
measurement_ic(31) = 1;
PFCS.measurement.initial_output = measurement_ic;

% Mission and environment.
PFCS.mission.vx_ref = 1.25;
PFCS.environment.Fd_x = 0.0;
PFCS.environment.Fd_y = 0.0;
PFCS.environment.Md = 0.0;
PFCS.environment.mu_x = 0.64;
PFCS.environment.mu_y = 0.64;

% Spatial reference path y = A sin(k x).
PFCS.path.amplitude = 0.90;
PFCS.path.wavelength = 32.0;
PFCS.path.wave_number = 2*pi/PFCS.path.wavelength;
PFCS.path.k = PFCS.path.wave_number;
PFCS.path.control_point_offset = p.lf;

% Fixed-MPC prediction model. Axle stiffnesses are the sums of the
% per-wheel negative cornering stiffnesses.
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

% Shared auxiliary longitudinal-speed controller.
s.Ts = 0.05;
s.Kp = 7.5e3;
s.Ki = 1.8e3;
s.Kaw = 0.35;
s.Tmin = -3.5e3;
s.Tmax = 7.0e3;
s.integrator_min = -4.0;
s.integrator_max = 4.0;
PFCS.speed = s;

PFCS.acceptance.smoke_rmse_ey_max = 0.65;
PFCS.acceptance.smoke_peak_ey_max = 1.25;
PFCS.acceptance.min_valid_fraction = 0.995;
PFCS.acceptance.min_mpc_success_fraction = 0.98;
end
