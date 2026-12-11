function nom = fixed_baseline_nominal_model(PFCS)
%FIXED_BASELINE_NOMINAL_MODEL Direct nominal physical model of the standard
% Fixed-MPC comparison baseline (G08, repositioned 2026-08-22).
%
% The Fixed-MPC baseline is an external-standard comparison controller, not
% a component of the paper's method. It is specified by a DIRECT nominal
% physical model: caller-supplied Plant initial geometry and mass
% properties, axle cornering stiffness from the Plant's declared
% load-exponent law, and the measured steering actuator. It is NOT
% specified through the four-dimensional lumped parameter set
% theta = [Cf/m; Cr/m; lf*Cf/Iz; lr*Cr/Iz] of the MHE identifiability
% study; that interface remains reserved to controller_theta_nominal
% (MHE/M0 only).
%
% Numerical-equivalence contract (整理包): the internal model gains below
% are computed with the identical expressions and evaluation order as
% controller_theta_nominal, so every downstream value is bit-identical to
% the previously frozen implementation; only the interface framing
% changes. Output schemas keep their historical field names.
%
% Sign convention (G01): u > 0 steers the rear wheels to +y and yaws the
% vehicle RIGHT (r < 0). C_alpha < 0, so all four internal gains are
% negative.

if nargin < 1 || isempty(PFCS)
    PFCS = init_pfcs18_params();
end
p = PFCS.plant;

props = pfcs_mass_properties(p.massModel, 0.0);   % caller's Plant at t = 0
m = props.m;
lf = props.lf;
lr = props.lr;
Iz = props.Iz;

% Per-axle cornering stiffness at the initial static wheel loads (signed,
% negative), using the same load-exponent law as the Plant tire model.
FzF = m * PFCS.plant.g * lr / (lf + lr) / 2;
FzR = m * PFCS.plant.g * lf / (lf + lr) / 2;
CwF = p.Calpha0(1) * (FzF / p.Fz0(1))^p.loadExponent;
CwR = p.Calpha0(3) * (FzR / p.Fz0(3))^p.loadExponent;
Cf = 2 * CwF;
Cr = 2 * CwR;

% Direct nominal physical model parameters.
nom.m = m;
nom.Iz = Iz;
nom.lf = lf;
nom.lr = lr;
nom.Cf = Cf;
nom.Cr = Cr;

% Internal model gains of the nominal 6-state prediction model
% (e_y, e_psi, vy, r, delta, deltaDot). Derived coefficients of the
% nominal physical model above -- NOT an identifiable parameter set.
% Expressions and evaluation order are identical to
% controller_theta_nominal.theta0 by the equivalence contract.
nom.modelGain = [Cf/m; Cr/m; lf*Cf/Iz; lr*Cr/Iz];

% Control-point lever arm from the initial CG (G06 x_c minus initial CG
% station measured from the rear axle).
refCfg = reference_config();
nom.lc = refCfg.controlPointX - lr;

% Actuator model (measured identification, G04).
nom.steerWn = p.steerWn;
nom.steerZeta = p.steerZeta;

nom.parameter_status = ...
    "CALLER_SUPPLIED_PLANT_T0_UNVALIDATED_TIRES_MEASURED_GEOMETRY";

if any(nom.modelGain >= 0)
    error('PFCS:FixedBaselineNominalModel:Sign', ...
        'The nominal model gains must be negative (C_alpha < 0 contract).');
end
end
