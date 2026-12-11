function [nom, audit] = anmpc_nominal_model(PFCS)
%ANMPC_NOMINAL_MODEL Independent nominal physical model for ANMPC.
%
% This is the ANMPC-owned initial prediction model. It is specified by a
% direct nominal
% physical model: caller-supplied Plant t=0 geometry and mass properties,
% axle cornering stiffness from the plant's declared
% load-exponent law, and the measured steering actuator. It is NOT
% specified through the four-dimensional lumped parameter set
% theta = [Cf/m; Cr/m; lf*Cf/Iz; lr*Cr/Iz] of the MHE identifiability
% study. The same four gains form theta0 at the MHE/ANMPC interface.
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

props = pfcs_mass_properties(p.massModel, 0.0);   % caller's Plant at t=0
m = props.m;
lf = props.lf;
lr = props.lr;
Iz = props.Iz;

% Per-axle cornering stiffness at the empty static wheel loads (signed,
% negative), using the same load-exponent law as the plant tire model.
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

% Control-point lever arm from the nominal CG (G06 x_c minus empty CG
% station measured from the rear axle).
refCfg = reference_config();
nom.lc = refCfg.controlPointX - lr;

% Actuator model (measured identification, G04).
nom.steerWn = p.steerWn;
nom.steerZeta = p.steerZeta;

nom.parameter_status = ...
    "CALLER_SUPPLIED_PLANT_T0_UNVALIDATED_TIRES_MEASURED_GEOMETRY";

if any(nom.modelGain >= 0)
    error('PFCS:ANMPCNominalModel:Sign', ...
        'The nominal model gains must be negative (C_alpha < 0 contract).');
end

% ANMPC owns this snapshot implementation.  It deliberately duplicates the
% Fixed-MPC snapshot schema so the two independent controllers can be
% audited field by field without sharing runtime controller code.
snapshot = struct( ...
    'mass_kg', nom.m, ...
    'yaw_inertia_kg_m2', nom.Iz, ...
    'lf_m', nom.lf, ...
    'lr_m', nom.lr, ...
    'front_axle_calpha_n_per_rad', nom.Cf, ...
    'rear_axle_calpha_n_per_rad', nom.Cr, ...
    'cg_to_control_point_m', nom.lc, ...
    'steering_natural_frequency_rad_s', nom.steerWn, ...
    'steering_damping_ratio', nom.steerZeta, ...
    'prediction_model_gain', reshape(nom.modelGain, 1, []));
audit = struct();
audit.schema_version = "PFCS_ANMPC_INITIAL_PARAMETER_SNAPSHOT_V1";
audit.policy = "COPY_PLANT_T0_THEN_MHE_UPDATE";
audit.source = "CALLER_SUPPLIED_INITIALIZED_PLANT";
audit.runtime_plant_parameter_reads_allowed = false;
audit.runtime_truth_reads_allowed = false;
audit.runtime_parameter_updates_allowed = true;
audit.runtime_parameter_update_source = "MHE_OUTPUT_ONLY";
audit.parameter_snapshot = snapshot;
audit.canonical_json = string(jsonencode(snapshot));
audit.sha256 = sha256Text(char(audit.canonical_json));

nom.initialization_policy = audit.policy;
nom.runtime_plant_parameter_reads_allowed = false;
nom.runtime_truth_reads_allowed = false;
nom.runtime_parameter_updates_allowed = true;
nom.runtime_parameter_update_source = audit.runtime_parameter_update_source;
nom.initial_parameter_snapshot_sha256 = audit.sha256;
end

function digestText = sha256Text(value)
bytes = unicode2native(value, 'UTF-8');
messageDigest = java.security.MessageDigest.getInstance('SHA-256');
messageDigest.update(int8(bytes));
digest = typecast(messageDigest.digest(), 'uint8');
digestText = lower(string(reshape(dec2hex(digest, 2).', 1, [])));
end

