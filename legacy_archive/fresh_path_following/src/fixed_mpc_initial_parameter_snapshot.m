function [nom, audit] = fixed_mpc_initial_parameter_snapshot(PFCS)
%FIXED_MPC_INITIAL_PARAMETER_SNAPSHOT Copy Plant t=0 parameters once.
%
% [NOM, AUDIT] = FIXED_MPC_INITIAL_PARAMETER_SNAPSHOT(PFCS) derives the
% reduced Fixed-MPC prediction model from the caller-supplied initialized
% Plant configuration.  The returned structures contain numeric copies;
% neither retains a Plant handle or permits a runtime Truth/Plant read.

if nargin ~= 1 || ~isstruct(PFCS) || ~isscalar(PFCS) || ...
        ~isfield(PFCS, 'plant') || ~isstruct(PFCS.plant) || ...
        ~isscalar(PFCS.plant)
    error('PFCS:FixedMpcInitialSnapshot:Input', ...
        'PFCS must contain one explicitly initialized scalar Plant struct.');
end

nom = fixed_baseline_nominal_model(PFCS);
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
audit.schema_version = "PFCS_FIXED_MPC_INITIAL_PARAMETER_SNAPSHOT_V1";
audit.policy = "COPY_PLANT_T0_THEN_FREEZE";
audit.source = "CALLER_SUPPLIED_INITIALIZED_PLANT";
audit.runtime_plant_parameter_reads_allowed = false;
audit.runtime_truth_reads_allowed = false;
audit.runtime_parameter_updates_allowed = false;
audit.parameter_snapshot = snapshot;
audit.canonical_json = string(jsonencode(snapshot));
audit.sha256 = sha256Text(char(audit.canonical_json));

nom.initialization_policy = audit.policy;
nom.runtime_plant_parameter_reads_allowed = false;
nom.runtime_truth_reads_allowed = false;
nom.runtime_parameter_updates_allowed = false;
nom.initial_parameter_snapshot_sha256 = audit.sha256;
end

function digestText = sha256Text(value)
bytes = unicode2native(value, 'UTF-8');
messageDigest = java.security.MessageDigest.getInstance('SHA-256');
messageDigest.update(int8(bytes));
digest = typecast(messageDigest.digest(), 'uint8');
digestText = lower(string(reshape(dec2hex(digest, 2).', 1, [])));
end
