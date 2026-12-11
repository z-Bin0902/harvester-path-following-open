function m=pm1_meta(r)
%PM1_META Plant and controller-nominal fields of one run record compared by the PM1 wiring gate
% (docs/RL_PLANT_MISMATCH_PM1_PROTOCOL.md). Reads run metadata only; Truth logs are not used here.
p=r.meta.plant_summary;
m.plant=struct('mass_kg',double(p.mass_kg),'payload_kg',double(p.payload_kg), ...
    'calpha0_n_per_rad',double(p.calpha0_n_per_rad(:)).','yaw_inertia_kg_m2',double(p.yaw_inertia_kg_m2), ...
    'lf_m',double(p.lf_m),'lr_m',double(p.lr_m));
m.nominal=struct(); m.report=struct();
c=r.meta.controller_summary;
names={'theta0','nominal_mass_kg','nominal_yaw_inertia_kg_m2','nominal_lf_m','nominal_lr_m', ...
    'nominal_cg_to_control_point_m','nominal_cf_n_per_rad','nominal_cr_n_per_rad','mhe_reference_theta0'};
for k=1:numel(names)
    if isfield(c,names{k}), m.nominal.(names{k})=double(c.(names{k})(:)).'; end
end
if isfield(c,'initial_parameter_snapshot_sha256')
    m.report.initial_parameter_snapshot_sha256=string(c.initial_parameter_snapshot_sha256);
end
if isfield(r.meta,'stage3_options')
    m.nominal.controller_model_gain=double(r.meta.stage3_options.controllerModelGain(:)).';
end
if isfield(r.meta,'mhe_joint_config')
    j=r.meta.mhe_joint_config;
    m.nominal.mhe_theta0=double(j.theta0(:)).'; m.nominal.mhe_geometry=[j.nom.lf j.nom.lr j.nom.lc];
end
q=[];
if isfield(r.meta,'anmpc_actuator_options'), q=r.meta.anmpc_actuator_options.actuatorNominal; end
if isfield(r.meta,'fixed_actuator_options'), q=r.meta.fixed_actuator_options.actuatorNominal; end
if ~isempty(q), m.nominal.actuator=double([q.wn q.zeta q.offset q.rate]); end
end
