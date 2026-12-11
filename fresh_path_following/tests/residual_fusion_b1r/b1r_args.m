function args=b1r_args(root,scene,level,residual)
%B1R_ARGS Runner arguments of the stage-4 MP arm (tests/mhe_actuator_stage4/stage4_case.m),
% with the optional shadow.residual. Plant untouched; controller-side level K0..K4.
root=char(root); level=string(level);
S=unified_scenes(root); d=S.scenes{scene}; a=d.row;
P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json'))); pe=P.P_eff;
levels=struct('K0',[1 pe.wn pe.zeta 0],'K1',[.6 pe.wn pe.zeta 0],'K2',[1 1.5 .9 0], ...
    'K3',[1 pe.wn pe.zeta 1.5],'K4',[.6 1.5 .9 1.5]);
v=levels.(char(level)); q=struct('wn',v(2),'zeta',v(3),'offset_deg',v(4));
ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',"gentle_tracking", ...
    'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
shadow=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC", ...
    'estimator_profile',"JOINT_PAPER",'arrival_penalty_mode',"joint",'stop_at_path_end',true, ...
    'input_reconstruction',"linear_measured",'curvature_reconstruction',"path_station", ...
    'published_state',"estimate");
shadow.mpc_actuator_model="second"; shadow.actuator_identification=true; shadow.mpc_actuator_source="mhe";
shadow.actuator_identification_gate="rate_rms_static";
shadow.mpc_actuator_parameters=q; shadow.mpc_reference_model="steady_state_blend";
if v(1)~=1, shadow.controller_calpha_scale=v(1); end
if ~isempty(residual), shadow.residual=residual; end
args={d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
    struct('s',2,'ey',.4,'ePsi',0),struct('rhoCalpha',1.1),a.requested_duration_s,ctx,shadow,[]};
end
