function frozen_pair_batch(jobFile)
job=jsondecode(fileread(jobFile)); root=job.root;
addpath(root,fullfile(root,'src'),fullfile(root,'tests','mpc_confirm_c1'),...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','frozen_fusion_evidence'),...
    fullfile(root,'tests','dense_preview_90'),fullfile(root,'results','dense_preview_90','runtime','harness'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
template=load(job.template,'policy'); trained=load(job.policies.r06.path,'policy');
policies.bc13=dense_runtime_policy(template.policy,job.policies.bc13.path,true);
policies.r06=trained.policy;
assert(isequaln(policies.bc13.cfg,policies.r06.cfg));
assert(~policies.bc13.UseExplorationPolicy && ~policies.r06.UseExplorationPolicy);
assert(isequal(policies.bc13.cfg.preview_times_s,(1:13)/5));
for i=1:numel(job.cases)
    c=job.cases(i);
    source=fullfile(root,'results','headland_90_20261127','runs',['away_' c.side '_RL'],'run.mat');
    prior=load(source,'d','decl'); d=prior.d; decl=prior.decl;
    folder=fullfile(job.output,'runs',c.id); assert(~isfolder(folder)); mkdir(folder);
    direction="turn_left"; if strcmp(c.side,'R'), direction="turn_right"; end
    d.path=reference_path_library(direction,struct('radius',c.R_m,'arcAngle',pi/2,'leadIn',c.lead_in_m,'leadOut',c.lead_out_m));
    d.row.path_id=string(c.case_id); d.row.speed_mps=c.speed_mps; d.row.random_seed=c.seed;
    d.row.path_library_name=direction; d.row.path_total_length_m=d.path.totalLength; d.row.path_segment_count=d.path.nSegments;
    if isfield(d.path,'characterizationId'), d.path.characterizationId=d.row.path_id; end
    duration=d.path.totalLength/c.speed_mps+30; d.row.requested_duration_s=duration;
    decl.initial_errors=struct('s',c.start_s_m,'ey',c.ey_m,'ePsi',deg2rad(c.heading_deg));
    decl.id=c.id; decl.arm=c.arm; decl.side=c.side; decl.level=c.posture; decl.path_id=d.row.path_id;
    decl.scene=c.pair_number; decl.speed_mps=c.speed_mps; decl.radius_m=c.R_m; decl.lead_in_m=c.lead_in_m; decl.lead_out_m=c.lead_out_m;
    decl.random_seed=c.seed; decl.requested_duration_s=duration; decl.forcing.time_s(end)=duration;
    decl.template_run=source; decl=rmfield(decl,{'baseline_arm','baseline_dir'});
    decl.run_context.study_purpose='FROZEN_13_POINT_REWARD_ABLATION_90';
    decl.policy_file=job.policies.(c.arm).path; decl.network_sha256=job.policies.(c.arm).network_sha256;
    decl.protocol_sha256=job.protocol_sha256;
    assert(decl.rhoCalpha==1.1 && decl.payload_kg==0 && all(decl.forcing.lateral_force_n==0) && ~decl.run_context.training_exploration);
    store(fullfile(folder,'declaration.json'),decl);
    vehicle=init_pfcs18_params(); vehicle.plant.Calpha0=decl.rhoCalpha*vehicle.plant.Calpha0;
    plant=pfcs_mismatch_plant("constant_load_force_test",vehicle,0,0,decl.forcing);
    wall=tic;
    r=dense_runtime_runner(d.path,c.speed_mps,"variant",decl.sensor_profile_id,c.seed,decl.initial_errors,...
        duration,policies.(c.arm),struct(),decl.run_context,plant);
    elapsed=toc(wall); save(fullfile(folder,'run.mat'),'r','d','decl','elapsed','-v7.3');
    s=unified_analyze(r,d,"RL",elapsed,1,folder,[]);
    s.id=c.id; s.arm=c.arm; s.actual_termination=r.termination.logical_reason; s.execution_status=r.execution_status;
    s.logical_time_s=r.termination.logical_time_s;
    store(fullfile(folder,'result.json'),s); fprintf('DONE %s %s\n',c.id,s.actual_termination);
end
end

function store(path,data)
tmp=[path '.tmp']; fp=fopen(tmp,'w'); assert(fp>=0); closeFile=onCleanup(@()fclose(fp));
fwrite(fp,jsonencode(data,'PrettyPrint',true)); clear closeFile; movefile(tmp,path);
end
