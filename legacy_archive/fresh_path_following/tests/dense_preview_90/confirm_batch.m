function confirm_batch(jobFile)
job=jsondecode(fileread(jobFile));root=job.root;
addpath(root,fullfile(root,'src'),fullfile(root,'tests','mpc_confirm_c1'),...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','frozen_fusion_evidence'),...
    fullfile(root,'tests','dense_preview_90'),fullfile(root,'results','dense_preview_90','runtime','harness'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
for i=1:numel(job.cases)
    c=job.cases(i); templateArm='RL'; isMpc=strcmp(c.arm,'fixed');
    if isMpc, templateArm='FG'; end
    prior=load(fullfile(root,'results','headland_90_20261127','runs',['away_' c.side '_' templateArm],'run.mat'),'d','decl');
    d=prior.d;decl=prior.decl;
    dir=fullfile(job.output,'runs',c.id);assert(~isfolder(dir));mkdir(dir);
    direction="turn_left";if strcmp(c.side,'R'),direction="turn_right";end
    if strcmp(c.attitude,'toward'),heading=-10;else,heading=10;end
    sg=1;if strcmp(c.side,'R'),sg=-1;end
    d.path=reference_path_library(direction,struct('radius',c.R_m,'arcAngle',pi/2,'leadIn',c.lead_in_m,'leadOut',c.lead_out_m));
    d.row.path_id=string(c.geometry)+"_"+c.side+"_90";d.row.speed_mps=c.speed_mps;d.row.random_seed=c.seed;
    d.row.path_library_name=direction;d.row.path_total_length_m=d.path.totalLength;d.row.path_segment_count=d.path.nSegments;
    if isfield(d.path,'characterizationId'),d.path.characterizationId=d.row.path_id;end
    dur=d.path.totalLength/c.speed_mps+30;d.row.requested_duration_s=dur;
    decl.initial_errors=struct('s',2,'ey',sg*.6,'ePsi',deg2rad(sg*heading));decl.id=c.id;decl.speed_mps=c.speed_mps;
    decl.path_id=d.row.path_id;decl.radius_m=c.R_m;decl.lead_in_m=c.lead_in_m;decl.lead_out_m=c.lead_out_m;
    decl.random_seed=c.seed;decl.requested_duration_s=dur;decl.forcing.time_s(end)=dur;
    decl.confirmation_arm=c.arm;decl.confirmation_case=c;decl.study_policy=c.policy;
    store(fullfile(dir,'declaration.json'),decl);
    vehicle=init_pfcs18_params();vehicle.plant.Calpha0=decl.rhoCalpha*vehicle.plant.Calpha0;
    plant=pfcs_mismatch_plant("constant_load_force_test",vehicle,0,0,decl.forcing);
    ticRun=tic;
    if isMpc
        fixed_mpc_scenario_runner('reset');label="A";
        r=fixed_mpc_scenario_runner(d.path,c.speed_mps,"variant",decl.sensor_profile_id,c.seed,decl.initial_errors,...
            struct(),dur,decl.run_context,decl.shadow,plant);
    else
        pol=load(c.policy,'policy');label="RL";p=pol.policy;assert(~p.UseExplorationPolicy);
        runPolicy=@rl_td3_scenario_runner;if strcmp(c.arm,'dense13'),runPolicy=@dense_runtime_runner;end
        r=runPolicy(d.path,c.speed_mps,"variant",decl.sensor_profile_id,c.seed,decl.initial_errors,...
            dur,p,struct(),decl.run_context,plant);
    end
    elapsed=toc(ticRun);save(fullfile(dir,'run.mat'),'r','d','decl','elapsed','-v7.3');
    assert(r.meta.truth_isolation_wiring_verified && all(r.logs.environment.values(:,3)==0));
    s=unified_analyze(r,d,label,elapsed,1,dir,[]);
    s.id=c.id;s.actual_termination=r.termination.logical_reason;s.execution_status=r.execution_status;
    store(fullfile(dir,'summary.json'),s);fprintf('DONE %s\n',c.id);
end
end

function store(path,s)
tmp=[path '.tmp'];fp=fopen(tmp,'w');assert(fp>=0);clean=onCleanup(@()fclose(fp));
fwrite(fp,jsonencode(s,'PrettyPrint',true));clear clean;movefile(tmp,path);
end
