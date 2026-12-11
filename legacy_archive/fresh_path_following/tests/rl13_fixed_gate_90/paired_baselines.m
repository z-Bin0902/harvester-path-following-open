function paired_baselines(file)
job=jsondecode(fileread(file)); root=job.root;
addpath(root,fullfile(root,'src'),fullfile(root,'tests','mpc_confirm_c1'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','frozen_fusion_evidence'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
frozen=load(job.policy,'policy');assert(~frozen.policy.UseExplorationPolicy);
for i=1:numel(job.cases)
    c=job.cases(i);folder=fullfile(job.out,'runs',c.name);assert(~isfolder(folder));mkdir(folder);
    source=fullfile(job.source,[c.case_id '_r06'],'run.mat');
    archive=load(source,'d','decl');d=archive.d;decl=archive.decl;
    decl.paired_source=source;decl.id=c.name;decl.arm=c.arm;decl.gate_protocol_sha256=job.plan_sha256;
    decl=rmfield(decl,{'policy_file','network_sha256'});
    assert(decl.random_seed==c.seed && d.row.speed_mps==c.speed_mps && decl.initial_errors.ey==c.ey_m);
    assert(decl.payload_kg==0 && decl.rhoCalpha==1.1 && all(decl.forcing.lateral_force_n==0));
    base=init_pfcs18_params();base.plant.Calpha0=base.plant.Calpha0*decl.rhoCalpha;
    plant=pfcs_mismatch_plant("constant_load_force_test",base,0,0,decl.forcing);
    if strcmp(c.arm,'fixed')
        sourceCfg=fullfile(job.original,['away_' c.side '_FG'],'run.mat'); a=load(sourceCfg,'decl');
        decl.run_context=a.decl.run_context;decl.shadow=a.decl.shadow;decl.controller_source=sourceCfg;
        assert(strcmp(decl.run_context.candidate_id,'gentle_tracking_g2'));
        fixed_mpc_scenario_runner('reset');label="A";
        wall=tic;
        r=fixed_mpc_scenario_runner(d.path,c.speed_mps,"variant",decl.sensor_profile_id,c.seed,decl.initial_errors,...
            struct(),decl.requested_duration_s,decl.run_context,decl.shadow,plant);
    else
        decl.policy_file=job.policy;assert(strcmp(c.side,'L') && strcmp(c.arm,'m_s04'));
        wall=tic;label="RL";
        r=rl_td3_scenario_runner(d.path,c.speed_mps,"variant",decl.sensor_profile_id,c.seed,decl.initial_errors,...
            decl.requested_duration_s,frozen.policy,struct(),decl.run_context,plant);
    end
    elapsed=toc(wall);save(fullfile(folder,'run.mat'),'r','d','decl','elapsed','-v7.3');
    assert(r.meta.truth_isolation_wiring_verified && all(r.logs.environment.values(:,3)==0));
    s=unified_analyze(r,d,label,elapsed,1,folder,[]);
    s.id=c.name;s.arm=c.arm;s.actual_termination=r.termination.logical_reason;s.execution_status=r.execution_status;
    s.logical_time_s=r.termination.logical_time_s;
    writeResult(fullfile(folder,'declaration.json'),decl);writeResult(fullfile(folder,'result.json'),s);
    fprintf('DONE %s %s\n',c.name,s.actual_termination);
end
end

function writeResult(file,data)
tmp=[file '.tmp'];fid=fopen(tmp,'w');assert(fid>=0);guard=onCleanup(@()fclose(fid));
fwrite(fid,jsonencode(data,'PrettyPrint',true));clear guard;movefile(tmp,file);
end
