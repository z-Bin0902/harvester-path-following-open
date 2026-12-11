function mismatch90_batch(file)
job=jsondecode(fileread(file));root=job.root;plan=jsondecode(fileread(job.plan));
addpath(root,fullfile(root,'src'),fullfile(root,'tests','mpc_confirm_c1'),fullfile(root,'tests','frozen_fusion_evidence'),...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','rl_plant_mismatch_pm1'),...
    fullfile(root,'tests','dense_preview_90'),fullfile(root,'results','dense_preview_90','runtime','harness'),fullfile(job.out,'runtime'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
z=load(plan.m_s04_path,'policy');pol.m_s04=z.policy;pol.bc13=dense_runtime_policy(z.policy,plan.source_weights.bc13.path,true);
z=load(plan.source_weights.r06.path,'policy');pol.r06=z.policy;
assert(isequaln(pol.bc13.cfg,pol.r06.cfg) && ~pol.m_s04.UseExplorationPolicy && ~pol.bc13.UseExplorationPolicy && ~pol.r06.UseExplorationPolicy);
nominal=init_pfcs18_params();
assert(nominal.plant.steerWn==plan.levels.k0.physical_wn && nominal.plant.steerZeta==plan.levels.k0.physical_zeta);
for sd={'L','R'}
    side=sd{1};
    for name={'fixed','mhe'}
        arm=name{1};tag='FG';if strcmp(arm,'mhe'),tag='MHE';end
        seed=load(fullfile(job.head,['away_' side '_' tag],'run.mat'),'decl','r');
        ref.(side).(arm)=struct('ctx',seed.decl.run_context,'shadow',seed.decl.shadow,'meta',pm1_meta(seed.r));
    end
end
for i=1:numel(job.tasks)
    task=job.tasks(i);folder=task.directory;assert(~isfolder(folder));mkdir(folder);
    src=load(fullfile(job.archive,[task.case_id '_r06'],'run.mat'),'d','decl');d=src.d;decl=src.decl;
    lev=plan.levels.(task.level);base=nominal;base.plant.Calpha0=nominal.plant.Calpha0*plan.levels.k0.rho_calpha;
    physical=nominal;physical.plant.Calpha0=nominal.plant.Calpha0*lev.rho_calpha;
    physical.plant.steerWn=lev.physical_wn;physical.plant.steerZeta=lev.physical_zeta;
    pair.nominal=pfcs_mismatch_plant("constant_load_force_test",base,0,0,decl.forcing);
    pair.actual=pfcs_mismatch_plant("constant_load_force_test",physical,0,lev.payload_kg,decl.forcing);
    assert(all(decl.forcing.lateral_force_n==0) && strcmp(decl.sensor_profile_id,'SENS-IDEAL-SYNC'));
    decl=rmfield(decl,{'network_sha256','policy_file'});decl.arm=task.arm;decl.condition=task.level;
    decl.rhoCalpha=lev.rho_calpha;decl.payload_kg=lev.payload_kg;decl.load_id='variant';
    decl.physical_steer_wn=lev.physical_wn;decl.physical_steer_zeta=lev.physical_zeta;decl.case_id=task.case_id;
    decl.id=[task.level '_' task.case_id '_' task.arm];decl.controller_nominal_condition='k0';decl.parity=task.parity;
    isMpc=ismember(task.arm,{'fixed','mhe'});
    if isMpc
        refinfo=ref.(task.side).(task.arm);decl.run_context=refinfo.ctx;decl.shadow=refinfo.shadow;
        label="A";if strcmp(task.arm,'mhe'),label="D";end
    else
        label="RL";decl.policy_file=plan.m_s04_path;
        if ~strcmp(task.arm,'m_s04'),decl.policy_file=plan.source_weights.(task.arm).path;end
    end
    writeResult(fullfile(folder,'declaration.json'),decl);
    fprintf('START %s\n',decl.id);wall=tic;
    if isMpc
        if strcmp(task.level,'k0') && ~task.parity
            runner=@fixed_mpc_scenario_runner;variant=pair.nominal;
        else
            runner=@mismatch90_mpc_runner;variant=pair;
        end
        runner('reset');
        r=runner(d.path,d.row.speed_mps,"variant",decl.sensor_profile_id,decl.random_seed,decl.initial_errors,...
            struct(),decl.requested_duration_s,decl.run_context,decl.shadow,variant);
    else
        runner=@dense_runtime_runner;if strcmp(task.arm,'m_s04'),runner=@rl_td3_scenario_runner;end
        r=runner(d.path,d.row.speed_mps,"variant",decl.sensor_profile_id,decl.random_seed,decl.initial_errors,...
            decl.requested_duration_s,pol.(task.arm),struct(),decl.run_context,pair.actual);
    end
    elapsed=toc(wall);native=fullfile(folder,'run.mat');save(native,'r','d','decl','elapsed','-v7.3');
    assert(strcmp(r.execution_status,'COMPLETED') || strcmp(r.execution_status,'SKIPPED') || ~isempty(r.logs.truth.t));
    if isempty(r.logs.truth.t)
        summary=struct('path_completed',false,'execution_status',r.execution_status,'binding_verified',false,'native_termination',r.termination.logical_reason,'elapsed',elapsed);
        if isfield(r,'reason'),summary.reason=r.reason;end
        writeResult(fullfile(folder,'result.json'),summary);fprintf('NO_TRAJECTORY %s\n',decl.id);continue;
    end
    assert(r.meta.truth_isolation_wiring_verified && all(r.logs.environment.values(:,3)==0));
    m=pm1_meta(r);pred=struct();
    if isMpc
        assert(isequaln(m.nominal,refinfo.meta.nominal) && isequaln(m.report,refinfo.meta.report),'Mismatch leaked into MPC prior.');
        assert(r.meta.controller_summary.frozen_before_plant_override && ~r.meta.controller_summary.runtime_truth_reads_allowed);
        pred=m.nominal;
    end
    assert(max(abs(m.plant.calpha0_n_per_rad(:)-physical.plant.Calpha0(:)))<1e-8);
    assert(m.plant.payload_kg==lev.payload_kg && all(abs(r.logs.truth.values(:,38)-(7800+lev.payload_kg))<1e-8));
    assert(all(abs(r.logs.truth.values(:,43)-lev.payload_kg)<1e-8) && abs(m.plant.mass_kg-7800-lev.payload_kg)<1e-8);
    s=unified_analyze(r,d,label,elapsed,1,folder,[]);
    s.arm=task.arm;s.case_id=task.case_id;s.level=task.level;s.native_termination=r.termination.logical_reason;
    s.execution_status=r.execution_status;s.logical_time_s=r.termination.logical_time_s;
    s.binding_verified=true;s.plant=m.plant;s.prior=pred;s.fingerprint=m.report;s.physical_wn=lev.physical_wn;s.physical_zeta=lev.physical_zeta;
    s.elapsed=elapsed;writeResult(fullfile(folder,'result.json'),s);fprintf('DONE %s %s\n',decl.id,s.native_termination);
end
end

function writeResult(file,data)
tmp=[file '.tmp'];fid=fopen(tmp,'w');assert(fid>=0);guard=onCleanup(@()fclose(fid));
fwrite(fid,jsonencode(data,'PrettyPrint',true));clear guard;movefile(tmp,file);
end
