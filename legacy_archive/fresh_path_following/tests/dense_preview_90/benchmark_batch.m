function benchmark_batch(request)
% Run the sealed dense actor on paths that are exactly the sparse evaluation paths.
job=jsondecode(fileread(request)); root=job.root;
old=fullfile(root,'results','symmetric_rl_90','evaluation','runs');
rt=fullfile(root,'results','dense_preview_90','runtime','harness');
addpath(root,fullfile(root,'src'),fullfile(root,'tests','dense_preview_90'),rt, ...
    fullfile(root,'tests','mpc_confirm_c1'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','frozen_fusion_evidence'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
record(fullfile(pwd,'entered.json'),struct('entered',true));
policydata=load(job.policy,'policy');
for k=1:numel(job.cases)
    c=job.cases(k); id=c.id;
    template=string(c.track)+"_"+c.level+"_"+c.side+"_NEW";
    base=load(fullfile(old,template,'run.mat'),'d','decl');d=base.d;decl=base.decl;
    assert(strcmp(decl.level,c.level) && strcmp(decl.side,c.side) && strcmp(decl.track,c.track));
    assert(decl.random_seed==c.seed && decl.radius_m==c.radius_m && decl.speed_mps==c.speed_mps);
    assert(decl.initial_errors.ey==c.ey_m && abs(rad2deg(decl.initial_errors.ePsi)-c.heading_deg)<1e-9);
    decl.id=id;decl.arm='DENSE';decl.policy_file=job.policy;decl.max_step_s=c.step;
    decl.policy_at_launch=job.lock;
    dest=fullfile(job.out,'runs',id);assert(~isfolder(dest));mkdir(dest);
    record(fullfile(dest,'declaration.json'),decl);
    vehicle=init_pfcs18_params();vehicle.plant.Calpha0=decl.rhoCalpha*vehicle.plant.Calpha0;
    variant=pfcs_mismatch_plant("constant_load_force_test",vehicle,0,0,decl.forcing);
    policy=policydata.policy;policy.cfg.runtime_max_step_s=c.step;
    assert(~policy.UseExplorationPolicy && ~decl.run_context.training_exploration && policy.cfg.Ts==.2);
    start=tic;
    r=dense_runtime_runner(d.path,decl.speed_mps,"variant",decl.sensor_profile_id,c.seed, ...
      decl.initial_errors,decl.requested_duration_s,policy,struct(),decl.run_context,variant);
    elapsed=toc(start);save(fullfile(dest,'run.mat'),'r','d','decl','elapsed','-v7.3');
    s=struct('id',id,'arm','DENSE','execution_status',r.execution_status,'analysis_status','NO_TRAJECTORY', ...
             'termination',r.termination.logical_reason,'path_completed',false);
    if isfield(r,'logs') && ~isempty(r.logs.truth.t)
        assert(r.meta.truth_isolation_wiring_verified);
        e=r.logs.environment;
        assert(all(e.values(:,3)==0) && all(e.values(:,6)==1) && all(r.logs.truth.values(:,38)==7800));
        s=unified_analyze(r,d,"RL",elapsed,1,dest,[]);s.id=id;s.arm='DENSE';
        s.execution_status=r.execution_status;s.termination=r.termination.logical_reason;s.analysis_status='COMPLETED';
        s.truth_isolation_verified=true;s.initial_errors=decl.initial_errors;s.verified_force_samples=numel(e.t);
        s.max_logged_step_s=max(diff(r.logs.truth.t));assert(s.max_logged_step_s<=c.step+1e-9);
        writetable(table(e.t(:),e.values(:,3),e.values(:,6),'VariableNames', ...
            {'t_s','lateral_force_n','height_m'}),fullfile(dest,'plant_input.csv'));
    end
    record(fullfile(dest,'summary.json'),s);fprintf('DONE %s %s\n',id,s.execution_status);
end
end

function record(path,v)
path=char(path);
fid=fopen([path '.tmp'],'w');assert(fid>=0);tidy=onCleanup(@()fclose(fid));
fwrite(fid,jsonencode(v,'PrettyPrint',true));clear tidy;movefile([path '.tmp'],path,'f');
end
