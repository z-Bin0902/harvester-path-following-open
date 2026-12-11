function confirm_precision_batch(request)
j=jsondecode(fileread(request)); root=j.root;
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','frozen_fusion_evidence'),fullfile(root,'tests','mpc_confirm_c1'), ...
    fullfile(root,'tests','dense_preview_90'),fullfile(root,'results','dense_preview_90','runtime','harness'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'), ...
    'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
for k=1:numel(j.cases)
    c=j.cases(k); id=c.id; template=fullfile(j.prior,'runs',id);
    saved=load(fullfile(template,'run.mat'),'d','decl');
    d=saved.d; decl=saved.decl;
    assert(strcmp(decl.id,id) && decl.arc_angle_deg==90 && decl.force_n==0 && decl.speed_mps==.85 && decl.radius_m==5.7);
    assert(strcmp(c.side,'R') && strcmp(decl.confirmation_arm,c.arm) && isequal(decl.confirmation_case,c));
    target=fullfile(j.out,'runs',id);assert(~isfolder(target));mkdir(target);
    decl.posthoc_precision=struct('original_run',template,'previous_step_s',.01,'current_step_s',.005,'controller_period_s',.2);
    put(fullfile(target,'declaration.json'),decl);
    vehicle=init_pfcs18_params();vehicle.plant.Calpha0=vehicle.plant.Calpha0*decl.rhoCalpha;
    model=pfcs_mismatch_plant("constant_load_force_test",vehicle,0,0,decl.forcing);
    ticRun=tic;
    if strcmp(c.arm,'fixed')
        fixed_mpc_scenario_runner('reset');shadow=decl.shadow;
        shadow.plant_solver=struct('solver',"ode15s",'max_step_s',.005);
        r=fixed_mpc_scenario_runner(d.path,c.speed_mps,"variant",decl.sensor_profile_id,c.seed, ...
            decl.initial_errors,struct(),decl.requested_duration_s,decl.run_context,shadow,model);
        assert(r.meta.harness.max_step_s==.005); label="A";
    else
        savedPolicy=load(c.policy,'policy');p=savedPolicy.policy;
        assert(~p.UseExplorationPolicy && p.cfg.Ts==.2);p.cfg.runtime_max_step_s=.005;
        r=dense_runtime_runner(d.path,c.speed_mps,"variant",decl.sensor_profile_id,c.seed, ...
            decl.initial_errors,decl.requested_duration_s,p,struct(),decl.run_context,model);
        assert(r.meta.plant_solver_settings.MaxStep==.005);label="RL";
    end
    elapsed=toc(ticRun);save(fullfile(target,'run.mat'),'r','d','decl','elapsed','-v7.3');
    assert(r.meta.truth_isolation_wiring_verified && all(r.logs.environment.values(:,3)==0));
    s=unified_analyze(r,d,label,elapsed,1,target,[]);s.id=id;
    s.actual_termination=r.termination.logical_reason;s.execution_status=r.execution_status;
    s.max_truth_step_s=max(diff(r.logs.truth.t));s.max_env_step_s=max(diff(r.logs.environment.t));
    assert(abs(s.max_truth_step_s-.005)<1e-9 && abs(s.max_env_step_s-.005)<1e-9);
    put(fullfile(target,'summary.json'),s);fprintf('DONE %s\n',id);
end
end

function put(path,v)
tmp=[path '.tmp'];f=fopen(tmp,'w');assert(f>=0);cleanup=onCleanup(@()fclose(f));
fwrite(f,jsonencode(v,'PrettyPrint',true));clear cleanup;movefile(tmp,path);
end
