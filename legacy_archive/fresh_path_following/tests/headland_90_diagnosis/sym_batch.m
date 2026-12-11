function sym_batch(request)
% Run the existing reflected-increment projection on recorded quarter-turn setups.
j=jsondecode(fileread(request)); root=char(j.root); out=char(j.out);
put(fullfile(pwd,'entered.json'),struct('entered',true));
addpath(root,fullfile(root,'src'),fullfile(root,'tests','mpc_confirm_c1'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','frozen_fusion_evidence'), ...
    fullfile(root,'tests','symmetry_followup_20261127'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
original=fullfile(root,'results','headland_90_20261127','runs');
useFrozen=isfield(j,'use_frozen') && j.use_frozen;
runner=@rl_td3_scenario_runner;
if isfield(j,'max_step_s')
    addpath(fullfile(pwd,'diagnostic_runner'));
    runner=@sym_refined_runner;
end
for k=1:numel(j.ids)
    base=string(j.ids{k});
    id="SYM_"+base;
    if useFrozen, id="RAW_"+base; end
    folder=fullfile(out,'runs',id);
    assert(~isfolder(folder)); mkdir(folder);
    input=load(fullfile(original,base,'run.mat'),'d','decl'); d=input.d; decl=input.decl;
    assert(string(decl.id)==base && string(decl.arm)=="RL" && decl.arc_angle_deg==90 && decl.force_n==0);
    assert(decl.rhoCalpha==1.1 && ~decl.run_context.training_exploration);
    assert(all(decl.forcing.lateral_force_n==0) && decl.payload_kg==0);
    decl.id=id; decl.intervention="Exact reflected projection of M-s04; frozen network evaluated twice";
    if useFrozen, decl.intervention="Unchanged frozen M-s04, refined solver"; end
    if isfield(j,'max_step_s'), decl.max_step_s=j.max_step_s; end
    put(fullfile(folder,'declaration.json'),decl);
    source=load(decl.policy_file,'policy');
    if useFrozen, policy=source.policy; else, policy=candidate_mirror(source.policy); end
    vehicle=init_pfcs18_params(); vehicle.plant.Calpha0=decl.rhoCalpha*vehicle.plant.Calpha0;
    variant=pfcs_mismatch_plant("constant_load_force_test",vehicle,0,0,decl.forcing);
    fprintf('START %s\n',id); stopwatch=tic;
    r=runner(d.path,decl.speed_mps,"variant",decl.sensor_profile_id,decl.random_seed,...
        decl.initial_errors,decl.requested_duration_s,policy,struct(),decl.run_context,variant);
    elapsed=toc(stopwatch);
    save(fullfile(folder,'run.mat'),'r','d','decl','elapsed','-v7.3');
    assert(strcmp(r.execution_status,'COMPLETED') && strcmp(r.termination.logical_reason,'PATH_END_REACHED'));
    assert(r.meta.truth_isolation_wiring_verified);
    env=r.logs.environment; mass=r.logs.truth.values(:,38); payload=r.logs.truth.values(:,43);
    assert(all(env.values(:,3)==0) && all(env.values(:,6)==1) && all(abs(mass-7800)<1e-8) && all(payload==0));
    writetable(table(env.t(:),env.values(:,3),env.values(:,6),'VariableNames',...
        {'t_s','lateral_force_n','height_m'}),fullfile(folder,'plant_input.csv'));
    s=unified_analyze(r,d,"RL",elapsed,1,folder,[]);
    s.id=id; s.arm="RL"; s.intervention=decl.intervention; s.initial_errors=decl.initial_errors;
    s.termination=r.termination.logical_reason; s.truth_isolation_verified=true;
    s.verified_force_samples=numel(env.t); s.analysis_status="COMPLETED";
    if isfield(j,'max_step_s')
        s.solver=r.meta.plant_solver_settings;
        s.max_logged_step_s=max(diff(env.t));
        assert(s.solver.MaxStep==j.max_step_s && s.max_logged_step_s<=j.max_step_s+1e-9);
    end
    s.execution_status=r.execution_status; s.path_id=decl.path_id;
    put(fullfile(folder,'summary.json'),s);
    fprintf('FINISH %s fault=%d fallback=%d\n',id,s.fault_count,s.fallback_count);
end
end

function put(dest,value)
fid=fopen(dest+".partial",'w','n','UTF-8'); assert(fid>=0);
close=onCleanup(@()fclose(fid)); fprintf(fid,'%s\n',jsonencode(value,'PrettyPrint',true)); clear close
movefile(dest+".partial",dest);
end
