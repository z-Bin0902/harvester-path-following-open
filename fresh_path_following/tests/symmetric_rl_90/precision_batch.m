function precision_batch(request)
% Run the known step-sensitive outward-facing case with a 5 ms integration cap.
j = jsondecode(fileread(request));
root = char(j.root);
out = char(j.out);
addpath(root, fullfile(root,'src'), fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','frozen_fusion_evidence'), fullfile(root,'tests','mpc_confirm_c1'));
if strcmp(j.batch,'candidate'), addpath(fullfile(pwd,'harness')); end
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'), ...
    'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
record(fullfile(pwd,'entered.json'),struct('entered',true));
for k = 1:numel(j.ids)
    id = string(j.ids{k}); tokens = split(id,'_'); side = tokens(1); arm = tokens(2);
    srcArm = arm; if arm=="candidate", srcArm="RL"; end
    src = fullfile(root,'results','headland_90_20261127','runs',"away_"+side+"_"+srcArm);
    input = load(fullfile(src,'run.mat'),'d','decl');
    d = input.d; decl = input.decl;
    assert(decl.force_n==0 && decl.arc_angle_deg==90 && decl.speed_mps==1 && decl.payload_kg==0);
    dest = fullfile(out,'runs',id); assert(~isfolder(dest)); mkdir(dest);
    record(fullfile(dest,'source.json'),struct('source',src,'id',id,'max_step_s',.005,'policy',j.policy));
    vehicle = init_pfcs18_params(); vehicle.plant.Calpha0 = vehicle.plant.Calpha0 * decl.rhoCalpha;
    variant = pfcs_mismatch_plant("constant_load_force_test",vehicle,0,0,decl.forcing);
    stopwatch = tic;
    if arm=="candidate"
        z = load(j.policy,'policy'); assert(~z.policy.UseExplorationPolicy);
        r = sym_refined_runner(d.path,decl.speed_mps,"variant",decl.sensor_profile_id,decl.random_seed, ...
            decl.initial_errors,decl.requested_duration_s,z.policy,struct(),decl.run_context,variant);
        label = "RL";
        assert(r.meta.plant_solver_settings.MaxStep==.005);
    else
        fixed_mpc_scenario_runner('reset');
        shadow = decl.shadow; shadow.plant_solver = struct('solver',"ode15s",'max_step_s',.005);
        r = fixed_mpc_scenario_runner(d.path,decl.speed_mps,"variant",decl.sensor_profile_id,decl.random_seed, ...
            decl.initial_errors,struct(),decl.requested_duration_s,decl.run_context,shadow,variant);
        label = "A"; if arm=="MHE", label="D"; end
        assert(r.meta.harness.max_step_s==.005);
    end
    elapsed = toc(stopwatch); save(fullfile(dest,'run.mat'),'r','d','decl','elapsed','-v7.3');
    assert(strcmp(r.execution_status,'COMPLETED') && r.meta.truth_isolation_wiring_verified);
    env = r.logs.environment; maxStep = max(diff(env.t));
    assert(maxStep<=.005+1e-9 && all(env.values(:,3)==0) && all(r.logs.truth.values(:,43)==0));
    s = unified_analyze(r,d,label,elapsed,1,dest,[]);
    s.max_logged_step_s = maxStep; s.request_id = id; s.end_reason = r.termination.logical_reason;
    record(fullfile(dest,'summary.json'),s);
    fprintf('FINE_DONE %s %s\n',id,s.end_reason);
end
end

function record(file,obj)
fid=fopen(file+".partial",'w','n','UTF-8'); assert(fid>=0);
c=onCleanup(@()fclose(fid)); fprintf(fid,'%s\n',jsonencode(obj,'PrettyPrint',true));
clear c; movefile(file+".partial",file);
end
