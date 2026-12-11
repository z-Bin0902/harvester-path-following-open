function closed_batch(request)
j=jsondecode(fileread(request));root=j.root;
addpath(root,fullfile(root,'src'),fullfile(root,'tests','mpc_confirm_c1'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','frozen_fusion_evidence'));
addpath(fullfile(pwd,'harness'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
put(fullfile(pwd,'entered.json'),struct('entered',true));
src=load(fullfile(root,'results','headland_90_20261127','runs','away_R_RL','run.mat'),'d','decl');
d=src.d;decl=src.decl;
base=load(decl.policy_file,'policy');
assert(~base.policy.UseExplorationPolicy && ~decl.run_context.training_exploration);
vehicle=init_pfcs18_params();vehicle.plant.Calpha0=decl.rhoCalpha*vehicle.plant.Calpha0;
variant=pfcs_mismatch_plant("constant_load_force_test",vehicle,0,0,decl.forcing);
for k=1:numel(j.cases)
    c=j.cases(k);folder=fullfile(j.out,'runs',c.id);
    assert(~isfolder(folder));mkdir(folder);policy=base.policy;policy.intervention=c;
    put(fullfile(folder,'declaration.json'),c);
    w=tic;
    r=closed_runner(d.path,decl.speed_mps,"variant",decl.sensor_profile_id,decl.random_seed, ...
        decl.initial_errors,decl.requested_duration_s,policy,struct(),decl.run_context,variant);
    elapsed=toc(w);
    save(fullfile(folder,'run.mat'),'r','d','decl','c','elapsed','-v7.3');
    assert(strcmp(r.execution_status,'COMPLETED') && strcmp(r.termination.logical_reason,'PATH_END_REACHED'));
    assert(r.meta.truth_isolation_wiring_verified && ~r.meta.training_exploration);
    assert(r.meta.plant_solver_settings.MaxStep==c.step && max(diff(r.logs.truth.t))<=c.step+1e-9);
    e=r.logs.environment; assert(all(e.values(:,3)==0) && all(r.logs.truth.values(:,38)==7800));
    s=unified_analyze(r,d,"RL",elapsed,1,folder,[]);s.id=c.id;
    assert(s.path_completed && s.operational_pass);
    put(fullfile(folder,'summary.json'),s);
    fprintf('DONE %s\n',c.id);
end
end

function put(dest,record)
fid=fopen(dest,'w');assert(fid>=0);cl=onCleanup(@()fclose(fid));fwrite(fid,jsonencode(record,'PrettyPrint',true));
end
