function pool_worker(root,out,folder)
% Native simulations share the production sensor, projection and actuator.
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','frozen_fusion_evidence'),fullfile(root,'tests','rl_plant_mismatch_pm1'), ...
    fullfile(root,'tests','rl13_mismatch_90'),fullfile(root,'tests','rl13_speed_fluctuation'), ...
    fullfile(root,'results','dense_preview_90','runtime','harness'), ...
    fullfile(root,'results','rl13_speed_fluctuation_20261130','runtime'), ...
    fullfile(root,'tests','joint_mismatch_online'),fullfile(root,'results','joint_mismatch_online_20261207','runtime'), ...
    fullfile(root,'tests','online_omega_bends'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
[policy,release]=load_final_rl_controller();
assert(strcmp(release.checkpoint,'ppo15') && policy.cfg.Ts==.2);
base=load(fullfile(root,'results','rl_initial_error_sweep_20261125','runs','E5_s16_RL','run.mat'),'d','decl');
bend_json(fullfile(folder,'ready.json'),struct('ready',true));
while ~isfile(fullfile(folder,'stop'))
    next=fullfile(folder,'next.json');
    if ~isfile(next),pause(.12);continue;end
    job=jsondecode(fileread(next));
    try
        pool_case(root,out,job,base,policy,release);
        ack=struct('ok',true);
    catch err
        ack=struct('ok',false,'error',getReport(err,'extended','hyperlinks','off'));
    end
    delete(next);bend_json(job.ack,ack);
end
end
