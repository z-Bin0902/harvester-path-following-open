function readout_worker(root,out,worker)
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','frozen_fusion_evidence'),fullfile(root,'tests','rl_plant_mismatch_pm1'), ...
    fullfile(root,'tests','rl13_mismatch_90'),fullfile(root,'tests','rl13_speed_fluctuation'), ...
    fullfile(root,'results','dense_preview_90','runtime','harness'), ...
    fullfile(root,'results','rl13_speed_fluctuation_20261130','runtime'), ...
    fullfile(root,'tests','joint_mismatch_online'),fullfile(root,'results','joint_mismatch_online_20261207','runtime'));
addpath(fullfile(root,'tests','online_omega_bends'),fullfile(root,'tests','online_omega_bends','readout_suite'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
[policy,release]=load_final_rl_controller();
assert(strcmp(release.checkpoint,'ppo15') && policy.cfg.Ts==.2);
base=load(fullfile(root,'results','rl_initial_error_sweep_20261125','runs','E5_s16_RL','run.mat'),'d','decl');
bend_json(fullfile(worker,'ready.json'),struct('checkpoint',release.checkpoint));
while ~isfile(fullfile(worker,'stop'))
    file=fullfile(worker,'next.json');
    if ~isfile(file),pause(.2);continue;end
    job=jsondecode(fileread(file));
    try
        readout_case(root,out,job,base,policy,release);
        reply=struct('ok',true);
    catch err
        reply=struct('ok',false,'error',getReport(err,'extended','hyperlinks','off'));
    end
    delete(file);bend_json(job.ack,reply);
end
end
