function cumulative_worker(root,out,worker)
% Independent MATLAB processes share only immutable configurations and completed runs.
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','frozen_fusion_evidence'),fullfile(root,'tests','rl_plant_mismatch_pm1'), ...
    fullfile(root,'tests','rl13_mismatch_90'),fullfile(root,'tests','rl13_speed_fluctuation'), ...
    fullfile(root,'results','dense_preview_90','runtime','harness'), ...
    fullfile(root,'results','rl13_speed_fluctuation_20261130','runtime'));
addpath(fullfile(root,'tests','fusion_continuous'),fullfile(root,'tests','fusion13_pilot'), ...
    fullfile(root,'results','fusion13_pilot_20261202','runtime'),fullfile(root,'tests','joint_mismatch_online'),fullfile(root,'results','joint_mismatch_online_20261207','runtime'),fullfile(out,'runtime'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
[policy,release]=load_final_rl_controller();
base=load(fullfile(root,'results','rl_initial_error_sweep_20261125','runs','E5_s16_RL','run.mat'),'d','decl');
assert(strcmp(release.checkpoint,'ppo15') && policy.cfg.Ts==.2 && isequal(policy.cfg.preview_times_s,(1:13)/5));
for k=0:4
    for mode=["low","high"]
        arms=["fg","mpg"]; n=13;
        if mode=="high", arms=["f","mp5h"];n=16;end
        labels=["fixed","mhe"];
        for j=1:2
            f=fullfile(root,'results','mpc_confirm_c1_20261028','matrix',sprintf('%s_k%d_s%02d',arms(j),k,n),'predeclared.mat');
            a=load(f,'declaration'); refs.(mode).(labels(j)).(sprintf('K%d',k))=a.declaration;
        end
    end
end
saveJson(fullfile(worker,'ready.json'),struct('checkpoint',release.checkpoint));
while ~isfile(fullfile(worker,'stop'))
    request=fullfile(worker,'next.json');
    if ~isfile(request),pause(.25);continue;end
    job=jsondecode(fileread(request));
    try
        cumulative_case(job,base,policy,release,refs,out);
        reply=struct('ok',true);
    catch err
        reply=struct('ok',false,'identifier',err.identifier,'error',getReport(err,'extended','hyperlinks','off'));
    end
    delete(request);saveJson(job.ack,reply);
end
end


function saveJson(file,data)
tmp=[char(file) '.tmp'];fid=fopen(tmp,'w');assert(fid>=0);guard=onCleanup(@()fclose(fid));fwrite(fid,jsonencode(data),'char');clear guard;movefile(tmp,file,'f');
end
