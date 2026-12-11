function fusion13_worker(root,out,worker)
addpath(root,fullfile(root,'src'),fullfile(root,'tests','final_three_matrix'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','frozen_fusion_evidence'), ...
    fullfile(root,'tests','rl_plant_mismatch_pm1'),fullfile(root,'tests','rl13_mismatch_90'), ...
    fullfile(root,'tests','rl13_speed_fluctuation'),fullfile(root,'results','dense_preview_90','runtime','harness'), ...
    fullfile(root,'results','rl13_speed_fluctuation_20261130','runtime'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
[policy,release]=load_final_rl_controller();
assert(~policy.UseExplorationPolicy && policy.cfg.Ts==.2 && isequal(policy.cfg.preview_times_s,(1:13)/5));
base=load(fullfile(root,'results','rl_initial_error_sweep_20261125','runs','E5_s16_RL','run.mat'),'d','decl');
for mode=["low","high"]
    names=["fg","mpg"]; series=13;
    if mode=="high", names=["f","mp5h"]; series=16; end
    labels=["fixed","mhe"];
    for j=1:2
        file=fullfile(root,'results','mpc_confirm_c1_20261028','matrix',sprintf('%s_k0_s%02d',names(j),series),'predeclared.mat');
        ref=load(file,'declaration'); refs.(mode).(labels(j)).K0=ref.declaration;
    end
end
writeJson(fullfile(worker,'ready.json'),struct('release',release.policy.sha256));
while ~isfile(fullfile(worker,'stop'))
    request=fullfile(worker,'next.json');
    if ~isfile(request), pause(.2); continue; end
    job=jsondecode(fileread(request));
    try
        if ismember(string(job.arm),["rl","fixed","mhe"])
            final_matrix_case(job,base,policy,release,refs,out);
        else
            addpath(fullfile(out,'runtime'));
            fusion13_case(job,policy,release);
        end
        response=struct('ok',true);
    catch ex
        response=struct('ok',false,'error',getReport(ex,'extended','hyperlinks','off'));
    end
    delete(request); writeJson(job.ack,response);
end
end

function writeJson(file,data)
tmp=[char(file) '.tmp']; f=fopen(tmp,'w'); assert(f>=0); guard=onCleanup(@()fclose(f));
fwrite(f,jsonencode(data),'char'); clear guard; movefile(tmp,file,'f');
end
