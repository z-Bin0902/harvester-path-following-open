function continuous_worker(root,out,worker)
addpath(fullfile(root,'tests','fusion_continuous'),root,fullfile(root,'src'),fullfile(root,'tests','final_three_matrix'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','frozen_fusion_evidence'), ...
    fullfile(root,'tests','rl_plant_mismatch_pm1'),fullfile(root,'tests','rl13_mismatch_90'), ...
    fullfile(root,'tests','rl13_speed_fluctuation'),fullfile(root,'results','dense_preview_90','runtime','harness'), ...
    fullfile(root,'results','rl13_speed_fluctuation_20261130','runtime'),fullfile(root,'tests','fusion13_pilot'), ...
    fullfile(root,'results','fusion13_pilot_20261202','runtime'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
[policy,release]=load_final_rl_controller();
assert(~policy.UseExplorationPolicy && policy.cfg.Ts==.2 && isequal(policy.cfg.preview_times_s,(1:13)/5));
base=load(fullfile(root,'results','rl_initial_error_sweep_20261125','runs','E5_s16_RL','run.mat'),'d','decl');
for pair=["fixed","mhe"]
    tag="f"; if pair=="mhe", tag="mp5h"; end
    f=fullfile(root,'results','mpc_confirm_c1_20261028','matrix',tag+"_k0_s16",'predeclared.mat');
    v=load(f,'declaration');refs.high.(pair).K0=v.declaration;
end
atomicjson(fullfile(worker,'ready.json'),struct('release',release.policy.sha256));
while ~isfile(fullfile(worker,'stop'))
    req=fullfile(worker,'next.json');
    if ~isfile(req),pause(.2);continue;end
    job=jsondecode(fileread(req));
    try
        arm=string(job.arm);
        if ismember(arm,["fixed","mhe","rl"])
            final_matrix_case(job,base,policy,release,refs,out);
        elseif arm=="error"
            fusion13_case(job,policy,release);
        else
            addpath(fullfile(out,'runtime'));
            continuous_case(job,policy,release);
        end
        response=struct('ok',true);
    catch ex
        response=struct('ok',false,'error',getReport(ex,'extended','hyperlinks','off'));
    end
    delete(req);atomicjson(job.ack,response);
end
end

function atomicjson(file,value)
tmp=[char(file) '.partial'];f=fopen(tmp,'w');assert(f>=0);c=onCleanup(@()fclose(f));
fwrite(f,jsonencode(value),'char');clear c;movefile(tmp,file,'f');
end
