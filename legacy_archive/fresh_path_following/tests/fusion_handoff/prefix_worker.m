function prefix_worker(root,out,worker)
addpath(root,fullfile(root,'src'),fullfile(root,'tests','fusion13_pilot'), ...
    fullfile(root,'tests','rl13_mismatch_90'),fullfile(root,'tests','rl13_speed_fluctuation'), ...
    fullfile(root,'results','rl13_speed_fluctuation_20261130','runtime'), ...
    fullfile(root,'results','fusion13_pilot_20261202','runtime'), ...
    fullfile(root,'results','dense_preview_90','runtime','harness'),fullfile(out,'runtime'));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
[pol,rel]=load_final_rl_controller();writeJson(fullfile(worker,'ready.json'),struct('hash',rel.policy.sha256));
while ~isfile(fullfile(worker,'stop'))
    path=fullfile(worker,'next.json');if ~isfile(path),pause(.2);continue;end
    job=jsondecode(fileread(path));
    try
        prefix_case(job,pol,rel,out);reply=struct('ok',true);
    catch ex
        reply=struct('ok',false,'error',getReport(ex,'extended','hyperlinks','off'));
    end
    delete(path);writeJson(job.ack,reply);
end
prefix_runner("reset");
end

function writeJson(file,value)
t=[file '.partial'];id=fopen(t,'w');assert(id>=0);c=onCleanup(@()fclose(id));fwrite(id,jsonencode(value),'char');clear c;movefile(t,file,'f');
end
