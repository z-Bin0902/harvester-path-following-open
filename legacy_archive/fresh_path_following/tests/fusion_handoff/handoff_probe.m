function handoff_probe(root,out)
addpath(root,fullfile(root,'src'),fullfile(root,'tests','fusion13_pilot'), ...
    fullfile(root,'tests','rl13_mismatch_90'),fullfile(root,'tests','rl13_speed_fluctuation'), ...
    fullfile(root,'results','rl13_speed_fluctuation_20261130','runtime'), ...
    fullfile(root,'results','fusion13_pilot_20261202','runtime'), ...
    fullfile(root,'results','dense_preview_90','runtime','harness'),fullfile(out,'runtime'));
spec=fullfile(out,'preflight','turn1');cd(spec);
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
[pol,release]=load_final_rl_controller();
for arm=["capture","replay"]
    j=jsondecode(fileread(fullfile(spec,arm,'request.json')));
    handoff_case(j,pol,release,out);
end
end
