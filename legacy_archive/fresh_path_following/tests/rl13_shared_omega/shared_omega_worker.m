function shared_omega_worker(root,out,worker)
addpath(fullfile(root,'tests','rl13_omega_reversals'),fullfile(root,'tests','rl13_speed_fluctuation'), ...
    fullfile(root,'results','rl13_speed_fluctuation_20261130','runtime'),fullfile(out,'runtime'));
[~,label]=fileparts(worker);
if strcmp(label,'w1')
    lock=jsondecode(fileread(fullfile(out,'design_lock.json')));
    reversal_check_paths(root,out,lock.protocol_sha256);
end
shared_native_worker(root,out,worker,fullfile(root,'results','rl13_omega_focus_20261128','candidate.mat'));
end
