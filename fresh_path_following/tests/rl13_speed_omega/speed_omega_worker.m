function speed_omega_worker(root,out,worker)
% Validate all frozen route geometries before any of the workers can run a test.
addpath(fullfile(root,'tests','rl13_omega_reversals'));
[~,label]=fileparts(worker);
if strcmp(label,'w1')
    lock=jsondecode(fileread(fullfile(out,'design_lock.json')));
    reversal_check_paths(root,out,lock.protocol_sha256);
end
reversal_worker(root,out,worker);
end
