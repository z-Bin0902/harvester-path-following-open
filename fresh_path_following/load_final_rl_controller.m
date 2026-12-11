function [policy, release] = load_final_rl_controller()
%LOAD_FINAL_RL_CONTROLLER Load the adopted standalone steering policy.
%   POLICY includes the deterministic actor, observation scales and steering
%   limits. RELEASE identifies the checkpoint for recording new comparisons.
root = fileparts(mfilename('fullpath'));
release = jsondecode(fileread(fullfile(root, 'models', 'final_rl_controller.json')));
policyFile = fullfile(root, release.policy.file);

[fid, message] = fopen(policyFile, 'rb');
assert(fid >= 0, 'PFCS:FinalRL:OpenCheckpoint', ...
    'Cannot open the adopted RL checkpoint %s (%s).', policyFile, message);
closeFile = onCleanup(@() fclose(fid));
bytes = fread(fid, Inf, '*uint8');
digest = java.security.MessageDigest.getInstance('SHA-256');
digest.update(typecast(bytes, 'int8'));
hex = lower(reshape(dec2hex(typecast(digest.digest(), 'uint8'), 2).', 1, []));
assert(strcmp(hex, release.policy.sha256), 'PFCS:FinalRL:CheckpointHash', ...
    'The checkpoint does not match the adopted RL release: %s', policyFile);
clear closeFile

saved = load(policyFile, 'policy');
policy = saved.policy;
assert(isa(policy.actor, 'dlnetwork') && ~policy.UseExplorationPolicy, ...
    'PFCS:FinalRL:Actor', 'The adopted policy requires a deterministic dlnetwork actor.');
end
