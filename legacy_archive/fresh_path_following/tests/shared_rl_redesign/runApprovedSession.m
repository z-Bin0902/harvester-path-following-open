function runApprovedSession()
%RUNAPPROVEDSESSION One clean process, bounded to 30 minutes externally.
% At most one targeted corrective rerun, only on an explicit file signal.
root=fileparts(fileparts(fileparts(mfilename('fullpath')))); addpath(root);
watch=tic; report=run_shared_rl_verification();
if ~report.passed
    request=fullfile(root,'results','shared_rl_redesign_validation', ...
        char("repair_request_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+".txt"));
    fprintf('SHARED_RL_AWAIT_REPAIR %s\n',request);
    while toc(watch)<1740 && ~isfile(request), pause(1); end
    if isfile(request)
        rehash; report=run_shared_rl_verification();
    end
end
assert(report.passed,'SharedRL:VerificationFailed','Offline verification did not pass within the approved session.');
end
