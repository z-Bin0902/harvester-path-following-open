function runApprovedClosedLoopSession()
%RUNAPPROVEDCLOSEDLOOPSESSION One clean process, at most one targeted repair.
root=fileparts(fileparts(fileparts(mfilename('fullpath')))); addpath(root,fullfile(root,'src'));
watch=tic; [report,session]=run_shared_rl_closed_loop_verification();
if report.passed, return; end
request=fullfile(root,'results','shared_rl_closed_loop_validation', ...
    char("repair_request_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+".json"));
fprintf('SHARED_RL_AWAIT_REPAIR %s\n',request);
while toc(watch)<1740
    if isfile(request)
        repair=jsondecode(fileread(request));
        if isfield(repair,'retry_tests'), session.retry_tests=string(repair.retry_tests); end
        rehash; clear sharedRlCollectorTest;
        [report,~]=run_shared_rl_closed_loop_verification(session);
        assert(report.passed,'SharedRL:Acceptance','The one permitted targeted correction did not pass.');
        return;
    end
    pause(1);
end
error('SharedRL:SessionBudget','Stopped at the approved session limit without a successful repair.');
end
