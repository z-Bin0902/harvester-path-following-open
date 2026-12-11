function runApprovedTrainingSession()
%RUNAPPROVEDTRAININGSESSION Explicit bounded execution; no rollout retry budget.
root=fileparts(fileparts(fileparts(mfilename('fullpath')))); addpath(root,fullfile(root,'src'));
p=shared_rl.protocol("pilot_draft"); p.approved=true;
p.approval_record="用户明确批准：教师预训练400步、Critic预热200步、TD3最多1200/600步；20轨迹/840秒Plant/90分钟；固定八条评估。";
prior=fullfile(root,'results','shared_rl_training_pilot','check_20261013_100553_269');
if isfile(fullfile(prior,'final_state.mat'))
    % Continue only the original remaining evaluations; never re-enter training.
    report=run_shared_rl_training_pilot(p,prior);
else
    report=run_shared_rl_training("pilot",p);
end
assert(report.passed,'SharedRL:PilotStopped','Pilot stopped; inspect sealed report. No automatic retry.');
end
