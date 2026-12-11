function runApprovedStartupRepairSession()
%RUNAPPROVEDSTARTUPREPAIRSESSION Exact approved package, with no retry loop.
root=fileparts(fileparts(fileparts(mfilename('fullpath')))); addpath(root,fullfile(root,'src'));
p=shared_rl.protocol("startup_repair_draft"); p.approved=true;
p.approval_record="用户批准教师预训练修复包：同一400步检查点各追加400步，均匀与起步均衡对照；24轨迹/1440秒Plant/90分钟；Critic及TD Actor更新0，固定验收，不追加训练。";
report=run_shared_rl_startup_repair(p);
assert(report.passed,'SharedRL:StartupRepairStopped','Execution stopped; inspect sealed evidence. No automatic retry.');
end
