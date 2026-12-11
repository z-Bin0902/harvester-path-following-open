function runApprovedSpeedBranchSession()
root=getenv('SHARED_RL_RUNTIME_ROOT');assert(isfolder(root));addpath(root,fullfile(root,'src'));
p=shared_rl.speed_branch_protocol('draft');p.approved=true;
p.approval_record="用户于2026-10-19明确同意保留上下文与速度分支两组修复：4500步保护组初始化，共用16条4900步冻结主组恢复轨迹；两组各最多1200步BC、212次轨迹上限、180分钟预算；400步完整TRAIN门任一组失败则整包停止。Critic不动，不自动追加训练。";
report=run_shared_rl_speed_branch_repair(p);
assert(report.passed,'SharedRL:Stopped','Inspect sealed evidence; no automatic training or trajectory retry.');
end
