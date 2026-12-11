function runApprovedRetentionSession()
root=getenv('SHARED_RL_RUNTIME_ROOT');assert(isfolder(root));addpath(root,fullfile(root,'src'));
p=shared_rl.retention_protocol('draft');p.approved=true;
p.approval_record="用户于2026-10-19明确同意旧能力保护与动态恢复修复包：两组各1200步BC、172次轨迹上限、180分钟预算；400步TRAIN保持门不通过即停；Critic不动，不自动追加训练。";
report=run_shared_rl_retention_repair(p);
assert(report.passed,'SharedRL:Stopped','Inspect sealed evidence; no automatic training or trajectory retry.');
end
