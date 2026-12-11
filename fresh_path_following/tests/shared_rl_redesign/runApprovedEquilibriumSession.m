function runApprovedEquilibriumSession()
root=getenv('SHARED_RL_RUNTIME_ROOT');assert(isfolder(root));addpath(root,fullfile(root,'src'));
p=shared_rl.equilibrium_protocol('draft');p.approved=true;
p.approval_record="用户于2026-10-19明确同意零点结构与受控动态教师拟合修复包：从4500步保护组出发，两组各最多1200步BC、200次轨迹上限、180分钟预算；任一组400步TRAIN完整动作/后段/零点门不通过则整包停止；Critic不动，不自动追加训练。";
report=run_shared_rl_equilibrium_repair(p);
assert(report.passed,'SharedRL:Stopped','Inspect sealed evidence; no automatic training or trajectory retry.');
end
