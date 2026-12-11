function runApprovedSpeedCurveSession()
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));addpath(root,fullfile(root,'src'));
p=shared_rl.speed_curve_protocol('draft');p.approved=true;
p.approval_record="用户于2026-10-19回复‘可以，继续’，批准三组速度曲率覆盖及恢复BC修复：冻结权重对照、覆盖组、恢复主组；新增BC各0/1800/1800；144次轨迹、18000秒Plant、180分钟MATLAB窗口；保留全部阈值，Critic/TD Actor/仲裁0，不追加训练。";
report=run_shared_rl_speed_curve_repair(p);
assert(report.passed,'SharedRL:Stopped','Inspect sealed evidence; no automatic additional training or trajectory retry.');
end
