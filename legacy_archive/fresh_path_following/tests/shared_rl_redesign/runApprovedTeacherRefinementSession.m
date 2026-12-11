function runApprovedTeacherRefinementSession()
%RUNAPPROVEDTEACHERREFINEMENTSESSION One bounded package; no retry loop.
root=fileparts(fileparts(fileparts(mfilename('fullpath')))); addpath(root,fullfile(root,'src'));
p=shared_rl.teacher_refinement_protocol("draft"); p.approved=true;
p.approval_record="用户批准三组教师拟合修复包：同一800步均衡检查点及Adam状态，各追加600步；原采样、细分时段、细分时段加8条新教师工况；56次轨迹/3120秒Plant/90分钟；固定验收，Critic、TD Actor和仲裁更新0，不自动追加训练。";
report=run_shared_rl_teacher_refinement(p);
assert(report.passed,'SharedRL:RefinementStopped','Execution stopped; inspect sealed evidence. No automatic retry.');
end
