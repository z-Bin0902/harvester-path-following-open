function runApprovedTeacherStartupSession()
%RUNAPPROVEDTEACHERSTARTUPSESSION Exact approved package, no automatic retry.
root=fileparts(fileparts(fileparts(mfilename('fullpath')))); addpath(root,fullfile(root,'src'));
p=shared_rl.teacher_startup_protocol("draft"); p.approved=true;
p.approval_record="用户批准首三拍拟合修复包：同一1400步检查点与Adam状态，各900步BC；原方法、辅助损失、辅助损失加前三拍采样；52次轨迹/3120秒Plant/90分钟，严格固定验收，Critic/TD Actor/仲裁0，不追加训练。";
report=run_shared_rl_teacher_startup_repair(p);
assert(report.passed,'SharedRL:StartupStopped','Inspect sealed evidence. No automatic retry.');
end
