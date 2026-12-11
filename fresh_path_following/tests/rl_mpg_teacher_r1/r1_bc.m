function r1_bc(root,out,dataDir)
%R1_BC Step 3 of docs/RL_MPG_TEACHER_R1_PROTOCOL.md: fresh Actor (rng = cfg.learn.seed) cloned on the MPG TRAIN
% samples with the existing learner pretrain; the checkpoint is selected on the HOLDOUT increment RMSE.
root=char(root); out=char(out); dataDir=char(dataDir);
addpath(root,fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
z=load(fullfile(dataDir,'teacher_data.mat'),'expertTrain','expertHoldout','cfg'); cfg=z.cfg;
expert=rmfield(z.expertTrain,'scene'); validation=rmfield(z.expertHoldout,'scene');
rng(cfg.learn.seed,'twister');
s=rl_td3_preview_learner("create",cfg);
[s,report]=rl_td3_preview_learner("pretrain",s,expert,validation);
policy=rl_td3_preview_learner("policy",s); actor=s.actor; %#ok<NASGU>
a=double(extractdata(predict(s.actor,dlarray(expert.obs,'CB'))));
report.train_increment_rmse=sqrt(mean((a-double(expert.action)).^2));
report.seed=cfg.learn.seed;
save(fullfile(out,'bc_policy.mat'),'policy','actor','report','-v7.3');
writetable(report.epochs,fullfile(out,'bc_epochs.csv'));
r=rmfield(report,'epochs'); r.conclusion_allowed=false;
fid=fopen(fullfile(out,'bc.json'),'w'); fprintf(fid,'%s\n',jsonencode(r,PrettyPrint=true)); fclose(fid);
fprintf('BC_FINISH epoch=%d holdout_rmse=%.5f train_rmse=%.5f\n',report.selected_epoch, ...
    report.validation_increment_rmse,report.train_increment_rmse);
end
