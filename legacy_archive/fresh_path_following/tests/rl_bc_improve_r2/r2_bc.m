function r2_bc(root,out,dataFile)
%R2_BC BC of docs/RL_BC_IMPROVE_R2_PROTOCOL.md: as R1 r1_bc (fresh Actor, rng = cfg.learn.seed, existing learner
% pretrain, checkpoint on the R1 HOLDOUT increment RMSE) with the epoch cap cfg.learn.bc_epochs raised from 100 to
% 400 in this script only.
root=char(root); out=char(out); dataFile=char(dataFile);
addpath(root,fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
z=load(dataFile,'expertTrain','expertHoldout','cfg'); cfg=z.cfg;
assert(cfg.learn.bc_epochs==100,'PFCS:R2:EpochCap','Unexpected source epoch cap.');
cfg.learn.bc_epochs=400;
expert=rmfield(z.expertTrain,'scene'); validation=rmfield(z.expertHoldout,'scene');
rng(cfg.learn.seed,'twister');
s=rl_td3_preview_learner("create",cfg);
[s,report]=rl_td3_preview_learner("pretrain",s,expert,validation);
policy=rl_td3_preview_learner("policy",s); actor=s.actor; %#ok<NASGU>
a=double(extractdata(predict(s.actor,dlarray(expert.obs,'CB'))));
report.train_increment_rmse=sqrt(mean((a-double(expert.action)).^2));
report.seed=cfg.learn.seed; report.bc_epochs_cap=cfg.learn.bc_epochs; report.epochs_run=height(report.epochs);
save(fullfile(out,'bc_policy.mat'),'policy','actor','report','-v7.3');
writetable(report.epochs,fullfile(out,'bc_epochs.csv'));
r=rmfield(report,'epochs'); r.conclusion_allowed=false; r.data_file=string(dataFile);
fid=fopen(fullfile(out,'bc.json'),'w'); fprintf(fid,'%s\n',jsonencode(r,PrettyPrint=true)); fclose(fid);
fprintf('BC_FINISH epoch=%d/%d holdout_rmse=%.5f train_rmse=%.5f samples=%d\n',report.selected_epoch, ...
    report.epochs_run,report.validation_increment_rmse,report.train_increment_rmse,report.train_samples);
end
