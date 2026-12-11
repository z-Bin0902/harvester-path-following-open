function r3_bc(root,out,dataFile,seed,refFile)
%R3_BC BC of docs/RL_BC_SEED_R3_PROTOCOL.md: copy of r2_bc (fresh Actor, existing learner pretrain, checkpoint on the
% R1 HOLDOUT increment RMSE, epoch cap 100 -> 400 in this script only) with the rng seed passed in. With refFile, the
% trained Actor is compared with the reference Actor (determinism check).
root=char(root); out=char(out); dataFile=char(dataFile);
addpath(root,fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
z=load(dataFile,'expertTrain','expertHoldout','cfg'); cfg=z.cfg;
assert(cfg.learn.bc_epochs==100,'PFCS:R3:EpochCap','Unexpected source epoch cap.');
assert(cfg.learn.seed==2026090601,'PFCS:R3:Seed','Unexpected source seed.');
cfg.learn.bc_epochs=400;
expert=rmfield(z.expertTrain,'scene'); validation=rmfield(z.expertHoldout,'scene');
rng(seed,'twister');
s=rl_td3_preview_learner("create",cfg);
[s,report]=rl_td3_preview_learner("pretrain",s,expert,validation);
policy=rl_td3_preview_learner("policy",s); actor=s.actor; %#ok<NASGU>
a=double(extractdata(predict(s.actor,dlarray(expert.obs,'CB'))));
report.train_increment_rmse=sqrt(mean((a-double(expert.action)).^2));
report.seed=seed; report.bc_epochs_cap=cfg.learn.bc_epochs; report.epochs_run=height(report.epochs);
save(fullfile(out,'bc_policy.mat'),'policy','actor','report','-v7.3');
writetable(report.epochs,fullfile(out,'bc_epochs.csv'));
r=rmfield(report,'epochs'); r.conclusion_allowed=false; r.data_file=string(dataFile);
fid=fopen(fullfile(out,'bc.json'),'w'); fprintf(fid,'%s\n',jsonencode(r,PrettyPrint=true)); fclose(fid);
fprintf('BC_FINISH seed=%d epoch=%d/%d holdout_rmse=%.5f train_rmse=%.5f samples=%d\n',seed,report.selected_epoch, ...
    report.epochs_run,report.validation_increment_rmse,report.train_increment_rmse,report.train_samples);
if nargin>=5 && strlength(string(refFile))>0
    ref=load(char(refFile),'actor','report');
    A=s.actor.Learnables; B=ref.actor.Learnables;
    same=height(A)==height(B) && all(A.Layer==B.Layer) && all(A.Parameter==B.Parameter);
    d=inf;
    if same
        d=0;
        for k=1:height(A)
            x=double(extractdata(A.Value{k})); y=double(extractdata(B.Value{k}));
            if ~isequal(size(x),size(y)), same=false; d=inf; break; end
            d=max(d,max(abs(x(:)-y(:))));
        end
    end
    det=struct('reference',string(refFile),'structure_equal',same,'max_abs_weight_diff',d, ...
        'selected_epoch',report.selected_epoch,'reference_selected_epoch',ref.report.selected_epoch, ...
        'validation_increment_rmse',report.validation_increment_rmse, ...
        'reference_validation_increment_rmse',ref.report.validation_increment_rmse, ...
        'passed',same && d<=1e-6,'conclusion_allowed',false);
    fid=fopen(fullfile(out,'determinism.json'),'w'); fprintf(fid,'%s\n',jsonencode(det,PrettyPrint=true)); fclose(fid);
    fprintf('DETERMINISM passed=%d max_abs_diff=%g epoch=%d/%d\n',det.passed,d,report.selected_epoch,ref.report.selected_epoch);
end
end
