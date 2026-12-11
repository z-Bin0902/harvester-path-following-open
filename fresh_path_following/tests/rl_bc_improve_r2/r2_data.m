function r2_data(root,r1Data,teacherRoot,out)
%R2_DATA Teacher data of docs/RL_BC_IMPROVE_R2_PROTOCOL.md (no simulation). Applies the teacher quality gate
% (Analysis outcome SUCCESS, no steering-equation excursion, convertible) to the 20 new frozen-MPG runs, converts
% them to truth-free expert transitions with the frozen RL Actor cfg and appends them to the R1 TRAIN samples;
% the HOLDOUT samples stay the R1 ones.
root=char(root); r1Data=char(r1Data); teacherRoot=char(teacherRoot); out=char(out);
addpath(root,fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
z=load(fullfile(r1Data,'teacher_data.mat'),'expertTrain','expertHoldout','cfg'); cfg=z.cfg;
train=z.expertTrain; expertHoldout=z.expertHoldout; r1Train=size(train.obs,2);
rows=struct([]);
for k=1:20
    caseDir=fullfile(teacherRoot,sprintf('t%03d',200+k));
    row=struct('scene',200+k,'path_id',"",'speed_mps',NaN,'outcome',"",'steering_excursions',NaN, ...
        'transitions',0,'used',false,'reason',"");
    f=fullfile(caseDir,'summary.json');
    if ~isfile(f), row.reason="NO_SUMMARY"; rows=[rows row]; continue; end %#ok<AGROW>
    s=jsondecode(fileread(f));
    if isfield(s,'path_id'), row.path_id=string(s.path_id); end
    if isfield(s,'speed_mps'), row.speed_mps=s.speed_mps; end
    if isfield(s,'outcome'), row.outcome=string(s.outcome); end
    if isfield(s,'steering_excursions'), row.steering_excursions=s.steering_excursions; end
    if row.outcome~="SUCCESS", row.reason="OUTCOME"; rows=[rows row]; continue; end %#ok<AGROW>
    if ~(row.steering_excursions==0), row.reason="STEERING_EXCURSION"; rows=[rows row]; continue; end %#ok<AGROW>
    try
        y=load(fullfile(caseDir,'run.mat'),'r');
        d=rl_td3_preview_transitions(y.r,cfg,true);
        d.scene=repmat(200+k,1,size(d.obs,2));
        for fn=string(fieldnames(train)).', train.(fn)=[train.(fn) d.(fn)]; end
        row.transitions=size(d.obs,2); row.used=true; row.reason="USED";
    catch ME
        row.reason="CONVERSION: "+string(ME.message);
    end
    rows=[rows row]; %#ok<AGROW>
end
expertTrain=train; %#ok<NASGU>
save(fullfile(out,'teacher_data_D.mat'),'expertTrain','expertHoldout','cfg','-v7.3');
writetable(struct2table(rows),fullfile(out,'teacher_records_r2.csv'));
res=struct('records',rows,'r1_train_samples',r1Train,'new_samples',size(train.obs,2)-r1Train, ...
    'train_samples',size(train.obs,2),'holdout_samples',size(expertHoldout.obs,2), ...
    'used_runs',sum([rows.used]),'conclusion_allowed',false);
fid=fopen(fullfile(out,'data.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
fprintf('DATA_FINISH used=%d/20 new=%d train=%d holdout=%d\n',res.used_runs,res.new_samples,res.train_samples,res.holdout_samples);
end
