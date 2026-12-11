function r4_data(root,dData,teacherRoot,out)
%R4_DATA Training data of docs/RL_BC_COVERAGE_R4_PROTOCOL.md (no simulation).
% G: the R2 D TRAIN samples plus the 24 new frozen-MPG runs that pass the R2 teacher quality gate.
% M: the R2 D TRAIN samples plus their left-right mirror (observation 12-vector negated except the speed, action and
% applied command negated; unified scenes 6 and 7 not mirrored because their mirrors are the holdout scenes 9 and 4).
% HOLDOUT samples stay the R1 ones. Also counts straight-ahead samples by (e_y, e_psi) region for D, G and M.
root=char(root); dData=char(dData); teacherRoot=char(teacherRoot); out=char(out);
addpath(root,fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
z=load(dData,'expertTrain','expertHoldout','cfg'); cfg=z.cfg; D=z.expertTrain; expertHoldout=z.expertHoldout;
fields=sort(string(fieldnames(D))).';
assert(isequal(fields,sort(["obs","action","next","reward","done","applied","expert","scene"])), ...
    'PFCS:R4:Fields','Unexpected training fields: %s',strjoin(fields,','));
sc=unique(D.scene);
assert(~any(ismember([4 9 14],sc)) && all(ismember([6 7],sc)),'PFCS:R4:Scenes','Unexpected R1 scene labels.');
% G
G=D; rows=struct([]);
for k=1:24
    caseDir=fullfile(teacherRoot,sprintf('t%03d',310+k));
    row=struct('scene',310+k,'label',"",'path_id',"",'speed_mps',NaN,'outcome',"",'steering_excursions',NaN, ...
        'transitions',0,'used',false,'reason',"");
    f=fullfile(caseDir,'summary.json');
    if ~isfile(f), row.reason="NO_SUMMARY"; rows=[rows row]; continue; end %#ok<AGROW>
    s=jsondecode(fileread(f));
    if isfield(s,'label'), row.label=string(s.label); end
    if isfield(s,'path_id'), row.path_id=string(s.path_id); end
    if isfield(s,'speed_mps'), row.speed_mps=s.speed_mps; end
    if isfield(s,'outcome'), row.outcome=string(s.outcome); end
    if isfield(s,'steering_excursions'), row.steering_excursions=s.steering_excursions; end
    if row.outcome~="SUCCESS", row.reason="OUTCOME"; rows=[rows row]; continue; end %#ok<AGROW>
    if ~(row.steering_excursions==0), row.reason="STEERING_EXCURSION"; rows=[rows row]; continue; end %#ok<AGROW>
    try
        y=load(fullfile(caseDir,'run.mat'),'r');
        d=rl_td3_preview_transitions(y.r,cfg,true);
        d.scene=repmat(310+k,1,size(d.obs,2));
        for fn=fields, G.(fn)=[G.(fn) d.(fn)]; end
        row.transitions=size(d.obs,2); row.used=true; row.reason="USED";
    catch ME
        row.reason="CONVERSION: "+string(ME.message);
    end
    rows=[rows row]; %#ok<AGROW>
end
expertTrain=G; %#ok<NASGU>
save(fullfile(out,'teacher_data_G.mat'),'expertTrain','expertHoldout','cfg','-v7.3');
writetable(struct2table(rows),fullfile(out,'teacher_records_r4.csv'));
% M
keep=~ismember(D.scene,[6 7]); flip=ones(12,1,'single'); flip(3)=1; flip([1 2 4:12])=-1;
Mi=struct('obs',D.obs(:,keep).*flip,'action',-D.action(keep),'next',D.next(:,keep).*flip, ...
    'reward',D.reward(keep),'done',D.done(keep),'applied',-D.applied(keep),'expert',D.expert(keep), ...
    'scene',D.scene(keep)+1000);
M=D;
for fn=fields, M.(fn)=[M.(fn) Mi.(fn)]; end
expertTrain=M; %#ok<NASGU>
save(fullfile(out,'teacher_data_M.mat'),'expertTrain','expertHoldout','cfg','-v7.3');
res=struct('records',rows,'d_train_samples',size(D.obs,2),'g_new_samples',size(G.obs,2)-size(D.obs,2), ...
    'g_train_samples',size(G.obs,2),'g_used_runs',sum([rows.used]),'m_mirrored_samples',size(Mi.obs,2), ...
    'm_excluded_samples',sum(~keep),'m_train_samples',size(M.obs,2),'holdout_samples',size(expertHoldout.obs,2), ...
    'regions',struct('D',regions(D,cfg),'G',regions(G,cfg),'M',regions(M,cfg),'holdout',regions(expertHoldout,cfg)), ...
    'conclusion_allowed',false);
fid=fopen(fullfile(out,'data.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
fprintf('DATA_FINISH g_used=%d/24 g_new=%d m_mirrored=%d m_excluded=%d\n',res.g_used_runs,res.g_new_samples, ...
    res.m_mirrored_samples,res.m_excluded_samples);
end

function c=regions(T,cfg)
% Straight ahead: current and the three previewed curvatures zero. Measured e_y, e_psi from the observation.
ey=double(T.obs(1,:))*cfg.scale.ey_m; ep=rad2deg(double(T.obs(2,:))*cfg.scale.epsi_rad);
st=all(abs(T.obs([7 10 11 12],:))<1e-9,1);
c=struct('straight',sum(st),'near',sum(st & abs(ey)<.15), ...
    'neg_away',sum(st & ey<=-.15 & ep<-1),'neg_flat',sum(st & ey<=-.15 & abs(ep)<=1),'neg_closing',sum(st & ey<=-.15 & ep>1), ...
    'pos_away',sum(st & ey>=.15 & ep>1),'pos_flat',sum(st & ey>=.15 & abs(ep)<=1),'pos_closing',sum(st & ey>=.15 & ep<-1));
end
