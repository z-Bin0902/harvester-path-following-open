function r5_data(root,mData,teacherRoot,out)
%R5_DATA Training data L of docs/RL_BC_TURNIN_R5_PROTOCOL.md (no simulation): the R4 M TRAIN samples (D plus its
% mirror) plus the new 2.0 m/s late-turn-in frozen-MPG runs that pass the R2 teacher quality gate and their left-right
% mirror (observation 12-vector negated except the speed, action and applied command negated, scene + 1000). HOLDOUT
% samples stay the R1 ones. Also counts straight-ahead samples by (e_y, e_psi) region and 2.0 m/s turn-in samples.
root=char(root); mData=char(mData); teacherRoot=char(teacherRoot); out=char(out);
addpath(root,fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
z=load(mData,'expertTrain','expertHoldout','cfg'); cfg=z.cfg; M=z.expertTrain; expertHoldout=z.expertHoldout;
fields=sort(string(fieldnames(M))).';
assert(isequal(fields,sort(["obs","action","next","reward","done","applied","expert","scene"])), ...
    'PFCS:R5:Fields','Unexpected training fields: %s',strjoin(fields,','));
sc=unique(M.scene);
assert(~any(ismember([4 9 14 1004 1009 1014 1006 1007],sc)),'PFCS:R5:Scenes','Unexpected M scene labels.');
N=struct(); for fn=fields, N.(fn)=M.(fn)(:,[]); end
rows=struct([]);
for k=1:15
    caseDir=fullfile(teacherRoot,sprintf('t%03d',500+k));
    row=struct('scene',500+k,'label',"",'path_id',"",'speed_mps',NaN,'outcome',"",'steering_excursions',NaN, ...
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
        d.scene=repmat(500+k,1,size(d.obs,2));
        for fn=fields, N.(fn)=[N.(fn) d.(fn)]; end
        row.transitions=size(d.obs,2); row.used=true; row.reason="USED";
    catch ME
        row.reason="CONVERSION: "+string(ME.message);
    end
    rows=[rows row]; %#ok<AGROW>
end
flip=ones(12,1,'single'); flip([1 2 4:12])=-1;
Ni=struct('obs',N.obs.*flip,'action',-N.action,'next',N.next.*flip,'reward',N.reward,'done',N.done, ...
    'applied',-N.applied,'expert',N.expert,'scene',N.scene+1000);
L=M;
for fn=fields, L.(fn)=[L.(fn) N.(fn) Ni.(fn)]; end
expertTrain=L; %#ok<NASGU>
save(fullfile(out,'teacher_data_L.mat'),'expertTrain','expertHoldout','cfg','-v7.3');
if isempty(rows), rows=struct('scene',{},'reason',{}); end
writetable(struct2table(rows,'AsArray',true),fullfile(out,'teacher_records_r5.csv'));
res=struct('records',rows,'m_train_samples',size(M.obs,2),'new_samples',size(N.obs,2), ...
    'new_mirrored_samples',size(Ni.obs,2),'l_train_samples',size(L.obs,2),'used_runs',sum([rows.used]), ...
    'holdout_samples',size(expertHoldout.obs,2), ...
    'regions',struct('M',regions(M,cfg),'L',regions(L,cfg),'new',regions(N,cfg)), ...
    'turnin_2ms',struct('M',turnin(M,cfg),'L',turnin(L,cfg),'new',turnin(N,cfg)),'conclusion_allowed',false);
fid=fopen(fullfile(out,'data.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
fprintf('DATA_FINISH used=%d/15 new=%d mirrored=%d L=%d turnin2ms M=%d L=%d\n',res.used_runs,res.new_samples, ...
    res.new_mirrored_samples,res.l_train_samples,res.turnin_2ms.M,res.turnin_2ms.L);
end

function c=regions(T,cfg)
% Straight ahead: current and the three previewed curvatures zero. Measured e_y, e_psi from the observation.
ey=double(T.obs(1,:))*cfg.scale.ey_m; ep=rad2deg(double(T.obs(2,:))*cfg.scale.epsi_rad);
st=all(abs(T.obs([7 10 11 12],:))<1e-9,1);
c=struct('straight',sum(st),'near',sum(st & abs(ey)<.15), ...
    'neg_away',sum(st & ey<=-.15 & ep<-1),'neg_flat',sum(st & ey<=-.15 & abs(ep)<=1),'neg_closing',sum(st & ey<=-.15 & ep>1), ...
    'pos_away',sum(st & ey>=.15 & ep>1),'pos_flat',sum(st & ey>=.15 & abs(ep)<=1),'pos_closing',sum(st & ey>=.15 & ep<-1));
end

function n=turnin(T,cfg)
% 2.0 m/s samples on a straight with a bend in the preview (current curvature zero, some previewed curvature non-zero)
v=double(T.obs(3,:))*cfg.scale.vx_m_s;
n=sum(abs(v-2)<.15 & abs(T.obs(7,:))<1e-9 & any(abs(T.obs(10:12,:))>1e-9,1));
end
