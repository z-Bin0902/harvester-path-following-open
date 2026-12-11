function summary=b1r_pilot(root,out,trainBudget,testBudget)
%B1R_PILOT B1R training pilot, checkpoint selection and truth test (docs/RESIDUAL_FUSION_B1R_PROTOCOL.md).
% Training episodes reuse the persistent harness; validation and test runs
% reset it first. Validation uses the controller-side e_y RMS only; the zero
% candidate's score comes from the stage-4 MP records (zero residual = MP,
% regression gate). Test: truth e_y full-run RMS from unified_analyze, as in stage 4.
root=char(root); out=char(out); here=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'),here,fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('fixed_mpc_scenario_runner'),fullfile(root,'src','fixed_mpc_scenario_runner.m')));
now=@()posixtime(datetime('now','TimeZone','UTC')); t0=now();
ix=residual_command_runtime("trace_index",[]); stage4=fullfile(root,'results','mhe_actuator_stage4_20261025','matrix');
summary=struct('protocol',"docs/RESIDUAL_FUSION_B1R_PROTOCOL.md",'conclusion_allowed',false);
% Zero candidate from the stage-4 MP records.
valSet={14,"K4";11,"K4";1,"K0"}; zeroScores=zeros(1,3);
for i=1:3
    z=load(fullfile(stage4,sprintf('mp_%s_s%02d',lower(valSet{i,2}),valSet{i,1}),'run.mat'),'r');
    zeroScores(i)=b1r_common("ey_rms",z.r);
end
fprintf('PILOT_TRAJECTORY_STARTED\n');
% Training.
trainScenes=[3 4 5 6 13]; trainLevels=["K3","K4","K0"];
s=b1r_td3("init",2026102601); rng(2026102602,'twister');
cap=60000; R=struct('obs',zeros(17,cap),'act',zeros(1,cap),'rew',zeros(1,cap),'next',zeros(17,cap),'done',zeros(1,cap),'n',0);
episodes=table(); validation=table(); checkpoints=struct('label',{},'episode',{},'actor_updates',{},'W',{},'score',{});
e=0; lastWall=90; valWall=360; sinceVal=0; validatedUpdates=0;
while now()-t0+1.3*lastWall+1.2*valWall < trainBudget
    e=e+1; scene=trainScenes(mod(e-1,5)+1); level=trainLevels(mod(floor((e-1)/5),3)+1);
    residual=b1r_common("residual",b1r_td3("weights",s),"explore",b1r_common("ou",2026102600+e,3000));
    [r,wall,info]=b1r_run(root,scene,level,residual,false,600); lastWall=wall;
    T=zeros(0,ix.width); if isfield(r.logs,'residual'), T=r.logs.residual.values; end
    [tr,ret]=b1r_common("transitions",T); n=size(tr.obs,2);
    if n>0
        idx=mod(R.n+(0:n-1),cap)+1; R.n=R.n+n;
        R.obs(:,idx)=tr.obs; R.act(idx)=tr.act; R.rew(idx)=tr.rew; R.next(:,idx)=tr.next; R.done(idx)=tr.done;
    end
    filled=min(R.n,cap); losses=nan(n,4);
    for u=1:n
        k=randi(filled,1,128);
        b=struct('obs',R.obs(:,k),'act',R.act(k),'rew',R.rew(k),'next',R.next(:,k),'done',R.done(k));
        [s,q]=b1r_td3("update",s,b,R.n>=6000); losses(u,:)=[q.critic1,q.actor,q.q,q.a2];
    end
    W=b1r_td3("weights",s); act=T(:,ix.active)>.5;
    row=table(e,scene,level,info.completed,info.termination,n,ret,wall,mean(losses(:,1),'omitnan'), ...
        mean(losses(:,2),'omitnan'),mean(losses(:,3),'omitnan'),mean(losses(:,4),'omitnan'), ...
        maxOr(abs(T(act,ix.a_actor))),rad2deg(rmsOr(T(act,ix.r))),s.actorUpdates, ...
        all(isfinite([W.W1(:);W.W2(:);W.W3(:);W.b1;W.b2;W.b3])), ...
        'VariableNames',{'episode','scene','level','completed','termination','transitions','episode_return','wall_s', ...
        'critic_loss','actor_loss','mean_q','mean_a2','max_abs_actor','residual_rms_deg','actor_updates','finite'});
    episodes=[episodes;row]; %#ok<AGROW>
    fprintf('EP %d scene %d %s done=%d n=%d return=%.2f wall=%.0fs critic=%.4f actor=%.4f |a|max=%.3f r_rms=%.3fdeg upd=%d\n', ...
        e,scene,level,info.completed,n,ret,wall,row.critic_loss,row.actor_loss,row.max_abs_actor,row.residual_rms_deg,s.actorUpdates);
    if s.actorUpdates>0, sinceVal=sinceVal+1; end
    if sinceVal>=15
        [checkpoints,validation,valWall]=validate(root,valSet,W,e,s.actorUpdates,checkpoints,validation,out);
        sinceVal=0; validatedUpdates=s.actorUpdates;
    end
end
if s.actorUpdates>validatedUpdates
    [checkpoints,validation,~]=validate(root,valSet,b1r_td3("weights",s),e,s.actorUpdates,checkpoints,validation,out);
end
writetable(episodes,fullfile(out,'episodes.csv')); writetable(validation,fullfile(out,'validation.csv'));
W=b1r_td3("weights",s); save(fullfile(out,'actor_final.mat'),'W','s','-v7');
summary.training=struct('episodes',e,'transitions',R.n,'actor_updates',s.actorUpdates,'critic_updates',s.criticUpdates, ...
    'finite',all(episodes.finite),'incomplete_episodes',nnz(~episodes.completed),'wall_s',now()-t0);
% Selection: lowest validation score; the zero residual wins ties.
zeroScore=mean(zeroScores); scores=[checkpoints.score];
selected="zero"; testW=[]; testLabel="";
if ~isempty(scores) && min(scores)<zeroScore
    [~,j]=min(scores); selected=checkpoints(j).label; testW=checkpoints(j).W; testLabel=selected;
elseif any(isfinite(scores))
    [~,j]=min(scores); testW=checkpoints(j).W; testLabel=checkpoints(j).label+" (reference only)";
end
summary.selection=struct('zero_score_m',zeroScore,'zero_scores_m',zeroScores,'checkpoint_scores_m',scores, ...
    'checkpoint_labels',string({checkpoints.label}),'selected',selected,'tested_actor',testLabel);
fprintf('SELECTED %s (zero %.4f, best %.4f)\n',selected,zeroScore,minOr(scores));
% Test with truth metrics.
t1=now(); rows=table(); lastTest=120; S=unified_scenes(root);
if ~isempty(testW)
    for level=["K3","K4","K0"]
        for scene=[2 7 8 9 15]
            if now()-t1+1.3*lastTest > testBudget, break; end
            caseDir=fullfile(out,'test',sprintf('fr_%s_s%02d',lower(level),scene)); mkdir(caseDir);
            [r,wall,info]=b1r_run(root,scene,level,b1r_common("residual",testW,"eval",zeros(1,0)),true,600);
            lastTest=wall; save(fullfile(caseDir,'run.mat'),'r','wall','info','-v7.3');
            a=struct('full_rmse_m',NaN,'outcome',"NOT_ANALYZED");
            try
                a=unified_analyze(r,S.scenes{scene},"D",wall,1,caseDir,[]);
            catch ME
                fprintf(2,'ANALYSIS_FAILED %s\n',ME.message);
            end
            mp=jsondecode(fileread(fullfile(stage4,sprintf('mp_%s_s%02d',lower(level),scene),'summary.json')));
            f=jsondecode(fileread(fullfile(stage4,sprintf('f_%s_s%02d',lower(level),scene),'summary.json')));
            T=zeros(0,ix.width); if isfield(r.logs,'residual'), T=r.logs.residual.values; end
            act=T(:,ix.active)>.5;
            rows=[rows;table(level,scene,info.completed,string(a.outcome),a.full_rmse_m,mp.full_rmse_m,f.full_rmse_m, ...
                a.full_rmse_m/mp.full_rmse_m-1,rad2deg(maxOr(abs(T(act,ix.r)))),rad2deg(rmsOr(T(act,ix.r))),wall, ...
                'VariableNames',{'level','scene','completed','outcome','fr_full_rmse_m','mp_full_rmse_m','f_full_rmse_m', ...
                'fr_vs_mp','max_abs_residual_deg','residual_rms_deg','wall_s'})]; %#ok<AGROW>
            fprintf('TEST %s scene %d rms=%.4f mp=%.4f done=%d\n',level,scene,a.full_rmse_m,mp.full_rmse_m,info.completed);
        end
    end
end
writetable(rows,fullfile(out,'test.csv'));
summary.test=struct('runs',height(rows),'wall_s',now()-t1,'actor',testLabel);
summary.criteria=criteria(rows,selected);
summary.total_wall_s=now()-t0;
fid=fopen(fullfile(out,'summary.json'),'w'); fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('PILOT go=%d\n',summary.criteria.go);
end

function [ck,val,wall]=validate(root,valSet,W,episode,updates,ck,val,out)
w=tic; label=sprintf('ep%03d',episode); scores=nan(1,3); done=false(1,3);
for i=1:3
    [r,~,info]=b1r_run(root,valSet{i,1},valSet{i,2},b1r_common("residual",W,"eval",zeros(1,0)),true,600);
    done(i)=info.completed; scores(i)=b1r_common("ey_rms",r);
end
score=mean(scores); if ~all(done), score=Inf; end
ck(end+1)=struct('label',string(label),'episode',episode,'actor_updates',updates,'W',W,'score',score);
save(fullfile(out,sprintf('actor_%s.mat',label)),'W');
val=[val;table(string(label),episode,updates,scores(1),scores(2),scores(3),all(done),score, ...
    'VariableNames',{'label','episode','actor_updates','s14_k4','s11_k4','s01_k0','completed','score'})];
wall=toc(w); fprintf('VAL %s score=%.4f (%.4f %.4f %.4f) wall=%.0fs\n',label,score,scores,wall);
end

function k=criteria(rows,selected)
k=struct('selected',selected,'tested',height(rows),'fr_failures',NaN,'mismatch_change_pct',NaN, ...
    'k0_change_pct',NaN,'mismatch_vs_f_pct',NaN,'k0_vs_f_pct',NaN);
if height(rows)>0
    bad=~rows.completed | rows.outcome~="SUCCESS"; k.fr_failures=nnz(bad);
    mis=ismember(rows.level,["K3","K4"]); k0=rows.level=="K0";
    k.mismatch_change_pct=100*mean(rows.fr_vs_mp(mis)); k.k0_change_pct=100*mean(rows.fr_vs_mp(k0));
    vf=rows.fr_full_rmse_m./rows.f_full_rmse_m-1;
    k.mismatch_vs_f_pct=100*mean(vf(mis)); k.k0_vs_f_pct=100*mean(vf(k0));
end
k.no_failure=k.tested==15 && k.fr_failures==0;
k.mismatch_improves=k.mismatch_change_pct<=-5;
k.k0_no_harm=k.k0_change_pct<=2;
k.go=selected~="zero" && k.no_failure && k.mismatch_improves && k.k0_no_harm;
end

function v=maxOr(x)
if isempty(x), v=0; else, v=max(x); end
end

function v=rmsOr(x)
if isempty(x), v=0; else, v=sqrt(mean(x.^2)); end
end

function v=minOr(x)
if isempty(x), v=NaN; else, v=min(x); end
end
