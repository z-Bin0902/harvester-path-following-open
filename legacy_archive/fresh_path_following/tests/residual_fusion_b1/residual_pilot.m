function summary=residual_pilot(root,out,trainSeconds,evalSeconds)
%RESIDUAL_PILOT B1 training pilot and short evaluation (docs/RESIDUAL_FUSION_B1_PROTOCOL.md).
% Smoke (zero residual), then TD3 episodes cycling the declared training set
% until trainSeconds of wall time, then paired evaluation (zero residual FR0
% vs final actor FR, no checkpoint selection) on held-out scenes within
% evalSeconds, with stage-4 F/MP references on the same metric.
root=char(root); out=char(out);
addpath(root,fullfile(root,'src'),fileparts(mfilename('fullpath')));
now=@()posixtime(datetime('now','TimeZone','UTC'));
t0=now(); ix=residual_runtime("trace_index",[]);
summary=struct('protocol',"docs/RESIDUAL_FUSION_B1_PROTOCOL.md",'conclusion_allowed',false);
% Smoke: zero residual on K0 left bend 2.0 m/s.
fprintf('SMOKE_STARTED\n');
[c,v]=residual_config(root,6,"K0");
smoke=residual_scenario(c,v,300);
summary.smoke=struct('completed',smoke.completed,'wall_s',smoke.wall_s,'max_abs_weighted_deg', ...
    rad2deg(max(abs(smoke.logs.trace.values(:,ix.weighted)))),'rms_ey_m',rmsEy(smoke));
assert(smoke.completed,'PFCS:ResidualB1:Smoke','Zero-residual smoke run failed.');
% Training.
trainScenes=[6 5 3 14]; trainLevels=["K3","K4","K0"];
s=residual_td3("init",2026102501); rng(2026102502,'twister');
cap=50000; R=struct('obs',zeros(17,cap),'act',zeros(1,cap),'rew',zeros(1,cap),'next',zeros(17,cap),'done',zeros(1,cap),'n',0);
episodes=table(); e=0; lastWall=60;
while now()-t0+lastWall*1.3 < trainSeconds
    e=e+1; scene=trainScenes(mod(e-1,4)+1); level=trainLevels(mod(floor((e-1)/4),3)+1);
    noise=ouNoise(2026102500+e,1000);
    [c,v]=residual_config(root,scene,level,residual_td3("weights",s),"explore",noise);
    run=residual_scenario(c,v,300); lastWall=run.build_and_sim_s;
    [tr,ret]=transitions(run,c,ix);
    n=size(tr.obs,2);
    if ~isfield(run.logs,'trace'), run.logs.trace.values=zeros(1,ix.width); end
    idx=mod(R.n+(0:n-1),cap)+1; R.n=R.n+n;
    R.obs(:,idx)=tr.obs; R.act(idx)=tr.act; R.rew(idx)=tr.rew; R.next(:,idx)=tr.next; R.done(idx)=tr.done;
    filled=min(R.n,cap); losses=nan(n,3);
    for u=1:n
        k=randi(filled,1,128);
        b=struct('obs',R.obs(:,k),'act',R.act(k),'rew',R.rew(k),'next',R.next(:,k),'done',R.done(k));
        [s,info]=residual_td3("update",s,b,R.n>=1500); losses(u,:)=[info.critic1,info.critic2,info.actor];
    end
    W=residual_td3("weights",s);
    row=table(e,scene,level,run.completed,run.failure,n,ret,run.build_and_sim_s,mean(losses(:,1),'omitnan'), ...
        mean(losses(:,3),'omitnan'),max(abs(run.logs.trace.values(:,ix.a_actor))),s.actorUpdates, ...
        all(isfinite([W.W1(:);W.W2(:);W.W3(:);W.b1;W.b2;W.b3])), ...
        'VariableNames',{'episode','scene','level','completed','failure','transitions','return','wall_s', ...
        'critic_loss','actor_loss','max_abs_actor','actor_updates','finite'});
    episodes=[episodes;row]; %#ok<AGROW>
    fprintf('EP %d scene %d %s done=%d n=%d return=%.2f wall=%.0fs critic=%.4f actor=%.4f |a|max=%.3f\n', ...
        e,scene,level,run.completed,n,ret,run.build_and_sim_s,row.critic_loss,row.actor_loss,row.max_abs_actor);
    if mod(e,10)==0, save(fullfile(out,sprintf('actor_ep%03d.mat',e)),'W'); end
end
writetable(episodes,fullfile(out,'episodes.csv'));
W=residual_td3("weights",s); save(fullfile(out,'actor_final.mat'),'W','s','-v7');
summary.training=struct('episodes',e,'transitions',R.n,'actor_updates',s.actorUpdates, ...
    'critic_updates',s.criticUpdates,'finite',all(episodes.finite),'failures',nnz(episodes.failure), ...
    'wall_s',now()-t0);
% Paired evaluation on held-out scenes.
t1=now(); evalScenes=[9 8 15 2]; evalLevels=["K3","K4","K0"]; rows=table();
for level=evalLevels
    for scene=evalScenes
        for arm=["FR0","FR"]
            if now()-t1+lastWall*1.3 > evalSeconds, break; end
            actor=residual_td3("zero_actor"); if arm=="FR", actor=W; end
            [c,v]=residual_config(root,scene,level,actor,"eval");
            run=residual_scenario(c,v,300); lastWall=run.build_and_sim_s;
            rows=[rows;table(string(arm),scene,level,run.completed,run.failure,rmsEy(run), ...
                rad2deg(max(abs(run.logs.trace.values(:,ix.weighted)))),run.build_and_sim_s, ...
                'VariableNames',{'arm','scene','level','completed','failure','rms_ey_m','max_abs_residual_deg','wall_s'})]; %#ok<AGROW>
            fprintf('EVAL %s scene %d %s rms=%.4f done=%d\n',arm,scene,level,rows.rms_ey_m(end),run.completed);
        end
    end
end
rows=[rows;stage4References(root,evalScenes,evalLevels)];
writetable(rows,fullfile(out,'evaluation.csv'));
summary.evaluation=struct('runs',nnz(rows.arm=="FR0"|rows.arm=="FR"),'wall_s',now()-t1);
summary.criteria=criteria(rows);
summary.total_wall_s=now()-t0;
fid=fopen(fullfile(out,'summary.json'),'w'); fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('PILOT go=%d\n',summary.criteria.go);
end

function x=ouNoise(seed,n)
g=RandStream('mt19937ar','Seed',seed); rho=exp(-.2/1); sigma=.3;
x=zeros(1,n); for k=2:n, x(k)=rho*x(k-1)+sigma*sqrt(1-rho^2)*randn(g); end
end

function [tr,ret]=transitions(run,c,ix)
tr=struct('obs',zeros(17,0),'act',zeros(1,0),'rew',zeros(1,0),'next',zeros(17,0),'done',zeros(1,0)); ret=NaN;
if ~isfield(run.logs,'trace'), return; end
T=run.logs.trace.values; active=find(T(:,ix.active)>.5);
obs=[]; act=[]; rew=[]; nxt=[]; done=[];
for j=1:numel(active)
    k=active(j); last=j==numel(active);
    if ~last && T(active(j+1),ix.tick)==T(k,ix.tick)+1
        k2=active(j+1); d=0;
    elseif k+1<=size(T,1) && T(k+1,ix.tick)==T(k,ix.tick)+1
        k2=k+1; d=1;          % next tick inactive (reference invalid or path end)
    else
        k2=k; d=1;            % run stopped at this tick
    end
    r=fusion_reward(T(k2,ix.ey),T(k2,ix.epsi),T(k2,ix.r),max(T(k2,ix.vx),.1),T(k2,ix.kappa), ...
        T(k,ix.admissible),T(k2,ix.near)>.5,c.fusion);
    nextObs=T(k2,ix.obs).'; if d==1 && k2==k, nextObs=T(k,ix.obs).'; end
    % Stored action = the normalized residual that actually reached the command.
    obs(:,end+1)=T(k,ix.obs).'; act(end+1)=T(k,ix.admissible)/c.fusion.residual_max_rad; rew(end+1)=r; nxt(:,end+1)=nextObs; done(end+1)=d; %#ok<AGROW>
end
if ~isempty(rew), tr=struct('obs',obs,'act',act,'rew',rew,'next',nxt,'done',done); ret=sum(rew); end
end

function v=rmsEy(run)
c=run.logs.controller.values; ok=c(:,11)>.5 & c(:,5)>.5; v=sqrt(mean(c(ok,1).^2));
end

function rows=stage4References(root,scenes,levels)
rows=table();
for level=levels, for scene=scenes, for arm=["F","MP"]
    file=fullfile(root,'results','mhe_actuator_stage4_20261025','matrix',sprintf('%s_%s_s%02d',lower(arm),lower(level),scene),'run.mat');
    if ~isfile(file), continue; end
    z=load(file,'r'); c=z.r.logs.controller.values; ok=c(:,11)>.5 & c(:,5)>.5;
    rows=[rows;table("STAGE4_"+arm,scene,level,true,false,sqrt(mean(c(ok,1).^2)),NaN,NaN, ...
        'VariableNames',{'arm','scene','level','completed','failure','rms_ey_m','max_abs_residual_deg','wall_s'})]; %#ok<AGROW>
end, end, end
end

function k=criteria(rows)
pair=@(lv)arrayfun(@(n)ratio(rows,n,lv),unique(rows.scene(rows.level==lv))');
mis=[pair("K3"),pair("K4")]; base=pair("K0");
k.mismatch_change_pct=100*mean(mis,'omitnan'); k.k0_change_pct=100*mean(base,'omitnan');
k.fr_failures=nnz(rows.arm=="FR" & rows.failure);
k.no_divergence=k.fr_failures==0;
k.mismatch_improves=k.mismatch_change_pct<=-5;
k.k0_no_harm=k.k0_change_pct<=2;
k.go=k.no_divergence && k.mismatch_improves && k.k0_no_harm;
end

function r=ratio(rows,scene,level)
a=rows(rows.arm=="FR" & rows.scene==scene & rows.level==level,:);
b=rows(rows.arm=="FR0" & rows.scene==scene & rows.level==level,:);
r=NaN; if height(a)==1 && height(b)==1, r=a.rms_ey_m/b.rms_ey_m-1; end
end
