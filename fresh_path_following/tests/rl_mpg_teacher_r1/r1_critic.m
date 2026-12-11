function r1_critic(root,out,policyFile,rollRoot)
%R1_CRITIC Steps 5-6 of docs/RL_MPG_TEACHER_R1_PROTOCOL.md: policy evaluation of the fixed BC Actor.
% Twin critics, TD target r + gamma(1-done) min(Q1',Q2')(s', pi(s')), no target noise, no return or pair labels.
% Variant A input [obs; action], variant B [obs; action; remaining/50 m]. Trained on the TRAIN rollouts only;
% calibrated on the complete HOLDOUT rollouts against the realized discounted returns.
root=char(root); out=char(out); rollRoot=char(rollRoot);
addpath(root,fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
z=load(char(policyFile),'policy'); actor=z.policy.actor; cfg=z.policy.cfg; L=cfg.learn;
train=collect(rollRoot,'train_'); hold=collect(rollRoot,'hold_');
res=struct('train_rollouts',{train.files},'train_complete',train.complete,'train_transitions',size(train.obs,2), ...
    'holdout_rollouts',{hold.files},'holdout_complete',hold.complete,'holdout_transitions_complete',0, ...
    'steps',20000,'conclusion_allowed',false);
% realized returns on complete HOLDOUT trajectories
G=zeros(1,0); H=struct('obs',zeros(12,0,'single'),'action',zeros(1,0,'single'),'remaining',zeros(1,0,'single'), ...
    'start',false(1,0),'traj',zeros(1,0));
for j=1:numel(hold.list)
    tr=hold.list{j}; if ~tr.complete, continue; end
    g=zeros(1,numel(tr.reward)); carry=0;
    for k=numel(tr.reward):-1:1, carry=double(tr.reward(k))+L.gamma*carry; g(k)=carry; end
    G=[G g]; H.obs=[H.obs tr.obs]; H.action=[H.action tr.action]; H.remaining=[H.remaining tr.remaining]; %#ok<AGROW>
    H.start=[H.start [true false(1,numel(g)-1)]]; H.traj=[H.traj repmat(j,1,numel(g))]; %#ok<AGROW>
end
res.holdout_transitions_complete=numel(G);
variants={'A_obs_action',false;'B_obs_action_remaining',true};
for v=1:2
    useD=variants{v,2}; rng(L.seed+v,'twister');
    n=13+double(useD); q1=network(n,L.hidden_units); q2=network(n,L.hidden_units); t1=q1; t2=q2;
    m1=[];v1=[];m2=[];v2=[]; losses=zeros(res.steps,1);
    for step=1:res.steps
        id=randi(size(train.obs,2),1,L.batch_size);
        ta=predict(actor,dlarray(train.next(:,id),'CB'));
        xn=cin(dlarray(train.next(:,id),'CB'),ta,train.next_remaining(id),useD);
        y=single(train.reward(id))+L.gamma*single(~train.done(id)).*min(extractdata(predict(t1,xn)),extractdata(predict(t2,xn)));
        x=cin(dlarray(train.obs(:,id),'CB'),dlarray(train.action(id),'CB'),train.remaining(id),useD);
        [l1,g1]=dlfeval(@loss,q1,x,dlarray(y,'CB')); [l2,g2]=dlfeval(@loss,q2,x,dlarray(y,'CB'));
        [q1,m1,v1]=adamupdate(q1,g1,m1,v1,step,L.critic_rate); [q2,m2,v2]=adamupdate(q2,g2,m2,v2,step,L.critic_rate);
        if mod(step,2)==0, t1=blend(t1,q1,L.tau); t2=blend(t2,q2,L.tau); end
        losses(step)=double(extractdata(l1+l2))/2;
    end
    x=cin(dlarray(H.obs,'CB'),dlarray(H.action,'CB'),H.remaining,useD);
    Q=min(double(extractdata(predict(q1,x))),double(extractdata(predict(q2,x))));
    startRel=abs(Q(H.start)-G(H.start))./max(abs(G(H.start)),1e-6);
    cal=struct('start_rel_error_median',median(startRel),'start_rel_errors',startRel, ...
        'start_Q',Q(H.start),'start_G',G(H.start),'rmse_over_std',sqrt(mean((Q-G).^2))/std(G), ...
        'spearman',spearman(Q,G),'final_loss_mean_last1000',mean(losses(end-999:end)));
    cal.passed=cal.start_rel_error_median<=0.10 && cal.rmse_over_std<=0.30 && cal.spearman>=0.90;
    res.(variants{v,1})=cal;
    critic1=q1; critic2=q2; %#ok<NASGU>
    save(fullfile(out,['critic_' variants{v,1} '.mat']),'critic1','critic2','losses','Q','G','useD','-v7.3');
    fprintf('CRITIC %s start_med=%.3f rmse/std=%.3f spearman=%.3f passed=%d\n',variants{v,1}, ...
        cal.start_rel_error_median,cal.rmse_over_std,cal.spearman,cal.passed);
end
res.holdout_G_std=std(G);
fid=fopen(fullfile(out,'critic.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
plots(out,variants,H);
end

function s=collect(rollRoot,prefix)
D=dir(fullfile(rollRoot,[prefix '*'])); D=D([D.isdir]); s=struct('files',{{}},'complete',0,'list',{{}});
s.obs=zeros(12,0,'single'); s.action=zeros(1,0,'single'); s.next=zeros(12,0,'single'); s.reward=zeros(1,0,'single');
s.done=false(1,0); s.remaining=zeros(1,0,'single'); s.next_remaining=zeros(1,0,'single');
for k=1:numel(D)
    f=fullfile(rollRoot,D(k).name,'transitions.mat'); if ~isfile(f), continue; end
    z=load(f,'tr'); tr=z.tr; s.files{end+1}=D(k).name; s.list{end+1}=tr; s.complete=s.complete+double(tr.complete);
    for g=["obs","action","next","reward","done","remaining","next_remaining"], s.(g)=[s.(g) tr.(g)]; end
end
end

function x=cin(obs,action,remaining,useD)
x=[obs;action];
if useD, x=[x;dlarray(single(remaining)/50,'CB')]; end
end

function net=network(n,h)
net=dlnetwork([featureInputLayer(n,'Normalization','none','Name','input')
    fullyConnectedLayer(h,'Name','hidden1'); reluLayer('Name','relu1')
    fullyConnectedLayer(h,'Name','hidden2'); reluLayer('Name','relu2')
    fullyConnectedLayer(1,'Name','output')]);
end

function [l,g]=loss(net,x,y)
l=mean((forward(net,x)-y).^2,'all'); g=dlgradient(l,net.Learnables);
end

function t=blend(t,o,tau)
t=dlupdate(@(a,b)(1-tau)*a+tau*b,t,o.Learnables);
end

function r=spearman(a,b)
ra=avgRank(a(:)); rb=avgRank(b(:)); c=corrcoef(ra,rb); r=c(1,2);
end

function r=avgRank(x)
% Ranks 1..n with tied values sharing their mean rank (no toolbox dependency).
[~,i]=sort(x); r=zeros(size(x)); r(i)=1:numel(x);
[~,~,j]=unique(x); m=accumarray(j,r,[],@mean); r=m(j);
end

function plots(out,variants,H)
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
fig=figure('Visible','off','Color','w','Position',[10 10 1200 520]);
tl=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
title(tl,'R1: Critic calibration on HOLDOUT rollouts of the fixed BC Actor (Q = min(Q1,Q2) vs realized return)');
for v=1:2
    z=load(fullfile(out,['critic_' variants{v,1} '.mat']),'Q','G');
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    scatter(ax,z.G,z.Q,6,[.1 .35 .75],'filled','MarkerFaceAlpha',.35,'DisplayName','all ticks');
    scatter(ax,z.G(H.start),z.Q(H.start),40,[.85 .2 .15],'filled','DisplayName','trajectory starts');
    lim=[min([z.G z.Q]) max([z.G z.Q])]; plot(ax,lim,lim,'k--','DisplayName','Q = G');
    xlabel(ax,'realized discounted return G'); ylabel(ax,'critic Q'); title(ax,strrep(variants{v,1},'_',' '));
    legend(ax,'Location','best');
end
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
for a=findall(fig,'Type','axes')', a.Title.Color=[.1 .1 .1]; end
exportgraphics(fig,fullfile(figdir,'fig_critic_calibration.png'),'Resolution',130); close(fig);
end
