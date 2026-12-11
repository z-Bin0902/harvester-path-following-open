function c2_diag(root,r1,out)
%C2_DIAG docs/RL_CRITIC_DIAG_C2_PROTOCOL.md: consistency checks, Monte Carlo regression baselines (inputs A and B)
% and two TD variants (input B: 100000 steps; rewards /10) for the fixed R1 BC Actor, on the saved R1 rollouts.
root=char(root); r1=char(r1); out=char(out); addpath(fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
z=load(fullfile(r1,'bc','bc_policy.mat'),'policy'); actor=z.policy.actor; L=z.policy.cfg.learn;
T=load_set(fullfile(r1,'roll'),'train_',L.gamma); H=load_set(fullfile(r1,'roll'),'hold_',L.gamma);
res=struct('conclusion_allowed',false,'train_trajectories',numel(T.list),'holdout_trajectories',numel(H.list));

% 1. consistency
mis=0; pairs=0; amax=0;
for s={T,H}
    for j=1:numel(s{1}.list)
        tr=s{1}.list{j}; d=max(abs(tr.next(:,1:end-1)-tr.obs(:,2:end)),[],1);
        mis=mis+sum(d>1e-6); pairs=pairs+numel(d);
        a=extractdata(predict(actor,dlarray(tr.obs,'CB'))); amax=max(amax,max(abs(double(a)-double(tr.action))));
    end
end
r1c=load(fullfile(r1,'critic_attempt_03','critic_B_obs_action_remaining.mat'),'G');
res.consistency=struct('next_mismatch_fraction',mis/pairs,'next_pairs',pairs,'action_max_abs_difference',amax, ...
    'holdout_return_max_abs_difference',gdiff(H.G,r1c.G),'reward_mean',mean(double([T.reward H.reward])), ...
    'reward_std',std(double([T.reward H.reward])),'train_G_mean',mean(T.G),'train_G_std',std(T.G), ...
    'holdout_G_mean',mean(H.G),'holdout_G_std',std(H.G));
c=res.consistency; c.passed=c.action_max_abs_difference<=1e-4 && c.holdout_return_max_abs_difference<=1e-9 && ...
    c.next_mismatch_fraction<=0.01; res.consistency=c;
fprintf('CONSISTENCY next_mismatch=%.4f action=%.2g return=%.2g passed=%d\n',c.next_mismatch_fraction, ...
    c.action_max_abs_difference,c.holdout_return_max_abs_difference,c.passed);
if ~c.passed, save_res(out,res); return; end

% 2. Monte Carlo regression
for v={'MC_A',false;'MC_B',true}.'
    rng(L.seed+10+double(v{2}),'twister'); net=network(13+double(v{2}),L.hidden_units); m=[]; s=[];
    for step=1:20000
        id=randi(numel(T.G),1,L.batch_size);
        x=cin(T,id,v{2}); [l,g]=dlfeval(@mse,net,x,dlarray(single(T.G(id)),'CB'));
        [net,m,s]=adamupdate(net,g,m,s,step,L.critic_rate);
    end
    res.(v{1})=struct('train',metrics(@(S,ii)pred1(net,S,ii,v{2}),T),'holdout',metrics(@(S,ii)pred1(net,S,ii,v{2}),H));
    nets.(v{1})=net; report(v{1},res.(v{1}));
end

% 3. TD variants (input B)
for v={'TD_long_B',100000,1;'TD_scaled_B',20000,10}.'
    rng(L.seed+20+v{3},'twister'); q1=network(14,L.hidden_units); q2=network(14,L.hidden_units); t1=q1; t2=q2;
    m1=[];s1=[];m2=[];s2=[]; scale=v{3}; losses=zeros(v{2},1);
    for step=1:v{2}
        id=randi(size(T.obs,2),1,L.batch_size);
        ta=predict(actor,dlarray(T.next(:,id),'CB'));
        xn=[dlarray(T.next(:,id),'CB');ta;dlarray(single(T.next_remaining(id))/50,'CB')];
        y=single(T.reward(id))/scale+L.gamma*single(~T.done(id)).*min(extractdata(predict(t1,xn)),extractdata(predict(t2,xn)));
        x=cin(T,id,true);
        [l1,g1]=dlfeval(@mse,q1,x,dlarray(y,'CB')); [l2,g2]=dlfeval(@mse,q2,x,dlarray(y,'CB'));
        [q1,m1,s1]=adamupdate(q1,g1,m1,s1,step,L.critic_rate); [q2,m2,s2]=adamupdate(q2,g2,m2,s2,step,L.critic_rate);
        if mod(step,2)==0, t1=blend(t1,q1,L.tau); t2=blend(t2,q2,L.tau); end
        losses(step)=double(extractdata(l1+l2))/2;
    end
    fmin=@(S,ii)scale*min(pred1(q1,S,ii,true),pred1(q2,S,ii,true));
    fmean=@(S,ii)scale*(pred1(q1,S,ii,true)+pred1(q2,S,ii,true))/2;
    res.(v{1})=struct('train',metrics(fmin,T),'holdout',metrics(fmin,H),'train_mean_of_two',metrics(fmean,T), ...
        'holdout_mean_of_two',metrics(fmean,H),'steps',v{2},'reward_scale',scale, ...
        'td_loss_last1000',mean(losses(end-999:end))*scale^2);
    nets.(v{1})={q1,q2,scale}; report(v{1},res.(v{1}));
end
pass=@(m)m.start_rel_error_median<=0.10 && m.rmse_over_std<=0.30 && m.spearman>=0.90;
mcTrain=pass(res.MC_A.train) || pass(res.MC_B.train);
tdPass=(pass(res.TD_long_B.train) && pass(res.TD_long_B.holdout)) || (pass(res.TD_scaled_B.train) && pass(res.TD_scaled_B.holdout));
if mcTrain && tdPass, reading="TD_SETTING_FIX_FOUND"; elseif mcTrain, reading="TD_LEARNING_STILL_FAILS"; else, reading="INPUT_INFORMATION"; end
res.reading=reading; res.pass=struct('MC_A_train',pass(res.MC_A.train),'MC_B_train',pass(res.MC_B.train), ...
    'MC_A_holdout',pass(res.MC_A.holdout),'MC_B_holdout',pass(res.MC_B.holdout), ...
    'TD_long_B_train',pass(res.TD_long_B.train),'TD_long_B_holdout',pass(res.TD_long_B.holdout), ...
    'TD_scaled_B_train',pass(res.TD_scaled_B.train),'TD_scaled_B_holdout',pass(res.TD_scaled_B.holdout));
save(fullfile(out,'c2_networks.mat'),'nets','-v7.3'); save_res(out,res);
plots(out,nets,T,H);
fprintf('C2_FINISH reading=%s\n',reading);
end

function d=gdiff(a,b)
if numel(a)~=numel(b), d=Inf; else, d=max(abs(a(:)-b(:))); end
end

function S=load_set(rollRoot,prefix,gamma)
D=dir(fullfile(rollRoot,[prefix '*'])); D=D([D.isdir]); S=struct('list',{{}});
S.obs=zeros(12,0,'single'); S.action=zeros(1,0,'single'); S.next=zeros(12,0,'single'); S.reward=zeros(1,0,'single');
S.done=false(1,0); S.remaining=zeros(1,0,'single'); S.next_remaining=zeros(1,0,'single'); S.G=zeros(1,0); S.start=false(1,0);
for k=1:numel(D)
    z=load(fullfile(rollRoot,D(k).name,'transitions.mat'),'tr'); tr=z.tr; if ~tr.complete, continue; end
    S.list{end+1}=tr;
    g=zeros(1,numel(tr.reward)); c=0; for j=numel(tr.reward):-1:1, c=double(tr.reward(j))+gamma*c; g(j)=c; end
    for f=["obs","action","next","reward","done","remaining","next_remaining"], S.(f)=[S.(f) tr.(f)]; end
    S.G=[S.G g]; S.start=[S.start [true false(1,numel(g)-1)]];
end
S.start=logical(S.start);
end

function x=cin(S,id,useD)
x=[dlarray(S.obs(:,id),'CB');dlarray(S.action(id),'CB')];
if useD, x=[x;dlarray(single(S.remaining(id))/50,'CB')]; end
end

function q=pred1(net,S,id,useD)
q=double(extractdata(predict(net,cin(S,id,useD))));
end

function m=metrics(f,S)
Q=f(S,1:numel(S.G)); G=S.G;
m=struct('start_rel_error_median',median(abs(Q(S.start)-G(S.start))./max(abs(G(S.start)),1e-6)), ...
    'rmse_over_std',sqrt(mean((Q-G).^2))/std(G),'spearman',sp(Q,G),'mean_bias',mean(Q-G),'ticks',numel(G));
end

function report(name,r)
fprintf('%s train: start=%.3f rmse/std=%.3f sp=%.3f bias=%.1f | holdout: start=%.3f rmse/std=%.3f sp=%.3f bias=%.1f\n',name, ...
    r.train.start_rel_error_median,r.train.rmse_over_std,r.train.spearman,r.train.mean_bias, ...
    r.holdout.start_rel_error_median,r.holdout.rmse_over_std,r.holdout.spearman,r.holdout.mean_bias);
end

function net=network(n,h)
net=dlnetwork([featureInputLayer(n,'Normalization','none','Name','input')
    fullyConnectedLayer(h,'Name','hidden1'); reluLayer('Name','relu1')
    fullyConnectedLayer(h,'Name','hidden2'); reluLayer('Name','relu2')
    fullyConnectedLayer(1,'Name','output')]);
end

function [l,g]=mse(net,x,y)
l=mean((forward(net,x)-y).^2,'all'); g=dlgradient(l,net.Learnables);
end

function t=blend(t,o,tau)
t=dlupdate(@(a,b)(1-tau)*a+tau*b,t,o.Learnables);
end

function r=sp(a,b)
ra=rk(a(:)); rb=rk(b(:)); c=corrcoef(ra,rb); r=c(1,2);
end

function r=rk(x)
[~,i]=sort(x); r=zeros(size(x)); r(i)=1:numel(x); [~,~,j]=unique(x); m=accumarray(j,r,[],@mean); r=m(j);
end

function save_res(out,res)
fid=fopen(fullfile(out,'c2.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
end

function plots(out,nets,T,H)
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
names={'MC_A','MC_B','TD_long_B','TD_scaled_B'};
fig=figure('Visible','off','Color','w','Position',[10 10 1500 760]);
tl=tiledlayout(fig,2,4,'TileSpacing','compact','Padding','compact');
title(tl,'C2: critic estimate vs realized discounted return (top: TRAIN, bottom: HOLDOUT), fixed BC Actor');
for row=1:2
    S=T; if row==2, S=H; end
    for k=1:4
        n=nets.(names{k}); ii=1:numel(S.G);
        if iscell(n), Q=n{3}*min(pred1(n{1},S,ii,true),pred1(n{2},S,ii,true)); else, Q=pred1(n,S,ii,names{k}=="MC_B"); end
        ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
        scatter(ax,S.G,Q,4,[.1 .35 .75],'filled','MarkerFaceAlpha',.25);
        scatter(ax,S.G(S.start),Q(S.start),25,[.85 .2 .15],'filled');
        lim=[min([S.G Q]) max([S.G Q])]; plot(ax,lim,lim,'k--');
        title(ax,strrep(names{k},'_',' ')); xlabel(ax,'G'); ylabel(ax,'Q');
    end
end
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
for a=findall(fig,'Type','axes')', a.Title.Color=[.1 .1 .1]; end
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
exportgraphics(fig,fullfile(figdir,'fig_c2_calibration.png'),'Resolution',120); close(fig);
end
