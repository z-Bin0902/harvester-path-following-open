function c3_diag(root,r1,c2,out)
%C3_DIAG docs/RL_CRITIC_DIAG_C3_PROTOCOL.md: TD target variants (single, mean of two) on input B, Monte Carlo and
% TD (mean target) on input C = B + remaining turning angle + curvature previews at 5/10/20 s, for the fixed R1 BC
% Actor on the saved R1 rollouts. New start metric: median |Q0-G0| / std(G).
root=char(root); r1=char(r1); c2=char(c2); out=char(out); addpath(fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
z=load(fullfile(r1,'bc','bc_policy.mat'),'policy'); actor=z.policy.actor; cfg=z.policy.cfg; L=cfg.learn;
T=load_set(fullfile(r1,'roll'),'train_',L.gamma,cfg); H=load_set(fullfile(r1,'roll'),'hold_',L.gamma,cfg);
res=struct('conclusion_allowed',false,'train_ticks',numel(T.G),'holdout_ticks',numel(H.G), ...
    'train_G_std',std(T.G),'holdout_G_std',std(H.G));
% C2 MC-B under the new metric (read-only)
w=load(fullfile(c2,'diag','c2_networks.mat'),'nets'); mcb=w.nets.MC_B;
res.MC_B_c2=struct('train',metrics(pred(mcb,T,'B'),T),'holdout',metrics(pred(mcb,H,'B'),H));
report('MC_B_c2',res.MC_B_c2);
% MC-C
rng(L.seed+30,'twister'); net=network(18,L.hidden_units); m=[]; s=[];
for step=1:20000
    id=randi(numel(T.G),1,L.batch_size);
    [~,g]=dlfeval(@mse,net,feat(T,id,'C'),dlarray(single(T.G(id)),'CB'));
    [net,m,s]=adamupdate(net,g,m,s,step,L.critic_rate);
end
res.MC_C=struct('train',metrics(pred(net,T,'C'),T),'holdout',metrics(pred(net,H,'C'),H)); nets.MC_C=net;
report('MC_C',res.MC_C);
% TD variants
V={'TD_B_single','B',1;'TD_B_mean','B',2;'TD_C_mean','C',2};
for k=1:size(V,1)
    name=V{k,1}; inp=V{k,2}; nq=V{k,3}; n=14+4*double(inp=="C");
    rng(L.seed+40+k,'twister'); q=cell(1,nq); t=cell(1,nq); m=cell(1,nq); s=cell(1,nq);
    for j=1:nq, q{j}=network(n,L.hidden_units); t{j}=q{j}; m{j}=[]; s{j}=[]; end
    ck=struct([]);
    for step=1:100000
        id=randi(size(T.obs,2),1,L.batch_size);
        ta=predict(actor,dlarray(T.next(:,id),'CB'));
        xn=featNext(T,id,ta,inp); qn=0;
        for j=1:nq, qn=qn+extractdata(predict(t{j},xn)); end
        y=single(T.reward(id))+L.gamma*single(~T.done(id)).*(qn/nq);
        x=feat(T,id,inp);
        for j=1:nq
            [~,g]=dlfeval(@mse,q{j},x,dlarray(y,'CB'));
            [q{j},m{j},s{j}]=adamupdate(q{j},g,m{j},s{j},step,L.critic_rate);
        end
        if mod(step,2)==0, for j=1:nq, t{j}=blend(t{j},q{j},L.tau); end, end
        if any(step==[20000 50000 100000])
            e=struct('step',step,'train',metrics(predMean(q,T,inp),T),'holdout',metrics(predMean(q,H,inp),H));
            ck=[ck e]; fprintf('%s @%d ',name,step); report('',e); %#ok<AGROW>
        end
    end
    res.(name)=struct('checkpoints',ck,'train',ck(end).train,'holdout',ck(end).holdout); nets.(name)=q;
end
pass=@(m)m.start_norm_error_median<=0.10 && m.rmse_over_std<=0.30 && m.spearman>=0.90;
tol=0.1*std(T.G);
res.reading=struct('min_cause_confirmed',abs(res.TD_B_single.train.mean_bias)<=tol || abs(res.TD_B_mean.train.mean_bias)<=tol, ...
    'info_sufficient',pass(res.MC_C.train) && ~pass(res.MC_B_c2.train), ...
    'critic_usable',pass(res.TD_C_mean.train) && pass(res.TD_C_mean.holdout), ...
    'pass',struct('MC_B_c2_train',pass(res.MC_B_c2.train),'MC_B_c2_holdout',pass(res.MC_B_c2.holdout), ...
    'MC_C_train',pass(res.MC_C.train),'MC_C_holdout',pass(res.MC_C.holdout), ...
    'TD_B_single_train',pass(res.TD_B_single.train),'TD_B_single_holdout',pass(res.TD_B_single.holdout), ...
    'TD_B_mean_train',pass(res.TD_B_mean.train),'TD_B_mean_holdout',pass(res.TD_B_mean.holdout), ...
    'TD_C_mean_train',pass(res.TD_C_mean.train),'TD_C_mean_holdout',pass(res.TD_C_mean.holdout)), ...
    'bias_tolerance',tol);
save(fullfile(out,'c3_networks.mat'),'nets','-v7.3');
fid=fopen(fullfile(out,'c3.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
plots(out,res,nets,T,H);
fprintf('C3_FINISH min_cause=%d info=%d usable=%d\n',res.reading.min_cause_confirmed,res.reading.info_sufficient,res.reading.critic_usable);
end

function S=load_set(rollRoot,prefix,gamma,cfg)
D=dir(fullfile(rollRoot,[prefix '*'])); D=D([D.isdir]); cache=containers.Map();
S=struct('obs',zeros(12,0,'single'),'action',zeros(1,0,'single'),'next',zeros(12,0,'single'),'reward',zeros(1,0,'single'), ...
    'done',false(1,0),'remaining',zeros(1,0),'next_remaining',zeros(1,0),'extra',zeros(4,0),'next_extra',zeros(4,0), ...
    'G',zeros(1,0),'start',false(1,0));
for k=1:numel(D)
    z=load(fullfile(rollRoot,D(k).name,'transitions.mat'),'tr'); tr=z.tr; if ~tr.complete, continue; end
    y=load(fullfile(rollRoot,D(k).name,'run.mat'),'d'); path=y.d.path; key=string(y.d.row.path_id);
    if ~isKey(cache,key), cache(key)=profile(path); end
    P=cache(key);
    g=zeros(1,numel(tr.reward)); c=0; for j=numel(tr.reward):-1:1, c=double(tr.reward(j))+gamma*c; g(j)=c; end
    vx=double(tr.obs(3,:))*cfg.scale.vx_m_s; vxn=double(tr.next(3,:))*cfg.scale.vx_m_s;
    S.extra=[S.extra extra(P,path.totalLength-double(tr.remaining),vx,cfg)];
    S.next_extra=[S.next_extra extra(P,path.totalLength-double(tr.next_remaining),vxn,cfg)];
    for f=["obs","action","next","reward","done"], S.(f)=[S.(f) tr.(f)]; end
    S.remaining=[S.remaining double(tr.remaining)]; S.next_remaining=[S.next_remaining double(tr.next_remaining)];
    S.G=[S.G g]; S.start=[S.start [true false(1,numel(g)-1)]];
end
S.start=logical(S.start);
end

function P=profile(path)
s=(0:0.05:path.totalLength).'; k=zeros(size(s));
for i=1:numel(s), q=reference_path_eval(path,s(i)); k(i)=q.kappa; end
turn=flipud(cumtrapz(flipud(s),flipud(abs(k)))); turn=abs(turn);
P=struct('s',s,'kappa',k,'turn_to_end',turn,'L',path.totalLength);
end

function e=extra(P,sStar,vx,cfg)
sStar=min(max(sStar,0),P.L); at=@(x)interp1(P.s,P.kappa,min(max(x,0),P.L),'previous','extrap');
e=[interp1(P.s,P.turn_to_end,sStar,'linear','extrap')/pi; at(sStar+5*vx)/cfg.scale.kappa_m_inv; ...
    at(sStar+10*vx)/cfg.scale.kappa_m_inv; at(sStar+20*vx)/cfg.scale.kappa_m_inv];
end

function x=feat(S,id,inp)
x=single([S.obs(:,id);S.action(id);S.remaining(id)/50]);
if inp=="C", x=[x;single(S.extra(:,id))]; end
x=dlarray(x,'CB');
end

function x=featNext(S,id,ta,inp)
x=[dlarray(S.next(:,id),'CB');ta;dlarray(single(S.next_remaining(id)/50),'CB')];
if inp=="C", x=[x;dlarray(single(S.next_extra(:,id)),'CB')]; end
end

function Q=pred(net,S,inp)
Q=double(extractdata(predict(net,feat(S,1:numel(S.G),inp))));
end

function Q=predMean(q,S,inp)
Q=0; for j=1:numel(q), Q=Q+pred(q{j},S,inp); end, Q=Q/numel(q);
end

function m=metrics(Q,S)
G=S.G; sg=std(G);
m=struct('start_norm_error_median',median(abs(Q(S.start)-G(S.start)))/sg, ...
    'start_rel_error_median_old',median(abs(Q(S.start)-G(S.start))./max(abs(G(S.start)),1e-6)), ...
    'rmse_over_std',sqrt(mean((Q-G).^2))/sg,'spearman',sp(Q,G),'mean_bias',mean(Q-G),'ticks',numel(G));
end

function report(name,r)
fprintf('%s train: start=%.3f rmse/std=%.3f sp=%.3f bias=%.1f | holdout: start=%.3f rmse/std=%.3f sp=%.3f bias=%.1f\n',name, ...
    r.train.start_norm_error_median,r.train.rmse_over_std,r.train.spearman,r.train.mean_bias, ...
    r.holdout.start_norm_error_median,r.holdout.rmse_over_std,r.holdout.spearman,r.holdout.mean_bias);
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

function plots(out,res,nets,T,H)
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
fig=figure('Visible','off','Color','w','Position',[10 10 1600 800]);
tl=tiledlayout(fig,2,4,'TileSpacing','compact','Padding','compact');
title(tl,'C3: TD target variants and distant-curve inputs (fixed BC Actor); scatter: critic Q vs realized return G');
ax=nexttile(tl,1); hold(ax,'on'); grid(ax,'on');
plot(ax,[20000 100000],[-44.0 -68.9],'k--o','DisplayName','min target (R1 / C2)');
cols={[.1 .35 .75],[.15 .6 .3],[.85 .2 .15]}; nm={'TD_B_single','TD_B_mean','TD_C_mean'};
for k=1:3
    ck=res.(nm{k}).checkpoints; plot(ax,[ck.step],arrayfun(@(c)c.train.mean_bias,ck),'-o','Color',cols{k},'DisplayName',strrep(nm{k},'_',' '));
end
yline(ax,0,'k:','HandleVisibility','off'); xlabel(ax,'TD steps'); ylabel(ax,'mean bias Q - G (TRAIN)'); legend(ax,'Location','best');
show={'MC_C','TD_B_mean','TD_C_mean'}; sets={T,H}; lab={'TRAIN','HOLDOUT'};
for r=1:2
    S=sets{r};
    for k=1:3
        n=nets.(show{k}); inp='B'; if contains(show{k},'_C'), inp='C'; end
        if iscell(n), Q=predMean(n,S,inp); else, Q=pred(n,S,inp); end
        ax=nexttile(tl,(r-1)*4+k+1); hold(ax,'on'); grid(ax,'on');
        scatter(ax,S.G,Q,4,[.1 .35 .75],'filled','MarkerFaceAlpha',.25);
        scatter(ax,S.G(S.start),Q(S.start),25,[.85 .2 .15],'filled');
        lim=[min([S.G Q]) max([S.G Q])]; plot(ax,lim,lim,'k--');
        title(ax,[strrep(show{k},'_',' ') ' - ' lab{r}]); xlabel(ax,'G'); ylabel(ax,'Q');
    end
end
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
for a=findall(fig,'Type','axes')', a.Title.Color=[.1 .1 .1]; end
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
exportgraphics(fig,fullfile(figdir,'fig_c3.png'),'Resolution',120); close(fig);
end
