function c4_critic(root,r1,c4,mode)
%C4_CRITIC docs/RL_CRITIC_DATA_C4_PROTOCOL.md: Critic policy evaluation of the fixed R1 BC Actor on R1 + C4 rollouts.
% mode "data": build the train (R1 + C4 train_*) and holdout (R1 hold_*) sets with inputs B and C (as C3);
% "MC": Monte Carlo regression on B and C (50k steps each); "TD_B_mean" / "TD_C_mean": two critics, mean target,
% 200k steps with checkpoints at 50k/100k/200k; "summary": reading on the 200k checkpoints and figure.
root=char(root); r1=char(r1); c4=char(c4); mode=string(mode); addpath(fullfile(root,'src'));
out=fullfile(c4,'critic'); if ~isfolder(out), mkdir(out); end
z=load(fullfile(r1,'bc','bc_policy.mat'),'policy'); actor=z.policy.actor; cfg=z.policy.cfg; L=cfg.learn;
if mode=="data"
    cache=containers.Map();
    [T,cache,infoT]=load_set({fullfile(r1,'roll'),fullfile(c4,'roll')},'train_',L.gamma,cfg,cache);
    [H,~,infoH]=load_set({fullfile(r1,'roll')},'hold_',L.gamma,cfg,cache);
    save(fullfile(out,'dataset.mat'),'T','H','-v7.3');
    info=struct('train_trajectories',sum(T.start),'holdout_trajectories',sum(H.start),'train_ticks',numel(T.G), ...
        'holdout_ticks',numel(H.G),'train_G_std',std(T.G),'holdout_G_std',std(H.G), ...
        'train_runs',{infoT},'holdout_runs',{infoH},'conclusion_allowed',false);
    writeJson(fullfile(out,'data.json'),info);
    fprintf('C4_DATA train=%d (%d ticks) holdout=%d (%d ticks) stdG=%.2f/%.2f\n',info.train_trajectories, ...
        info.train_ticks,info.holdout_trajectories,info.holdout_ticks,info.train_G_std,info.holdout_G_std);
    return
end
y=load(fullfile(out,'dataset.mat'),'T','H'); T=y.T; H=y.H;
switch mode
    case "MC"
        res=struct(); nets=struct();
        for inp=["B","C"]
            name="MC_"+inp; rng(L.seed+60+double(inp=="C"),'twister'); net=network(14+4*double(inp=="C"),L.hidden_units); m=[]; s=[];
            for step=1:50000
                id=randi(numel(T.G),1,L.batch_size);
                [~,g]=dlfeval(@mse,net,feat(T,id,inp),dlarray(single(T.G(id)),'CB'));
                [net,m,s]=adamupdate(net,g,m,s,step,L.critic_rate);
            end
            res.(name)=struct('steps',50000,'train',metrics(pred(net,T,inp),T),'holdout',metrics(pred(net,H,inp),H));
            nets.(name)=net; report(char(name),res.(name));
        end
        save(fullfile(out,'MC_networks.mat'),'nets','-v7.3'); writeJson(fullfile(out,'MC.json'),res);
    case {"TD_B_mean","TD_C_mean"}
        inp=extractBetween(mode,4,4); n=14+4*double(inp=="C");
        rng(L.seed+62+double(inp=="C"),'twister'); q=cell(1,2); t=q; m=q; s=q;
        for j=1:2, q{j}=network(n,L.hidden_units); t{j}=q{j}; m{j}=[]; s{j}=[]; end
        for step=1:200000
            id=randi(size(T.obs,2),1,L.batch_size);
            ta=predict(actor,dlarray(T.next(:,id),'CB'));
            xn=featNext(T,id,ta,inp); qn=0;
            for j=1:2, qn=qn+extractdata(predict(t{j},xn)); end
            yv=single(T.reward(id))+L.gamma*single(~T.done(id)).*(qn/2);
            x=feat(T,id,inp);
            for j=1:2
                [~,g]=dlfeval(@mse,q{j},x,dlarray(yv,'CB'));
                [q{j},m{j},s{j}]=adamupdate(q{j},g,m{j},s{j},step,L.critic_rate);
            end
            if mod(step,2)==0, for j=1:2, t{j}=blend(t{j},q{j},L.tau); end, end
            if any(step==[50000 100000 200000])
                e=struct('step',step,'train',metrics(predMean(q,T,inp),T),'holdout',metrics(predMean(q,H,inp),H));
                tag=sprintf('%s_ck%06d',mode,step);
                writeJson(fullfile(out,[tag '.json']),e); save(fullfile(out,[tag '.mat']),'q','-v7.3');
                fprintf('%s @%d ',mode,step); report('',e);
            end
        end
    case "summary"
        summary(out,T,H);
end
end

function summary(out,T,H)
pass=@(m)m.start_norm_error_median<=0.10 && m.rmse_over_std<=0.30 && m.spearman>=0.90;
data=readJson(fullfile(out,'data.json')); res=struct('conclusion_allowed',false,'data',rmfield(data,{'train_runs','holdout_runs'}));
mcFile=fullfile(out,'MC.json'); hasMC=isfile(mcFile);
if hasMC, mc=readJson(mcFile); res.MC_B=mc.MC_B; res.MC_C=mc.MC_C; end
for name=["TD_B_mean","TD_C_mean"]
    ck=struct([]);
    for step=[50000 100000 200000]
        f=fullfile(out,sprintf('%s_ck%06d.json',name,step));
        if isfile(f), ck=[ck readJson(f)]; end %#ok<AGROW>
    end
    res.(name)=struct('checkpoints',ck,'reached_200k',~isempty(ck) && ck(end).step==200000);
end
tdPass=@(n)res.(n).reached_200k && pass(res.(n).checkpoints(end).train) && pass(res.(n).checkpoints(end).holdout);
mcPass=@(n)hasMC && pass(res.(n).train) && pass(res.(n).holdout);
usable=tdPass("TD_B_mean") || tdPass("TD_C_mean");
mcOk=mcPass("MC_B") || mcPass("MC_C");
mcHoldFail=hasMC && ~pass(res.MC_B.holdout) && ~pass(res.MC_C.holdout);
if usable, reading="CRITIC_USABLE";
elseif mcOk, reading="DATA_SUFFICIENT_TD_NEEDS_MORE";
elseif mcHoldFail, reading="DATA_OR_GENERALIZATION_LIMIT";
else, reading="INCOMPLETE"; end
res.reading=struct('verdict',reading,'critic_usable',usable,'mc_passes_train_and_holdout',mcOk, ...
    'mc_fails_holdout',mcHoldFail,'td_B_mean_200k_pass',tdPass("TD_B_mean"),'td_C_mean_200k_pass',tdPass("TD_C_mean"));
writeJson(fullfile(out,'c4.json'),res);
plots(out,res,T,H);
fprintf('C4_FINISH verdict=%s usable=%d mc_ok=%d mc_hold_fail=%d\n',reading,usable,mcOk,mcHoldFail);
end

function [S,cache,info]=load_set(rollRoots,prefix,gamma,cfg,cache)
S=struct('obs',zeros(12,0,'single'),'action',zeros(1,0,'single'),'next',zeros(12,0,'single'),'reward',zeros(1,0,'single'), ...
    'done',false(1,0),'remaining',zeros(1,0),'next_remaining',zeros(1,0),'extra',zeros(4,0),'next_extra',zeros(4,0), ...
    'G',zeros(1,0),'start',false(1,0),'source',zeros(1,0));
info=struct('source',{},'name',{},'used',{},'ticks',{});
for r=1:numel(rollRoots)
    D=dir(fullfile(rollRoots{r},[prefix '*'])); D=D([D.isdir]);
    for k=1:numel(D)
        f=fullfile(rollRoots{r},D(k).name,'transitions.mat');
        if ~isfile(f), info(end+1)=struct('source',r,'name',D(k).name,'used',false,'ticks',0); continue; end %#ok<AGROW>
        z=load(f,'tr'); tr=z.tr;
        if ~tr.complete, info(end+1)=struct('source',r,'name',D(k).name,'used',false,'ticks',numel(tr.reward)); continue; end %#ok<AGROW>
        y=load(fullfile(rollRoots{r},D(k).name,'run.mat'),'d'); path=y.d.path; key=string(y.d.row.path_id);
        if ~isKey(cache,key), cache(key)=profile(path); end
        P=cache(key);
        g=zeros(1,numel(tr.reward)); c=0; for j=numel(tr.reward):-1:1, c=double(tr.reward(j))+gamma*c; g(j)=c; end
        vx=double(tr.obs(3,:))*cfg.scale.vx_m_s; vxn=double(tr.next(3,:))*cfg.scale.vx_m_s;
        S.extra=[S.extra extra(P,path.totalLength-double(tr.remaining),vx,cfg)];
        S.next_extra=[S.next_extra extra(P,path.totalLength-double(tr.next_remaining),vxn,cfg)];
        for fn=["obs","action","next","reward","done"], S.(fn)=[S.(fn) tr.(fn)]; end
        S.remaining=[S.remaining double(tr.remaining)]; S.next_remaining=[S.next_remaining double(tr.next_remaining)];
        S.G=[S.G g]; S.start=[S.start [true false(1,numel(g)-1)]]; S.source=[S.source repmat(r,1,numel(g))];
        info(end+1)=struct('source',r,'name',D(k).name,'used',true,'ticks',numel(g)); %#ok<AGROW>
    end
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
    'rmse_over_std',sqrt(mean((Q-G).^2))/sg,'spearman',sp(Q,G),'mean_bias',mean(Q-G),'ticks',numel(G), ...
    'trajectories',sum(S.start));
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

function writeJson(file,value)
fid=fopen(file,'w'); assert(fid>=0,'Unable to create %s',file);
clean=onCleanup(@()fclose(fid)); fprintf(fid,'%s\n',jsonencode(value,PrettyPrint=true));
end

function v=readJson(file)
v=jsondecode(fileread(file));
end

function plots(out,res,T,H)
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
fig=figure('Visible','off','Color','w','Position',[10 10 1600 800]);
tl=tiledlayout(fig,2,4,'TileSpacing','compact','Padding','compact');
title(tl,sprintf('C4: critic of the fixed BC Actor on %d train / %d holdout trajectories; scatter: Q vs realized return G', ...
    sum(T.start),sum(H.start)));
ax=nexttile(tl,1); hold(ax,'on'); grid(ax,'on');
plot(ax,[20000 50000 100000],[-33.4 -13.6 -3.1],'k--o','DisplayName','C3 TD B mean (48 traj)');
cols={[.15 .6 .3],[.85 .2 .15]}; nm={'TD_B_mean','TD_C_mean'};
for k=1:2
    ck=res.(nm{k}).checkpoints;
    if isempty(ck), continue; end
    plot(ax,[ck.step],arrayfun(@(c)c.train.mean_bias,ck),'-o','Color',cols{k},'DisplayName',[strrep(nm{k},'_',' ') ' train']);
    plot(ax,[ck.step],arrayfun(@(c)c.holdout.mean_bias,ck),':s','Color',cols{k},'DisplayName',[strrep(nm{k},'_',' ') ' holdout']);
end
yline(ax,0,'k:','HandleVisibility','off'); xlabel(ax,'TD steps'); ylabel(ax,'mean bias Q - G'); legend(ax,'Location','best');
show={'MC_C','TD_B_mean','TD_C_mean'}; sets={T,H}; lab={'TRAIN','HOLDOUT'}; nets=struct();
if isfile(fullfile(out,'MC_networks.mat')), w=load(fullfile(out,'MC_networks.mat'),'nets'); nets.MC_C=w.nets.MC_C; end
for k=2:3
    f=fullfile(out,sprintf('%s_ck%06d.mat',show{k},200000));
    if isfile(f), w=load(f,'q'); nets.(show{k})=w.q; end
end
for r=1:2
    S=sets{r};
    for k=1:3
        ax=nexttile(tl,(r-1)*4+k+1); hold(ax,'on'); grid(ax,'on');
        if ~isfield(nets,show{k}), title(ax,[strrep(show{k},'_',' ') ' - not available']); continue; end
        n=nets.(show{k}); inp='B'; if contains(show{k},'_C'), inp='C'; end
        if iscell(n), Q=predMean(n,S,inp); else, Q=pred(n,S,inp); end
        scatter(ax,S.G,Q,4,[.1 .35 .75],'filled','MarkerFaceAlpha',.2);
        scatter(ax,S.G(S.start),Q(S.start),20,[.85 .2 .15],'filled');
        lim=[min([S.G Q]) max([S.G Q])]; plot(ax,lim,lim,'k--');
        title(ax,[strrep(show{k},'_',' ') ' - ' lab{r}]); xlabel(ax,'G'); ylabel(ax,'Q');
    end
end
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
for a=findall(fig,'Type','axes')', a.Title.Color=[.1 .1 .1]; end
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
exportgraphics(fig,fullfile(figdir,'fig_c4.png'),'Resolution',120); close(fig);
end
