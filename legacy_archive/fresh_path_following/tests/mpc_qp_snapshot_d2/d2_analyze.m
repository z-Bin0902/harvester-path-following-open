function d2_analyze(root,c1,out)
%D2_ANALYZE Offline analysis of the D2 QP snapshots of mp5h_k3_s16 (docs/MPC_QP_SNAPSHOT_D2_PROTOCOL.md).
% No simulation. Checks snapshot coverage, re-solves the window QPs, finds the largest common normalized margin t
% of all hard rows by linear programming (rows with dual > 1e-9 block), removes one row group at a time on
% infeasible ticks, decomposes the step-1 average-rate row and relates the margins to the actuator wn updates.
% Truth is used for analysis only. Writes analysis.json, window_margin.csv and two figures into out.
root=char(root); c1=char(c1); out=char(out); %#ok<NASGU>
addpath(fullfile(root,'src'));
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
W=4; DUAL=1e-9;
acfg=anmpc_config(); Ts=acfg.Ts; NC=acfg.Nc; rb=acfg.rateMax*Ts;
z=load(fullfile(out,'run_on','snapshots.mat'),'snapshots','stats'); S=z.snapshots; stats=z.stats;
z=load(fullfile(out,'run_on','run.mat'),'r'); r=z.r;
c=r.logs.controller.values; tc=r.logs.controller.t; tick=round(tc/Ts);
fb=find(c(:,30)>0); assert(numel(fb)==4,'PFCS:D2:FallbackCount','Expected the 4 C1 fallback ticks.');

% Snapshot coverage and agreement with the controller log (columns 7 exitflag, 22 iterations).
st=cellfun(@(s)s.tick,S); assert(numel(unique(st))==numel(st),'PFCS:D2:SnapshotTicks','Duplicate snapshot ticks.');
[ct,ci]=unique(tick,'last'); [found,loc]=ismember(st,ct);
assert(all(found),'PFCS:D2:SnapshotRows','A snapshot tick has no controller row.'); row=ci(loc);
ef=cellfun(@(s)s.qp.exitflag,S); it=cellfun(@(s)s.qp.iterations,S);
efMatch=sum(arrayfun(@(j)isequaln(ef(j),c(row(j),7)),1:numel(S)));
itMatch=sum(arrayfun(@(j)isequaln(it(j),c(row(j),22)),1:numel(S)));
expected=c(ci,11)>.5 & (c(ci,20)>0 | c(ci,7)<=0 | c(ci,8)>acfg.budgetSeconds);
cov=struct('snapshots',numel(S),'expected_qp_ticks',sum(expected),'fallback_ticks',numel(fb), ...
    'fallback_ticks_captured',sum(ismember(tick(fb),st)),'exitflag_matches',efMatch,'iteration_matches',itMatch, ...
    'controller_duplicate_rows',numel(tick)-numel(ct),'recorder_stats',stats);
cov.passed=cov.fallback_ticks_captured==numel(fb) && efMatch==numel(S) && itMatch==numel(S);
assert(all(abs(S{1}.qp.rateBound-rb)<1e-15) && all(abs(S{1}.qp.ub(1:NC)-acfg.uMax)<1e-15), ...
    'PFCS:D2:Limits','Snapshot limits differ from anmpc_config.');

% Window: first failure - 4 s to last failure + 4 s.
ts=cellfun(@(s)s.time,S); win=find(ts>=tc(fb(1))-W-1e-9 & ts<=tc(fb(end))+W+1e-9); nW=numel(win);
[grp,sgn,stp,scale]=rowLabels(NC,rb,acfg);
groups=["increment","angle","rate","bound"];
lpo=optimoptions('linprog','Algorithm','dual-simplex','Display','off','OptimalityTolerance',1e-9, ...
    'ConstraintTolerance',1e-9);
A=holdAt(r.logs.mhe.actuator.t,r.logs.mhe.actuator.values,ts(win));
[tu,iu]=unique(r.logs.truth.t,'last'); dl=r.logs.truth.values(iu,7);
truthRate=rad2deg(interp1(tu,gradient(dl,tu),ts(win)));
T=table('Size',[nW 24],'VariableTypes',[repmat({'double'},1,9) {'string'} repmat({'double'},1,14)], ...
    'VariableNames',{'t_s','tick','nl_mode','exitflag','qp_iterations','fallback_code','resolve_exitflag', ...
    'resolve_iterations','hard_margin','binding_rows','resolve_match','step1_rate_min_degps','step1_rate_max_degps', ...
    'step1_rate_margin_degps','step1_free_rate_degps','step1_gain_du1','step1_authority_degps','x0_delta_deg', ...
    'x0_deltadot_degps','last_u_deg','act_wn','act_zeta','act_updates','truth_rate_degps'});
bind=cell(nW,1); fails=struct([]);
for m=1:nW
    j=win(m); s=S{j}; q=s.qp;
    [~,~,e2,o2]=quadprog(q.H,q.f,q.Aineq,q.bineq,[],[],q.lb,q.ub,q.initialGuess,s.solverOptions);
    [Ah,bh]=hardRows(q,NC);
    [tm,lam]=maxMargin(Ah,bh,scale,true(size(bh)),lpo);
    bind{m}=find(lam>DUAL);
    % Step-1 average rate (delta_1 - delta_0)/Ts depends on u1 only.
    assert(all(abs(q.Gu(5,2:end))<1e-12),'PFCS:D2:Causality','Step-1 angle depends on later moves.');
    gain=q.Gu(5,1); base=(q.c0(5)-q.x0(5))/Ts;
    lo=max(q.lastU-rb,-acfg.uMax); hi=min(q.lastU+rb,acfg.uMax); rr=sort(base+gain*[lo hi]/Ts);
    if rr(1)<=0 && rr(2)>=0, best=0; else, best=min(abs(rr)); end
    T(m,:)={s.time,s.tick,s.nlMode,q.exitflag,q.iterations,c(row(j),30),e2,o2.iterations,tm, ...
        strjoin(compose("%s%s@%d",grp(bind{m}),sgn(bind{m}),stp(bind{m})),";"), ...
        double(e2==q.rawExitflag && o2.iterations==q.solverOutput.iterations), ...
        rad2deg(rr(1)),rad2deg(rr(2)),rad2deg(acfg.rateMax-best),rad2deg(base+gain*q.lastU/Ts),gain, ...
        rad2deg(abs(gain)*rb/Ts),rad2deg(q.x0(5)),rad2deg(q.x0(6)),rad2deg(q.lastU),A(m,3),A(m,4),A(m,10), ...
        truthRate(m)};
    if c(row(j),30)>0 || tm<0
        f=struct('t_s',s.time,'exitflag',q.exitflag,'raw_exitflag',q.rawExitflag,'qp_iterations',q.iterations, ...
            'fallback_code',c(row(j),30),'warm_start_feasible',q.warmStartInfo.feasible,'hard_margin',tm, ...
            'binding_rows',T.binding_rows(m),'step1_rate_margin_degps',T.step1_rate_margin_degps(m));
        for g=groups
            f.(char("margin_without_"+g))=maxMargin(Ah,bh,scale,grp~=g,lpo);
        end
        fails=[fails f]; %#ok<AGROW>
    end
end
writetable(T,fullfile(out,'window_margin.csv'));

% Relation to the wn updates inside the window (update counter increases and wn decreases).
upd=[false; diff(T.act_updates)>0]; drop=upd & [false; diff(T.act_wn)<0];
firstNeg=find(T.hard_margin<0,1); firstNeg1=find(T.step1_rate_margin_degps<0,1); firstDrop=find(drop,1);
rel=struct('wn_update_times_s',T.t_s(upd),'wn_drop_times_s',T.t_s(drop), ...
    'first_negative_hard_margin_s',pick(T.t_s,firstNeg),'first_negative_step1_margin_s',pick(T.t_s,firstNeg1), ...
    'first_wn_drop_s',pick(T.t_s,firstDrop));
if ~isempty(firstNeg) && ~isempty(firstDrop)
    rel.ticks_from_drop_to_negative_margin=firstNeg-firstDrop;
    rel.synchronous=ismember(firstNeg-firstDrop,[0 1]);
    if firstDrop>1
        rel.gain_du1_before_drop=T.step1_gain_du1(firstDrop-1); rel.gain_du1_at_drop=T.step1_gain_du1(firstDrop);
        rel.wn_before_drop=T.act_wn(firstDrop-1); rel.wn_at_drop=T.act_wn(firstDrop);
    end
else
    rel.synchronous=false;
end
res=struct('protocol',"docs/MPC_QP_SNAPSHOT_D2_PROTOCOL.md",'conclusion_allowed',false,'coverage',cov, ...
    'window_s',[ts(win(1)) ts(win(end))],'window_ticks',nW,'resolve_matches',sum(T.resolve_match), ...
    'infeasible_ticks',sum(T.hard_margin<0),'failing_or_infeasible_ticks',fails,'relation_to_wn',rel);
fid=fopen(fullfile(out,'analysis.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);
plots(T,bind,grp,sgn,stp,NC,acfg,figdir);
fprintf('D2_ANALYSIS %s\n',jsonencode(res));
end

function [grp,sgn,stp,scale]=rowLabels(NC,rb,acfg)
% Hard rows: anmpc_qp increment +/- (2NC), angle +/- (2NC), average rate +/- (2NC), then command bounds +/-.
grp=repelem(["increment","angle","rate","bound"],2*NC)';
sgn=repmat([repmat("+",NC,1); repmat("-",NC,1)],4,1); stp=repmat((1:NC)',8,1);
scale=[rb*ones(2*NC,1); acfg.deltaSoftMax*ones(2*NC,1); acfg.rateMax*ones(2*NC,1); acfg.uMax*ones(2*NC,1)];
end

function [Ah,bh]=hardRows(q,NC)
% Angle and rate slacks have upper bound 0, so their rows are hard; the e_y rows (soft) are left out.
Ah=[q.Aineq(1:6*NC,1:NC); eye(NC); -eye(NC)]; bh=[q.bineq(1:6*NC); q.ub(1:NC); -q.lb(1:NC)];
end

function [t,lam]=maxMargin(Ah,bh,scale,keep,lpo)
% max t s.t. A_i U + t*scale_i <= b_i over the kept rows; t < 0 means no U satisfies them all.
nU=size(Ah,2); lam=zeros(size(bh));
[x,~,flag,~,l]=linprog([zeros(nU,1);-1],[Ah(keep,:) scale(keep)],bh(keep),[],[],[],[],lpo);
if flag==1, t=x(end); lam(keep)=l.ineqlin; else, t=NaN; end
end

function v=pick(x,i)
if isempty(i), v=NaN; else, v=x(i); end
end

function v=holdAt(t,x,tq)
[t,i]=unique(t,'last'); x=x(i,:); v=interp1(t,x,tq,'previous','extrap');
end

function plots(T,bind,grp,sgn,stp,NC,acfg,figdir)
fb=T.t_s(T.fallback_code>0); x=T.t_s; red=[.85 .2 .15]; blue=[.1 .35 .75];
fig=figure('Visible','off','Color','w','Position',[10 10 1300 1150]);
tl=tiledlayout(fig,4,1,'TileSpacing','compact','Padding','compact');
title(tl,'D2: MHE-MPC QP around the failures (new double \Omega, 2.0 m/s, K3)');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
plot(ax,x,T.hard_margin,'-o','Color',blue,'MarkerSize',4,'MarkerFaceColor',blue,'DisplayName','largest common margin t');
bad=T.hard_margin<0; plot(ax,x(bad),T.hard_margin(bad),'o','Color',red,'MarkerFaceColor',red,'DisplayName','t < 0: infeasible');
yline(ax,0,'k-','HandleVisibility','off'); ylabel(ax,{'hard-row margin','(fraction of limit)'}); legend(ax,'Location','best');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
for m=1:height(T)
    plot(ax,[x(m) x(m)],[T.step1_rate_min_degps(m) T.step1_rate_max_degps(m)],'-','Color',blue,'LineWidth',3, ...
        'HandleVisibility','off');
end
plot(ax,nan,nan,'-','Color',blue,'LineWidth',3,'DisplayName','reachable step-1 rate (u1 within limits)');
plot(ax,x,T.x0_deltadot_degps,'k.','MarkerSize',10,'DisplayName','measured steering rate (x0)');
plot(ax,x,T.truth_rate_degps,'-','Color',[.6 .6 .6],'DisplayName','truth steering rate (analysis only)');
yline(ax,rad2deg(acfg.rateMax)*[-1 1],'--','Color',red,'HandleVisibility','off');
ylabel(ax,{'step-1 average rate','/ (deg/s)'}); legend(ax,'Location','best');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
stairs(ax,x,T.act_wn,'-','Color',blue,'LineWidth',1.4,'DisplayName','w_n estimate');
u=[false; diff(T.act_updates)>0]; plot(ax,x(u),T.act_wn(u),'s','Color',red,'MarkerFaceColor',red,'DisplayName','identifier update');
ylabel(ax,{'actuator w_n','/ (rad/s)'}); legend(ax,'Location','best');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
plot(ax,x,T.step1_authority_degps,'-o','Color',blue,'MarkerSize',4,'DisplayName','step-1 rate change from one 3.2 deg command step');
nl=T.nl_mode>.5; plot(ax,x(nl),T.step1_authority_degps(nl),'o','Color',[.3 .3 .3],'MarkerFaceColor',[.3 .3 .3], ...
    'MarkerSize',4,'DisplayName','RTI (nonlinear) mode tick');
ylabel(ax,{'command authority','on step-1 rate / (deg/s)'}); xlabel(ax,'time / s'); legend(ax,'Location','best');
for a=findall(fig,'Type','axes')'
    xlim(a,[x(1) x(end)]); xline(a,fb,':','Color',red,'LineWidth',1.2,'HandleVisibility','off');
end
save1(fig,figdir,'fig01_margin_window.png');
fig=figure('Visible','off','Color','w','Position',[10 10 1100 900]); ax=axes(fig); hold(ax,'on'); grid(ax,'on');
for t=fb', patch(ax,[.5 NC+.5 NC+.5 .5],t+[-.08 -.08 .08 .08],red,'FaceAlpha',.12,'EdgeColor','none','HandleVisibility','off'); end
style=struct('increment',[.45 .45 .45],'angle',[.2 .6 .3],'rate',red,'bound',[.5 .3 .7]);
shown=strings(0);
for m=1:height(T)
    for k=bind{m}'
        key=grp(k)+sgn(k); mk='^'; if sgn(k)=="-", mk='v'; end
        vis='off'; if ~ismember(key,shown), vis='on'; shown(end+1)=key; end %#ok<AGROW>
        plot(ax,stp(k),T.t_s(m),mk,'Color',style.(char(grp(k))),'MarkerFaceColor',style.(char(grp(k))), ...
            'MarkerSize',7,'DisplayName',char(key),'HandleVisibility',vis);
    end
end
xlim(ax,[.5 NC+.5]); ylim(ax,[T.t_s(1)-.2 T.t_s(end)+.2]); set(ax,'YDir','reverse','XTick',1:NC);
xlabel(ax,'prediction step k'); ylabel(ax,'time / s');
title(ax,{'Rows with positive dual in the max-margin LP (blocking rows)','shaded: fallback ticks'});
legend(ax,'Location','eastoutside');
save1(fig,figdir,'fig02_blocking_rows.png');
end

function save1(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
for a=findall(fig,'Type','axes')', a.Title.Color=[.1 .1 .1]; end
t=findall(fig,'Type','tiledlayout'); for i=1:numel(t), t(i).Title.Color=[.1 .1 .1]; t(i).Title.FontWeight='bold'; end
exportgraphics(fig,fullfile(figdir,name),'Resolution',130); close(fig);
end
