function e1_analyze(root,c1,out)
%E1_ANALYZE Step 7 of docs/MHE_MPC_FIX_E1_PROTOCOL.md: retry ticks of the target rerun of mp5h_k3_s16 and the
% comparison figure against the C1 MHE-MPC record and the fixed MPC f_k3_s16 (truth used in Analysis only).
root=char(root); c1=char(c1); out=char(out);
addpath(fullfile(root,'src'));
z=load(fullfile(out,'target','run.mat'),'r'); r=z.r;
z=load(fullfile(out,'target','snapshots.mat'),'snapshots'); S=z.snapshots;
z=load(fullfile(c1,'matrix','mp5h_k3_s16','run.mat'),'r'); o=z.r;
c=r.logs.controller.values; tc=r.logs.controller.t;

% Retry ticks from the snapshots (every QP tick is captured with qpSnapshotSlowSeconds = 0).
used=find(cellfun(@(s)isfield(s.qp,'rateSoftRetry') && s.qp.rateSoftRetry.used,S));
rows=struct([]);
for m=1:numel(used)
    s=S{used(m)}; q=s.qp; y=q.rateSoftRetry;
    rows=[rows struct('t_s',s.time,'hard_exitflag',y.hardExitflag,'hard_iterations',q.iterations, ...
        'retry_exitflag',y.exitflag,'retry_raw_exitflag',y.rawExitflag,'retry_iterations',y.iterations, ...
        'accepted',y.accepted,'rate_slack_degps',rad2deg(y.rateSlack),'u0_deg',rad2deg(q.u0), ...
        'retry_quadprog_s',y.quadprogTime)]; %#ok<AGROW>
end
if ~isempty(rows), writetable(struct2table(rows),fullfile(out,'retry_ticks.csv')); end
res=struct('snapshots',numel(S),'all_have_retry_record',all(cellfun(@(s)isfield(s.qp,'rateSoftRetry'),S)), ...
    'retries',numel(rows),'retries_accepted',sum([rows.accepted]),'ticks',rows, ...
    'log_retry_ticks',sum(c(:,7)<=0 & c(:,30)==0),'log_fallback_ticks',sum(c(:,30)~=0), ...
    'c1_fallback_times_s',o.logs.controller.t(o.logs.controller.values(:,30)~=0).', ...
    'conclusion_allowed',false);
res.consistent=res.retries_accepted==res.log_retry_ticks && res.retries-res.retries_accepted==res.log_fallback_ticks;

% Truth e_y, steering angle and identified wn.
E=readtable(fullfile(out,'target','series.csv')); C=readtable(fullfile(c1,'matrix','mp5h_k3_s16','series.csv'));
F=readtable(fullfile(c1,'matrix','f_k3_s16','series.csv'));
[~,iE]=max(abs(E.ey_truth_m)); [~,iC]=max(abs(C.ey_truth_m)); [~,iF]=max(abs(F.ey_truth_m));
res.peak=struct('e1_cm',100*abs(E.ey_truth_m(iE)),'e1_t_s',E.t_s(iE),'c1_cm',100*abs(C.ey_truth_m(iC)), ...
    'c1_t_s',C.t_s(iC),'fixed_cm',100*abs(F.ey_truth_m(iF)),'fixed_t_s',F.t_s(iF));
res.wn=struct('e1_final',r.logs.mhe.actuator.values(end,3),'c1_final',o.logs.mhe.actuator.values(end,3), ...
    'e1_min',min(r.logs.mhe.actuator.values(:,3)),'c1_min',min(o.logs.mhe.actuator.values(:,3)));
assert(~isfile(fullfile(out,'analysis.json')),'PFCS:E1:Overwrite','analysis.json exists.'); fid=fopen(fullfile(out,'analysis.json'),'w');
fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);

figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
red=[.85 .2 .15]; blue=[.1 .35 .75]; gray=[.45 .45 .45];
rt=[]; if ~isempty(rows), rt=[rows([rows.accepted]).t_s]; end; fb=res.c1_fallback_times_s;
fig=figure('Visible','off','Color','w','Position',[10 10 1300 1000]);
tl=tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
title(tl,'E1: mp5h\_k3\_s16 (double \Omega, 2.0 m/s, K3) before and after the rate-slack retry');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
plot(ax,F.t_s,100*F.ey_truth_m,'Color',gray,'LineWidth',1.1,'DisplayName','fixed MPC (F)');
plot(ax,C.t_s,100*C.ey_truth_m,'Color',red,'LineWidth',1.3,'DisplayName','MHE-MPC, C1 (no retry)');
plot(ax,E.t_s,100*E.ey_truth_m,'Color',blue,'LineWidth',1.3,'DisplayName','MHE-MPC, E1 (retry)');
vl(ax,fb,':',red,''); vl(ax,rt,'--',blue,'');
ylabel(ax,'truth e_y / cm'); legend(ax,'Location','best');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
w=[40 60];
[tu,iu]=unique(o.logs.truth.t,'last'); plot(ax,tu,rad2deg(o.logs.truth.values(iu,7)),'Color',red,'LineWidth',1.2, ...
    'DisplayName','C1 steering angle');
[tu,iu]=unique(r.logs.truth.t,'last'); plot(ax,tu,rad2deg(r.logs.truth.values(iu,7)),'Color',blue,'LineWidth',1.2, ...
    'DisplayName','E1 steering angle');
stairs(ax,tc,rad2deg(c(:,13)),'Color',[.3 .6 1],'DisplayName','E1 command');
vl(ax,fb,':',red,'C1 fallback ticks'); vl(ax,rt,'--',blue,'E1 retry ticks');
xlim(ax,w); ylabel(ax,'steering / deg'); legend(ax,'Location','best');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
stairs(ax,o.logs.mhe.actuator.t,o.logs.mhe.actuator.values(:,3),'Color',red,'LineWidth',1.2,'DisplayName','C1 identified w_n');
stairs(ax,r.logs.mhe.actuator.t,r.logs.mhe.actuator.values(:,3),'Color',blue,'LineWidth',1.2,'DisplayName','E1 identified w_n');
ylabel(ax,'w_n / (rad/s)'); xlabel(ax,'time / s'); legend(ax,'Location','best');
save1(fig,figdir,'fig01_e1_target.png');
fprintf('ANALYSIS_FINISH retries=%d accepted=%d consistent=%d\n',res.retries,res.retries_accepted,res.consistent);
end

function vl(ax,x,style,color,name)
if isempty(x), return; end
h=xline(ax,x,style,'Color',color);
if isempty(name), set(h,'HandleVisibility','off'); else, set(h(2:end),'HandleVisibility','off'); h(1).DisplayName=name; end
end

function save1(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
for a=findall(fig,'Type','axes')', a.Title.Color=[.1 .1 .1]; end
t=findall(fig,'Type','tiledlayout'); for i=1:numel(t), t(i).Title.Color=[.1 .1 .1]; t(i).Title.FontWeight='bold'; end
exportgraphics(fig,fullfile(figdir,name),'Resolution',130); close(fig);
end
