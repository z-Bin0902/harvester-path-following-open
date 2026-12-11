function d1_analyze(root,c1,out)
%D1_ANALYZE Read-only diagnosis of the C1 MPC QP fallbacks of mp5h_k3_s16 (docs/MPC_QP_FALLBACK_D1_PROTOCOL.md).
% Reads saved C1 records only (no simulation): per-tick MPC diagnostics around the failures, the same scene at
% K2/K4 and Fixed-MPC K3, and the largest QP iteration count of every one of the 140 MHE runs. Truth is used for
% analysis only. Writes diagnosis.json, window.csv, iteration_margin.csv and two figures into out.
root=char(root); c1=char(c1); out=char(out); mat=fullfile(c1,'matrix'); %#ok<NASGU>
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
UMAX=32; ITERMAX=200; W=4; NEAR=.5;
% Controller diagnostic columns (fixed_mpc_scenario_runner nameController30).
K=struct('sStar',3,'kappa',4,'nlMode',6,'exitflag',7,'failCount',9,'enable',11,'deltaCmd',13,'iters',22, ...
    'wsCold',25,'wsFeasible',26,'wsViolation',27,'iterLimit',29,'fallback',30);
f=load1(mat,'mp5h_k3_s16');
fb=find(f.c(:,K.fallback)>0);
s=jsondecode(fileread(fullfile(mat,'mp5h_k3_s16','summary.json')));
assert(numel(fb)==s.fallback_count && numel(fb)==4,'PFCS:D1:FallbackCount', ...
    'Fallback ticks %d disagree with the C1 summary (%d).',numel(fb),s.fallback_count);
% Failing ticks and the tick before the first one.
rows=[fb(1)-1; fb];
fail=struct('tick',num2cell(rows),'t_s',num2cell(f.t(rows)),'s_m',num2cell(f.c(rows,K.sStar)), ...
    'kappa_per_m',num2cell(f.c(rows,K.kappa)),'nl_mode',num2cell(f.c(rows,K.nlMode)), ...
    'exitflag',num2cell(f.c(rows,K.exitflag)),'qp_iterations',num2cell(f.c(rows,K.iters)), ...
    'iteration_limit_hit',num2cell(f.c(rows,K.iterLimit)),'warm_start_cold',num2cell(f.c(rows,K.wsCold)), ...
    'warm_start_feasible',num2cell(f.c(rows,K.wsFeasible)),'warm_start_max_violation',num2cell(f.c(rows,K.wsViolation)), ...
    'delta_cmd_deg',num2cell(rad2deg(f.c(rows,K.deltaCmd))),'fail_count',num2cell(f.c(rows,K.failCount)), ...
    'fallback_code',num2cell(f.c(rows,K.fallback)));
lim=f.c(fb,K.iterLimit)>.5; bad=(f.c(fb,K.exitflag)<=0 & ~lim) | f.c(fb,K.wsFeasible)<.5;
cls="UNCLASSIFIED";
if sum(lim)>numel(fb)/2, cls="A_ITERATION_LIMIT"; elseif sum(bad)>numel(fb)/2, cls="B_INFEASIBLE_OR_OTHER_EXIT"; end
% Window of the focus run, per controller tick.
in=f.t>=f.t(fb(1))-W & f.t<=f.t(fb(end))+W; tq=f.t(in);
A=holdAt(f.at,f.a,tq); E=holdAt(f.et,f.e,tq);
win=table(tq,f.c(in,K.sStar),f.c(in,K.kappa),100*linAt(f.st,f.ey,tq),linAt(f.tt,f.delta,tq), ...
    rad2deg(f.c(in,K.deltaCmd)),f.c(in,K.exitflag),f.c(in,K.iters),f.c(in,K.iterLimit),f.c(in,K.wsFeasible), ...
    f.c(in,K.fallback),A(:,3),A(:,4),rad2deg(A(:,6)),A(:,10),E(:,7),E(:,8),E(:,9),E(:,10), ...
    'VariableNames',{'t_s','s_m','kappa_per_m','ey_truth_cm','delta_truth_deg','delta_cmd_deg','exitflag', ...
    'qp_iterations','iteration_limit_hit','warm_start_feasible','fallback_code','act_wn','act_zeta', ...
    'act_offset_deg','act_updates','theta1','theta2','theta3','theta4'});
writetable(win,fullfile(out,'window.csv'));
% Estimator change over the 2 s before the first failure.
tb=f.t(fb(1)); a0=holdAt(f.at,f.a,tb-2); a1=holdAt(f.at,f.a,tb); e0=holdAt(f.et,f.e,tb-2); e1=holdAt(f.et,f.e,tb);
est=struct('wn_before',a0(3),'wn_at',a1(3),'zeta_before',a0(4),'zeta_at',a1(4), ...
    'offset_deg_before',rad2deg(a0(6)),'offset_deg_at',rad2deg(a1(6)),'actuator_updates_in_2s',a1(10)-a0(10), ...
    'theta_before',e0(7:10),'theta_at',e1(7:10));
near=abs(rad2deg(f.c(rows,K.deltaCmd)))>=UMAX-NEAR;
% Comparisons over the same path-station range.
sr=[min(f.c(in,K.sStar)) max(f.c(in,K.sStar))];
names=["mp5h_k2_s16","mp5h_k3_s16","mp5h_k4_s16","f_k3_s16"]; runs=cell(1,4); cmp=struct([]);
for j=1:4
    if j==2, g=f; else, g=load1(mat,names(j)); end
    runs{j}=g; m=g.c(:,K.sStar)>=sr(1) & g.c(:,K.sStar)<=sr(2) & g.c(:,K.enable)>.5;
    ms=g.ss>=sr(1) & g.ss<=sr(2);
    cmp(j).run=names(j); cmp(j).max_qp_iterations=max(g.c(m,K.iters)); %#ok<AGROW>
    cmp(j).iteration_limit_ticks=sum(g.c(m,K.iterLimit)>.5);
    cmp(j).exitflag_not_1_ticks=sum(g.c(m,K.exitflag)~=1);
    cmp(j).fallback_ticks=sum(g.c(m,K.fallback)>0);
    cmp(j).max_abs_delta_cmd_deg=max(abs(rad2deg(g.c(m,K.deltaCmd))));
    cmp(j).ticks_within_half_deg_of_limit=sum(abs(rad2deg(g.c(m,K.deltaCmd)))>=UMAX-NEAR);
    cmp(j).peak_abs_ey_cm=100*max(abs(g.ey(ms)));
end
% Iteration margin of all 140 MHE runs.
d=[dir(fullfile(mat,'mp5h_k*_s*')); dir(fullfile(mat,'mpg_k*_s*'))];
assert(numel(d)==140,'PFCS:D1:RunCount','Expected 140 MHE runs, found %d.',numel(d));
sp=[.8 1 1.25 2]; M=table('Size',[140 9],'VariableTypes',["string","string","double","double","double","double","double","double","double"], ...
    'VariableNames',{'run','level','scene','speed_mps','max_qp_iterations','ticks_ge_150','ticks_ge_200','exitflag_not_1_ticks','fallback_ticks'});
for j=1:140
    z=load(fullfile(d(j).folder,d(j).name,'run.mat'),'r'); c=z.r.logs.controller.values; on=c(:,K.enable)>.5;
    tok=regexp(d(j).name,'^(\w+?)_(k\d)_s(\d+)$','tokens','once'); n=str2double(tok{3});
    M(j,:)={string(d(j).name),upper(string(tok{2})),n,sp(mod(n-1,4)+1),max(c(on,K.iters)),sum(c(on,K.iters)>=150), ...
        sum(c(on,K.iters)>=ITERMAX),sum(c(on,K.exitflag)~=1),sum(c(:,K.fallback)>0)};
end
writetable(M,fullfile(out,'iteration_margin.csv'));
others=M(M.run~="mp5h_k3_s16",:);
margin=struct('runs',height(M),'runs_with_any_tick_ge_200',sum(M.ticks_ge_200>0),'runs_with_fallback',sum(M.fallback_ticks>0), ...
    'runs_with_any_tick_ge_150',sum(M.ticks_ge_150>0),'max_iterations_other_runs',max(others.max_qp_iterations), ...
    'max_iterations_by_speed',struct('v0p8',max(M.max_qp_iterations(M.speed_mps==.8)),'v1p0',max(M.max_qp_iterations(M.speed_mps==1)), ...
    'v1p25',max(M.max_qp_iterations(M.speed_mps==1.25)),'v2p0',max(M.max_qp_iterations(M.speed_mps==2))), ...
    'median_of_run_max',median(M.max_qp_iterations));
D=struct('focus',"mp5h_k3_s16",'fallback_ticks_read',numel(fb),'fallback_ticks_c1_summary',s.fallback_count, ...
    'classification',cls,'iteration_limit_hit_ticks',sum(lim),'infeasible_or_other_exit_ticks',sum(bad), ...
    'ticks',fail,'command_within_half_deg_of_32_limit',near,'estimator_change_2s_before',est, ...
    'station_window_m',sr,'comparison',cmp,'iteration_margin',margin,'solver_max_iterations',ITERMAX, ...
    'command_limit_deg',UMAX,'conclusion_allowed',false);
fid=fopen(fullfile(out,'diagnosis.json'),'w'); fprintf(fid,'%s\n',jsonencode(D,PrettyPrint=true)); fclose(fid);
plots(runs,names,sr,f,fb,K,UMAX,ITERMAX,M,figdir);
fprintf('D1_DONE class=%s limit=%d bad=%d\n',cls,sum(lim),sum(bad));
end

function s=load1(mat,name)
z=load(fullfile(mat,char(name),'run.mat'),'r'); r=z.r;
s.name=string(name); s.t=r.logs.controller.t; s.c=r.logs.controller.values;
s.tt=r.logs.truth.t; s.delta=rad2deg(r.logs.truth.values(:,7));
S=readtable(fullfile(mat,char(name),'series.csv')); s.st=S.t_s; s.ss=S.s_truth_m; s.ey=S.ey_truth_m;
if isfield(r.logs,'mhe') && isstruct(r.logs.mhe) && isfield(r.logs.mhe,'actuator')
    s.at=r.logs.mhe.actuator.t; s.a=r.logs.mhe.actuator.values; s.et=r.logs.mhe.estimate.t; s.e=r.logs.mhe.estimate.values;
end
end

function v=linAt(t,x,tq)
[t,i]=unique(t,'last'); v=interp1(t,x(i),tq);
end

function v=holdAt(t,x,tq)
[t,i]=unique(t,'last'); x=x(i,:); v=interp1(t,x,tq,'previous','extrap');
end

function plots(runs,names,sr,f,fb,K,UMAX,ITERMAX,M,figdir)
cc=[.55 .75 .9; .85 .2 .15; .1 .35 .75; .35 .35 .35];
lab=["MHE-MPC K2","MHE-MPC K3 (failed)","MHE-MPC K4","Fixed-MPC K3"];
fig=figure('Visible','off','Color','w','Position',[10 10 1400 1250]);
tl=tiledlayout(fig,5,1,'TileSpacing','compact','Padding','compact');
title(tl,'D1: new double \Omega, 2.0 m/s, around the MHE-MPC solver failures (x = path station)');
sf=f.c(fb,K.sStar); x0=sr(1)-5; x1=sr(2)+5;
yl=["truth e_y / cm","steering command / deg","QP iterations per tick","MHE offset estimate / deg","MHE w_n estimate / (rad/s)"];
for p=1:5
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    for j=1:4
        g=runs{j}; m=g.c(:,K.sStar)>=x0 & g.c(:,K.sStar)<=x1;
        switch p
            case 1, ms=g.ss>=x0 & g.ss<=x1; plot(ax,g.ss(ms),100*g.ey(ms),'-','Color',cc(j,:),'LineWidth',1.3,'DisplayName',lab(j));
            case 2, plot(ax,g.c(m,K.sStar),rad2deg(g.c(m,K.deltaCmd)),'-','Color',cc(j,:),'LineWidth',1.3,'DisplayName',lab(j));
            case 3, plot(ax,g.c(m,K.sStar),g.c(m,K.iters),'.-','Color',cc(j,:),'MarkerSize',8,'DisplayName',lab(j));
            otherwise
                if isfield(g,'at')
                    v=holdAt(g.at,g.a,g.t(m)); y=v(:,3); if p==4, y=rad2deg(v(:,6)); end
                    plot(ax,g.c(m,K.sStar),y,'-','Color',cc(j,:),'LineWidth',1.3,'DisplayName',lab(j));
                end
        end
    end
    xline(ax,sf,'r:','HandleVisibility','off');
    if p==2, yline(ax,[-UMAX UMAX],'k--','HandleVisibility','off'); end
    if p==3, yline(ax,ITERMAX,'k--','iteration limit 200','HandleVisibility','off'); end
    xlim(ax,[x0 x1]); ylabel(ax,yl(p));
    if p==1, legend(ax,'Location','northwest','FontSize',8); end
    if p==5, xlabel(ax,'path station s / m (red dotted: failing ticks)'); end
end
save1(fig,figdir,'fig01_failure_window.png');
fig=figure('Visible','off','Color','w','Position',[10 10 1300 560]);
ax=axes(fig); hold(ax,'on'); grid(ax,'on');
lv=["K0","K1","K2","K3","K4"]; lc=lines(5);
for l=1:5
    m=M.level==lv(l); x=M.scene(m)+(l-3)*.12+.06*(startsWith(M.run(m),"mpg")-.5);
    scatter(ax,x,M.max_qp_iterations(m),28,lc(l,:),'filled','DisplayName',lv(l));
end
k=M.run=="mp5h_k3_s16"; scatter(ax,M.scene(k)+.0,M.max_qp_iterations(k),120,'r','LineWidth',1.5,'DisplayName','failed run');
yline(ax,ITERMAX,'k--','iteration limit 200','HandleVisibility','off');
set(ax,'XTick',1:16); xlabel(ax,'C1 scene (4, 8, 12, 16 = 2.0 m/s; 13-16 = double \Omega)'); ylabel(ax,'max QP iterations in run');
title(ax,sprintf('D1: largest MPC QP iteration count in each of the %d MHE runs (MP5H and MPG)',height(M)));
legend(ax,'Location','northwest','FontSize',9);
save1(fig,figdir,'fig02_iteration_margin.png');
end

function save1(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
t=findall(fig,'Type','tiledlayout'); for i=1:numel(t), t(i).Title.Color=[.1 .1 .1]; t(i).Title.FontWeight='bold'; end
exportgraphics(fig,fullfile(figdir,name),'Resolution',130); close(fig);
end
