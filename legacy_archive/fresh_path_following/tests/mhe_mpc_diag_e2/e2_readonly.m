function e2_readonly(root,c1,d2,e1,out)
%E2_READONLY Part 1 of docs/MHE_MPC_DIAG_E2_PROTOCOL.md: read-only analysis of saved records (no simulation).
% a identification (wn, zeta, offset) of mp5h_k2/k3/k4_s16 and saturation inside each update window;
% b 13-step predictions rebuilt from the D2 snapshots (X = c0 + Gu*U) against truth at steps 1, 5, 13;
% c MHE state estimate against truth; d MHE-MPC and fixed-MPC steering commands. Truth is Analysis only.
root=char(root); c1=char(c1); d2=char(d2); e1=char(e1); out=char(out);
addpath(fullfile(root,'src'));
if ~isfolder(out), mkdir(out); end
acfg=anmpc_config(); Ts=acfg.Ts; Np=acfg.Np; satDeg=15.9;
P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json')));
res=struct('conclusion_allowed',false,'peff_wn',P.P_eff.wn,'peff_zeta',P.P_eff.zeta);
W=[40 64];

% a. Identification per level.
lv={'k2','k3','k4'}; R=struct(); ident=struct();
for i=1:3
    z=load(fullfile(c1,'matrix',['mp5h_' lv{i} '_s16'],'run.mat'),'r'); r=z.r; R.(lv{i})=r;
    A=r.logs.mhe.actuator; a=A.named; ta=A.t;
    [tu,iu]=unique(r.logs.truth.t,'last'); rate=rad2deg(r.logs.truth.values(iu,8));
    upd=find([false; diff(a.updates)>0] & ta>=W(1) & ta<=W(2));
    rows=struct([]);
    for j=upd(:).'
        m=tu>=ta(j)-a.windowTicks(j)*Ts-1e-9 & tu<=ta(j)+1e-9;
        rows=[rows struct('t_s',ta(j),'wn',a.wn(j),'zeta',a.zeta(j),'offset_deg',rad2deg(a.offset(j)), ...
            'window_ticks',a.windowTicks(j),'excitation_deg',a.excitationDeg(j),'fit_rms_deg',a.fitRmsDeg(j), ...
            'saturated_fraction',mean(abs(rate(m))>=satDeg))]; %#ok<AGROW>
    end
    if ~isempty(rows), writetable(struct2table(rows),fullfile(out,['ident_updates_' lv{i} '.csv'])); end
    w=ta>=44 & ta<=64;
    if isempty(rows), nSat=0; nDrop=0; else
        nSat=sum([rows.saturated_fraction]>0); nDrop=sum([false diff([rows.wn])<0] & [rows.saturated_fraction]>0);
    end
    ident.(lv{i})=struct('updates_in_window',numel(rows),'wn_min',min(a.wn(w)),'wn_at_46',a.wn(find(ta<=46+1e-9,1,'last')), ...
        'zeta_range',[min(a.zeta(w)) max(a.zeta(w))],'offset_deg_range',rad2deg([min(a.offset(w)) max(a.offset(w))]), ...
        'updates_with_saturation',nSat,'wn_drops_with_saturation',nDrop,'updates',rows);
end
res.identification=ident;

% b. Predictions of the C1 K3 run (D2 snapshots are identical to C1) against truth.
r=R.k3; S=load(fullfile(d2,'run_on','snapshots.mat'),'snapshots'); S=S.snapshots;
E=readtable(fullfile(c1,'matrix','mp5h_k3_s16','series.csv'));
[tu,iu]=unique(r.logs.truth.t,'last'); dTruth=r.logs.truth.values(iu,7);
ts=cellfun(@(s)s.time,S); keep=find(ts>=44-1e-9 & ts<=56+1e-9);
K=[1 5 13]; pr=struct([]);
for j=keep(:).'
    q=S{j}.qp; if ~q.success, continue; end
    n=numel(q.x0); X=q.c0+q.Gu*q.U;
    row=struct('t_s',ts(j),'x0_ey_cm',100*q.x0(1),'truth_ey_cm',100*interp1(E.t_s,E.ey_truth_m,ts(j)), ...
        'x0_delta_deg',rad2deg(q.x0(5)),'truth_delta_deg',rad2deg(interp1(tu,dTruth,ts(j))),'u0_deg',rad2deg(q.u0));
    for k=K
        tk=ts(j)+k*Ts;
        row.(sprintf('pred_delta_k%d_deg',k))=rad2deg(X((k-1)*n+5));
        row.(sprintf('truth_delta_k%d_deg',k))=rad2deg(interp1(tu,dTruth,tk,'linear',NaN));
        row.(sprintf('pred_ey_k%d_cm',k))=100*X((k-1)*n+1);
        row.(sprintf('truth_ey_k%d_cm',k))=100*interp1(E.t_s,E.ey_truth_m,tk,'linear',NaN);
    end
    pr=[pr row]; %#ok<AGROW>
end
T=struct2table(pr); writetable(T,fullfile(out,'prediction_k3.csv'));
pe=struct();
for k=K
    ed=T.(sprintf('pred_delta_k%d_deg',k))-T.(sprintf('truth_delta_k%d_deg',k));
    ey=T.(sprintf('pred_ey_k%d_cm',k))-T.(sprintf('truth_ey_k%d_cm',k));
    [~,id]=max(abs(ed)); [~,ie]=max(abs(ey));
    pe.(sprintf('k%d',k))=struct('delta_err_max_deg',ed(id),'delta_err_max_at_s',T.t_s(id), ...
        'ey_err_max_cm',ey(ie),'ey_err_max_at_s',T.t_s(ie),'delta_err_rms_deg',sqrt(mean(ed.^2,'omitnan')), ...
        'ey_err_rms_cm',sqrt(mean(ey.^2,'omitnan')));
end
res.prediction_k3=pe;

% c. MHE estimate against truth.
est=struct();
for i=1:3
    r=R.(lv{i}); m=r.logs.mhe.estimate; e=m.named; te=m.t;
    Ei=readtable(fullfile(c1,'matrix',['mp5h_' lv{i} '_s16'],'series.csv'));
    [tu,iu]=unique(r.logs.truth.t,'last'); tv=r.logs.truth.values(iu,:);
    w=te>=W(1) & te<=W(2) & e.valid>.5;
    dey=100*(e.ey(w)-interp1(Ei.t_s,Ei.ey_truth_m,te(w)));
    dps=rad2deg(e.ePsi(w)-interp1(Ei.t_s,Ei.epsi_truth_rad,te(w)));
    dvy=e.vy(w)-interp1(tu,tv(:,5),te(w)); dr=rad2deg(e.r(w)-interp1(tu,tv(:,6),te(w)));
    est.(lv{i})=struct('ey_err_maxabs_cm',max(abs(dey)),'epsi_err_maxabs_deg',max(abs(dps)), ...
        'vy_err_maxabs_mps',max(abs(dvy)),'r_err_maxabs_degps',max(abs(dr)), ...
        'ey_err_rms_cm',sqrt(mean(dey.^2,'omitnan')),'r_err_rms_degps',sqrt(mean(dr.^2,'omitnan')));
    if i==2, estK3=struct('t',te(w),'dey',dey,'dr',dr,'dvy',dvy); end
end
res.estimate=est;

% d. Commands of MHE-MPC (C1 K3) and fixed MPC (f_k3_s16) during the reversal.
F=readtable(fullfile(c1,'matrix','f_k3_s16','series.csv'));
w=E.t_s>=44 & E.t_s<=56; wf=F.t_s>=44 & F.t_s<=56;
[pm,im]=max(rad2deg(E.delta_cmd_rad(w))); tw=E.t_s(w);
[pf,ifx]=max(rad2deg(F.delta_cmd_rad(wf))); tfw=F.t_s(wf);
res.commands=struct('mhe_mpc_peak_deg',pm,'mhe_mpc_peak_t_s',tw(im),'fixed_peak_deg',pf,'fixed_peak_t_s',tfw(ifx), ...
    'mhe_mpc_ey_peak_cm',100*max(abs(E.ey_truth_m)),'fixed_ey_peak_cm',100*max(abs(F.ey_truth_m)));

fid=fopen(fullfile(out,'part1.json'),'w'); fprintf(fid,'%s\n',jsonencode(res,PrettyPrint=true)); fclose(fid);

% Figures.
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
col={[.15 .6 .3],[.85 .2 .15],[.1 .35 .75]}; names={'K2','K3','K4'};
[tu,iu]=unique(R.k3.logs.truth.t,'last'); sat=abs(rad2deg(R.k3.logs.truth.values(iu,8)))>=satDeg; tsat=tu(sat);
fig=figure('Visible','off','Color','w','Position',[10 10 1300 950]);
tl=tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
title(tl,'E2 part 1: identified actuator of MHE-MPC on scene 16 (double \Omega, 2.0 m/s)');
lab={'w_n / (rad/s)','\zeta','offset / deg'}; fld={'wn','zeta','offset'};
for p=1:3
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    for i=1:3
        A=R.(lv{i}).logs.mhe.actuator; v=A.named.(fld{p}); if p==3, v=rad2deg(v); end
        stairs(ax,A.t,v,'Color',col{i},'LineWidth',1.2,'DisplayName',names{i});
    end
    if p==1, yline(ax,P.P_eff.wn,'--','Color',[.4 .4 .4],'DisplayName','P_{eff} w_n'); end
    if p==2, yline(ax,P.P_eff.zeta,'--','Color',[.4 .4 .4],'DisplayName','P_{eff} \zeta'); end
    yl=ylim(ax); shade(ax,tsat,yl); ylim(ax,yl);
    xlim(ax,W); ylabel(ax,lab{p}); legend(ax,'Location','best');
end
xlabel(ax,'time / s (shaded: K3 truth steering rate at the 16 deg/s limit)');
save1(fig,figdir,'fig01_identification.png');

fig=figure('Visible','off','Color','w','Position',[10 10 1300 1150]);
tl=tiledlayout(fig,4,1,'TileSpacing','compact','Padding','compact');
title(tl,'E2 part 1: C1 MHE-MPC K3 predictions, estimate and command around the reversal');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
[tu,iu]=unique(R.k3.logs.truth.t,'last'); plot(ax,tu,rad2deg(R.k3.logs.truth.values(iu,7)),'k','LineWidth',1.4,'DisplayName','truth steering');
for k=K, plot(ax,T.t_s+k*Ts,T.(sprintf('pred_delta_k%d_deg',k)),'.-','DisplayName',sprintf('predicted, step %d',k)); end
xlim(ax,[44 58]); ylabel(ax,'steering / deg'); legend(ax,'Location','best');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
plot(ax,E.t_s,100*E.ey_truth_m,'k','LineWidth',1.4,'DisplayName','truth e_y');
for k=K, plot(ax,T.t_s+k*Ts,T.(sprintf('pred_ey_k%d_cm',k)),'.-','DisplayName',sprintf('predicted, step %d',k)); end
xlim(ax,[44 58]); ylabel(ax,'e_y / cm'); legend(ax,'Location','best');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
yyaxis(ax,'left'); plot(ax,estK3.t,estK3.dey,'LineWidth',1.2); ylabel(ax,'MHE e_y error / cm');
yyaxis(ax,'right'); plot(ax,estK3.t,estK3.dr,'LineWidth',1.2); ylabel(ax,'MHE r error / (deg/s)');
xlim(ax,[44 58]);
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
stairs(ax,E.t_s,rad2deg(E.delta_cmd_rad),'Color',col{2},'LineWidth',1.2,'DisplayName','MHE-MPC command');
stairs(ax,F.t_s,rad2deg(F.delta_cmd_rad),'Color',[.4 .4 .4],'LineWidth',1.2,'DisplayName','fixed MPC command');
xlim(ax,[44 58]); ylabel(ax,'command / deg'); xlabel(ax,'time / s'); legend(ax,'Location','best');
save1(fig,figdir,'fig02_prediction_estimate_command.png');
fprintf('PART1_FINISH\n');
end

function shade(ax,t,yl)
if isempty(t), return; end
b=[true; diff(t)>0.05]; s=t(b); e=t([b(2:end); true]);
for i=1:numel(s)
    patch(ax,[s(i) e(i) e(i) s(i)],[yl(1) yl(1) yl(2) yl(2)],[.85 .85 .85],'EdgeColor','none', ...
        'FaceAlpha',.5,'HandleVisibility','off');
end
uistack(findobj(ax,'Type','patch'),'bottom');
end

function save1(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
for a=findall(fig,'Type','axes')', a.Title.Color=[.1 .1 .1]; end
t=findall(fig,'Type','tiledlayout'); for i=1:numel(t), t(i).Title.Color=[.1 .1 .1]; t(i).Title.FontWeight='bold'; end
exportgraphics(fig,fullfile(figdir,name),'Resolution',130); close(fig);
end
