function stage1b_plots(res)
%STAGE1B_PLOTS Figures of the stage-1b package from saved files (analysis only).
% Inputs in res: r2_series.csv, r2_aspects.json, offline_attempt_*/offline_*.
res=char(res); figdir=fullfile(res,'figures'); if ~isfolder(figdir), mkdir(figdir); end
T=readtable(fullfile(res,'r2_series.csv'),'TextType','string');
A=jsondecode(fileread(fullfile(res,'r2_aspects.json')));
off=dir(fullfile(res,'offline_attempt_*','offline_summary.json')); offDir=off(end).folder;
O=jsondecode(fileread(fullfile(offDir,'offline_summary.json')));
E=readtable(fullfile(offDir,'offline_accepted_estimates.csv'),'TextType','string');
arms=["A","D","A_PRIME","D_F","D_PRIME"]; labels=["A Fixed","D","A' fixed 2nd","D-F","D' online ID"];
colors=[.45 .45 .45; .15 .35 .80; .90 .50 .10; .10 .60 .30; .80 .10 .20]; styles={'-','-','--','-.','-'};
scenes=[3 4 6 12]; names=["straight 2.0 m/s","left bend 0.8 m/s","left bend 2.0 m/s","double omega 2.0 m/s"];

% 1. Lateral error time histories
fig=newFig(1500,1050); tl=tiledlayout(fig,4,1,'TileSpacing','compact','Padding','compact');
title(tl,"Lateral error e_y (measured, ideal sensor), common window per scene");
for i=1:4
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    S=T(T.scene==scenes(i),:); tEnd=min(splitapply(@max,S.t_s,findgroups(S.arm)));
    for a=1:numel(arms)
        q=S(S.arm==arms(a) & S.t_s<=tEnd+1e-9,:);
        plot(ax,q.t_s,100*q.ey_m,styles{a},'Color',colors(a,:),'LineWidth',1.3,'DisplayName',labels(a));
    end
    q=S(S.arm=="A_PRIME0" & S.t_s<=tEnd+1e-9,:);
    if ~isempty(q), plot(ax,q.t_s,100*q.ey_m,':','Color',[.75 .55 .30],'LineWidth',1.1,'DisplayName',"A'_0 nominal 2nd (stage 1)"); end
    yline(ax,0,'k-','HandleVisibility','off'); xlim(ax,[0 tEnd]);
    shadeBends(ax,S(S.arm=="D",:),tEnd);
    ylabel(ax,'e_y / cm'); title(ax,names(i)); if i==4, xlabel(ax,'time / s'); end
    if i==1, legend(ax,'Location','northeast','FontSize',9,'NumColumns',3); end
end
saveFig(fig,figdir,'fig01_lateral_error.png');

% 2. Online identification of D-prime
fig=newFig(1500,800); tl=tiledlayout(fig,3,4,'TileSpacing','compact','Padding','compact');
title(tl,"D' online actuator identification (band B shaded; P_{eff} dashed)");
q1={'act_wn','act_zeta','act_offset_deg'}; yl=["\omega_n / rad/s","\zeta","offset / deg"];
bandLo=[O.band.wn(1) O.band.zeta(1) -O.band.offsetDeg]; bandHi=[O.band.wn(2) O.band.zeta(2) O.band.offsetDeg];
peff=[O.P_eff.wn O.P_eff.zeta O.P_eff.offset_deg];
for r=1:3
    for i=1:4
        ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
        q=T(T.scene==scenes(i) & T.arm=="D_PRIME",:);
        patch(ax,[0 q.t_s(end) q.t_s(end) 0],[bandLo(r) bandLo(r) bandHi(r) bandHi(r)],[.80 .90 .80], ...
            'EdgeColor','none','FaceAlpha',.5);
        v=q.act_valid>.5; y=q.(q1{r}); y(~v)=NaN;
        stairs(ax,q.t_s,y,'-','Color',colors(5,:),'LineWidth',1.4);
        yline(ax,peff(r),'--','Color',[.2 .2 .2]);
        if r==1, title(ax,names(i)); end
        if i==1, ylabel(ax,yl(r)); end
        if r==3, xlabel(ax,'time / s'); end
    end
end
saveFig(fig,figdir,'fig02_dprime_identification.png');

% 3. Three-aspect summary
metrics={'conv_10cm_s','initial convergence to 10 cm / s',1; 'straight_rms_m','steady straight RMS / cm',100; ...
    'mean_arc_rms_m','in-bend RMS (mean over bends) / cm',100; 'worst_exit_peak_m','worst exit overshoot / cm',100; ...
    'mean_exit_settle_5cm_s','exit settle to 5 cm (mean) / s',1; 'full_rms_m','whole-window RMS / cm',100};
fig=newFig(1500,850); tl=tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
title(tl,"Three-aspect comparison (single run per scene, exploratory)");
for m=1:size(metrics,1)
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    V=nan(4,numel(arms));
    for i=1:4
        s=A.(sprintf('x%d',scenes(i)));
        for a=1:numel(arms)
            if isfield(s,arms(a)) && isfield(s.(arms(a)),metrics{m,1})
                x=s.(arms(a)).(metrics{m,1}); if isempty(x), x=NaN; end
                V(i,a)=metrics{m,3}*x;
            end
        end
    end
    b=bar(ax,V,'grouped');
    for a=1:numel(arms), b(a).FaceColor=colors(a,:); b(a).DisplayName=labels(a); end
    set(ax,'XTick',1:4,'XTickLabel',names,'XTickLabelRotation',15,'FontSize',9);
    title(ax,metrics{m,2});
    if m==1, legend(ax,'Location','northwest','FontSize',8); end
end
saveFig(fig,figdir,'fig03_three_aspects.png');

% 4. Offline gate replay
fig=newFig(1500,800); tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(tl,sprintf('Offline identifier replay on 183 records: selected gate %g deg',O.selected_gate_deg));
g2=E(E.gate_deg==2,:); armList=["A","D","RL","FUSION","ZERO_WEIGHT"]; ac=[.45 .45 .45;.15 .35 .80;.55 .25 .70;.10 .60 .30;.85 .60 .10];
for r=1:2
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); set(ax,'XScale','log');
    col=["wn","zeta"]; lo=[O.band.wn(1) O.band.zeta(1)]; hi=[O.band.wn(2) O.band.zeta(2)];
    for a=1:numel(armList)
        q=g2(g2.arm==armList(a),:);
        scatter(ax,q.excitation_deg,q.(col(r)),12,ac(a,:),'filled','MarkerFaceAlpha',.5,'DisplayName',armList(a));
    end
    yline(ax,lo(r),'k--','HandleVisibility','off'); yline(ax,hi(r),'k--','HandleVisibility','off');
    xline(ax,O.selected_gate_deg,'r-','LineWidth',1.5,'DisplayName','selected gate');
    xlabel(ax,'window command range / deg'); ylabel(ax,col(r)); title(ax,"accepted estimates at the stage-1 gate (2 deg)");
    if r==1, legend(ax,'Location','best','FontSize',8); end
end
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
G=[O.gates.gate_deg]; b=bar(ax,G,[[O.gates.cond1_out_of_band];[O.gates.cond23_out_of_band]]','grouped');
b(1).FaceColor=colors(2,:); b(2).FaceColor=colors(3,:);
legend(ax,["condition 1 (selection)","conditions 2-3 (validation)"],'Location','northeast','FontSize',8);
xlabel(ax,'gate / deg'); ylabel(ax,'accepted estimates outside band B'); title(ax,'out-of-band count');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
b=bar(ax,G,100*[[O.gates.cond1_coverage];[O.gates.cond23_coverage]]','grouped');
b(1).FaceColor=colors(2,:); b(2).FaceColor=colors(3,:); yline(ax,90,'k--');
xlabel(ax,'gate / deg'); ylabel(ax,'records with >=1 update / %'); title(ax,'coverage');
saveFig(fig,figdir,'fig04_offline_gate.png');
fprintf('FIGURES written %s\n',figdir);
end

function shadeBends(ax,q,tEnd)
% Grey bands behind the curves over the bend ticks, at the current y-limits.
yl=ylim(ax); k=abs(q.kappa_1pm)>1e-6; t=q.t_s; i=1;
while i<=numel(k)
    if k(i)
        j=i; while j<numel(k) && k(j+1), j=j+1; end
        h=patch(ax,[t(i) min(t(j),tEnd) min(t(j),tEnd) t(i)],yl([1 1 2 2]),[.92 .92 .92], ...
            'EdgeColor','none','HandleVisibility','off');
        uistack(h,'bottom');
        i=j+1;
    else
        i=i+1;
    end
end
ylim(ax,yl);
end

function fig=newFig(w,h)
fig=figure('Visible','off','Color','w','Position',[10 10 w h]);
end

function saveFig(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]);
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
layouts=findall(fig,'Type','tiledlayout');
for i=1:numel(layouts), layouts(i).Title.Color=[.1 .1 .1]; layouts(i).Title.FontWeight='bold'; end
exportgraphics(fig,fullfile(figdir,name),'Resolution',130); close(fig);
end
