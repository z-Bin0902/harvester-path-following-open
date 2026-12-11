function stage3_plots(root,res,out)
%STAGE3_PLOTS Final figures of the stage-3 mismatch study (analysis only).
% Inputs: res/comparison.csv (stage3_metrics.py), case series.csv,
% actuator_estimate.csv and mhe_theta.csv. Writes res/figures/*.png.
root=char(root); res=char(res); figdir=fullfile(res,'figures'); if ~isfolder(figdir), mkdir(figdir); end
C=readtable(fullfile(res,'comparison.csv'),'TextType','string');
arms=["F","M","MP"]; labels=["Fixed-MPC (no adaptation)","MHE-MPC (\theta adaptive)","MHE-MPC + actuator ID"];
col=[.30 .30 .30; .15 .40 .85; .85 .20 .15]; levels=["K0","K1","K2","K3","K4"];
lvlNames=["K0 matched","K1 stiffness x0.6","K2 actuator slow","K3 offset 1.5 deg","K4 combined"];
scenes=[1 3 4 6 7 9 10 12 13 15]; paths=["straight","left bend","right bend","double omega","S-bend"];
speedList=[.8 1.25 2]; sceneName=@(n)paths(ceil(n/3))+" "+string(speedList(mod(n-1,3)+1));
P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json')));

% 0. Mean full RMSE by mismatch, two speeds, RL reference line
fig=newFig(1500,560); tl=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
title(tl,"Controller-side mismatch (Plant unchanged): mean full-run lateral RMSE");
for sp=[.8 2]
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); V=nan(5,3);
    for l=1:5, for a=1:3
        q=C(C.arm==arms(a) & C.level==levels(l) & abs(C.speed_mps-sp)<1e-9,:); V(l,a)=100*mean(q.full_rmse_m);
    end, end
    b=bar(ax,V,'grouped'); for a=1:3, b(a).FaceColor=col(a,:); b(a).DisplayName=labels(a); end
    q=C(C.arm=="RL" & abs(C.speed_mps-sp)<1e-9,:);
    yline(ax,100*mean(q.full_rmse_m),'--','Color',[.55 .28 .72],'LineWidth',1.5,'DisplayName','RL (no model)');
    set(ax,'XTick',1:5,'XTickLabel',lvlNames,'XTickLabelRotation',20); ylabel(ax,'RMSE / cm');
    title(ax,sprintf('%.1f m/s (5 paths)',sp)); legend(ax,'Location','northwest','FontSize',8);
end
saveFig(fig,figdir,'fig00_mismatch_overview.png');

% 1. Change vs K0 per scene
fig=newFig(1500,620); tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,"RMSE change relative to the matched setting K0 (%, positive = worse)");
MM=nan(10,4,3);
for a=1:3, for l=2:5, for i=1:10
    x=C(C.arm==arms(a) & C.level==levels(l) & C.scene==scenes(i),:); y=C(C.arm==arms(a) & C.level=="K0" & C.scene==scenes(i),:);
    if height(x)==1 && height(y)==1, MM(i,l-1,a)=100*(x.full_rmse_m/y.full_rmse_m-1); end
end, end, end
lim=max(10,min(150,max(abs(MM(:)))));
for a=1:3
    ax=nexttile(tl); M=MM(:,:,a); h=imagesc(ax,M); set(h,'AlphaData',~isnan(M)); set(ax,'Color',[.85 .85 .85]);
    caxis(ax,[-lim lim]); colormap(ax,divergent()); colorbar(ax);
    for i=1:10, for l=1:4
        if isfinite(M(i,l)), text(ax,l,i,sprintf('%+.0f',M(i,l)),'HorizontalAlignment','center','FontSize',8);
        else, text(ax,l,i,'failed','HorizontalAlignment','center','FontSize',8,'FontWeight','bold'); end
    end, end
    set(ax,'XTick',1:4,'XTickLabel',lvlNames(2:5),'XTickLabelRotation',20,'YTick',1:10, ...
        'YTickLabel',arrayfun(sceneName,scenes),'FontSize',8);
    title(ax,labels(a));
end
saveFig(fig,figdir,'fig01_change_vs_matched.png');

% 2. Time histories under K4 (combined) and K3 (offset)
show={4,"K4";6,"K4";12,"K4";15,"K4";3,"K3";1,"K3"};
fig=newFig(1700,900); tl=tiledlayout(fig,3,2,'TileSpacing','compact','Padding','compact');
title(tl,"Lateral error under mismatch (solid) and matched K0 (thin dotted, same colour)");
for i=1:size(show,1)
    n=show{i,1}; lv=show{i,2}; ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    for a=1:3
        T=seriesOf(arms(a),"K0",n);
        if ~isempty(T), plot(ax,T.time_from_score_start_s,100*T.ey_truth_m,':','Color',col(a,:),'LineWidth',.9,'HandleVisibility','off'); end
        T=seriesOf(arms(a),lv,n);
        if ~isempty(T), plot(ax,T.time_from_score_start_s,100*T.ey_truth_m,'-','Color',col(a,:),'LineWidth',1.3,'DisplayName',labels(a));
        else, text(ax,.02,.1+.08*a,labels(a)+": no trajectory",'Units','normalized','FontSize',8,'Color',col(a,:)); end
    end
    T=seriesOf("F",lv,n); if isempty(T), T=seriesOf("M",lv,n); end
    if ~isempty(T), shade(ax,T.time_from_score_start_s,T.kappa_per_m); end
    yline(ax,0,'k-','HandleVisibility','off'); ylabel(ax,'e_y / cm');
    title(ax,sceneName(n)+" m/s | "+lvlNames(levels==lv),'FontSize',9);
    if i==1, legend(ax,'Location','northeast','FontSize',8); end
    if i>=5, xlabel(ax,'time from scoring start / s'); end
end
saveFig(fig,figdir,'fig02_lateral_error_mismatch.png');

% 3. Online actuator identification (MP)
fig=newFig(1600,800); tl=tiledlayout(fig,3,3,'TileSpacing','compact','Padding','compact');
title(tl,sprintf('Online actuator identification (MP), 2.0 m/s left bend; dashed = effective plant values (\\omega_n %.3f, \\zeta %.3f, offset 0)',P.P_eff.wn,P.P_eff.zeta));
qn=["\omega_n / rad/s","\zeta","offset / deg"]; truth=[P.P_eff.wn P.P_eff.zeta 0];
for l=["K2","K3","K4"]
    file=fullfile(res,'matrix',sprintf('mp_%s_s06',lower(l)),'actuator_estimate.csv');
    for q=1:3
        ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
        if isfile(file)
            E=readmatrix(file); y=E(:,2+q); stairs(ax,E(:,1),y,'-','Color',col(3,:),'LineWidth',1.4);
        end
        yline(ax,truth(q),'k--','LineWidth',1.2); ylabel(ax,qn(q));
        if q==1, title(ax,lvlNames(levels==l)); end
        if l=="K4", xlabel(ax,'time / s'); end
    end
end
saveFig(fig,figdir,'fig03_actuator_identification.png');

% 4. MHE theta under the stiffness mismatch
fig=newFig(1600,520); tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,"MHE \theta estimate / true \theta under K1 (controller stiffness x0.6 at start), 2.0 m/s");
thetaTrue=[-20.4776149152542 -18.1373160677966 -10.7563862587893 -8.60510900703144];
for n=[6 12 15]
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    file=fullfile(res,'matrix',sprintf('m_k1_s%02d',n),'mhe_theta.csv');
    if isfile(file)
        T=readtable(file); v=T.valid>.5;
        for q=1:4, plot(ax,T.t_s(v),T.(sprintf('theta%d',q))(v)/thetaTrue(q),'LineWidth',1.2,'DisplayName',sprintf('\\theta_%d',q)); end
    end
    yline(ax,1,'k--','HandleVisibility','off'); yline(ax,.6,'k:','HandleVisibility','off');
    title(ax,sceneName(n)+" m/s"); xlabel(ax,'time / s'); ylabel(ax,'\theta / \theta_{true}');
    if n==6, legend(ax,'Location','best','FontSize',8); end
end
saveFig(fig,figdir,'fig04_mhe_theta_k1.png');

% 5. Three aspects by mismatch and speed
metrics={'straight_rms_m','steady straight RMS / cm'; 'mean_arc_rms_m','in-bend RMS / cm'; ...
    'worst_exit_peak_m','worst exit overshoot / cm'};
fig=newFig(1600,800); tl=tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
title(tl,"Three aspects under mismatch (mean over 5 paths)");
for sp=[.8 2], for m=1:3
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); V=nan(5,3);
    for l=1:5, for a=1:3
        q=C(C.arm==arms(a) & C.level==levels(l) & abs(C.speed_mps-sp)<1e-9,:); V(l,a)=100*mean(q.(metrics{m,1}),'omitnan');
    end, end
    b=bar(ax,V,'grouped'); for a=1:3, b(a).FaceColor=col(a,:); b(a).DisplayName=labels(a); end
    set(ax,'XTick',1:5,'XTickLabel',levels); title(ax,sprintf('%s, %.1f m/s',metrics{m,2},sp));
    if sp==.8 && m==1, lg=legend(ax,'NumColumns',3,'FontSize',9); lg.Layout.Tile='south'; end
end, end
saveFig(fig,figdir,'fig05_three_aspects_mismatch.png');

% 6. Steady-state reference effect (matched setting) vs stage 2 and RL
fig=newFig(1400,520); tl=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
title(tl,"Steady-state reference (matched K0) vs stage 2 without it, and RL");
grp=["A2","F","D2","M","RL"]; gl=["Fixed 2nd (stage 2)","Fixed 2nd + steady ref","MHE 2nd (stage 2)","MHE 2nd + steady ref","RL"];
gc=[.70 .70 .70; .30 .30 .30; .62 .74 .95; .15 .40 .85; .58 .28 .72];
for m=1:2
    f={'mean_abs_arc_bias_m','in-bend bias (absolute) / cm';'full_rmse_m','full-run RMSE / cm'};
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); V=nan(2,5);
    for s=1:2, sp=[.8 2]; for g=1:5
        lv="K0"; if ismember(grp(g),["A2","D2","RL"]), lv="REF"; end
        q=C(C.arm==grp(g) & C.level==lv & abs(C.speed_mps-sp(s))<1e-9,:); V(s,g)=100*mean(q.(f{m,1}),'omitnan');
    end, end
    b=bar(ax,V,'grouped'); for g=1:5, b(g).FaceColor=gc(g,:); b(g).DisplayName=gl(g); end
    set(ax,'XTick',1:2,'XTickLabel',["0.8 m/s","2.0 m/s"]); title(ax,f{m,2});
    if m==1, legend(ax,'Location','northwest','FontSize',8); end
end
saveFig(fig,figdir,'fig06_steady_reference_effect.png');
fprintf('FIGURES written %s\n',figdir);

    function T=seriesOf(arm,lv,n)
        file=fullfile(res,'matrix',sprintf('%s_%s_s%02d',lower(arm),lower(lv),n),'series.csv');
        if isfile(file), T=readtable(file); else, T=[]; end
    end
end

function shade(ax,t,kap)
yl=ylim(ax); k=abs(kap)>1e-9; i=1;
while i<=numel(k)
    if k(i)
        j=i; while j<numel(k) && k(j+1), j=j+1; end
        h=patch(ax,[t(i) t(j) t(j) t(i)],yl([1 1 2 2]),[.92 .92 .92],'EdgeColor','none','HandleVisibility','off');
        uistack(h,'bottom'); i=j+1;
    else
        i=i+1;
    end
end
ylim(ax,yl);
end

function cmap=divergent()
n=128; cmap=[[linspace(.15,1,n)',linspace(.35,1,n)',linspace(.80,1,n)'];[linspace(1,.80,n)',linspace(1,.15,n)',linspace(1,.15,n)']];
end

function fig=newFig(w,h)
fig=figure('Visible','off','Color','w','Position',[10 10 w h]);
end

function saveFig(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]);
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
set(findall(fig,'Type','colorbar'),'Color',[.1 .1 .1]);
layouts=findall(fig,'Type','tiledlayout');
for i=1:numel(layouts), layouts(i).Title.Color=[.1 .1 .1]; layouts(i).Title.FontWeight='bold'; end
exportgraphics(fig,fullfile(figdir,name),'Resolution',130); close(fig);
end
