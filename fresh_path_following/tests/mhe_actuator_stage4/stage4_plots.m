function stage4_plots(root,res,out)
%STAGE4_PLOTS Final figures of the stage-4 matrix (analysis only).
% Inputs: res/comparison.csv (stage4_metrics.py), case series.csv and
% actuator_estimate.csv. Writes res/figures/*.png.
root=char(root); res=char(res); figdir=fullfile(res,'figures'); if ~isfolder(figdir), mkdir(figdir); end
C=readtable(fullfile(res,'comparison.csv'),'TextType','string');
arms=["F","MP"]; labels=["Fixed-MPC (no adaptation)","MHE-MPC + actuator ID"]; col=[.30 .30 .30; .85 .20 .15];
levels=["K0","K1","K2","K3","K4"];
lvlNames=["K0 matched","K1 stiffness x0.6","K2 actuator slow","K3 offset 1.5 deg","K4 combined"];
paths=["straight","left bend","right bend","double omega","S-bend"]; speeds=[.8 1.25 2];
sceneName=@(n)paths(ceil(n/3))+" "+string(speeds(mod(n-1,3)+1));
P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json')));

% 0. Mean RMSE by mismatch at three speeds, RL line
fig=newFig(1700,540); tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,"Controller-side mismatch (Plant unchanged), final configuration: mean full-run lateral RMSE");
for sp=speeds
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); V=nan(5,2);
    for l=1:5, for a=1:2
        q=C(C.arm==arms(a) & C.level==levels(l) & abs(C.speed_mps-sp)<1e-9,:); V(l,a)=100*mean(q.full_rmse_m);
    end, end
    b=bar(ax,V,'grouped'); for a=1:2, b(a).FaceColor=col(a,:); b(a).DisplayName=labels(a); end
    q=C(C.arm=="RL" & abs(C.speed_mps-sp)<1e-9,:);
    yline(ax,100*mean(q.full_rmse_m),'--','Color',[.55 .28 .72],'LineWidth',1.5,'DisplayName','RL (no model)');
    set(ax,'XTick',1:5,'XTickLabel',lvlNames,'XTickLabelRotation',25); ylabel(ax,'RMSE / cm');
    title(ax,sprintf('%g m/s (5 paths)',sp)); if sp==.8, legend(ax,'Location','northwest','FontSize',8); end
end
saveFig(fig,figdir,'fig00_mismatch_overview.png');

% 1. MP vs F per scene and level
fig=newFig(1100,780); ax=axes(fig); M=nan(15,5);
for n=1:15, for l=1:5
    a=C(C.arm=="MP" & C.level==levels(l) & C.scene==n,:); b=C(C.arm=="F" & C.level==levels(l) & C.scene==n,:);
    if height(a)==1 && height(b)==1, M(n,l)=100*(a.full_rmse_m/b.full_rmse_m-1); end
end, end
h=imagesc(ax,M); set(h,'AlphaData',~isnan(M)); set(ax,'Color',[.85 .85 .85]);
lim=max(5,min(60,max(abs(M(:))))); caxis(ax,[-lim lim]); colormap(ax,divergent()); colorbar(ax);
for n=1:15, for l=1:5
    if isfinite(M(n,l)), text(ax,l,n,sprintf('%+.0f',M(n,l)),'HorizontalAlignment','center','FontSize',8);
    else, text(ax,l,n,'failed','HorizontalAlignment','center','FontSize',8,'FontWeight','bold'); end
end, end
set(ax,'XTick',1:5,'XTickLabel',lvlNames,'XTickLabelRotation',20,'YTick',1:15,'YTickLabel',arrayfun(sceneName,1:15),'FontSize',8);
title(ax,"MHE-MPC + actuator ID vs Fixed-MPC, RMSE change (%, negative = MHE better)");
saveFig(fig,figdir,'fig01_mp_vs_f.png');

% 2. Time histories
show={4,"K4";5,"K4";6,"K4";12,"K4";15,"K4";1,"K3";2,"K3";3,"K3"};
fig=newFig(1700,1150); tl=tiledlayout(fig,4,2,'TileSpacing','compact','Padding','compact');
title(tl,"Lateral error under mismatch (solid) and matched K0 (thin dotted, same colour)");
for i=1:size(show,1)
    n=show{i,1}; lv=show{i,2}; ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    for a=1:2
        T=seriesOf(arms(a),"K0",n);
        if ~isempty(T), plot(ax,T.time_from_score_start_s,100*T.ey_truth_m,':','Color',col(a,:),'LineWidth',.9,'HandleVisibility','off'); end
        T=seriesOf(arms(a),lv,n);
        if ~isempty(T), plot(ax,T.time_from_score_start_s,100*T.ey_truth_m,'-','Color',col(a,:),'LineWidth',1.3,'DisplayName',labels(a));
        else, text(ax,.02,.1+.08*a,labels(a)+": no trajectory",'Units','normalized','FontSize',8); end
    end
    T=seriesOf("F",lv,n); if isempty(T), T=seriesOf("MP",lv,n); end
    if ~isempty(T), shade(ax,T.time_from_score_start_s,T.kappa_per_m); end
    yline(ax,0,'k-','HandleVisibility','off'); ylabel(ax,'e_y / cm');
    title(ax,sceneName(n)+" m/s | "+lvlNames(levels==lv),'FontSize',9);
    if i==1, legend(ax,'Location','northeast','FontSize',8); end
    if i>=7, xlabel(ax,'time from scoring start / s'); end
end
saveFig(fig,figdir,'fig02_lateral_error_mismatch.png');

% 3. Identification traces (MP, K2..K4) at 0.8 and 2.0 m/s left bend
fig=newFig(1700,900); tl=tiledlayout(fig,3,6,'TileSpacing','compact','Padding','compact');
title(tl,sprintf('Online actuator identification (MP); dashed = effective plant values (\\omega_n %.3f, \\zeta %.3f, offset 0)',P.P_eff.wn,P.P_eff.zeta));
qn=["\omega_n","\zeta","offset / deg"]; truth=[P.P_eff.wn P.P_eff.zeta 0];
for l=["K2","K3","K4"]
    for n=[4 6]
        file=fullfile(res,'matrix',sprintf('mp_%s_s%02d',lower(l),n),'actuator_estimate.csv');
        for q=1:3
            ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
            if isfile(file), E=readmatrix(file); stairs(ax,E(:,1),E(:,2+q),'-','Color',col(2,:),'LineWidth',1.3); end
            yline(ax,truth(q),'k--'); ylabel(ax,qn(q),'FontSize',8);
            title(ax,lvlNames(levels==l)+" | "+sceneName(n),'FontSize',8);
        end
    end
end
saveFig(fig,figdir,'fig03_actuator_identification.png');

% 4. Stage 4 vs stage 3 (shared 0.8 / 2.0 m/s scenes)
fig=newFig(1500,520); tl=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
title(tl,"Stage 4 (blended reference + static offset) vs stage 3, mean full-run RMSE on shared scenes");
for a=1:2
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); V=nan(5,4);
    for l=1:5
        k=0;
        for sp=[.8 2]
            for st=["3",""]
                k=k+1; q=C(C.arm==arms(a)+st & C.level==levels(l) & abs(C.speed_mps-sp)<1e-9,:); V(l,k)=100*mean(q.full_rmse_m);
            end
        end
    end
    b=bar(ax,V,'grouped'); cc=[.75 .75 .75; .25 .55 .85; .55 .55 .55; .10 .30 .70];
    nm=["0.8 m/s stage 3","0.8 m/s stage 4","2.0 m/s stage 3","2.0 m/s stage 4"];
    for k=1:4, b(k).FaceColor=cc(k,:); b(k).DisplayName=nm(k); end
    set(ax,'XTick',1:5,'XTickLabel',levels); ylabel(ax,'RMSE / cm'); title(ax,labels(a)); legend(ax,'Location','northwest','FontSize',8);
end
saveFig(fig,figdir,'fig04_stage4_vs_stage3.png');

% 5. Three aspects by level and speed
metrics={'straight_rms_m','steady straight RMS / cm'; 'mean_arc_rms_m','in-bend RMS / cm'; 'worst_exit_peak_m','worst exit overshoot / cm'};
fig=newFig(1700,1000); tl=tiledlayout(fig,3,3,'TileSpacing','compact','Padding','compact');
title(tl,"Three aspects under mismatch (mean over 5 paths)");
for sp=speeds, for m=1:3
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); V=nan(5,2);
    for l=1:5, for a=1:2
        q=C(C.arm==arms(a) & C.level==levels(l) & abs(C.speed_mps-sp)<1e-9,:); V(l,a)=100*mean(q.(metrics{m,1}),'omitnan');
    end, end
    b=bar(ax,V,'grouped'); for a=1:2, b(a).FaceColor=col(a,:); b(a).DisplayName=labels(a); end
    set(ax,'XTick',1:5,'XTickLabel',levels); title(ax,sprintf('%s, %g m/s',metrics{m,2},sp),'FontSize',9);
    if sp==.8 && m==1, lg=legend(ax,'NumColumns',2,'FontSize',9); lg.Layout.Tile='south'; end
end, end
saveFig(fig,figdir,'fig05_three_aspects_mismatch.png');

% 6. Final configuration (K0) vs stage 2 and RL at three speeds
fig=newFig(1500,520); tl=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
title(tl,"Matched setting K0: final configuration vs stage-2 controllers and RL (scenes where all five have a trajectory)");
grp=["A2","F","D2","MP","RL"]; gl=["Fixed 2nd (stage 2)","Fixed final","MHE 2nd (stage 2)","MHE + ID final","RL"];
gc=[.70 .70 .70; .30 .30 .30; .62 .74 .95; .85 .20 .15; .58 .28 .72];
f={'full_rmse_m','full-run RMSE / cm';'mean_arc_rms_m','in-bend RMS / cm'};
commonK0=[];
for n=1:15
    have=arrayfun(@(g)any(C.arm==grp(g) & C.scene==n & (C.level=="K0" | C.level=="REF")),1:5);
    if all(have), commonK0(end+1)=n; end %#ok<AGROW>
end
for m=1:2
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); V=nan(3,5);
    for s=1:3, for g=1:5
        lv="K0"; if ismember(grp(g),["A2","D2","RL"]), lv="REF"; end
        q=C(C.arm==grp(g) & C.level==lv & abs(C.speed_mps-speeds(s))<1e-9 & ismember(C.scene,commonK0),:);
        V(s,g)=100*mean(q.(f{m,1}),'omitnan');
    end, end
    b=bar(ax,V,'grouped'); for g=1:5, b(g).FaceColor=gc(g,:); b(g).DisplayName=gl(g); end
    set(ax,'XTick',1:3,'XTickLabel',["0.8 m/s","1.25 m/s","2.0 m/s"]); title(ax,f{m,2});
    if m==1, legend(ax,'Location','northwest','FontSize',8); end
end
saveFig(fig,figdir,'fig06_final_vs_references.png');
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
