function stage2_plots(root,res,out)
%STAGE2_PLOTS Final figures of the stage-2 package from saved files (analysis only).
% Inputs: res/comparison.csv (stage2_metrics.py), res/peff_attempt_*/peff_fits.csv,
% series.csv of every unified and stage-2 case. Writes res/figures/*.png.
root=char(root); res=char(res); figdir=fullfile(res,'figures'); if ~isfolder(figdir), mkdir(figdir); end
unified=fullfile(root,'results','unified_four_algorithm_20261023');
manifest=jsondecode(fileread(fullfile(unified,'manifest.json')));
C=readtable(fullfile(res,'comparison.csv'),'TextType','string');
arms=["A","A2","D","D2","FUSION","FUSION2","RL"];
labels=["Fixed-MPC (old)","Fixed-MPC 2nd","MHE-MPC D (old)","MHE-MPC 2nd","Fusion (old)","Fusion 2nd","RL"];
col=[.70 .70 .70; .25 .25 .25; .62 .74 .95; .12 .32 .80; .62 .86 .66; .08 .55 .22; .58 .28 .72];
paths=["straight","left bend","right bend","double omega","S-bend"]; speeds=[.8 1.25 2.0];
conds=["baseline (empty)","fixed 1200 kg","time-varying load + disturbance"];

% 0. Overview: mean full-run RMSE
fig=newFig(1500,520); tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,"Mean full-run lateral RMSE over the scenes where all seven controllers have a trajectory (Truth e_y)");
common=commonKeys(C,arms);
for k=1:3
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); v=nan(1,7); nk=nnz(common(:,1)==k);
    for a=1:7
        q=C(C.condition==k & C.arm==arms(a) & ismember(C.scene,common(common(:,1)==k,2)),:);
        v(a)=100*mean(q.full_rmse_m);
    end
    for a=1:7
        bar(ax,a,v(a),.7,'FaceColor',col(a,:));
        if isfinite(v(a)), text(ax,a,v(a)+.15,sprintf('%.2f',v(a)),'HorizontalAlignment','center','FontSize',9); end
    end
    set(ax,'XTick',1:7,'XTickLabel',labels,'XTickLabelRotation',35,'FontSize',9); ylabel(ax,'RMSE / cm');
    title(ax,conds(k)+sprintf(' (%d scenes)',nk)); ylim(ax,[0 max(v)*1.15]);
end
saveFig(fig,figdir,'fig00_overview.png');

% 1. RMSE heatmap
fig=newFig(1600,700); tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,"Full-run lateral RMSE per scene / cm");
names=strings(15,1); for n=1:15, names(n)=paths(ceil(n/3))+" "+speeds(mod(n-1,3)+1); end
for k=1:3
    ax=nexttile(tl); M=nan(15,7);
    for a=1:7, for n=1:15
        q=C(C.condition==k & C.arm==arms(a) & C.scene==n,:); if height(q)==1, M(n,a)=100*q.full_rmse_m; end
    end, end
    imagesc(ax,M); colormap(ax,[ones(256,1),linspace(1,.35,256)',linspace(1,.25,256)']);
    caxis(ax,[0 min(40,max(M(:)))]); colorbar(ax);
    for a=1:7, for n=1:15
        if isfinite(M(n,a)), text(ax,a,n,sprintf('%.1f',M(n,a)),'HorizontalAlignment','center','FontSize',7);
        else, text(ax,a,n,'failed','HorizontalAlignment','center','FontSize',7,'FontWeight','bold'); end
    end, end
    set(ax,'XTick',1:7,'XTickLabel',labels,'XTickLabelRotation',35,'YTick',1:15,'YTickLabel',names,'FontSize',8);
    title(ax,conds(k));
end
saveFig(fig,figdir,'fig01_rmse_heatmap.png');

% 2. New vs old per controller
fig=newFig(1500,700); tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,"Second-order actuator model: RMSE change new vs old (%, negative = better)");
pairs=["A2","A";"D2","D";"FUSION2","FUSION"]; pname=["Fixed-MPC","MHE-MPC","Fusion"];
MM=nan(15,3,3);
for p=1:3, for k=1:3, for n=1:15
    a=C(C.condition==k & C.arm==pairs(p,1) & C.scene==n,:); b=C(C.condition==k & C.arm==pairs(p,2) & C.scene==n,:);
    if height(a)==1 && height(b)==1, MM(n,k,p)=100*(a.full_rmse_m/b.full_rmse_m-1); end
end, end, end
lim=max(5,min(70,max(abs(MM(:)))));
for p=1:3
    ax=nexttile(tl); M=MM(:,:,p);
    h=imagesc(ax,M); set(h,'AlphaData',~isnan(M)); set(ax,'Color',[.80 .80 .80]);
    caxis(ax,[-lim lim]); colormap(ax,divergent()); colorbar(ax);
    for k=1:3, for n=1:15
        if isfinite(M(n,k)), text(ax,k,n,sprintf('%+.0f',M(n,k)),'HorizontalAlignment','center','FontSize',8);
        else, text(ax,k,n,'failed','HorizontalAlignment','center','FontSize',8,'FontWeight','bold'); end
    end, end
    set(ax,'XTick',1:3,'XTickLabel',["baseline","1200 kg","ramp+dist."],'YTick',1:15,'YTickLabel',names,'FontSize',8);
    title(ax,pname(p)+sprintf(' (mean %+.1f%%)',mean(M(:),'omitnan')));
end
saveFig(fig,figdir,'fig02_new_vs_old_change.png');

% 3. Lateral error time histories, new controllers (old Fixed-MPC as grey reference)
show=["A","A2","D2","FUSION2","RL"]; showIdx=[1 2 4 6 7];
for k=1:3
    fig=newFig(1700,1150); tl=tiledlayout(fig,5,3,'TileSpacing','compact','Padding','compact');
    title(tl,"Lateral error, "+conds(k)+": new controllers (grey = old Fixed-MPC)");
    for pth=1:5, for sp=1:3
        n=(pth-1)*3+sp; ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
        for a=1:numel(show)
            T=seriesOf(show(a),k,n); if isempty(T), continue; end
            style='-'; w=1.2; if show(a)=="A", style='--'; w=1.0; end
            plot(ax,T.time_from_score_start_s,100*T.ey_truth_m,style,'Color',col(showIdx(a),:),'LineWidth',w, ...
                'DisplayName',labels(showIdx(a)));
        end
        T=seriesOf("A2",k,n);
        if ~isempty(T), shade(ax,T.time_from_score_start_s,T.kappa_per_m);
        else
            T=seriesOf("D2",k,n); if ~isempty(T), shade(ax,T.time_from_score_start_s,T.kappa_per_m); end
            text(ax,.02,.08,'Fixed-MPC 2nd: no trajectory (Plant solver failure)','Units','normalized','FontSize',8,'FontWeight','bold');
        end
        yline(ax,0,'k-','HandleVisibility','off');
        title(ax,paths(pth)+" "+speeds(sp)+" m/s",'FontSize',9); ylabel(ax,'e_y / cm');
        if pth==5, xlabel(ax,'time from scoring start / s'); end
        if pth==1 && sp==1, legend(ax,'Location','northeast','FontSize',7); end
    end, end
    saveFig(fig,figdir,sprintf('fig03_lateral_error_condition%d.png',k));
end

% 4. Old vs new at 2.0 m/s, baseline
fig=newFig(1700,900); tl=tiledlayout(fig,3,5,'TileSpacing','compact','Padding','compact');
title(tl,"Old (dashed) vs second-order (solid), 2.0 m/s, baseline");
for p=1:3
    for pth=1:5
        n=(pth-1)*3+3; ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
        To=seriesOf(pairs(p,2),1,n); Tn=seriesOf(pairs(p,1),1,n);
        io=find(arms==pairs(p,2)); in=find(arms==pairs(p,1));
        if ~isempty(To), plot(ax,To.time_from_score_start_s,100*To.ey_truth_m,'--','Color',col(io,:),'LineWidth',1.2,'DisplayName','old'); end
        if ~isempty(Tn)
            plot(ax,Tn.time_from_score_start_s,100*Tn.ey_truth_m,'-','Color',col(in,:),'LineWidth',1.3,'DisplayName','2nd order');
            shade(ax,Tn.time_from_score_start_s,Tn.kappa_per_m);
        else
            text(ax,.03,.08,'2nd-order run: Plant solver failure at 99 s, no trajectory','Units','normalized','FontSize',8,'FontWeight','bold');
        end
        yline(ax,0,'k-','HandleVisibility','off');
        title(ax,pname(p)+" | "+paths(pth),'FontSize',9);
        if pth==1, ylabel(ax,'e_y / cm'); end
        if p==3, xlabel(ax,'time / s'); end
        if p==1 && pth==1, legend(ax,'Location','northeast','FontSize',8); end
    end
end
saveFig(fig,figdir,'fig04_old_vs_new_2mps.png');

% 5. XY at 2.0 m/s, baseline (control point = reference + e_y normal)
fig=newFig(1700,450); tl=tiledlayout(fig,1,5,'TileSpacing','compact','Padding','compact');
title(tl,"Control-point paths, 2.0 m/s, baseline");
for pth=1:5
    n=(pth-1)*3+3; ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
    T=seriesOf("A2",1,n);
    if ~isempty(T), plot(ax,T.ref_x_m,T.ref_y_m,'k:','LineWidth',1.5,'DisplayName','reference'); end
    for a=[2 4 6 7]
        T=seriesOf(arms(a),1,n); if isempty(T), continue; end
        plot(ax,T.ref_x_m-T.ey_truth_m.*sin(T.ref_psi_rad),T.ref_y_m+T.ey_truth_m.*cos(T.ref_psi_rad),'-', ...
            'Color',col(a,:),'LineWidth',1.2,'DisplayName',labels(a));
    end
    title(ax,paths(pth)); xlabel(ax,'X / m'); if pth==1, ylabel(ax,'Y / m'); legend(ax,'Location','best','FontSize',7); end
end
saveFig(fig,figdir,'fig05_xy_2mps.png');

% 6. Three aspects by speed (mean over paths and conditions)
metrics={'conv_10cm_s','initial convergence to 10 cm / s',1; 'straight_rms_m','steady straight RMS / cm',100; ...
    'mean_arc_rms_m','in-bend RMS / cm',100; 'worst_exit_peak_m','worst exit overshoot / cm',100; ...
    'mean_exit_settle_5cm_s','exit settle to 5 cm / s',1; 'full_rmse_m','full-run RMSE / cm',100};
fig=newFig(1600,850); tl=tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
title(tl,"Three-aspect comparison by speed (mean over paths and conditions where all seven controllers have a trajectory)");
inCommon=ismember([C.condition,C.scene],common,'rows');
for m=1:size(metrics,1)
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); V=nan(3,7);
    for sp=1:3, for a=1:7
        q=C(inCommon & C.arm==arms(a) & abs(C.speed_mps-speeds(sp))<1e-9,:);
        V(sp,a)=metrics{m,3}*mean(q.(metrics{m,1}),'omitnan');
    end, end
    b=bar(ax,V,'grouped'); for a=1:7, b(a).FaceColor=col(a,:); b(a).DisplayName=labels(a); end
    set(ax,'XTick',1:3,'XTickLabel',["0.8 m/s","1.25 m/s","2.0 m/s"]); title(ax,metrics{m,2});
    if m==1, lg=legend(ax,'FontSize',9,'NumColumns',7,'Orientation','horizontal'); lg.Layout.Tile='south'; end
end
saveFig(fig,figdir,'fig06_three_aspects.png');

% 7. P_eff fit
p1=dir(fullfile(res,'peff_attempt_*','peff_fits.csv')); F=readtable(fullfile(p1(end).folder,p1(end).name));
P=jsondecode(fileread(fullfile(p1(end).folder,'peff_summary.json')));
fig=newFig(1400,500); tl=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
title(tl,sprintf('Fixed effective actuator: P_{eff} = (\\omega_n %.3f, \\zeta %.3f) from windows with command-rate RMS >= 6 deg/s',P.P_eff.wn,P.P_eff.zeta));
yl={'wn','zeta'}; yn=["\omega_n / rad/s","\zeta"]; pv=[P.P_eff.wn P.P_eff.zeta];
for i=1:2
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    scatter(ax,F.rate_rms_deg_s,F.(yl{i}),10,[.15 .35 .80],'filled','MarkerFaceAlpha',.3);
    xline(ax,6,'r-','LineWidth',1.4); yline(ax,pv(i),'k--','LineWidth',1.4);
    xlabel(ax,'window command-rate RMS / deg/s'); ylabel(ax,yn(i));
end
saveFig(fig,figdir,'fig07_peff_fit.png');
fprintf('FIGURES written %s\n',figdir);

    function T=seriesOf(arm,k,n)
        if ismember(arm,["A2","D2","FUSION2"])
            file=fullfile(res,'matrix',sprintf('%s_c%d_s%02d',lower(arm),k,n),'series.csv');
        else
            e=manifest([manifest.condition_index]==k & [manifest.scene]==n & strcmp({manifest.arm},char(arm)));
            file=fullfile(unified,sprintf('case_%03d',e.case_id),'series.csv');
        end
        if isfile(file), T=readtable(file); else, T=[]; end
    end
end

function keys=commonKeys(C,arms)
% (condition, scene) pairs for which every arm has an analysed trajectory.
keys=zeros(0,2);
for k=1:3, for n=1:15
    if all(arrayfun(@(a)any(C.condition==k & C.scene==n & C.arm==a),arms)), keys(end+1,:)=[k n]; end %#ok<AGROW>
end, end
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
n=128; b=[linspace(.15,1,n)',linspace(.35,1,n)',linspace(.80,1,n)'];
r=[linspace(1,.80,n)',linspace(1,.15,n)',linspace(1,.15,n)'];
cmap=[b;r];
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
