function r4_figures(root,out)
%R4_FIGURES Figures of docs/RL_BC_COVERAGE_R4_PROTOCOL.md (Truth in Analysis only): per-seed C1 gap and failures of
% BC-D (R3), BC-G and BC-M, median gap by speed, the mirror-validity check, and the truth lateral error on C1 scene 1
% (0.8 m/s) for each G and M seed against MPG.
root=char(root); out=char(out);
C1=fullfile(root,'results','mpc_confirm_c1_20261028','matrix');
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
T=readtable(fullfile(out,'figure_seeds.csv'),'VariableNamingRule','preserve','TextType','string');
arms=["D","G","M"]; col={[.85 .2 .15],[.15 .6 .3],[.45 .3 .75]}; r1col=[.55 .55 .55]; mpgCol=[.1 .35 .75];
sp=[.8 1 1.25 2]; spn={'0.8','1.0','1.25','2.0'};
fig=figure('Visible','off','Color','w','Position',[10 10 1600 900]);
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(tl,'R4: teacher-data coverage - BC-D (R3), BC-G (+new starts), BC-M (+mirror); seeds s01-s04, C1 16 scenes (K0)');
ax=nexttile(tl,1); hold(ax,'on'); grid(ax,'on'); top=200;
for a=1:3
    for k=1:4
        r=T(T.arm==arms(a) & T.seed_index==k,:); if isempty(r) || r.scenes_run==0, continue; end
        x=k+(a-2)*.2; ok=r.success==16;
        if ok, plot(ax,x,r.gap_vs_mpg_pct,'o','MarkerFaceColor',col{a},'MarkerEdgeColor',col{a},'MarkerSize',9,'HandleVisibility','off');
        else, plot(ax,x,top,'x','Color',col{a},'MarkerSize',12,'LineWidth',2,'HandleVisibility','off');
            text(ax,x,top-12,sprintf('%d fail',16-r.success),'Color',col{a},'HorizontalAlignment','center'); end
    end
    plot(ax,nan,nan,'o','MarkerFaceColor',col{a},'MarkerEdgeColor',col{a},'DisplayName',"BC-"+arms(a));
end
r1=T(T.arm=="R1",:); yline(ax,r1.gap_vs_mpg_pct,'-','Color',r1col,'LineWidth',1.4,'DisplayName','R1 BC');
yline(ax,35,'--','Color',[.4 .4 .4],'DisplayName','+35%'); yline(ax,10,':','Color',[.4 .4 .4],'DisplayName','+10%');
xlim(ax,[.5 4.5]); ylim(ax,[0 top+10]); xticks(ax,1:4); xticklabels(ax,{'s01','s02','s03','s04'});
ylabel(ax,'mean per-scene gap to MPG / % (x = C1 failures)'); legend(ax,'Location','northwest'); title(ax,'C1 gap per seed');
ax=nexttile(tl,2); hold(ax,'on'); grid(ax,'on');
F=zeros(4,3);
for a=1:3
    for k=1:4
        r=T(T.arm==arms(a) & T.seed_index==k,:); if ~isempty(r), F(k,a)=r.c1_failures+r.holdout_failures; end
    end
end
b=bar(ax,1:4,F,'grouped'); for a=1:3, b(a).FaceColor=col{a}; end
xticks(ax,1:4); xticklabels(ax,{'s01','s02','s03','s04'}); legend(ax,"BC-"+arms,'Location','northwest');
ylabel(ax,'failed runs (C1 16 + holdout 12)'); title(ax,'divergence per seed');
ax=nexttile(tl,3); hold(ax,'on'); grid(ax,'on');
for a=1:3
    G=nan(4,4);
    for k=1:4
        r=T(T.arm==arms(a) & T.seed_index==k,:);
        if ~isempty(r) && r.success==16, for i=1:4, G(k,i)=r.(['gap_' spn{i}]); end; end
    end
    if all(isnan(G),'all'), continue; end
    plot(ax,sp,median(G,1,'omitnan'),'-o','Color',col{a},'LineWidth',1.5,'DisplayName',"BC-"+arms(a)+" median (16/16 seeds)");
end
plot(ax,sp,[r1.('gap_0.8') r1.('gap_1.0') r1.('gap_1.25') r1.('gap_2.0')],'-o','Color',r1col,'LineWidth',1.2,'DisplayName','R1 BC');
yline(ax,35,'--','Color',[.4 .4 .4],'HandleVisibility','off');
xlabel(ax,'speed / (m/s)'); ylabel(ax,'gap to MPG / %'); legend(ax,'Location','northwest'); title(ax,'gap by speed');
ax=nexttile(tl,4); hold(ax,'on'); grid(ax,'on');
M=nan(4,3);
for a=1:3
    for k=1:4
        r=T(T.arm==arms(a) & T.seed_index==k,:); if ~isempty(r), M(k,a)=r.scene16_tail30_rms_cm; end
    end
end
b=bar(ax,1:4,M,'grouped'); for a=1:3, b(a).FaceColor=col{a}; end
m=T(T.arm=="MPG",:); yline(ax,m.scene16_tail30_rms_cm,'-','Color',mpgCol,'LineWidth',1.5,'DisplayName','MPG');
xticks(ax,1:4); xticklabels(ax,{'s01','s02','s03','s04'}); legend(ax,[("BC-"+arms) "MPG"],'Location','northwest');
ylabel(ax,'e_y RMS, last 30 s / cm'); title(ax,'C1 scene 16 (2.0 m/s omega): end-of-run oscillation');
style(fig,tl); exportgraphics(fig,fullfile(figdir,'fig_r4_seeds.png'),'Resolution',110); close(fig);

fig=figure('Visible','off','Color','w','Position',[10 10 1500 800]);
tl=tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
title(tl,'R4 mirror check: frozen MPG on straight\_L60 from (+0.4, 0) and (-0.4, 0); mirrored run shown with sign flipped');
spd=[.8 1.25 2];
for k=1:3
    A=readtable(fullfile(out,'mirror',sprintf('m%d',299+2*k),'series.csv'));
    B=readtable(fullfile(out,'mirror',sprintf('m%d',300+2*k),'series.csv'));
    ax=nexttile(tl,k); hold(ax,'on'); grid(ax,'on');
    plot(ax,A.t_s,100*A.ey_truth_m,'Color',mpgCol,'LineWidth',1.4,'DisplayName','start +0.4');
    plot(ax,B.t_s,-100*B.ey_truth_m,'--','Color',[.85 .2 .15],'LineWidth',1.4,'DisplayName','start -0.4, negated');
    ylabel(ax,'e_y / cm'); title(ax,sprintf('%.2f m/s',spd(k))); legend(ax,'Location','northeast');
    ax=nexttile(tl,k+3); hold(ax,'on'); grid(ax,'on');
    plot(ax,A.t_s,rad2deg(A.delta_cmd_rad),'Color',mpgCol,'LineWidth',1.4,'DisplayName','start +0.4');
    plot(ax,B.t_s,-rad2deg(B.delta_cmd_rad),'--','Color',[.85 .2 .15],'LineWidth',1.4,'DisplayName','start -0.4, negated');
    ylabel(ax,'\delta_{cmd} / deg'); xlabel(ax,'time / s'); legend(ax,'Location','northeast');
end
style(fig,tl); exportgraphics(fig,fullfile(figdir,'fig_r4_mirror.png'),'Resolution',110); close(fig);

fig=figure('Visible','off','Color','w','Position',[10 10 1600 1000]);
tl=tiledlayout(fig,4,2,'TileSpacing','compact','Padding','compact');
title(tl,'R4: truth lateral error on C1 scene 1 (0.8 m/s, start -0.3 m / +5 deg); left BC-G, right BC-M; shaded: curvature non-zero');
mf=fullfile(C1,'mp5h_k0_s01','series.csv');
for k=1:4
    for a=["G","M"]
        ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
        f=fullfile(out,sprintf('roll_%s_s%02d',a,k),'c1_s01','series.csv'); first=true;
        for src={mf,f}
            if ~isfile(src{1}), continue; end
            S=readtable(src{1});
            if first
                yl=[-40 40]; on=abs(S.kappa_per_m)>1e-9;
                area(ax,S.t_s,yl(2)*on,'FaceColor',[.9 .9 .9],'EdgeColor','none','HandleVisibility','off');
                area(ax,S.t_s,yl(1)*on,'FaceColor',[.9 .9 .9],'EdgeColor','none','HandleVisibility','off'); first=false;
            end
            if strcmp(src{1},mf), plot(ax,S.t_s,100*S.ey_truth_m,'Color',mpgCol,'LineWidth',1.1,'DisplayName','MPG');
            else, plot(ax,S.t_s,100*S.ey_truth_m,'Color',col{find(arms==a)},'LineWidth',1.1,'DisplayName',sprintf('BC-%s s%02d',a,k)); end
        end
        ylabel(ax,'e_y / cm'); title(ax,sprintf('BC-%s s%02d',a,k)); legend(ax,'Location','eastoutside');
    end
end
xlabel(ax,'time / s'); style(fig,tl);
exportgraphics(fig,fullfile(figdir,'fig_r4_ey.png'),'Resolution',110); close(fig);
fprintf('FIGURES_FINISH\n');
end

function style(fig,tl)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
for a=findall(fig,'Type','axes')', a.Title.Color=[.1 .1 .1]; end
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
end
