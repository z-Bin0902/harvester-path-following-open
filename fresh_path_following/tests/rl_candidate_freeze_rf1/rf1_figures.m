function rf1_figures(root,out)
%RF1_FIGURES Figures of docs/RL_CANDIDATE_FREEZE_RF1_PROTOCOL.md (Truth in Analysis only): the RL candidate M-s04 against
% the 2026-09-15 adopted RL under the same protocol - C1 gap by speed (with Fixed-MPC), holdout per run, V2 per run, and
% the truth lateral error on the four 2.0 m/s C1 scenes.
root=char(root); out=char(out);
C1=fullfile(root,'results','mpc_confirm_c1_20261028','matrix'); R4=fullfile(root,'results','rl_bc_coverage_r4_20261112');
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
cmp=jsondecode(fileread(fullfile(out,'comparison.json'))); A=cmp.arms;
H=readtable(fullfile(out,'figure_holdout.csv'),'VariableNamingRule','preserve');
cA=[.85 .45 .1]; cM=[.45 .3 .75]; cF=[.2 .2 .2]; cMPG=[.1 .35 .75]; cR1=[.6 .6 .6];
fig=figure('Visible','off','Color','w','Position',[10 10 1600 900]);
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(tl,'RF1: RL candidate M-s04 vs the 2026-09-15 adopted RL (same runner, C1 16 scenes, K0)');
ax=nexttile(tl,1); hold(ax,'on'); grid(ax,'on'); sp={'x0_8','x1_0','x1_25','x2_0'}; spl={'0.8','1.0','1.25','2.0'};
G=[field4(A.ADOPTED.by_speed_gap_vs_mpg_pct,sp); field4(A.M_s04.by_speed_gap_vs_mpg_pct,sp)];
b=bar(ax,categorical(spl,spl),G','grouped'); b(1).FaceColor=cA; b(2).FaceColor=cM;
yline(ax,0,'k-','HandleVisibility','off');
legend(ax,{sprintf('adopted RL (C1 %+.1f%%)',A.ADOPTED.gap_vs_mpg_pct),sprintf('M-s04 (C1 %+.1f%%)',A.M_s04.gap_vs_mpg_pct)},'Location','northwest');
ylabel(ax,'gap to MPG / %'); xlabel(ax,'speed / (m/s)'); title(ax,'C1 gap to MPG by speed');
ax=nexttile(tl,2); hold(ax,'on'); grid(ax,'on');
G=[field4(A.ADOPTED.by_speed_gap_vs_f_pct,sp); field4(A.M_s04.by_speed_gap_vs_f_pct,sp)];
b=bar(ax,categorical(spl,spl),G','grouped'); b(1).FaceColor=cA; b(2).FaceColor=cM; yline(ax,0,'k-','HandleVisibility','off');
legend(ax,{sprintf('adopted RL (C1 %+.1f%%)',A.ADOPTED.gap_vs_f_pct),sprintf('M-s04 (C1 %+.1f%%)',A.M_s04.gap_vs_f_pct)},'Location','northwest');
ylabel(ax,'gap to Fixed-MPC / %'); xlabel(ax,'speed / (m/s)'); title(ax,'C1 gap to Fixed-MPC by speed');
ax=nexttile(tl,3); hold(ax,'on'); grid(ax,'on');
Y=[H.ADOPTED_full_cm H.M_s04_full_cm H.R1_full_cm];
b=bar(ax,1:height(H),Y,'grouped'); b(1).FaceColor=cA; b(2).FaceColor=cM; b(3).FaceColor=cR1;
xticks(ax,1:height(H)); xticklabels(ax,compose('s%d v%d',H.scene,H.variant)); ylabel(ax,'full truth RMS / cm');
legend(ax,{'adopted RL','M-s04','R1 BC'},'Location','northwest'); title(ax,'unified holdout (scenes 4, 9, 14 x 4 starts)');
ax=nexttile(tl,4); hold(ax,'on'); grid(ax,'on');
va=A.ADOPTED.v2_gaps_pct; vm=A.M_s04.v2_gaps_pct; lab={'L .8','R .8','S .8','L 1.25','R 1.25','S 1.25','L 2','R 2','S 2'};
if ~isempty(va) && ~isempty(vm)
    b=bar(ax,1:9,[va(:) vm(:)],'grouped'); b(1).FaceColor=cA; b(2).FaceColor=cM;
    legend(ax,{sprintf('adopted RL (V2 %.0f%%)',A.ADOPTED.v2_score_pct),sprintf('M-s04 (V2 %.0f%%)',A.M_s04.v2_score_pct)},'Location','northwest');
end
xticks(ax,1:9); xticklabels(ax,lab); ylabel(ax,'gap to MPG / %'); title(ax,'validation set V2 (radius 5.6 m)');
style(fig,tl); exportgraphics(fig,fullfile(figdir,'fig_rf1_compare.png'),'Resolution',110); close(fig);

fig=figure('Visible','off','Color','w','Position',[10 10 1500 1000]);
tl=tiledlayout(fig,4,1,'TileSpacing','compact','Padding','compact');
title(tl,'RF1: truth lateral error on the 2.0 m/s C1 scenes (shaded: curvature non-zero)');
for n=[4 8 12 16]
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); first=true;
    srcs={fullfile(C1,sprintf('mp5h_k0_s%02d',n),'series.csv'),fullfile(out,'adopted',sprintf('c1_s%02d',n),'series.csv'), ...
        fullfile(R4,'roll_M_s04',sprintf('c1_s%02d',n),'series.csv')};
    names={'MPG','adopted RL','M-s04'}; cs={cMPG,cA,cM};
    for i=1:3
        if ~isfile(srcs{i}), continue; end
        S=readtable(srcs{i});
        if first
            yl=[-60 60]; on=abs(S.kappa_per_m)>1e-9;
            area(ax,S.t_s,yl(2)*on,'FaceColor',[.9 .9 .9],'EdgeColor','none','HandleVisibility','off');
            area(ax,S.t_s,yl(1)*on,'FaceColor',[.9 .9 .9],'EdgeColor','none','HandleVisibility','off'); first=false;
        end
        plot(ax,S.t_s,100*S.ey_truth_m,'Color',cs{i},'LineWidth',1.2,'DisplayName',names{i});
    end
    ylabel(ax,'e_y / cm'); title(ax,sprintf('C1 scene %d, 2.0 m/s',n)); legend(ax,'Location','eastoutside');
end
xlabel(ax,'time / s'); style(fig,tl);
exportgraphics(fig,fullfile(figdir,'fig_rf1_fast_ey.png'),'Resolution',110); close(fig);
fprintf('FIGURES_FINISH\n');
end

function v=field4(s,names)
v=nan(1,numel(names));
for i=1:numel(names), if isfield(s,names{i}), v(i)=s.(names{i}); end, end
end

function style(fig,tl)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
for a=findall(fig,'Type','axes')', a.Title.Color=[.1 .1 .1]; end
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
end
