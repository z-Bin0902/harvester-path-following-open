function r6_figures(root,out)
%R6_FIGURES Figures of docs/RL_BC_SELECT_R6_PROTOCOL.md (Truth in Analysis only): V2 score, 2.0 m/s-only score and offline
% RMSE against the C1 gap for the 12 M policies (selected one ringed), C1 gap per seed by speed, and the truth lateral
% error of the selected policy on the four 2.0 m/s C1 scenes against MPG.
root=char(root); out=char(out);
C1=fullfile(root,'results','mpc_confirm_c1_20261028','matrix');
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
T=readtable(fullfile(out,'figure_seeds.csv'),'VariableNamingRule','preserve','TextType','string');
cmp=jsondecode(fileread(fullfile(out,'comparison.json'))); rd=cmp.reading;
M=T(startsWith(T.tag,"M_s"),:); sel=M(M.selected==1,:);
pc=[.45 .3 .75]; sc=[.9 .2 .2]; mpgCol=[.1 .35 .75];
fig=figure('Visible','off','Color','w','Position',[10 10 1700 900]);
tl=tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
title(tl,'R6: selecting one of 12 BC-M policies by the validation set V2 (ringed: selected before C1)');
fields={'v2_score_pct','v2_score_2ms_pct','offline_rmse'};
xl={'V2 score (mean gap to MPG, 9 runs) / %','2.0 m/s-only score (3 runs) / %','offline holdout increment RMSE'};
rh=[val(rd.v2,'spearman_v2_vs_c1_gap') val(rd.v2,'spearman_v2_2ms_only_vs_c1_gap') val(rd.v2,'spearman_offline_rmse_vs_c1_gap')];
for i=1:3
    ax=nexttile(tl,i); hold(ax,'on'); grid(ax,'on');
    ok=~isnan(M.(fields{i})) & M.scenes_run==16;
    scatter(ax,M.(fields{i})(ok),M.gap_vs_mpg_pct(ok),60,pc,'filled');
    text(ax,M.(fields{i})(ok),M.gap_vs_mpg_pct(ok),"  "+extractAfter(M.tag(ok),"M_"),'Color',pc);
    if ~isempty(sel) && ~isnan(sel.(fields{i})) && sel.scenes_run==16
        plot(ax,sel.(fields{i}),sel.gap_vs_mpg_pct,'o','MarkerSize',16,'LineWidth',2,'Color',sc);
    end
    yline(ax,35,'--','Color',[.4 .4 .4]); xlabel(ax,xl{i}); ylabel(ax,'C1 gap to MPG / %');
    title(ax,sprintf('Spearman %.2f',rh(i)));
end
ax=nexttile(tl,[1 2]); hold(ax,'on'); grid(ax,'on');
sp={'0.8','1.0','1.25','2.0'}; G=nan(height(M),4);
for i=1:4, G(:,i)=M.(['gap_' sp{i}]); end
b=bar(ax,1:height(M),G,'grouped'); cs=lines(4); for i=1:4, b(i).FaceColor=cs(i,:); end
plot(ax,1:height(M),M.gap_vs_mpg_pct,'kd','MarkerFaceColor','k','DisplayName','overall');
if ~isempty(sel), xline(ax,find(M.selected==1),'r-','LineWidth',1.5,'DisplayName','selected'); end
yline(ax,35,'--','Color',[.4 .4 .4],'HandleVisibility','off');
xticks(ax,1:height(M)); xticklabels(ax,extractAfter(M.tag,"M_")); ylabel(ax,'C1 gap to MPG / %');
legend(ax,[strcat(sp,' m/s') {'overall'}],'Location','northwest'); title(ax,'C1 gap per seed and speed');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
v=M.v2_score_pct; v(M.v2_failed==1)=NaN;
bar(ax,1:height(M),v,'FaceColor',pc); if ~isempty(sel), xline(ax,find(M.selected==1),'r-','LineWidth',1.5); end
xticks(ax,1:height(M)); xticklabels(ax,extractAfter(M.tag,"M_")); ylabel(ax,'V2 score / %'); title(ax,'V2 score per seed (NaN: failed run)');
style(fig,tl); exportgraphics(fig,fullfile(figdir,'fig_r6_selection.png'),'Resolution',110); close(fig);

if isempty(sel), fprintf('FIGURES_FINISH\n'); return; end
tag=char(sel.tag); k=str2double(tag(4:end));
if k<=4, base=fullfile(root,'results','rl_bc_coverage_r4_20261112',sprintf('roll_M_s%02d',k)); else, base=fullfile(out,sprintf('roll_M_s%02d',k)); end
fig=figure('Visible','off','Color','w','Position',[10 10 1500 1000]);
tl=tiledlayout(fig,4,1,'TileSpacing','compact','Padding','compact');
title(tl,sprintf('R6 selected policy %s: truth lateral error on the 2.0 m/s C1 scenes (shaded: curvature non-zero)',strrep(tag,'_','\_')));
for n=[4 8 12 16]
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); first=true;
    for srcf={fullfile(C1,sprintf('mp5h_k0_s%02d',n),'series.csv'),fullfile(base,sprintf('c1_s%02d',n),'series.csv')}
        if ~isfile(srcf{1}), continue; end
        S=readtable(srcf{1});
        if first
            yl=[-50 50]; on=abs(S.kappa_per_m)>1e-9;
            area(ax,S.t_s,yl(2)*on,'FaceColor',[.9 .9 .9],'EdgeColor','none','HandleVisibility','off');
            area(ax,S.t_s,yl(1)*on,'FaceColor',[.9 .9 .9],'EdgeColor','none','HandleVisibility','off'); first=false;
            plot(ax,S.t_s,100*S.ey_truth_m,'Color',mpgCol,'LineWidth',1.2,'DisplayName','MPG');
        else
            plot(ax,S.t_s,100*S.ey_truth_m,'Color',sc,'LineWidth',1.2,'DisplayName',strrep(tag,'_','\_'));
        end
    end
    ylabel(ax,'e_y / cm'); title(ax,sprintf('C1 scene %d, 2.0 m/s',n)); legend(ax,'Location','eastoutside');
end
xlabel(ax,'time / s'); style(fig,tl);
exportgraphics(fig,fullfile(figdir,'fig_r6_selected_ey.png'),'Resolution',110); close(fig);
fprintf('FIGURES_FINISH\n');
end

function v=val(s,f)
if isfield(s,f) && ~isempty(s.(f)), v=s.(f); else, v=NaN; end
end

function style(fig,tl)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
for a=findall(fig,'Type','axes')', a.Title.Color=[.1 .1 .1]; end
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
end
