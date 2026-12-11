function r5_figures(root,out)
%R5_FIGURES Figures of docs/RL_BC_TURNIN_R5_PROTOCOL.md (Truth in Analysis only): per-seed C1 and 2.0 m/s gaps of BC-M (R4)
% and BC-L, turn-in lag against MPG, validation score against C1 gap, the late-turn-in teacher demonstrations, and the
% truth lateral error of the BC-L seeds on the 2.0 m/s C1 scenes 4 and 12.
root=char(root); out=char(out);
C1=fullfile(root,'results','mpc_confirm_c1_20261028','matrix'); R2=fullfile(root,'results','rl_bc_improve_r2_20261105');
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
T=readtable(fullfile(out,'figure_seeds.csv'),'VariableNamingRule','preserve','TextType','string');
cmp=jsondecode(fileread(fullfile(out,'comparison.json'))); rd=cmp.reading;
arms=["M","L"]; col={[.45 .3 .75],[.9 .5 .1]}; r1col=[.55 .55 .55]; mpgCol=[.1 .35 .75];
fig=figure('Visible','off','Color','w','Position',[10 10 1600 900]);
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(tl,'R5: BC-M (R4) vs BC-L (+late turn-in demonstrations), seeds s01-s04, C1 16 scenes (K0)');
ax=nexttile(tl,1); hold(ax,'on'); grid(ax,'on'); seedPlot(ax,T,arms,col,'gap_vs_mpg_pct');
r1=T(T.arm=="R1",:); yline(ax,r1.gap_vs_mpg_pct,'-','Color',r1col,'LineWidth',1.3,'DisplayName','R1 BC');
yline(ax,35,'--','Color',[.4 .4 .4],'DisplayName','+35%'); ylabel(ax,'mean per-scene gap to MPG / %');
title(ax,'C1 overall gap'); legend(ax,'Location','northwest');
ax=nexttile(tl,2); hold(ax,'on'); grid(ax,'on'); seedPlot(ax,T,arms,col,'gap_2.0');
ylabel(ax,'gap to MPG at 2.0 m/s / %'); title(ax,'C1 2.0 m/s gap'); legend(ax,'Location','northwest');
ax=nexttile(tl,3); hold(ax,'on'); grid(ax,'on'); sc=[4 8 12]; mk={'o','s','^'};
for a=1:2
    for k=1:4
        r=T(T.arm==arms(a) & T.seed_index==k,:); if isempty(r), continue; end
        for i=1:3
            nm=sprintf('lag_s%d',sc(i)); if ~ismember(nm,T.Properties.VariableNames), continue; end
            plot(ax,k+(a-1.5)*.3+(i-2)*.06,r.(nm),mk{i},'MarkerFaceColor',col{a},'MarkerEdgeColor',col{a},'HandleVisibility','off');
        end
    end
    plot(ax,nan,nan,'o','MarkerFaceColor',col{a},'MarkerEdgeColor',col{a},'DisplayName',"BC-"+arms(a));
end
for i=1:3, plot(ax,nan,nan,mk{i},'Color','k','DisplayName',sprintf('scene %d',sc(i))); end
yline(ax,.4,'--','Color',[.4 .4 .4],'DisplayName','on-time limit +0.4 s'); yline(ax,0,'k:','HandleVisibility','off');
xlim(ax,[.5 4.5]); xticks(ax,1:4); xticklabels(ax,{'s01','s02','s03','s04'});
ylabel(ax,'turn-in lag vs MPG (|\delta| > 20 deg) / s'); title(ax,'turn-in timing, first bend at 2.0 m/s'); legend(ax,'Location','northwest');
ax=nexttile(tl,4); hold(ax,'on'); grid(ax,'on');
for a=1:2
    r=T(T.arm==arms(a),:); r=r(~isnan(r.v_score_cm),:);
    scatter(ax,r.v_score_cm,r.gap_vs_mpg_pct,60,col{a},'filled','DisplayName',"BC-"+arms(a));
    text(ax,r.v_score_cm,r.gap_vs_mpg_pct,compose('  s%02d',r.seed_index),'Color',col{a});
end
yline(ax,35,'--','Color',[.4 .4 .4],'HandleVisibility','off');
s=rd.selection; rv=s.spearman_v_vs_c1_gap; ro=s.spearman_offline_rmse_vs_c1_gap;
if isempty(rv), rv=NaN; end; if isempty(ro), ro=NaN; end
xlabel(ax,'validation score V (mean full RMS, 3 runs) / cm'); ylabel(ax,'C1 gap to MPG / %');
title(ax,sprintf('selection: Spearman V %.2f, offline RMSE %.2f',rv,ro)); legend(ax,'Location','northwest');
style(fig,tl); exportgraphics(fig,fullfile(figdir,'fig_r5_seeds.png'),'Resolution',110); close(fig);

fig=figure('Visible','off','Color','w','Position',[10 10 1600 520]);
tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,'R5 teacher demonstrations at 2.0 m/s: steering command vs distance to the first bend (dashed black: R2 run, leadIn 20 m)');
names={'turn\_left\_R55\_A150','turn\_right\_R55\_A120','s\_bend\_R55\_I12'}; refRun=[204 208 212];
li=[3.2 2.7 2.2 1.7 1.2]; cm=parula(7);
for p=1:3
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    S=readtable(fullfile(R2,'teacher',sprintf('t%d',refRun(p)),'series.csv'));
    plot(ax,S.s_truth_m-20,rad2deg(S.delta_cmd_rad),'k--','LineWidth',1.3,'DisplayName','R2, leadIn 20 m');
    for j=1:5
        f=fullfile(out,'teacher',sprintf('t%d',500+(p-1)*5+j),'series.csv'); if ~isfile(f), continue; end
        S=readtable(f);
        plot(ax,S.s_truth_m-li(j),rad2deg(S.delta_cmd_rad),'Color',cm(j,:),'LineWidth',1.3,'DisplayName',sprintf('leadIn %.1f m',li(j)));
    end
    xline(ax,0,'k:','HandleVisibility','off'); xlim(ax,[-3 16]);
    xlabel(ax,'distance past bend start / m'); ylabel(ax,'\delta_{cmd} / deg'); title(ax,names{p}); legend(ax,'Location','southeast');
end
style(fig,tl); exportgraphics(fig,fullfile(figdir,'fig_r5_teacher.png'),'Resolution',110); close(fig);

fig=figure('Visible','off','Color','w','Position',[10 10 1600 1000]);
tl=tiledlayout(fig,4,2,'TileSpacing','compact','Padding','compact');
title(tl,'R5: truth lateral error of BC-L on C1 2.0 m/s scenes 4 (left) and 12 (right); shaded: curvature non-zero');
for k=1:4
    for n=[4 12]
        ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
        mf=fullfile(C1,sprintf('mp5h_k0_s%02d',n),'series.csv'); f=fullfile(out,sprintf('roll_L_s%02d',k),sprintf('c1_s%02d',n),'series.csv');
        first=true;
        for srcf={mf,f}
            if ~isfile(srcf{1}), continue; end
            S=readtable(srcf{1});
            if first
                yl=[-60 60]; on=abs(S.kappa_per_m)>1e-9;
                area(ax,S.t_s,yl(2)*on,'FaceColor',[.9 .9 .9],'EdgeColor','none','HandleVisibility','off');
                area(ax,S.t_s,yl(1)*on,'FaceColor',[.9 .9 .9],'EdgeColor','none','HandleVisibility','off'); first=false;
            end
            if strcmp(srcf{1},mf), plot(ax,S.t_s,100*S.ey_truth_m,'Color',mpgCol,'LineWidth',1.1,'DisplayName','MPG');
            else, plot(ax,S.t_s,100*S.ey_truth_m,'Color',col{2},'LineWidth',1.1,'DisplayName',sprintf('BC-L s%02d',k)); end
        end
        ylabel(ax,'e_y / cm'); title(ax,sprintf('BC-L s%02d, C1 scene %d',k,n)); legend(ax,'Location','eastoutside');
    end
end
xlabel(ax,'time / s'); style(fig,tl);
exportgraphics(fig,fullfile(figdir,'fig_r5_ey.png'),'Resolution',110); close(fig);
fprintf('FIGURES_FINISH\n');
end

function seedPlot(ax,T,arms,col,field)
for a=1:2
    for k=1:4
        r=T(T.arm==arms(a) & T.seed_index==k,:); if isempty(r) || r.scenes_run==0, continue; end
        x=k+(a-1.5)*.3;
        if r.success==16
            plot(ax,x,r.(field),'o','MarkerFaceColor',col{a},'MarkerEdgeColor',col{a},'MarkerSize',9,'HandleVisibility','off');
        else
            plot(ax,x,0,'x','Color',col{a},'MarkerSize',12,'LineWidth',2,'HandleVisibility','off');
            text(ax,x,10,sprintf('%d fail',16-r.success),'Color',col{a},'HorizontalAlignment','center');
        end
    end
    plot(ax,nan,nan,'o','MarkerFaceColor',col{a},'MarkerEdgeColor',col{a},'DisplayName',"BC-"+arms(a));
end
xlim(ax,[.5 4.5]); xticks(ax,1:4); xticklabels(ax,{'s01','s02','s03','s04'});
end

function style(fig,tl)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
for a=findall(fig,'Type','axes')', a.Title.Color=[.1 .1 .1]; end
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
end
