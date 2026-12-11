function r3_figures(root,out)
%R3_FIGURES Figures of docs/RL_BC_SEED_R3_PROTOCOL.md (Truth in Analysis only): per-seed C1 gap of BC-D and BC-E,
% gap by speed and straight-window RMS by speed of the BC-D seeds, and the truth lateral error of C1 scene 1
% (0.8 m/s) and scene 16 (2.0 m/s) for each BC-D seed against MPG.
root=char(root); out=char(out);
R2=fullfile(root,'results','rl_bc_improve_r2_20261105'); C1=fullfile(root,'results','mpc_confirm_c1_20261028','matrix');
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
T=readtable(fullfile(out,'figure_seeds.csv'),'VariableNamingRule','preserve','TextType','string');
sp=[.8 1 1.25 2]; spn={'0.8','1.0','1.25','2.0'};
dcol=[.85 .2 .15]; ecol=[.95 .6 .1]; r1col=[.55 .55 .55]; mpgCol=[.1 .35 .75];
shade=@(k)dcol+(1-dcol)*(k-1)*.22;
fig=figure('Visible','off','Color','w','Position',[10 10 1600 900]);
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(tl,'R3: BC seed reproduction on the 16 C1 scenes (K0) - s01 = R2 seed');
ax=nexttile(tl,1); hold(ax,'on'); grid(ax,'on');
for k=1:4
    d=T(T.arm=="D" & T.seed_index==k,:); e=T(T.arm=="E" & T.seed_index==k,:);
    if ~isempty(d), plot(ax,k-.1,d.gap_vs_mpg_pct,'o','MarkerFaceColor',dcol,'MarkerEdgeColor',dcol,'MarkerSize',9,'HandleVisibility','off'); end
    if ~isempty(e), plot(ax,k+.1,e.gap_vs_mpg_pct,'s','MarkerFaceColor',ecol,'MarkerEdgeColor',ecol,'MarkerSize',9,'HandleVisibility','off'); end
    if ~isempty(d) && ~isempty(e), plot(ax,[k-.1 k+.1],[d.gap_vs_mpg_pct e.gap_vs_mpg_pct],'-','Color',[.6 .6 .6],'HandleVisibility','off'); end
end
plot(ax,nan,nan,'o','MarkerFaceColor',dcol,'MarkerEdgeColor',dcol,'DisplayName','BC-D (+data)');
plot(ax,nan,nan,'s','MarkerFaceColor',ecol,'MarkerEdgeColor',ecol,'DisplayName','BC-E (R1 data)');
r1=T(T.arm=="R1",:); yline(ax,r1.gap_vs_mpg_pct,'-','Color',r1col,'LineWidth',1.4,'DisplayName','R1 BC');
yline(ax,35,'--','Color',[.4 .4 .4],'DisplayName','+35% (clear improvement)');
yline(ax,10,':','Color',[.4 .4 .4],'DisplayName','+10% (close to teacher)');
xlim(ax,[.5 4.5]); xticks(ax,1:4); xticklabels(ax,{'s01 (R2)','s02','s03','s04'});
ylabel(ax,'mean per-scene gap to MPG / %'); legend(ax,'Location','northeast'); title(ax,'overall gap per seed');
ax=nexttile(tl,2); hold(ax,'on'); grid(ax,'on');
plot(ax,sp,row(r1,'gap_',spn),'-o','Color',r1col,'LineWidth',1.4,'DisplayName','R1 BC');
for k=1:4
    d=T(T.arm=="D" & T.seed_index==k,:); if isempty(d), continue; end
    plot(ax,sp,row(d,'gap_',spn),'-o','Color',shade(k),'LineWidth',1.4,'DisplayName',sprintf('BC-D s%02d',k));
end
yline(ax,0,'k:','HandleVisibility','off'); yline(ax,35,'--','Color',[.4 .4 .4],'HandleVisibility','off');
xlabel(ax,'speed / (m/s)'); ylabel(ax,'mean per-scene gap to MPG / %'); legend(ax,'Location','northwest'); title(ax,'gap by speed');
ax=nexttile(tl,3); hold(ax,'on'); grid(ax,'on');
m=T(T.arm=="MPG",:);
plot(ax,sp,row(m,'straight_',spn),'-o','Color',mpgCol,'LineWidth',1.6,'DisplayName','MPG');
plot(ax,sp,row(r1,'straight_',spn),'-o','Color',r1col,'LineWidth',1.4,'DisplayName','R1 BC');
for k=1:4
    d=T(T.arm=="D" & T.seed_index==k,:); if isempty(d), continue; end
    plot(ax,sp,row(d,'straight_',spn),'-o','Color',shade(k),'LineWidth',1.4,'DisplayName',sprintf('BC-D s%02d',k));
end
xlabel(ax,'speed / (m/s)'); ylabel(ax,'mean straight-window RMS / cm'); legend(ax,'Location','northwest'); title(ax,'straight window by speed');
ax=nexttile(tl,4); hold(ax,'on'); grid(ax,'on');
tags=[r1.tag; T.tag(T.arm=="D")]; vals=[r1.scene16_tail30_rms_cm; T.scene16_tail30_rms_cm(T.arm=="D")];
tags=[tags; "MPG"]; vals=[vals; m.scene16_tail30_rms_cm];
b=bar(ax,categorical(tags,tags),vals); b.FaceColor='flat';
b.CData=repmat(dcol,numel(tags),1); b.CData(1,:)=r1col; b.CData(end,:)=mpgCol;
ylabel(ax,'e_y RMS, last 30 s / cm'); title(ax,'C1 scene 16 (2.0 m/s omega): end-of-run oscillation indicator');
style(fig,tl); exportgraphics(fig,fullfile(figdir,'fig_r3_seeds.png'),'Resolution',110); close(fig);

fig=figure('Visible','off','Color','w','Position',[10 10 1600 1100]);
tl=tiledlayout(fig,4,2,'TileSpacing','compact','Padding','compact');
title(tl,'R3: truth lateral error per BC-D seed (left: C1 scene 1, 0.8 m/s; right: C1 scene 16, 2.0 m/s; shaded: curvature non-zero)');
for k=1:4
    if k==1, base=fullfile(R2,'roll_D'); else, base=fullfile(out,sprintf('roll_D_s%02d',k)); end
    for n=[1 16]
        ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
        mf=fullfile(C1,sprintf('mp5h_k0_s%02d',n),'series.csv'); f=fullfile(base,sprintf('c1_s%02d',n),'series.csv');
        first=true;
        for src={mf,f}
            if ~isfile(src{1}), continue; end
            S=readtable(src{1});
            if first
                yl=[-40 40]; on=abs(S.kappa_per_m)>1e-9;
                area(ax,S.t_s,yl(2)*on,'FaceColor',[.9 .9 .9],'EdgeColor','none','HandleVisibility','off');
                area(ax,S.t_s,yl(1)*on,'FaceColor',[.9 .9 .9],'EdgeColor','none','HandleVisibility','off'); first=false;
            end
            if strcmp(src{1},mf), plot(ax,S.t_s,100*S.ey_truth_m,'Color',mpgCol,'LineWidth',1.1,'DisplayName','MPG');
            else, plot(ax,S.t_s,100*S.ey_truth_m,'Color',dcol,'LineWidth',1.1,'DisplayName',sprintf('BC-D s%02d',k)); end
        end
        ylabel(ax,'e_y / cm'); title(ax,sprintf('BC-D s%02d, C1 scene %d',k,n)); legend(ax,'Location','eastoutside');
    end
end
xlabel(ax,'time / s'); style(fig,tl);
exportgraphics(fig,fullfile(figdir,'fig_r3_ey.png'),'Resolution',110); close(fig);
fprintf('FIGURES_FINISH\n');
end

function v=row(T,prefix,spn)
v=nan(1,numel(spn));
for i=1:numel(spn)
    name=[prefix spn{i}];
    if ismember(name,T.Properties.VariableNames), v(i)=double(T.(name)(1)); end
end
end

function style(fig,tl)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
for a=findall(fig,'Type','axes')', a.Title.Color=[.1 .1 .1]; end
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
end
