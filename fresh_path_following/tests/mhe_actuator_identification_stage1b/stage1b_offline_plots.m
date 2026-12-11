function stage1b_offline_plots(res)
%STAGE1B_OFFLINE_PLOTS T1 figure from saved files (analysis only, no simulation).
% Inputs in res: offline_attempt_*/offline_summary.json, rate_diagnosis.csv/json.
res=char(res); figdir=fullfile(res,'figures'); if ~isfolder(figdir), mkdir(figdir); end
off=dir(fullfile(res,'offline_attempt_*','offline_summary.json'));
O=jsondecode(fileread(fullfile(off(end).folder,off(end).name)));
T=readtable(fullfile(res,'rate_diagnosis.csv'),'TextType','string');
R=jsondecode(fileread(fullfile(res,'rate_diagnosis.json')));
speeds=[.8 1.25 2.0]; sc=[.85 .35 .10; .55 .25 .70; .15 .35 .80];
fig=figure('Visible','off','Color','w','Position',[10 10 1500 950]);
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(tl,"Stage 1b T1: offline identifier replay on 183 records (accepted estimates at the stage-1 gate, 2 deg)");
x={'range_deg','rate_rms_deg_s'}; xl=["window command range / deg","window command-rate RMS / deg/s"];
for p=1:2
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    patch(ax,[min(T.(x{p})) max(T.(x{p})) max(T.(x{p})) min(T.(x{p}))],O.band.zeta([1 1 2 2]).',[.85 .93 .85], ...
        'EdgeColor','none','FaceAlpha',.6,'DisplayName','band B (\zeta)');
    for v=1:3
        q=T(abs(T.speed_mps-speeds(v))<1e-9,:);
        scatter(ax,q.(x{p}),q.zeta,8,sc(v,:),'filled','MarkerFaceAlpha',.35,'DisplayName',sprintf('%g m/s',speeds(v)));
    end
    set(ax,'XScale','log'); ylim(ax,[.2 1.02]); xlabel(ax,xl(p)); ylabel(ax,'\zeta estimate');
    title(ax,"\zeta vs "+extractBefore(xl(p)," /"));
    legend(ax,'Location','northeast','FontSize',8);
end
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
G=[O.gates.gate_deg]; b=bar(ax,G,[[O.gates.cond1_out_of_band];[O.gates.cond23_out_of_band]]','grouped');
b(1).FaceColor=sc(3,:); b(2).FaceColor=sc(1,:);
legend(ax,["condition 1 (selection)","conditions 2-3 (validation)"],'Location','northeast','FontSize',8);
xlabel(ax,'range gate / deg (actual replay)'); ylabel(ax,'accepted estimates outside band B');
title(ax,'Range gate never reaches zero (rule: zero needed)');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
rs=R.range_sweep; ts=R.rate_sweep;
f=@(s)100*arrayfun(@(e)nanIfEmpty(e.cond1.out_of_band_fraction),s);
k=@(s)100*arrayfun(@(e)e.cond1.kept_fraction,s);
plot(ax,k(rs),f(rs),'o-','Color',sc(1,:),'LineWidth',1.5,'DisplayName','range threshold 2-20 deg');
plot(ax,k(ts),f(ts),'s-','Color',sc(3,:),'LineWidth',1.5,'DisplayName','rate-RMS threshold 1-8 deg/s');
ylabel(ax,'out-of-band share of kept estimates / %');
xlabel(ax,'share of estimates kept / % (condition 1)'); set(ax,'XDir','reverse');
title(ax,'Post-hoc filter: rate separates, range does not');
legend(ax,'Location','northwest','FontSize',8);
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]);
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
exportgraphics(fig,fullfile(figdir,'fig01_offline_gate_diagnosis.png'),'Resolution',130); close(fig);
fprintf('FIGURE written %s\n',figdir);
end

function v=nanIfEmpty(x)
if isempty(x), v=NaN; else, v=x; end
end
