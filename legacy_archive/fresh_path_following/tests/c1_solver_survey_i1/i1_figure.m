function i1_figure(out)
%I1_FIGURE Largest steering-equation residual of every C1 run, by arm (docs/C1_SOLVER_SURVEY_I1_PROTOCOL.md).
out=char(out); T=readtable(fullfile(out,'survey','survey.csv'),'TextType','string');
arm=extractBefore(T.name,'_'); arms=["f","fg","mp5h","mpg"]; lab=["F","FG","MP5H","MPG"];
col={[.45 .45 .45],[.6 .6 .6],[.85 .2 .15],[.1 .35 .75]};
fig=figure('Visible','off','Color','w','Position',[10 10 1100 520]); ax=axes(fig); hold(ax,'on'); grid(ax,'on');
for i=1:4
    m=arm==arms(i); x=i+0.25*(rand(sum(m),1)-0.5);
    scatter(ax,x,max(T.resid_max_degps2(m),1e-3),18,col{i},'filled','DisplayName',lab(i));
end
yline(ax,50,'--','Color',[.2 .2 .2],'DisplayName','50 deg/s^2 threshold');
k=find(T.substantive_excursions>0);
for j=k(:).', text(ax,find(arms==arm(j))+0.1,T.resid_max_degps2(j),"  "+T.name(j),'FontSize',9); end
set(ax,'YScale','log','XTick',1:4,'XTickLabel',lab); xlim(ax,[0.5 4.5]);
ylabel(ax,'largest steering-equation residual / (deg/s^2)');
title(ax,'I1: Plant steering-equation residual in all 280 C1 runs (original solver ode15s, MaxStep 0.01 s)');
legend(ax,'Location','northwest');
set(ax,'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25); ax.Title.Color=[.1 .1 .1];
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
exportgraphics(fig,fullfile(figdir,'fig01_survey.png'),'Resolution',130); close(fig);
fprintf('FIGURE_FINISH\n');
end
