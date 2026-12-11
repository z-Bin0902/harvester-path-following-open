function b1_plots(pilotDir,figdir)
%B1_PLOTS Figures of the B1 pilot from its saved CSV files (analysis only).
pilotDir=char(pilotDir); figdir=char(figdir); if ~isfolder(figdir), mkdir(figdir); end
E=readtable(fullfile(pilotDir,'episodes.csv'),'TextType','string','VariableNamingRule','preserve');
V=readtable(fullfile(pilotDir,'evaluation.csv'),'TextType','string');
fig=figure('Visible','off','Color','w','Position',[10 10 1500 520]);
tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,"B1 residual TD3 pilot: training");
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); lv=unique(E.level); col=lines(numel(lv));
for i=1:numel(lv), q=E(E.level==lv(i),:); plot(ax,q.episode,q.('return')./max(q.transitions,1),'o-','Color',col(i,:),'DisplayName',lv(i)); end
xlabel(ax,'episode'); ylabel(ax,'mean reward per step'); legend(ax,'Location','best'); title(ax,'episode reward');
ax=nexttile(tl); grid(ax,'on'); hold(ax,'on');
yyaxis(ax,'left'); plot(ax,E.episode,E.critic_loss,'-'); ylabel(ax,'critic loss');
yyaxis(ax,'right'); plot(ax,E.episode,E.actor_loss,'-'); ylabel(ax,'actor loss (-Q)'); xlabel(ax,'episode'); title(ax,'losses');
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
plot(ax,E.episode,E.max_abs_actor,'k-'); plot(ax,E.episode,double(E.failure),'rx');
xlabel(ax,'episode'); ylabel(ax,'max |actor output| / failure'); title(ax,'policy output and failures');
save1(fig,figdir,'fig01_training.png');
levels=["K0","K3","K4"]; arms=["STAGE4_F","STAGE4_MP","FR0","FR"];
names=["Fixed-MPC (stage 4)","MHE+ID (stage 4)","fusion base, zero residual","fusion + trained residual"];
cc=[.3 .3 .3; .85 .2 .15; .55 .7 .9; .1 .35 .75];
fig=figure('Visible','off','Color','w','Position',[10 10 1600 520]);
tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,["B1 evaluation on held-out scenes: controller-log e_y RMS (protocol metric, not truth)"; ...
    "stage-4 bars recomputed on the same column; stage-4 report uses truth e_y and ranks F/MP differently"]);
for l=1:3
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); sc=unique(V.scene(V.level==levels(l))).';
    M=nan(numel(sc),4);
    for i=1:numel(sc), for a=1:4
        q=V(V.level==levels(l) & V.scene==sc(i) & V.arm==arms(a),:); if height(q)==1, M(i,a)=100*q.rms_ey_m; end
    end, end
    if isempty(sc), continue; end
    b=bar(ax,M,'grouped'); for a=1:4, b(a).FaceColor=cc(a,:); b(a).DisplayName=names(a); end
    labels=["","straight 1.25","","","","","","right 1.25","right 2.0","","","","","","S-bend 2.0"];
    set(ax,'XTick',1:numel(sc),'XTickLabel',labels(sc)); ylabel(ax,'RMS e_y / cm'); title(ax,levels(l));
    if l==1, legend(ax,'Location','northwest','FontSize',8); end
end
save1(fig,figdir,'fig02_evaluation.png');
end

function save1(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
t=findall(fig,'Type','tiledlayout'); for i=1:numel(t), t(i).Title.Color=[.1 .1 .1]; t(i).Title.FontWeight='bold'; end
exportgraphics(fig,fullfile(figdir,name),'Resolution',130); close(fig);
end
