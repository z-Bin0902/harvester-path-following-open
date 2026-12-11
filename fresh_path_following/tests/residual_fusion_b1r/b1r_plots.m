function b1r_plots(pilotDir,figdir)
%B1R_PLOTS Figures of the B1R pilot from its saved CSV/JSON files (analysis only).
pilotDir=char(pilotDir); figdir=char(figdir); if ~isfolder(figdir), mkdir(figdir); end
opts={'TextType','string','VariableNamingRule','preserve'};
E=readtable(fullfile(pilotDir,'episodes.csv'),opts{:});
S=jsondecode(fileread(fullfile(pilotDir,'summary.json')));
fig=figure('Visible','off','Color','w','Position',[10 10 1700 480]);
tl=tiledlayout(fig,1,4,'TileSpacing','compact','Padding','compact');
title(tl,"B1R residual pilot on the stage-4 MP stack: training");
ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); lv=["K0","K3","K4"]; col=lines(3);
for i=1:3, q=E(E.level==lv(i),:); plot(ax,q.episode,q.episode_return./max(q.transitions,1),'o-','Color',col(i,:),'DisplayName',lv(i)); end
start=E.episode(find(E.actor_updates>0,1)); if ~isempty(start), xline(ax,start,'k--','actor updates start','HandleVisibility','off'); end
xlabel(ax,'episode'); ylabel(ax,'mean reward per step'); legend(ax,'Location','best'); title(ax,'episode reward');
ax=nexttile(tl); grid(ax,'on'); hold(ax,'on');
yyaxis(ax,'left'); plot(ax,E.episode,E.critic_loss,'-'); ylabel(ax,'critic loss');
yyaxis(ax,'right'); plot(ax,E.episode,E.actor_loss,'-'); ylabel(ax,'actor loss (-\lambdaQ + a^2)'); xlabel(ax,'episode'); title(ax,'losses');
ax=nexttile(tl); grid(ax,'on'); hold(ax,'on');
yyaxis(ax,'left'); plot(ax,E.episode,E.residual_rms_deg,'-'); ylabel(ax,'applied residual RMS / deg'); ylim(ax,[0 1.05]);
yyaxis(ax,'right'); plot(ax,E.episode,E.max_abs_actor,'-'); ylabel(ax,'max |actor output|'); ylim(ax,[0 1.05]);
xlabel(ax,'episode'); title(ax,'policy output (incl. exploration)');
ax=nexttile(tl); grid(ax,'on'); hold(ax,'on');
yline(ax,100*S.selection.zero_score_m,'r-','zero residual (= MP)','LineWidth',1.5);
vf=fullfile(pilotDir,'validation.csv');
if isfile(vf)
    V=readtable(vf,opts{:}); ok=isfinite(V.score);
    plot(ax,V.episode(ok),100*V.score(ok),'bo-','DisplayName','checkpoint');
    if any(~ok), plot(ax,V.episode(~ok),100*min(V.score(ok))*ones(nnz(~ok),1),'kx'); end
end
xlabel(ax,'episode'); ylabel(ax,'validation controller e_y RMS / cm'); title(ax,"selection: "+string(S.selection.selected));
save1(fig,figdir,'fig01_training.png');
tf=fullfile(pilotDir,'test.csv'); if ~isfile(tf), return; end
T=readtable(tf,opts{:}); if height(T)==0, return; end
fig=figure('Visible','off','Color','w','Position',[10 10 1700 520]);
tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,["B1R test on held-out scenes: truth e_y full-run RMS (stage-4 metric)";"tested actor: "+string(S.test.actor)]);
names=["Fixed-MPC (stage 4)","MHE+ID = MP (stage 4)","MP + RL residual"]; cc=[.3 .3 .3; .85 .2 .15; .1 .35 .75];
labels=["","straight 1.25","","","","","right 0.8","right 1.25","right 2.0","","","","","","S-bend 2.0"];
for l=["K0","K3","K4"]
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); q=T(T.level==l,:);
    if height(q)==0, title(ax,l+" (not run)"); continue; end
    M=100*[q.f_full_rmse_m,q.mp_full_rmse_m,q.fr_full_rmse_m];
    b=bar(ax,M,'grouped'); for a=1:3, b(a).FaceColor=cc(a,:); b(a).DisplayName=names(a); end
    set(ax,'XTick',1:height(q),'XTickLabel',labels(q.scene)); ylabel(ax,'RMS e_y / cm');
    title(ax,sprintf('%s: RL residual vs MP %+.1f%%',l,100*mean(q.fr_vs_mp)));
    if l=="K0", legend(ax,'Location','northwest','FontSize',8); end
end
save1(fig,figdir,'fig02_test.png');
end

function save1(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
t=findall(fig,'Type','tiledlayout'); for i=1:numel(t), t(i).Title.Color=[.1 .1 .1]; t(i).Title.FontWeight='bold'; end
exportgraphics(fig,fullfile(figdir,name),'Resolution',130); close(fig);
end
