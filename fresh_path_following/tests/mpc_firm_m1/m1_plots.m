function m1_plots(root,res,out)
%M1_PLOTS Figures of the M1 package from comparison.csv / criteria.json (analysis only).
root=char(root); res=char(res); figdir=fullfile(res,'figures'); if ~isfolder(figdir), mkdir(figdir); end %#ok<NASGU>
C=readtable(fullfile(res,'comparison.csv'),'TextType','string','VariableNamingRule','preserve');
K=jsondecode(fileread(fullfile(res,'criteria.json')));
levels=["K0","K1","K2","K3","K4"]; arms=["F","FG","MP5H","MPG"];
names=["Fixed-MPC","Fixed-MPC stiffened","MHE-MPC (MP5H)","MHE-MPC stiffened (MPG)"];
cc=[.55 .55 .55; .25 .25 .25; .55 .75 .9; .1 .35 .75];
low=C.speed_mps<1.5;
% fig01: mean full-run RMS per level.
fig=figure('Visible','off','Color','w','Position',[10 10 1300 560]);
ax=axes(fig); hold(ax,'on'); grid(ax,'on'); M=nan(5,4);
for l=1:5, for a=1:4, M(l,a)=100*mean(C.full_rmse_m(C.arm==arms(a) & C.level==levels(l))); end, end
b=bar(ax,M,'grouped'); for a=1:4, b(a).FaceColor=cc(a,:); b(a).DisplayName=names(a); end
set(ax,'XTick',1:5,'XTickLabel',levels); ylabel(ax,'RMS e_y / cm');
verdict="adopted"; if ~K.adopt_mpg, verdict="not adopted"; end
title(ax,sprintf('M1: full-run truth e_y RMS, mean over 15 scenes (stiffening at 0.8/1.25 m/s only; MPG %s)',verdict));
legend(ax,'Location','northwest','FontSize',9);
save1(fig,figdir,'fig01_full_rmse.png');
% fig02: three aspects at 0.8 / 1.25 m/s (2.0 m/s is unchanged by construction).
fig=figure('Visible','off','Color','w','Position',[10 10 1800 520]);
tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,'M1: error by aspect at 0.8 and 1.25 m/s (truth e_y RMS per window, mean over 10 scenes)');
wins=["initial","straight","bend"]; wl=["initial convergence (t<6 s)","steady straight","bends incl. 6 s exit"];
for w=1:3
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); M=nan(5,4);
    for l=1:5, for a=1:4
        M(l,a)=100*mean(C.(wins(w)+"_rms_m")(C.arm==arms(a) & C.level==levels(l) & low),'omitnan');
    end, end
    b=bar(ax,M,'grouped'); for a=1:4, b(a).FaceColor=cc(a,:); b(a).DisplayName=names(a); end
    set(ax,'XTick',1:5,'XTickLabel',levels); ylabel(ax,'RMS e_y / cm'); title(ax,wl(w));
    if w==2, legend(ax,'Location','northwest','FontSize',8); end
end
save1(fig,figdir,'fig02_aspects_low_speed.png');
% fig03: per-scene change of the stiffened arms at 0.8 / 1.25 m/s.
fig=figure('Visible','off','Color','w','Position',[10 10 1600 640]);
tl=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
title(tl,'M1: per-scene full-run RMS change from stiffening, % (negative = better)');
scenes=unique(C.scene(low))'; pathNames=["straight","left","right","double \Omega","S-bend"]; sp=[.8 1.25 2];
lbl=strings(1,numel(scenes)); for j=1:numel(scenes), n=scenes(j); lbl(j)=sprintf('%d %s %.4g',n,pathNames(ceil(n/3)),sp(mod(n-1,3)+1)); end
pairs=["MPG","MP5H";"FG","F"]; ttl=["MHE-MPC: MPG vs MP5H","Fixed-MPC: FG vs F"];
cm=[linspace(.1,1,64)' linspace(.45,1,64)' linspace(.85,1,64)'; linspace(1,.85,64)' linspace(1,.3,64)' linspace(1,.15,64)'];
for p=1:2
    ax=nexttile(tl); M=nan(5,numel(scenes));
    for l=1:5, for j=1:numel(scenes)
        x=C.full_rmse_m(C.arm==pairs(p,1) & C.level==levels(l) & C.scene==scenes(j));
        y=C.full_rmse_m(C.arm==pairs(p,2) & C.level==levels(l) & C.scene==scenes(j));
        M(l,j)=100*(x/y-1);
    end, end
    imagesc(ax,M); colormap(ax,cm); clim(ax,[-25 25]); colorbar(ax);
    for l=1:5, for j=1:numel(scenes)
        text(ax,j,l,sprintf('%+.1f',M(l,j)),'HorizontalAlignment','center','FontSize',8);
    end, end
    set(ax,'YTick',1:5,'YTickLabel',levels,'XTick',1:numel(scenes),'XTickLabel',lbl,'XTickLabelRotation',35);
    title(ax,ttl(p));
end
save1(fig,figdir,'fig03_per_scene_change.png');
% fig04: MHE-MPC gain over Fixed-MPC per level.
fig=figure('Visible','off','Color','w','Position',[10 10 1300 560]);
ax=axes(fig); hold(ax,'on'); grid(ax,'on'); M=nan(5,3);
for l=1:5
    lv=char(levels(l));
    M(l,:)=[K.mp5h_vs_f_pct.(lv) K.mpg_vs_fg_pct.(lv) K.mpg_vs_stronger_fixed_pct.(lv)];
end
b=bar(ax,M,'grouped'); gc=[.6 .6 .6; .1 .35 .75; .85 .35 .15];
dn=["neither stiffened (MP5H vs F)","both stiffened (MPG vs FG)","MPG vs the stronger Fixed arm"];
for s=1:3, b(s).FaceColor=gc(s,:); b(s).DisplayName=dn(s); end
yline(ax,0,'k-','HandleVisibility','off');
set(ax,'XTick',1:5,'XTickLabel',levels); ylabel(ax,'full-run RMS change vs Fixed-MPC / %');
title(ax,'M1: MHE-MPC relative to Fixed-MPC (mean of per-scene ratios, 15 scenes; negative = MHE better)');
legend(ax,'Location','southwest','FontSize',9);
save1(fig,figdir,'fig04_mhe_gain.png');
fid=fopen(fullfile(out,'plots_done.txt'),'w'); fprintf(fid,'4 figures'); fclose(fid);
end

function save1(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
t=findall(fig,'Type','tiledlayout'); for i=1:numel(t), t(i).Title.Color=[.1 .1 .1]; t(i).Title.FontWeight='bold'; end
exportgraphics(fig,fullfile(figdir,name),'Resolution',130); close(fig);
end
