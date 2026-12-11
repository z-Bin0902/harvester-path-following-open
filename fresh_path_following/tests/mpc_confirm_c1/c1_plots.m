function c1_plots(root,res,out)
%C1_PLOTS Figures of the C1 confirmation from comparison.csv / criteria.json and case CSVs (analysis only).
root=char(root); res=char(res); figdir=fullfile(res,'figures'); if ~isfolder(figdir), mkdir(figdir); end %#ok<NASGU>
C=readtable(fullfile(res,'comparison.csv'),'TextType','string','VariableNamingRule','preserve');
K=jsondecode(fileread(fullfile(res,'criteria.json')));
levels=["K0","K1","K2","K3","K4"]; arms=["F","FG","MP5H","MPG"];
names=["Fixed-MPC","Fixed-MPC stiffened","MHE-MPC (MP5H)","MHE-MPC stiffened (MPG)"];
cc=[.55 .55 .55; .25 .25 .25; .55 .75 .9; .1 .35 .75];
low=C.speed_mps<1.5;
verdict="FREEZE"; if ~K.freeze, verdict="NO FREEZE"; end
% fig01: mean full-run RMS per level on the 16 new scenes.
fig=figure('Visible','off','Color','w','Position',[10 10 1300 560]);
ax=axes(fig); hold(ax,'on'); grid(ax,'on'); M=nan(5,4);
for l=1:5, for a=1:4, M(l,a)=100*mean(C.full_rmse_m(C.arm==arms(a) & C.level==levels(l))); end, end
b=bar(ax,M,'grouped'); for a=1:4, b(a).FaceColor=cc(a,:); b(a).DisplayName=names(a); end
set(ax,'XTick',1:5,'XTickLabel',levels); ylabel(ax,'RMS e_y / cm');
title(ax,sprintf('C1 new scenes: full-run truth e_y RMS, mean over 16 scenes (verdict: %s)',verdict));
legend(ax,'Location','northwest','FontSize',9);
save1(fig,figdir,'fig01_full_rmse.png');
% fig02: three aspects at 0.8 / 1.0 / 1.25 m/s.
fig=figure('Visible','off','Color','w','Position',[10 10 1800 520]);
tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,'C1 new scenes: error by aspect at 0.8, 1.0 and 1.25 m/s (truth e_y RMS per window, mean over 12 scenes)');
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
% fig03: per-scene change from stiffening on the 12 low-speed new scenes.
fig=figure('Visible','off','Color','w','Position',[10 10 1700 640]);
tl=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
title(tl,'C1 new scenes: per-scene full-run RMS change from stiffening, % (negative = better)');
scenes=unique(C.scene(low))'; pn=["left 120","right 60","S-bend","double \Omega"]; sp=[.8 1 1.25 2];
lbl=strings(1,numel(scenes)); for j=1:numel(scenes), n=scenes(j); lbl(j)=sprintf('%d %s %.4g',n,pn(ceil(n/4)),sp(mod(n-1,4)+1)); end
pairs=["MPG","MP5H";"FG","F"]; ttl=["MHE-MPC: MPG vs MP5H","Fixed-MPC: FG vs F"];
cm=[linspace(.1,1,64)' linspace(.45,1,64)' linspace(.85,1,64)'; linspace(1,.85,64)' linspace(1,.3,64)' linspace(1,.15,64)'];
for p=1:2
    ax=nexttile(tl); M=nan(5,numel(scenes));
    for l=1:5, for j=1:numel(scenes)
        x=C.full_rmse_m(C.arm==pairs(p,1) & C.level==levels(l) & C.scene==scenes(j));
        y=C.full_rmse_m(C.arm==pairs(p,2) & C.level==levels(l) & C.scene==scenes(j));
        if ~isempty(x) && ~isempty(y), M(l,j)=100*(x/y-1); end
    end, end
    imagesc(ax,M); colormap(ax,cm); clim(ax,[-25 25]); colorbar(ax);
    for l=1:5, for j=1:numel(scenes)
        text(ax,j,l,sprintf('%+.1f',M(l,j)),'HorizontalAlignment','center','FontSize',8);
    end, end
    set(ax,'YTick',1:5,'YTickLabel',levels,'XTick',1:numel(scenes),'XTickLabel',lbl,'XTickLabelRotation',35);
    title(ax,ttl(p));
end
save1(fig,figdir,'fig03_per_scene_change.png');
% fig04: MHE-MPC relative to Fixed-MPC per level, old scenes (M1) vs new scenes (C1).
fig=figure('Visible','off','Color','w','Position',[10 10 1300 560]);
ax=axes(fig); hold(ax,'on'); grid(ax,'on'); M=nan(5,4);
for l=1:5
    lv=char(levels(l));
    M(l,:)=[K.m1_reference.mp5h_vs_f_pct.(lv) K.m1_reference.mpg_vs_fg_pct.(lv) K.mp5h_vs_f_pct.(lv) K.mpg_vs_fg_pct.(lv)];
end
b=bar(ax,M,'grouped'); gc=[.75 .75 .75; .55 .75 .9; .45 .45 .45; .1 .35 .75];
dn=["old scenes, neither stiffened","old scenes, both stiffened","new scenes, neither stiffened","new scenes, both stiffened"];
for s=1:4, b(s).FaceColor=gc(s,:); b(s).DisplayName=dn(s); end
yline(ax,0,'k-','HandleVisibility','off');
set(ax,'XTick',1:5,'XTickLabel',levels); ylabel(ax,'MHE-MPC vs Fixed-MPC, full-run RMS change / %');
title(ax,'MHE-MPC relative to Fixed-MPC: old scenes (M1, 15) vs new scenes (C1, 16); negative = MHE better');
legend(ax,'Location','southwest','FontSize',9);
save1(fig,figdir,'fig04_mhe_gain_old_vs_new.png');
% fig05: double omega at K4, 1.25 m/s (all arms) and 2.0 m/s (rule: no stiffening).
fig=figure('Visible','off','Color','w','Position',[10 10 1700 760]);
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(tl,'C1 new double \Omega (R 5.8 m), K4: truth e_y and steering command');
for n=[15 16]
    for p=1:2
        ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); S0=[];
        for a=1:4
            f=fullfile(res,'matrix',sprintf('%s_k4_s%02d',lower(arms(a)),n),'series.csv');
            if isfile(f)
                S=readtable(f); if isempty(S0), S0=S; end
                y=100*S.ey_truth_m; if p==2, y=rad2deg(S.delta_cmd_rad); end
                plot(ax,S.time_from_score_start_s,y,'-','Color',cc(a,:),'LineWidth',1.2,'DisplayName',names(a));
            end
        end
        lab=["e_y / cm","steering command / deg"]; ylabel(ax,lab(p)); xlabel(ax,'t / s');
        title(ax,sprintf('scene %d, double \\Omega, %.4g m/s',n,sp(mod(n-1,4)+1)));
        if n==15 && p==1, legend(ax,'Location','northeast','FontSize',8); end
    end
end
save1(fig,figdir,'fig05_omega_traces.png');
fid=fopen(fullfile(out,'plots_done.txt'),'w'); fprintf(fid,'5 figures'); fclose(fid);
end

function save1(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
t=findall(fig,'Type','tiledlayout'); for i=1:numel(t), t(i).Title.Color=[.1 .1 .1]; t(i).Title.FontWeight='bold'; end
exportgraphics(fig,fullfile(figdir,name),'Resolution',130); close(fig);
end
