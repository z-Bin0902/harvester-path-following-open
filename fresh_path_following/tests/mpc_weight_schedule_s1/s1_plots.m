function s1_plots(root,res,out)
%S1_PLOTS Figures of the RL-S stage S1 sweep from comparison.csv / criteria.json and case CSVs (analysis only).
root=char(root); res=char(res); figdir=fullfile(res,'figures'); if ~isfolder(figdir), mkdir(figdir); end
C=readtable(fullfile(res,'comparison.csv'),'TextType','string','VariableNamingRule','preserve');
K=jsondecode(fileread(fullfile(res,'criteria.json')));
levels=["K0","K4"]; settings=["G1","C05","C2","B2"]; speeds=[.8 1.25 2];
names=["MP5H (g = 1)","constant g = 0.5","constant g = 2","bend-triggered g = 2"];
cc=[.1 .35 .75; .55 .75 .9; .85 .35 .15; .95 .65 .1];
pathNames=["straight","left bend","right bend","double \Omega","S-bend"];
% fig01: full-run RMS by speed, K0 and K4.
fig=figure('Visible','off','Color','w','Position',[10 10 1500 520]);
tl=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
title(tl,sprintf('RL-S S1: full-run truth e_y RMS (per-scene best vs MP5H: K0 %+.1f%%, K4 %+.1f%%)', ...
    K.oracle_per_level.K0.change_pct,K.oracle_per_level.K4.change_pct));
for l=1:2
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); M=nan(3,4);
    for i=1:3, for s=1:4
        q=C(C.setting==settings(s) & C.level==levels(l) & abs(C.speed_mps-speeds(i))<1e-9,:); M(i,s)=100*mean(q.full_rmse_m);
    end, end
    b=bar(ax,M,'grouped'); for s=1:4, b(s).FaceColor=cc(s,:); b(s).DisplayName=names(s); end
    set(ax,'XTick',1:3,'XTickLabel',compose('%.4g m/s',speeds)); ylabel(ax,'RMS e_y / cm'); title(ax,levels(l)+" (mean over 5 scenes)");
    if l==1, legend(ax,'Location','northwest','FontSize',8); end
end
save1(fig,figdir,'fig01_full_rmse.png');
% fig02: three-aspect windows.
fig=figure('Visible','off','Color','w','Position',[10 10 1700 820]);
tl=tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
title(tl,'RL-S S1: error by aspect (truth e_y RMS per window, mean over scenes)');
wins=["initial","straight","bend"]; wl=["initial convergence (t<6 s)","steady straight","bends incl. 6 s exit"];
for row=1:2
    for w=1:3
        ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); M=nan(2,4);
        for l=1:2, for s=1:4
            q=C(C.setting==settings(s) & C.level==levels(l),:);
            if row==1, q=q(q.speed_mps<1.5,:); else, q=q(q.speed_mps>1.5,:); end
            M(l,s)=100*mean(q.(wins(w)+"_rms_m"),'omitnan');
        end, end
        b=bar(ax,M,'grouped'); for s=1:4, b(s).FaceColor=cc(s,:); b(s).DisplayName=names(s); end
        sfx="0.8 and 1.25 m/s"; if row==2, sfx="2.0 m/s"; end
        set(ax,'XTick',1:2,'XTickLabel',levels); ylabel(ax,'RMS e_y / cm'); title(ax,wl(w)+" — "+sfx);
        if row==1 && w==1, legend(ax,'Location','southeast','FontSize',8); end
    end
end
save1(fig,figdir,'fig02_aspects.png');
% fig03: per-scene full-RMS change relative to MP5H.
fig=figure('Visible','off','Color','w','Position',[10 10 1600 820]);
tl=tiledlayout(fig,2,1,'TileSpacing','compact','Padding','compact');
title(tl,'RL-S S1: per-scene full-run RMS change relative to MP5H (negative = better)');
lbl=strings(1,15); for n=1:15, lbl(n)=sprintf('%d %s %.4g',n,pathNames(ceil(n/3)),speeds(mod(n-1,3)+1)); end
for l=1:2
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); M=nan(15,3);
    for n=1:15
        g1=C.full_rmse_m(C.setting=="G1" & C.level==levels(l) & C.scene==n);
        for s=2:4
            v=C.full_rmse_m(C.setting==settings(s) & C.level==levels(l) & C.scene==n);
            if ~isempty(v) && ~isempty(g1), M(n,s-1)=100*(v/g1-1); end
        end
    end
    b=bar(ax,M,'grouped'); for s=1:3, b(s).FaceColor=cc(s+1,:); b(s).DisplayName=names(s+1); end
    yline(ax,0,'k-','HandleVisibility','off'); ylabel(ax,'change / %'); title(ax,levels(l));
    set(ax,'XTick',1:15,'XTickLabel',lbl,'XTickLabelRotation',30);
    if l==1, legend(ax,'Location','northwest','FontSize',8); end
end
save1(fig,figdir,'fig03_per_scene.png');
% fig04: truth e_y and steering command at K4, left bend 1.25 m/s (largest gain) and double Omega 2.0 m/s (only loss).
s5=fullfile(root,'results','mhe_actuator_stage5h_20261026','matrix'); sw=fullfile(res,'sweep');
src={fullfile(s5,'mp5h_k4_s%02d'),fullfile(sw,'c05_k4_s%02d'),fullfile(sw,'c2_k4_s%02d'),fullfile(sw,'b2_k4_s%02d')};
fig=figure('Visible','off','Color','w','Position',[10 10 1700 760]);
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(tl,'RL-S S1: truth e_y and steering command, K4 (combined mismatch)');
for n=[5 12]
    for p=1:2
        ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); S0=[];
        for s=1:4
            f=fullfile(sprintf(src{s},n),'series.csv');
            if isfile(f)
                S=readtable(f); if isempty(S0), S0=S; end
                y=100*S.ey_truth_m; if p==2, y=rad2deg(S.delta_cmd_rad); end
                plot(ax,S.time_from_score_start_s,y,'-','Color',cc(s,:),'LineWidth',1.3,'DisplayName',names(s));
            end
        end
        if ~isempty(S0), on=find(abs(S0.kappa_per_m)>1e-9); t=S0.time_from_score_start_s;
            if ~isempty(on), xline(ax,t(on(1)),'k:','HandleVisibility','off'); xline(ax,t(on(end)),'k:','HandleVisibility','off'); end
        end
        lab=["e_y / cm","steering command / deg"]; ylabel(ax,lab(p)); xlabel(ax,'t / s');
        title(ax,sprintf('scene %d, %s, %.4g m/s',n,pathNames(ceil(n/3)),speeds(mod(n-1,3)+1)));
        if n==5 && p==1, legend(ax,'Location','northeast','FontSize',8); end
    end
end
save1(fig,figdir,'fig04_traces.png');
fid=fopen(fullfile(out,'plots_done.txt'),'w'); fprintf(fid,'4 figures'); fclose(fid);
end

function save1(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
t=findall(fig,'Type','tiledlayout'); for i=1:numel(t), t(i).Title.Color=[.1 .1 .1]; t(i).Title.FontWeight='bold'; end
exportgraphics(fig,fullfile(figdir,name),'Resolution',130); close(fig);
end
