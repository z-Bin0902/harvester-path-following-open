function rlu_plots(root,res,out)
%RLU_PLOTS Figures of the RL-U comparison from comparison.csv / summary.json and case CSVs (analysis only).
root=char(root); res=char(res); figdir=fullfile(res,'figures'); if ~isfolder(figdir), mkdir(figdir); end
C=readtable(fullfile(res,'comparison.csv'),'TextType','string','VariableNamingRule','preserve');
levels=["K0","K1","K2","K3","K4"]; arms=["F","MP","MP5H"]; speeds=[.8 1.25 2];
names=["Fixed-MPC (stage 4)","MHE+ID, stage-4 gate","MHE+ID, burst\_hybrid (stage 5H)"];
cc=[.3 .3 .3; .85 .2 .15; .1 .35 .75]; crl=[.95 .55 .1]; rlName="frozen RL (same at every K)";
pathNames=["straight","left bend","right bend","double \Omega","S-bend"];
RL=C(C.arm=="RL",:);
% fig01: full-run RMS by speed; RL drawn as a level-independent line.
fig=figure('Visible','off','Color','w','Position',[10 10 1700 500]);
tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,'RL-U: full-run truth e_y RMS on the unified platform (mean over 5 scenes per speed)');
for i=1:3
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); M=nan(5,3);
    for l=1:5, for a=1:3
        q=C(C.arm==arms(a) & C.level==levels(l) & abs(C.speed_mps-speeds(i))<1e-9,:); M(l,a)=100*mean(q.full_rmse_m);
    end, end
    b=bar(ax,M,'grouped'); for a=1:3, b(a).FaceColor=cc(a,:); b(a).DisplayName=names(a); end
    v=100*mean(RL.full_rmse_m(abs(RL.speed_mps-speeds(i))<1e-9));
    yline(ax,v,'-','Color',crl,'LineWidth',2.2,'DisplayName',rlName);
    ylim(ax,[0 max([M(:);v])*1.15]);
    set(ax,'XTick',1:5,'XTickLabel',levels); ylabel(ax,'RMS e_y / cm'); title(ax,sprintf('%.4g m/s',speeds(i)));
    if i==1, legend(ax,'Location','northwest','FontSize',8); end
end
save1(fig,figdir,'fig01_full_rmse.png');
% fig02: three-aspect windows, low speed and 2.0 m/s.
fig=figure('Visible','off','Color','w','Position',[10 10 1700 820]);
tl=tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
title(tl,'RL-U: error by aspect (truth e_y RMS per window, mean over scenes)');
wins=["initial","straight","bend"]; wl=["initial convergence (t<6 s)","steady straight","bends incl. 6 s exit"];
for row=1:2
    for w=1:3
        ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); M=nan(5,3);
        sel=@(T)T(T.speed_mps<1.5,:); sfx="0.8 and 1.25 m/s";
        if row==2, sel=@(T)T(T.speed_mps>1.5,:); sfx="2.0 m/s"; end
        for l=1:5, for a=1:3
            q=sel(C(C.arm==arms(a) & C.level==levels(l),:)); M(l,a)=100*mean(q.(wins(w)+"_rms_m"),'omitnan');
        end, end
        b=bar(ax,M,'grouped'); for a=1:3, b(a).FaceColor=cc(a,:); b(a).DisplayName=names(a); end
        q=sel(RL); v=100*mean(q.(wins(w)+"_rms_m"),'omitnan');
        yline(ax,v,'-','Color',crl,'LineWidth',2.2,'DisplayName',rlName);
        ylim(ax,[0 max([M(:);v])*1.15]);
        set(ax,'XTick',1:5,'XTickLabel',levels); ylabel(ax,'RMS e_y / cm'); title(ax,wl(w)+" — "+sfx);
        if row==1 && w==1, legend(ax,'Location','southeast','FontSize',8); end
    end
end
save1(fig,figdir,'fig02_aspects.png');
% fig03: truth e_y and steering command, left bend 0.8 / 2.0 m/s and double-Omega 2.0 m/s.
s4=fullfile(root,'results','mhe_actuator_stage4_20261025','matrix'); s5=fullfile(root,'results','mhe_actuator_stage5h_20261026','matrix');
tr={fullfile(res,'matrix','rl_s%02d'),crl,'-',rlName; fullfile(s4,'f_k0_s%02d'),cc(1,:),'-','Fixed-MPC, K0'; ...
    fullfile(s5,'mp5h_k0_s%02d'),cc(3,:),'-','MHE+ID 5H, K0 (matched)'; fullfile(s5,'mp5h_k4_s%02d'),cc(3,:),'--','MHE+ID 5H, K4 (combined mismatch)'};
fig=figure('Visible','off','Color','w','Position',[10 10 1700 1050]);
tl=tiledlayout(fig,3,2,'TileSpacing','compact','Padding','compact');
title(tl,'RL-U: truth e_y and steering command');
for n=[4 6 12]
    for p=1:2
        ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); S0=[];
        for a=1:size(tr,1)
            f=fullfile(sprintf(tr{a,1},n),'series.csv');
            if isfile(f)
                S=readtable(f); if isempty(S0), S0=S; end
                y=100*S.ey_truth_m; if p==2, y=rad2deg(S.delta_cmd_rad); end
                plot(ax,S.time_from_score_start_s,y,tr{a,3},'Color',tr{a,2},'LineWidth',1.3,'DisplayName',tr{a,4});
            end
        end
        if ~isempty(S0), on=find(abs(S0.kappa_per_m)>1e-9); t=S0.time_from_score_start_s;
            if ~isempty(on), xline(ax,t(on(1)),'k:','HandleVisibility','off'); xline(ax,t(on(end)),'k:','HandleVisibility','off'); end
        end
        lab=["e_y / cm","steering command / deg"]; ylabel(ax,lab(p)); xlabel(ax,'t / s');
        title(ax,sprintf('scene %d, %s, %.4g m/s',n,pathNames(ceil(n/3)),speeds(mod(n-1,3)+1)));
        if n==4 && p==1, legend(ax,'Location','northeast','FontSize',8); end
    end
end
save1(fig,figdir,'fig03_traces.png');
% fig04: per-scene full-RMS change of RL relative to MP5H at K0 and K4.
fig=figure('Visible','off','Color','w','Position',[10 10 1500 520]);
ax=axes(fig); hold(ax,'on'); grid(ax,'on'); M=nan(15,2); lv=["K0","K4"];
for n=1:15
    r=RL.full_rmse_m(RL.scene==n);
    for j=1:2, q=C(C.arm=="MP5H" & C.level==lv(j) & C.scene==n,:); M(n,j)=100*(r/q.full_rmse_m-1); end
end
b=bar(ax,M,'grouped'); b(1).FaceColor=[.45 .6 .85]; b(2).FaceColor=[.1 .25 .55];
b(1).DisplayName='RL vs MHE+ID 5H at K0 (matched)'; b(2).DisplayName='RL vs MHE+ID 5H at K4 (combined mismatch)';
yline(ax,0,'k-','HandleVisibility','off');
lbl=strings(1,15); for n=1:15, lbl(n)=sprintf('%d %s %.4g',n,pathNames(ceil(n/3)),speeds(mod(n-1,3)+1)); end
set(ax,'XTick',1:15,'XTickLabel',lbl,'XTickLabelRotation',35); ylabel(ax,'RL full-run RMS change / %');
title(ax,'RL-U: frozen RL relative to MHE+ID 5H per scene (negative = RL better)'); legend(ax,'Location','northwest','FontSize',8);
save1(fig,figdir,'fig04_per_scene.png');
fid=fopen(fullfile(out,'plots_done.txt'),'w'); fprintf(fid,'4 figures'); fclose(fid);
end

function save1(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
t=findall(fig,'Type','tiledlayout'); for i=1:numel(t), t(i).Title.Color=[.1 .1 .1]; t(i).Title.FontWeight='bold'; end
exportgraphics(fig,fullfile(figdir,name),'Resolution',130); close(fig);
end
