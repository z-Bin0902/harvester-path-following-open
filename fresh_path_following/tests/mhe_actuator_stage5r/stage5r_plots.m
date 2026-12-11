function stage5r_plots(root,res,out)
%STAGE5R_PLOTS Figures of the stage-5 matrix from comparison.csv / criteria.json and case CSVs (analysis only).
root=char(root); res=char(res); figdir=fullfile(res,'figures'); if ~isfolder(figdir), mkdir(figdir); end
C=readtable(fullfile(res,'comparison.csv'),'TextType','string','VariableNamingRule','preserve');
K=jsondecode(fileread(fullfile(res,'criteria.json')));
levels=["K0","K1","K2","K3","K4"]; arms=["F","MP","MP5R"]; speeds=[.8 1.25 2];
names=["Fixed-MPC (stage 4)","MHE+ID, stage-4 gate","MHE+ID, burst\_robust gate (stage 5R)"];
cc=[.3 .3 .3; .85 .2 .15; .1 .45 .25];
% fig01: full-run RMS by speed and level.
fig=figure('Visible','off','Color','w','Position',[10 10 1700 500]);
tl=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(tl,sprintf('Stage 5R: full-run truth e_y RMS (K2+K4 change vs stage-4 MP %+.1f%%, low-speed bend recovery %.0f%%)', ...
    K.k2_k4_full_change_pct,100*K.low_speed_bend.recovery));
for i=1:3
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); M=nan(5,3);
    for l=1:5, for a=1:3
        q=C(C.arm==arms(a) & C.level==levels(l) & abs(C.speed_mps-speeds(i))<1e-9,:); M(l,a)=100*mean(q.full_rmse_m,'omitnan');
    end, end
    b=bar(ax,M,'grouped'); for a=1:3, b(a).FaceColor=cc(a,:); b(a).DisplayName=names(a); end
    set(ax,'XTick',1:5,'XTickLabel',levels); ylabel(ax,'RMS e_y / cm'); title(ax,sprintf('%.2g m/s (5 scenes)',speeds(i)));
    if i==1, legend(ax,'Location','northwest','FontSize',8); end
end
save1(fig,figdir,'fig01_full_rmse.png');
% fig02: three-aspect windows, all speeds and low speed only.
fig=figure('Visible','off','Color','w','Position',[10 10 1700 820]);
tl=tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
title(tl,'Stage 5R: error by aspect (truth e_y RMS per window, mean over scenes)');
wins=["initial","straight","bend"]; wl=["initial convergence (t<6 s)","steady straight","bends incl. 6 s exit"];
for row=1:2
    for w=1:3
        ax=nexttile(tl); hold(ax,'on'); grid(ax,'on'); M=nan(5,3);
        for l=1:5, for a=1:3
            q=C(C.arm==arms(a) & C.level==levels(l),:); if row==2, q=q(q.speed_mps<1.5,:); end
            M(l,a)=100*mean(q.(wins(w)+"_rms_m"),'omitnan');
        end, end
        b=bar(ax,M,'grouped'); for a=1:3, b(a).FaceColor=cc(a,:); b(a).DisplayName=names(a); end
        set(ax,'XTick',1:5,'XTickLabel',levels); ylabel(ax,'RMS e_y / cm');
        sfx="all speeds"; if row==2, sfx="0.8 and 1.25 m/s"; end
        title(ax,wl(w)+" — "+sfx);
        if row==1 && w==1, legend(ax,'Location','northwest','FontSize',8); end
    end
end
save1(fig,figdir,'fig02_aspects.png');
% fig03: identified wn/zeta, K2 at 0.8 and 1.25 m/s left bend.
P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json'))); pe=P.P_eff;
fig=figure('Visible','off','Color','w','Position',[10 10 1500 760]);
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(tl,'Stage 5R: identified actuator parameters, K2 (controller starts at \omega_n 1.5, \zeta 0.9)');
src={fullfile(root,'results','mhe_actuator_stage4_20261025','matrix'),fullfile(res,'matrix')};
for n=[4 5]
    for p=1:2
        ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
        for a=1:2
            f=fullfile(src{a},sprintf('%s_k2_s%02d',lower(arms(a+1)),n),'actuator_estimate.csv');
            if isfile(f), E=readmatrix(f); plot(ax,E(:,1),E(:,2+p),'-','Color',cc(a+1,:),'LineWidth',1.4,'DisplayName',names(a+1)); end
        end
        ref=[pe.wn pe.zeta]; yline(ax,ref(p),'k--','P_{eff}','HandleVisibility','off');
        lab=["\omega_n / rad s^{-1}","\zeta"]; ylabel(ax,lab(p)); xlabel(ax,'t / s');
        title(ax,sprintf('scene %d (left bend, %.2g m/s)',n,speeds(mod(n-1,3)+1)));
        if n==4 && p==1, legend(ax,'Location','best','FontSize',8); end
    end
end
save1(fig,figdir,'fig03_identification.png');
% fig04: truth e_y traces at low speed under K4.
fig=figure('Visible','off','Color','w','Position',[10 10 1500 700]);
tl=tiledlayout(fig,2,1,'TileSpacing','compact','Padding','compact');
title(tl,'Stage 5R: truth e_y, K4 (stiffness x0.6, slow actuator, offset 1.5 deg), left bend');
src3={fullfile(root,'results','mhe_actuator_stage4_20261025','matrix'),fullfile(root,'results','mhe_actuator_stage4_20261025','matrix'),fullfile(res,'matrix')};
for n=[4 5]
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    f0=fullfile(src3{2},sprintf('mp_k0_s%02d',n),'series.csv');
    if isfile(f0), S0=readtable(f0); plot(ax,S0.time_from_score_start_s,100*S0.ey_truth_m,':','Color',[.5 .5 .5],'LineWidth',1.2,'DisplayName','MHE+ID, K0 (matched)'); end
    for a=1:3
        f=fullfile(src3{a},sprintf('%s_k4_s%02d',lower(arms(a)),n),'series.csv');
        if isfile(f), S=readtable(f); plot(ax,S.time_from_score_start_s,100*S.ey_truth_m,'-','Color',cc(a,:),'LineWidth',1.3,'DisplayName',names(a)); end
    end
    if isfile(f0), k=S0.kappa_per_m; t=S0.time_from_score_start_s; on=find(abs(k)>1e-9);
        if ~isempty(on), xline(ax,t(on(1)),'k:','bend in','HandleVisibility','off'); xline(ax,t(on(end)),'k:','bend out','HandleVisibility','off'); end
    end
    ylabel(ax,'e_y / cm'); xlabel(ax,'t / s'); title(ax,sprintf('scene %d, %.2g m/s',n,speeds(mod(n-1,3)+1))); ylim(ax,[-30 42]);
    if n==4, legend(ax,'Location','northeast','FontSize',8); end
end
save1(fig,figdir,'fig04_traces.png');
fid=fopen(fullfile(out,'plots_done.txt'),'w'); fprintf(fid,'4 figures'); fclose(fid);
end

function save1(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]); set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
t=findall(fig,'Type','tiledlayout'); for i=1:numel(t), t(i).Title.Color=[.1 .1 .1]; t(i).Title.FontWeight='bold'; end
exportgraphics(fig,fullfile(figdir,name),'Resolution',130); close(fig);
end
