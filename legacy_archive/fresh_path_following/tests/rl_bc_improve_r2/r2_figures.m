function r2_figures(root,out)
%R2_FIGURES Figures of docs/RL_BC_IMPROVE_R2_PROTOCOL.md (Truth in Analysis only): C1 summary of R1 BC, BC-E, BC-D
% against MPG, F and FG (K0), and the truth lateral error of the four 2.0 m/s C1 scenes.
root=char(root); out=char(out); C1=fullfile(root,'results','mpc_confirm_c1_20261028','matrix');
R1=fullfile(root,'results','rl_mpg_teacher_r1_20261104','roll');
figdir=fullfile(out,'figures'); if ~isfolder(figdir), mkdir(figdir); end
T=readtable(fullfile(out,'figure_rows.csv'),'VariableNamingRule','preserve');
Hd=readtable(fullfile(out,'figure_holdout.csv'),'VariableNamingRule','preserve');
arms={'R1','E','D'}; lab={'R1 BC','BC-E (epochs 400)','BC-D (+data, epochs 400)'};
col={[.55 .55 .55],[.95 .6 .1],[.85 .2 .15]}; mpgCol=[.1 .35 .75];
fig=figure('Visible','off','Color','w','Position',[10 10 1600 900]);
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(tl,'R2: BC Actors on the 16 C1 scenes (K0) - full RMS, gap to MPG, error windows, holdout');
ax=nexttile(tl,1); hold(ax,'on'); grid(ax,'on');
Y=[col4(T,'R1_full_cm') col4(T,'E_full_cm') col4(T,'D_full_cm') T.MPG_full_cm];
b=bar(ax,T.scene,Y,'grouped'); for k=1:3, b(k).FaceColor=col{k}; end; b(4).FaceColor=mpgCol;
legend(ax,[lab {'MPG (MP5H at 2.0)'}],'Location','northwest'); xlabel(ax,'C1 scene (speeds 0.8/1.0/1.25/2.0 repeat)');
ylabel(ax,'full truth RMS / cm');
ax=nexttile(tl,2); hold(ax,'on'); grid(ax,'on'); sp=[.8 1 1.25 2];
for k=1:3
    g=arrayfun(@(s)mean(col4(T(T.speed==s,:),[arms{k} '_full_cm'])./T.MPG_full_cm(T.speed==s)-1,'omitnan')*100,sp);
    plot(ax,sp,g,'-o','Color',col{k},'LineWidth',1.4,'DisplayName',lab{k});
end
yline(ax,0,'k:','HandleVisibility','off'); yline(ax,35,'--','Color',[.4 .4 .4],'DisplayName','+35% (clear improvement)');
yline(ax,10,':','Color',[.4 .4 .4],'DisplayName','+10% (close to teacher)');
xlabel(ax,'speed / (m/s)'); ylabel(ax,'mean per-scene gap to MPG / %'); legend(ax,'Location','northwest');
ax=nexttile(tl,3); hold(ax,'on'); grid(ax,'on'); W={'initial','straight','bend'};
M=zeros(3,5);
for w=1:3
    for k=1:3, M(w,k)=mean(col4(T,[arms{k} '_' W{w} '_rms_cm']),'omitnan'); end
    M(w,4)=mean(T.(['MPG_' W{w} '_rms_cm'])); M(w,5)=mean(T.(['F_' W{w} '_rms_cm']));
end
b=bar(ax,categorical(W,W),M,'grouped'); for k=1:3, b(k).FaceColor=col{k}; end; b(4).FaceColor=mpgCol; b(5).FaceColor=[.2 .2 .2];
legend(ax,[lab {'MPG','F'}],'Location','northwest'); ylabel(ax,'mean window RMS / cm');
ax=nexttile(tl,4); hold(ax,'on'); grid(ax,'on');
Y=[col4(Hd,'R1_full_cm') col4(Hd,'E_full_cm') col4(Hd,'D_full_cm')];
b=bar(ax,1:height(Hd),Y,'grouped'); for k=1:3, b(k).FaceColor=col{k}; end
xticks(ax,1:height(Hd)); xticklabels(ax,compose('s%d v%d',Hd.scene,Hd.variant)); legend(ax,lab,'Location','northwest');
ylabel(ax,'full truth RMS / cm'); title(ax,'unified holdout (scenes 4, 9, 14 x 4 starts)');
style(fig,tl); exportgraphics(fig,fullfile(figdir,'fig_r2_summary.png'),'Resolution',110); close(fig);

fig=figure('Visible','off','Color','w','Position',[10 10 1500 1000]);
tl=tiledlayout(fig,4,1,'TileSpacing','compact','Padding','compact');
title(tl,'R2: truth lateral error on the 2.0 m/s C1 scenes (shaded: path curvature non-zero)');
for n=[4 8 12 16]
    ax=nexttile(tl); hold(ax,'on'); grid(ax,'on');
    runs={fullfile(R1,sprintf('c1_s%02d',n)),fullfile(out,'roll_E',sprintf('c1_s%02d',n)), ...
        fullfile(out,'roll_D',sprintf('c1_s%02d',n)),fullfile(C1,sprintf('mp5h_k0_s%02d',n))};
    names=[lab {'MPG (MP5H)'}]; cs=[col {mpgCol}]; first=true;
    for i=1:4
        f=fullfile(runs{i},'series.csv'); if ~isfile(f), continue; end
        S=readtable(f);
        if first
            yl=[-40 40]; on=abs(S.kappa_per_m)>1e-9;
            area(ax,S.t_s,yl(2)*on,'FaceColor',[.9 .9 .9],'EdgeColor','none','HandleVisibility','off');
            area(ax,S.t_s,yl(1)*on,'FaceColor',[.9 .9 .9],'EdgeColor','none','HandleVisibility','off'); first=false;
        end
        plot(ax,S.t_s,100*S.ey_truth_m,'Color',cs{i},'LineWidth',1.2,'DisplayName',names{i});
    end
    ylabel(ax,'e_y / cm'); title(ax,sprintf('C1 scene %d, 2.0 m/s',n)); legend(ax,'Location','eastoutside');
end
xlabel(ax,'time / s'); style(fig,tl);
exportgraphics(fig,fullfile(figdir,'fig_r2_fast_ey.png'),'Resolution',110); close(fig);
fprintf('FIGURES_FINISH\n');
end

function v=col4(T,name)
if ismember(name,T.Properties.VariableNames), v=double(T.(name)); else, v=nan(height(T),1); end
end

function style(fig,tl)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
for a=findall(fig,'Type','axes')', a.Title.Color=[.1 .1 .1]; end
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
tl.Title.Color=[.1 .1 .1]; tl.Title.FontWeight='bold';
end
