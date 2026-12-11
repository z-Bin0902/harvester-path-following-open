function files=unified_plots(root,out,figSub)
%UNIFIED_PLOTS Figures of the unified four-algorithm test (read-only on records).
root=char(root); out=char(out); here=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'),here);
manifest=jsondecode(fileread(fullfile(out,'manifest.json')));
S=unified_scenes(root);
arms=["A","D","RL","FUSION"]; labels=["A Fixed-MPC","D MHE-MPC","RL (frozen)","Fusion (D+RL)"];
colors=[.15 .35 .80; .90 .40 .10; .10 .55 .25; .55 .25 .70]; styles={'-','-','--','-.'};
conds=["Baseline (empty)","Fixed 1200 kg","Ramp 1200-2300 kg + 1 kN side force"];
pathOrder=["straight","turn_left","turn_right","compound_omega","s_bend"];
pathNames=["Straight","Left bend","Right bend","Double Omega","S-bend"];
speeds=[.8,1.25,2];
rmse=nan(3,15,4); peak=rmse; ok=false(3,15,4); alpha=nan(3,15); corr=nan(3,15);
mheP95=nan(3,15,2); mheMax=mheP95; data=cell(3,15,4); caseOf=zeros(3,15,4);
for j=1:numel(manifest)
    e=manifest(j); a=find(arms==string(e.arm)); if isempty(a), continue; end
    f=fullfile(out,sprintf('case_%03d',e.case_id),'analysis.mat'); if ~isfile(f), continue; end
    z=load(f,'series','summary','mhe');
    k=e.condition_index; n=e.scene; data{k,n,a}=z; caseOf(k,n,a)=e.case_id;
    rmse(k,n,a)=z.summary.full_rmse_m; peak(k,n,a)=z.summary.peak_m;
    ok(k,n,a)=string(z.summary.outcome)=="SUCCESS" && string(z.summary.termination)=="PATH_END_REACHED";
    if a==4, alpha(k,n)=z.summary.alpha_mean; corr(k,n)=z.summary.correction_rms_deg; end
    if a==2, mheP95(k,n,1)=z.mhe.solve_time_p95_ms; mheMax(k,n,1)=z.mhe.solve_time_max_ms; end
    if a==4, mheP95(k,n,2)=z.mhe.solve_time_p95_ms; mheMax(k,n,2)=z.mhe.solve_time_max_ms; end
end
sceneLabel=strings(15,1); pathIdx=zeros(15,1); speedIdx=zeros(15,1);
for n=1:15
    a=S.scenes{n}.row; pid=string(a.path_id);
    p=find(arrayfun(@(x) startsWith(pid,x),pathOrder),1); pathIdx(n)=p;
    speedIdx(n)=find(abs(speeds-a.speed_mps)<1e-9); sceneLabel(n)=pathNames(p)+" "+string(a.speed_mps);
end
[~,order]=sortrows([pathIdx speedIdx]); % straight, left, right, omega, S-bend; speeds ascending
if nargin<3, figSub='figures'; end
figdir=fullfile(out,char(figSub)); if ~isfolder(figdir), mkdir(figdir); end
files=strings(0,1);

% 0. overview: mean over scenes with every scene as a dot
fig=newFigure(1500,600); t=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(t,'Full-path lateral RMSE per scene (dots) and mean (bar); x = failed / not at path end');
for k=1:3
    ax=nexttile(t); hold(ax,'on'); grid(ax,'on');
    for a=1:4
        v=squeeze(rmse(k,:,a)); m=mean(v(ok(k,:,a)),'omitnan');
        bar(ax,a,100*m,.6,'FaceColor',colors(a,:),'FaceAlpha',.35,'EdgeColor',colors(a,:));
        jitter=linspace(-.22,.22,15);
        good=ok(k,:,a); scatter(ax,a+jitter(good),100*v(good),18,colors(a,:),'filled');
        scatter(ax,a+jitter(~good & ~isnan(v)),100*v(~good & ~isnan(v)),40,'k','x','LineWidth',1.2);
        text(ax,a,100*m,sprintf('%.1f',100*m),'HorizontalAlignment','center','VerticalAlignment','bottom','FontWeight','bold');
    end
    set(ax,'XTick',1:4,'XTickLabel',labels,'XTickLabelRotation',15); ylabel(ax,'Lateral RMSE / cm'); title(ax,conds(k));
end
files(end+1)=saveFig(fig,figdir,'fig00_overview.png');

% 1. RMSE heatmaps and 2. change versus A
fig=newFigure(1600,820); t=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(t,'Full-path lateral RMSE / cm  (! = failed or not at path end)');
lim=[0,ceil(100*max(rmse(:),[],'omitnan'))];
for k=1:3
    ax=nexttile(t); M=100*squeeze(rmse(k,order,:)); F=~squeeze(ok(k,order,:));
    heat(ax,M,sceneLabel(order),labels,sequential(),lim,'%.1f',F); title(ax,conds(k));
end
files(end+1)=saveFig(fig,figdir,'fig01_rmse_heatmap.png');
fig=newFigure(1450,820); t=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(t,'RMSE change versus A Fixed-MPC / %  (green = better than A, red = worse; colour clipped at +-60 %)');
for k=1:3
    ax=nexttile(t); base=squeeze(rmse(k,order,1)); M=zeros(15,3); F=false(15,3);
    for a=2:4
        M(:,a-1)=100*(squeeze(rmse(k,order,a))-base)./base;
        F(:,a-1)=~squeeze(ok(k,order,a)) | ~squeeze(ok(k,order,1));
    end
    heat(ax,M,sceneLabel(order),labels(2:4),diverging(),[-60,60],'%+.0f',F); title(ax,conds(k));
end
files(end+1)=saveFig(fig,figdir,'fig02_change_vs_fixed.png');

% 3. peak heatmap
fig=newFigure(1600,820); t=tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
title(t,'Peak |lateral error| / cm  (start offset is 40 cm; ! = failed or not at path end)');
lim=[0,ceil(100*max(peak(:),[],'omitnan'))];
for k=1:3
    ax=nexttile(t); M=100*squeeze(peak(k,order,:)); F=~squeeze(ok(k,order,:));
    heat(ax,M,sceneLabel(order),labels,sequential(),lim,'%.0f',F); title(ax,conds(k));
end
files(end+1)=saveFig(fig,figdir,'fig03_peak_heatmap.png');

% 4. lateral error versus station, one figure per condition
for k=1:3
    fig=newFigure(1700,1900); t=tiledlayout(fig,5,3,'TileSpacing','compact','Padding','compact');
    title(t,"Lateral error versus path station | "+conds(k)+"  (grey = curves"+ ...
        ternary(k==3,", red = nominal side-force windows","")+")");
    for p=1:5
        for sp=1:3
            n=find(pathIdx==p & speedIdx==sp); ax=nexttile(t); hold(ax,'on'); grid(ax,'on');
            ys=[];
            for a=1:4
                z=data{k,n,a}; if isempty(z), continue; end
                c=z.series.controller; ys=[ys;c.ey_truth_m(:)]; %#ok<AGROW>
                plot(ax,c.sstar_truth_m,c.ey_truth_m,styles{a},'Color',colors(a,:),'LineWidth',1.1,'DisplayName',labels(a));
                if ~ok(k,n,a), plot(ax,c.sstar_truth_m(end),c.ey_truth_m(end),'kx','MarkerSize',9,'LineWidth',1.5,'HandleVisibility','off'); end
            end
            yl=[min([ys;-.1]),max([ys;.45])]; yl=yl+[-.03,.03]; ylim(ax,yl);
            shade(ax,S.scenes{n}.path,yl,k==3);
            title(ax,pathNames(p)+" | "+string(speeds(sp))+" m/s"); ylabel(ax,'e_y / m'); xlabel(ax,'Station s / m');
            if p==1 && sp==1, legend(ax,'Location','northeast','FontSize',8); end
        end
    end
    files(end+1)=saveFig(fig,figdir,sprintf('fig04_lateral_error_condition%d.png',k)); %#ok<AGROW>
end

% 5. XY trajectories at 2.0 m/s
fig=newFigure(2000,1150); t=tiledlayout(fig,3,5,'TileSpacing','compact','Padding','compact');
title(t,'Control-point trajectories at 2.0 m/s (dotted = reference)');
for k=1:3
    for p=1:5
        n=find(pathIdx==p & speedIdx==3); ax=nexttile(t); hold(ax,'on'); grid(ax,'on');
        for a=1:4
            z=data{k,n,a}; if isempty(z), continue; end
            if a==1 || isempty(data{k,n,1}), plot(ax,z.series.reference.x_m,z.series.reference.y_m,'k:','LineWidth',1,'DisplayName','Reference'); end
            plot(ax,z.series.truth.control_point_x_m,z.series.truth.control_point_y_m,styles{a},'Color',colors(a,:),'LineWidth',1.1,'DisplayName',labels(a));
        end
        if p==1, ylim(ax,[-.8,.8]); else, axis(ax,'equal'); end
        title(ax,pathNames(p)+" | "+conds(k),'FontSize',9); xlabel(ax,'X / m'); ylabel(ax,'Y / m');
        if k==1 && p==1, legend(ax,'Location','best','FontSize',8); end
    end
end
files(end+1)=saveFig(fig,figdir,'fig05_xy_2mps.png');

% 6. fusion: how much the frozen RL actually acts
fig=newFigure(1700,800); t=tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
title(t,'Fusion: mean RL weight alpha (top) and RMS of applied RL correction (bottom)');
for row=1:2
    for k=1:3
        ax=nexttile(t); v=alpha(k,order); yl='mean alpha';
        if row==2, v=corr(k,order); yl='RL correction RMS / deg'; end
        bar(ax,v,'FaceColor',colors(4,:)); grid(ax,'on'); ylabel(ax,yl); title(ax,conds(k));
        set(ax,'XTick',1:15,'XTickLabel',sceneLabel(order),'XTickLabelRotation',60,'FontSize',8);
    end
end
files(end+1)=saveFig(fig,figdir,'fig06_fusion_rl_share.png');

% 7. MHE: D parameters on the S-bend at 2.0 m/s and solve times
fig=newFigure(1700,900); t=tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
title(t,'D MHE: parameter ratios theta/theta0 (S-bend, 2.0 m/s) and MHE solve time per scene');
nS=find(pathIdx==5 & speedIdx==3);
for k=1:3
    ax=nexttile(t); hold(ax,'on'); grid(ax,'on');
    f=fullfile(out,sprintf('case_%03d',caseOf(k,nS,2)),'mhe_theta.csv');
    if isfile(f)
        T=readtable(f); theta0=[T.theta1(1),T.theta2(1),T.theta3(1),T.theta4(1)]; v=T.valid>.5;
        X=[T.theta1 T.theta2 T.theta3 T.theta4]./theta0;
        thetaColors=[.10 .35 .75;.85 .35 .05;.15 .60 .25;.55 .20 .65];
        for q=1:4, plot(ax,T.t_s(v),X(v,q),'LineWidth',1.4,'Color',thetaColors(q,:),'DisplayName',"theta"+q+"/theta0"); end
        yline(ax,[0.2,2],':k','HandleVisibility','off');
        legend(ax,'Location','best','FontSize',8);
    end
    xlabel(ax,'Time / s'); ylabel(ax,'theta / theta0'); title(ax,conds(k));
end
for k=1:3
    ax=nexttile(t); hold(ax,'on'); grid(ax,'on');
    b=bar(ax,[squeeze(mheP95(k,order,1));squeeze(mheP95(k,order,2))]','grouped');
    b(1).FaceColor=colors(2,:); b(2).FaceColor=colors(4,:);
    plot(ax,1:15,squeeze(mheMax(k,order,1)),'v','Color',colors(2,:),'MarkerFaceColor',colors(2,:));
    plot(ax,1:15,squeeze(mheMax(k,order,2)),'^','Color',colors(4,:),'MarkerFaceColor',colors(4,:));
    yline(ax,200,'--r','200 ms deadline','LabelHorizontalAlignment','left');
    set(ax,'XTick',1:15,'XTickLabel',sceneLabel(order),'XTickLabelRotation',60,'FontSize',8);
    ylabel(ax,'MHE solve time / ms'); title(ax,conds(k)+" (bars P95, markers max)");
    legend(ax,["D P95","Fusion P95","D max","Fusion max"],'Location','northwest','FontSize',7);
end
files(end+1)=saveFig(fig,figdir,'fig07_mhe_parameters_and_timing.png');

% 8. steering command on demanding 2.0 m/s scenes
fig=newFigure(1700,1100); t=tiledlayout(fig,3,3,'TileSpacing','compact','Padding','compact');
title(t,'Steering command at 2.0 m/s');
pick=[2,5,4];
for k=1:3
    for c=1:3
        n=find(pathIdx==pick(c) & speedIdx==3); ax=nexttile(t); hold(ax,'on'); grid(ax,'on');
        for a=1:4
            z=data{k,n,a}; if isempty(z), continue; end
            cc=z.series.controller;
            plot(ax,cc.time_from_score_start_s,rad2deg(cc.delta_cmd_rad),styles{a},'Color',colors(a,:),'LineWidth',1.05,'DisplayName',labels(a));
        end
        title(ax,pathNames(pick(c))+" | "+conds(k),'FontSize',9); xlabel(ax,'Time / s'); ylabel(ax,'Command / deg');
        if k==1 && c==1, legend(ax,'Location','best','FontSize',8); end
    end
end
files(end+1)=saveFig(fig,figdir,'fig08_steering_2mps.png');
fid=fopen(fullfile(figdir,'figures.json'),'w'); assert(fid>=0); cleanup=onCleanup(@()fclose(fid));
fprintf(fid,'%s\n',jsonencode(struct('files',files,'scene_order',sceneLabel(order)),PrettyPrint=true));
fprintf('PLOTS %d files\n',numel(files));
end

function fig=newFigure(w,h)
fig=figure('Visible','off','Color','w','Position',[10,10,w,h]);
end

function file=saveFig(fig,figdir,name)
set(findall(fig,'Type','axes'),'Color','w','XColor',[.1 .1 .1],'YColor',[.1 .1 .1],'GridAlpha',.25);
set(findall(fig,'Type','text'),'Color',[.1 .1 .1]);
set(findall(fig,'Type','legend'),'Color','w','TextColor',[.1 .1 .1]);
set(findall(fig,'Type','colorbar'),'Color',[.1 .1 .1]);
layouts=findall(fig,'Type','tiledlayout');
for i=1:numel(layouts), layouts(i).Title.Color=[.1 .1 .1]; layouts(i).Title.FontWeight='bold'; end
file=string(fullfile(figdir,name)); exportgraphics(fig,file,'Resolution',130); close(fig);
end

function heat(ax,M,rowLabels,colLabels,cmap,limits,fmt,flags)
imagesc(ax,M,'AlphaData',~isnan(M)); colormap(ax,cmap); clim(ax,limits); colorbar(ax);
set(ax,'XTick',1:size(M,2),'XTickLabel',colLabels,'YTick',1:size(M,1),'YTickLabel',rowLabels, ...
    'TickLength',[0 0],'XAxisLocation','top','TickLabelInterpreter','none');
for i=1:size(M,1)
    for j=1:size(M,2)
        if isnan(M(i,j)), txt='n/a'; lum=1;
        else
            txt=sprintf(fmt,M(i,j)); if flags(i,j), txt=[txt '!']; end
            idx=round(1+(size(cmap,1)-1)*min(max((M(i,j)-limits(1))/diff(limits),0),1));
            lum=cmap(idx,:)*[.299;.587;.114];
        end
        tc=[0 0 0]; if lum<.5, tc=[1 1 1]; end
        text(ax,j,i,txt,'HorizontalAlignment','center','FontSize',8,'Color',tc,'FontWeight','bold');
    end
end
end

function c=sequential()
c=interp1([0;.5;1],[.97 .98 1;.55 .70 .90;.08 .20 .55],linspace(0,1,256)');
end

function c=diverging()
c=interp1([0;.5;1],[.10 .60 .30;1 1 1;.85 .20 .20],linspace(0,1,256)');
end

function shade(ax,path,yl,disturbed)
s=linspace(0,path.totalLength,1500); kap=zeros(size(s));
for i=1:numel(s), q=reference_path_eval(path,s(i)); kap(i)=q.kappa; end
on=abs(kap)>1e-9; edges=diff([false on false]); st=find(edges==1); en=find(edges==-1)-1;
for i=1:numel(st)
    patch(ax,[s(st(i)) s(en(i)) s(en(i)) s(st(i))],[yl(1) yl(1) yl(2) yl(2)],[.85 .85 .85], ...
        'EdgeColor','none','FaceAlpha',.45,'HandleVisibility','off');
end
if disturbed
    for w=[15 25;35 45]'
        patch(ax,2+[w(1) w(2) w(2) w(1)],[yl(1) yl(1) yl(2) yl(2)],[1 .75 .75], ...
            'EdgeColor','none','FaceAlpha',.35,'HandleVisibility','off');
    end
end
ch=get(ax,'Children'); set(ax,'Children',[ch(~strcmp(get(ch,'Type'),'patch'));ch(strcmp(get(ch,'Type'),'patch'))]);
xlim(ax,[0 path.totalLength]);
end

function v=ternary(c,a,b)
if c, v=a; else, v=b; end
end
