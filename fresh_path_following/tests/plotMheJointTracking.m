function output=plotMheJointTracking(sourceDir)
%PLOTMHEJOINTTRACKING Journal-style control figures from saved raw evidence.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root,fullfile(root,'src'));
resultRoot=fullfile(root,'results','mhe_joint_validation');
pfcs_result_lifecycle("inspect",resultRoot,sourceDir);
z=load(fullfile(sourceDir,'report.mat'),'report'); report=z.report;
configHashes=strings(0,1); initialHashes=strings(0,1);
for k=1:height(report.summary)
    raw=load(fullfile(sourceDir,report.summary.raw_mat_relative_path(k)),'record');
    if isempty(raw.record.run), continue; end
    cs=raw.record.run.meta.controller_summary;
    assert(isequaln(orderfields(cs.weights),orderfields(report.declaration.weights)));
    configHashes(end+1,1)=string(cs.controller_config_hash); %#ok<AGROW>
    initialHashes(end+1,1)=string(cs.initial_parameter_snapshot_sha256); %#ok<AGROW>
end
assert(numel(unique(configHashes))==1 && numel(unique(initialHashes))==1);
output=fullfile(resultRoot,"figures_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
[~,lease]=pfcs_result_lifecycle("create",resultRoot,output, ...
    struct('purpose',"JOINT_MHE_TRACKING_FIGURES",'source',string(sourceDir),'conclusion_allowed',false));
cleanup=onCleanup(@()pfcs_result_lifecycle("release",resultRoot,output,lease));
pdf=fullfile(output,'tracking_and_estimation.pdf'); count=0;
colors=[0,.35,.7;.8,.2,.12]; styles={'-','--'};
for n=1:12
    if isempty(report.series{n,1}) && isempty(report.series{n,2}), continue; end
    a=report.declaration.scenarios{n}.row;
    fig=newFigure([18,13]); tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
    nexttile; trajectory(n,true);
    title(pathLabel(a.path_id)+", "+scenarioTitle(n),'Interpreter','none');
    nexttile; response(n,'ey_truth_m',1,'e_y (m)',true);
    nexttile; response(n,'epsi_truth_rad',180/pi,'e_\psi (deg)',false);
    nexttile; response(n,'delta_cmd_rad',180/pi,'\delta (deg)',false);
    for owner=1:2
        s=report.series{n,owner}; if isempty(s), continue; end
        plot(s.truth.t_s,s.truth.delta_rad*180/pi,':','Color',colors(owner,:), ...
            'LineWidth',.7,'HandleVisibility','off');
    end
    yline(32,'k:','HandleVisibility','off'); yline(-32,'k:','HandleVisibility','off');
    title('Command / dotted actual steering');
    saveFigure(fig,sprintf('scenario_%02d',n));
end
paths=unique(string(report.summary.path_id),'stable');
for p=1:numel(paths)
    indices=[];
    for n=1:12
        if string(report.declaration.scenarios{n}.row.path_id)==paths(p) && ...
                (~isempty(report.series{n,1}) || ~isempty(report.series{n,2}))
            indices(end+1)=n; %#ok<AGROW>
        end
    end
    if isempty(indices), continue; end
    fig=newFigure([max(12,7.7*numel(indices)),23]);
    tiledlayout(4,numel(indices),'TileSpacing','compact','Padding','compact');
    for row=1:4
        for j=1:numel(indices)
            n=indices(j); nexttile;
            if row==1
                trajectory(n,j==1);
                title(scenarioTitle(n),'Interpreter','none');
            elseif row==2
                response(n,'ey_truth_m',1,'e_y (m)',false);
            elseif row==3
                response(n,'epsi_truth_rad',180/pi,'e_\psi (deg)',false);
            else
                response(n,'delta_cmd_rad',180/pi,'\delta (deg)',false);
                for owner=1:2
                    s=report.series{n,owner}; if isempty(s), continue; end
                    plot(s.truth.t_s,s.truth.delta_rad*180/pi,':', ...
                        'Color',colors(owner,:),'LineWidth',.7,'HandleVisibility','off');
                end
                yline(32,'k:','HandleVisibility','off'); yline(-32,'k:','HandleVisibility','off');
                title('Command / dotted actual');
            end
        end
    end
    sgtitle(pathLabel(paths(p))+" - paired tracking",'Interpreter','none');
    saveFigure(fig,"tracking_"+p);
    fig=newFigure([max(12,7.7*numel(indices)),20]);
    tiledlayout(4,numel(indices),'TileSpacing','compact','Padding','compact');
    for parameter=1:4
        for j=1:numel(indices)
            n=indices(j); a=report.declaration.scenarios{n}.row; nexttile; hold on;
            e=report.estimation{n};
            if ~isempty(e)
                raw=load(fullfile(sourceDir,'scenarios',"case_"+n+"_2.mat"),'record');
                cfg=raw.record.run.meta.mhe_joint_config;
                plot(e.t,e.theta(:,parameter),'Color',colors(2,:),'LineWidth',1);
                yline(cfg.theta0(parameter),'k--','LineWidth',.7);
                yline(cfg.theta0(parameter)-abs(cfg.theta0(parameter)),':','Color',[.6,.6,.6]);
                yline(cfg.theta0(parameter)+.8*abs(cfg.theta0(parameter)),':','Color',[.6,.6,.6]);
            end
            xlabel('Time (s)'); ylabel(['\theta_' num2str(parameter)]); prettify();
            if parameter==1, title(num2str(a.speed_mps)+" m/s"); end
        end
    end
    sgtitle({char(pathLabel(paths(p))+" - parameter estimates"), ...
        'Dashed: initial reference (not truth)'}, ...
        'Interpreter','none','FontName','Times New Roman','FontSize',10);
    saveFigure(fig,"parameters_"+p);
end
summary=report.summary; writable(fullfile(output,'scenario_summary.csv'));
writetable(summary,fullfile(output,'scenario_summary.csv'));
comparison=table();
for n=1:12
    f=summary(summary.scenario_order==n & summary.controller=="Fixed-MPC",:);
    m=summary(summary.scenario_order==n & summary.controller=="MHE-MPC",:);
    if isempty(f) || isempty(m), continue; end
    comparable=f.outcome_status=="SUCCESS" && m.outcome_status=="SUCCESS";
    improvement=NaN;
    if comparable, improvement=100*(f.truth_ey_rmse_m-m.truth_ey_rmse_m)/f.truth_ey_rmse_m; end
    item=table(n,string(f.path_id),f.speed_mps,string(f.outcome_status),string(m.outcome_status), ...
        f.path_completion_percent,m.path_completion_percent,f.truth_ey_rmse_m,m.truth_ey_rmse_m, ...
        f.truth_ey_peak_abs_m,m.truth_ey_peak_abs_m, ...
        f.truth_epsi_rmse_rad*180/pi,m.truth_epsi_rmse_rad*180/pi,comparable,improvement, ...
        'VariableNames',{'scenario_order','path_id','speed_mps','fixed_outcome','mhe_outcome', ...
        'fixed_completion_percent','mhe_completion_percent','fixed_ey_rmse_m','mhe_ey_rmse_m', ...
        'fixed_ey_peak_m','mhe_ey_peak_m','fixed_epsi_rmse_deg','mhe_epsi_rmse_deg', ...
        'full_path_comparable','mhe_ey_rmse_reduction_percent'});
    comparison=[comparison;item]; %#ok<AGROW>
end
writable(fullfile(output,'tracking_comparison.csv'));
writetable(comparison,fullfile(output,'tracking_comparison.csv'));
manifest=struct('source',string(sourceDir),'figure_count',count, ...
    'pdf_pages',count,'conclusion_allowed',false,'failed_prefixes_retained',true, ...
    'verified_configuration_count',numel(configHashes), ...
    'controller_config_hash',unique(configHashes), ...
    'initial_parameter_snapshot_sha256',unique(initialHashes), ...
    'weights_verified',true);
writable(fullfile(output,'figure_manifest.mat')); save(fullfile(output,'figure_manifest.mat'),'manifest');
pfcs_result_lifecycle("seal",resultRoot,output,lease); disp("FIGURES "+output);
    function trajectory(n,showLegend)
        hold on; ref=[];
        for o=1:2
            s=report.series{n,o}; if isempty(s), continue; end
            if isempty(ref)
                plot(s.reference.x_m,s.reference.y_m,'k:','DisplayName','Reference','LineWidth',1.1);
                ref=s.reference;
            end
            label=controllerLabel(o,n);
            plot(s.truth.control_point_x_m,s.truth.control_point_y_m,styles{o}, ...
                'Color',colors(o,:),'DisplayName',label,'LineWidth',1);
            plot(s.truth.control_point_x_m(end),s.truth.control_point_y_m(end),'o', ...
                'Color',colors(o,:),'MarkerSize',3,'HandleVisibility','off');
        end
        if pathLabel(report.declaration.scenarios{n}.row.path_id)=="Straight path"
            axis normal; ylabel('Y (m), expanded scale');
        else
            axis equal; ylabel('Y (m)');
        end
        xlabel('X (m)'); prettify();
        limits=xlim; xlim(limits+[-1,1]*.03*diff(limits));
        limits=ylim; ylim(limits+[-1,1]*.03*diff(limits));
        if showLegend, legend('Location','best','FontSize',8); end
    end
    function response(n,field,scale,label,showLegend)
        hold on; yline(0,'k:','HandleVisibility','off');
        for o=1:2
            s=report.series{n,o}; if isempty(s), continue; end
            plot(s.controller.t_s,s.controller.(field)*scale,styles{o}, ...
                'Color',colors(o,:),'DisplayName',controllerLabel(o,n),'LineWidth',1);
        end
        xlabel('Time (s)'); ylabel(label); prettify();
        if string(field)~="delta_cmd_rad"
            limits=ylim; ylim(limits+[-1,1]*.06*diff(limits));
        end
        if showLegend, legend('Location','best','FontSize',8); end
    end
    function label=controllerLabel(o,n)
        labels=["Fixed-MPC","MHE-MPC"]; label=labels(o);
        summaryMask=report.summary.scenario_order==n & string(report.summary.controller)==label;
        if any(summaryMask) && any(report.summary.outcome_status(summaryMask)~="SUCCESS")
            label=label+" (incomplete)";
        end
    end
    function label=scenarioTitle(n)
        label=num2str(report.declaration.scenarios{n}.row.speed_mps)+" m/s";
        mask=report.summary.scenario_order==n;
        if any(report.summary.outcome_status(mask)~="SUCCESS")
            label=label+" | incomplete";
        end
    end
    function saveFigure(fig,name)
        png=fullfile(output,name+".png"); writable(png); writable(pdf);
        % Retain the page canvas so tight export does not crop outer labels.
        annotation(fig,'rectangle',[.005,.005,.99,.99], ...
            'Color','white','LineWidth',.1);
        exportgraphics(fig,png,'Resolution',450);
        exportgraphics(fig,pdf,'ContentType','vector','Append',count>0);
        count=count+1; close(fig);
    end
    function writable(path)
        pfcs_result_lifecycle("assert_writable",resultRoot,output,lease,path);
    end
end
function fig=newFigure(sizeCm)
fig=figure('Visible','off','Color','w','Units','centimeters','Position',[2,2,sizeCm]);
end
function prettify()
set(gca,'FontName','Times New Roman','FontSize',9,'LineWidth',.65,'Box','on');
grid on; set(gca,'GridAlpha',.12);
end
function label=pathLabel(id)
id=string(id);
if contains(lower(id),'omega'), label="Double Omega";
elseif contains(lower(id),'left'), label="Left turn";
elseif contains(lower(id),'right'), label="Right turn";
else, label="Straight path";
end
end
