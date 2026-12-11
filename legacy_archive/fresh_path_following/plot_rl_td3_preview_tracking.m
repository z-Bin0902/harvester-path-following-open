function report = plot_rl_td3_preview_tracking(sourceDirectory)
%PLOT_RL_TD3_PREVIEW_TRACKING Journal tracking comparison from sealed data.
% Four XY/turn-detail figures and four error/command figures; no training
% process charts. Native failed traces stop without padding or extrapolation.
root=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'));
trainingRoot=fullfile(root,'results','rl_td3_preview_training');
source=pfcs_result_lifecycle('inspect',trainingRoot,sourceDirectory);
assert(string(source.state)=="SEALED" && string(source.integrity_status)=="MATCH");
saved=load(fullfile(sourceDirectory,'report.mat'),'report');
assert(saved.report.test_completed,'Frozen regression/holdout testing is not complete.');
selected=load(fullfile(sourceDirectory,'selected_policy.mat'),'state');
joint=isfield(saved.report,'teacherInfo') && ...
    isfield(saved.report.teacherInfo,'teacher_profile') && ...
    saved.report.teacherInfo.teacher_profile=="JOINT_MHE_MPC";
teacherRoot=fullfile(root,'results','fixed_mpc_path_speed_matrix');
teacherDir=fullfile(teacherRoot,'run_20260826_175936_888');
if joint
    teacherDir=saved.report.teacherInfo.source_directory;
    teacherRoot=fileparts(teacherDir);
end
teacher=pfcs_result_lifecycle('inspect',teacherRoot,teacherDir);
assert(string(teacher.state)=="SEALED" && string(teacher.integrity_status)=="MATCH");
if joint
    paired=load(fullfile(teacherDir,'report.mat'),'report');
    manifest=table();
    for k=1:12,manifest=[manifest;paired.report.declaration.scenarios{k}.row];end %#ok<AGROW>
else
    manifest=readtable(fullfile(teacherDir,'predeclared_scenario_manifest.csv'),'TextType','string');
end
resultRoot=fullfile(root,'results','rl_td3_preview_journal_tracking');
if ~isfolder(resultRoot),mkdir(resultRoot);end
directory=fullfile(resultRoot,char("run_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('schema_version',"PFCS_RL_PREVIEW_JOURNAL_V1", ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'policy_source',string(sourceDirectory),'policy_source_sha256',source.content_tree_sha256, ...
    'fixed_source',string(teacherDir),'fixed_source_sha256',teacher.content_tree_sha256);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease));
g=struct('root',resultRoot,'directory',directory,'lease',lease);
label="TD3-RL";
if string(saved.report.selected_label)=="BC",label="BC initializer (selected)";end
names=["straight","turn_left","turn_right","compound_omega"];
titles=["Straight path","Left turn","Right turn","Double-Omega path"];
speeds=[0.8,1.25,2.0];
rows=table();
for p=1:4
    records=cell(1,3);
    for v=1:3
        entry=find(manifest.path_library_name==names(p) & abs(manifest.speed_mps-speeds(v))<1e-9);
        assert(isscalar(entry));
        if joint
            fixed=load(fullfile(teacherDir,'scenarios',sprintf('case_%d_1.mat',entry)),'record');
            mhe=load(fullfile(teacherDir,'scenarios',sprintf('case_%d_2.mat',entry)),'record');
        else
            fixed=load(fullfile(teacherDir,'scenarios',manifest.scenario_id(entry),'raw_scenario_record.mat'),'record');
        end
        tag="regression_"+names(p)+"_v"+replace(string(speeds(v)),'.','p');
        learned=load(fullfile(sourceDirectory,tag+".mat"),'run','metrics','series','row');
        % Verify every logged requested action against the same frozen
        % network. This is Analysis-only, not controller truth feedback.
        trace=learned.run.logs.policy_trace.values;
        valid=learned.run.logs.controller.values(:,11)>0.5 & ...
            learned.run.logs.controller.values(:,5)>0.5;
        expected=double(extractdata(predict(selected.state.actor, ...
            dlarray(single(trace(valid,1:12).'),'CB'))));
        policyError=max(abs(expected(:)-trace(valid,13)));
        assert(policyError<5e-6,'Logged actions differ from the frozen policy.');
        assert(abs(learned.run.config.initial_ey_m-0.4)<1e-12 && ...
            abs(learned.run.config.initial_epsi_rad)<1e-12 && ...
            learned.run.config.random_seed==manifest.random_seed(entry) && ...
            abs(learned.run.config.rho_calpha-manifest.rho_calpha(entry))<1e-12 && ...
            abs(learned.run.path.totalLength-fixed.record.run.path.totalLength)<1e-9, ...
            'Controller comparison conditions differ.');
        fm=pfcs_metrics(fixed.record.run);
        fs=pfcs_performance_series(fixed.record.run,fm);
        records{v}=struct('path',learned.run.path,'fixed',fs,'policy',learned.series, ...
            'fixed_complete',string(fm.outcome_status)=="SUCCESS" && fixed.record.run.termination.path_end_reached, ...
            'policy_complete',learned.row.completed);
        if joint
            mm=pfcs_metrics(mhe.record.run);
            ms=pfcs_performance_series(mhe.record.run,mm);
            records{v}.mhe=ms;
            records{v}.mhe_complete=string(mm.outcome_status)=="SUCCESS" && mhe.record.run.termination.path_end_reached;
            assert(learned.run.meta.plant_solver=="ode15s");
            assert(max(abs(learned.run.logs.truth.values(1,:)-fixed.record.run.logs.truth.values(1,:)))<1e-8, ...
                'Native initial Plant outputs differ between the paired runs.');
        end
        row=table(names(p),speeds(v),fm.tracking_true_ey_rmse_m, ...
            learned.metrics.tracking_true_ey_rmse_m,records{v}.fixed_complete, ...
            records{v}.policy_complete,policyError, ...
            records{v}.fixed_complete && records{v}.policy_complete, ...
            'VariableNames',{'path','speed_mps','fixed_ey_rmse_m','selected_ey_rmse_m', ...
            'fixed_complete','selected_complete','frozen_policy_max_action_error', ...
            'both_complete_comparable'});
        if joint
            row.mhe_ey_rmse_m=mm.tracking_true_ey_rmse_m;
            row.mhe_complete=records{v}.mhe_complete;
            row.selected_ey_peak_m=learned.metrics.tracking_true_ey_peak_abs_m;
            row.fixed_ey_peak_m=fm.tracking_true_ey_peak_abs_m;
            row.mhe_ey_peak_m=mm.tracking_true_ey_peak_abs_m;
        end
        rows=[rows;row]; %#ok<AGROW>
    end
    trajectory(records,speeds,titles(p),label,g,names(p));
    responses(records,speeds,titles(p),label,g,names(p));
end
target=fullfile(directory,'tracking_comparison.csv');
assertWrite(g,target);writetable(rows,target);
teacherAfter=pfcs_result_lifecycle('inspect',teacherRoot,teacherDir);
sourceAfter=pfcs_result_lifecycle('inspect',trainingRoot,sourceDirectory);
assert(string(teacherAfter.integrity_status)=="MATCH" && string(sourceAfter.integrity_status)=="MATCH");
report=struct('directory',string(directory),'logical_figure_count',8, ...
    'png_resolution_dpi',600,'pdf_content',"VECTOR", ...
    'source',identity,'comparison',rows,'selected_policy_label',label, ...
    'conclusion_allowed',false);
target=fullfile(directory,'report.mat');assertWrite(g,target);save(target,'report');
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
end

function trajectory(data,speeds,titleText,label,g,name)
widePath=name=="compound_omega";
if widePath
    f=canvas(18,8);
else
    f=canvas(18,13);
    tiledlayout(2,3,'TileSpacing','compact','Padding','compact');
end
cleanup=onCleanup(@()close(f));
for v=1:3
    d=data{v};
    [x,y,curve]=referenceXY(d.path);
    for zoom=0:1
        if widePath
            position=[0.065+(v-1)*0.315,0.71,0.27,0.12];
            if zoom,position(2:4)=[0.13,0.27,0.43];end
            ax=axes(f,'Units','normalized','Position',position);
        else
            ax=nexttile(v+3*zoom);
        end
        h1=plot(x,y,'k:','LineWidth',1);hold on;
        h2=plot(d.fixed.truth.control_point_x_m,d.fixed.truth.control_point_y_m, ...
            '-','Color',[0 .35 .65],'LineWidth',1.05);
        h3=plot(d.policy.truth.control_point_x_m,d.policy.truth.control_point_y_m, ...
            '--','Color',[.85 .33 .1],'LineWidth',1.05);
        handles=[h1,h2,h3]; labels=["Reference","Fixed-MPC",label];
        if isfield(d,'mhe')
            h4=plot(d.mhe.truth.control_point_x_m,d.mhe.truth.control_point_y_m, ...
                '-.','Color',[.15 .55 .3],'LineWidth',1.05);
            handles=[h1,h2,h4,h3]; labels=["Reference","Fixed-MPC","MHE-MPC",label];
            markEndpoint(d.mhe,d.mhe_complete,[.15 .55 .3]);
        end
        markEndpoint(d.fixed,d.fixed_complete,[0 .35 .65]);
        markEndpoint(d.policy,d.policy_complete,[.85 .33 .1]);
        axis equal;axis tight;
        if isempty(curve),daspect('auto');end
        grid on;xlabel('X (m)');ylabel('Y (m)');
        if zoom
            if isempty(curve),center=[12,0]; half=[8,0.6];
            else
                % Bound the first whole turn, including all Omega lobes.
                gap=find(diff(curve)>30,1);
                firstTurn=curve;
                if ~isempty(gap),firstTurn=curve(1:gap);end
                lo=[min(x(firstTurn)),min(y(firstTurn))];
                hi=[max(x(firstTurn)),max(y(firstTurn))];
                center=(lo+hi)/2;half=max((hi-lo)/2+1,3);
            end
            xlim(center(1)+[-half(1),half(1)]);
            ylim(center(2)+[-half(2),half(2)]);
            if isempty(curve),daspect('auto');end
            title('Tracking detail');
        else
            title(sprintf('%.2f m/s',speeds(v)));
        end
        if v==1 && zoom==0
            lg=legend(ax,handles,labels, ...
                'Orientation','horizontal','Box','off','FontSize',8);
            if widePath
                lg.Units='normalized';lg.Position=[0.08,0.875,0.84,0.045];
                ax.Position=position;
            else
                lg.Layout.Tile='north';
            end
        end
    end
end
if widePath
    annotation(f,'textbox',[0,0.945,1,0.05],'String',titleText, ...
        'EdgeColor','none','HorizontalAlignment','center', ...
        'FontName','Times New Roman','FontSize',11);
else
    sgtitle(titleText,'FontName','Times New Roman','FontSize',11);
end
finish(f,g,name+"_trajectories");
end

function responses(data,speeds,titleText,label,g,name)
f=canvas(18,17);cleanup=onCleanup(@()close(f));
tiledlayout(3,3,'TileSpacing','compact','Padding','compact');
fields={'ey_truth_m','epsi_truth_rad','delta_cmd_rad'};
units=["Lateral error (m)","Heading error (deg)","Steering command (deg)"];
for row=1:3
    for v=1:3
        nexttile((row-1)*3+v);
        d=data{v};scale=1;if row>1,scale=180/pi;end
        h1=plot(d.fixed.controller.time_from_score_start_s, ...
            d.fixed.controller.(fields{row})*scale,'-','Color',[0 .35 .65],'LineWidth',1.05);hold on;
        h2=plot(d.policy.controller.time_from_score_start_s, ...
            d.policy.controller.(fields{row})*scale,'--','Color',[.85 .33 .1],'LineWidth',1.05);
        handles=[h1,h2]; labels=["Fixed-MPC",label];
        if isfield(d,'mhe')
            h3=plot(d.mhe.controller.time_from_score_start_s, ...
                d.mhe.controller.(fields{row})*scale,'-.','Color',[.15 .55 .3],'LineWidth',1.05);
            handles=[h1,h3,h2]; labels=["Fixed-MPC","MHE-MPC",label];
            if row==3
                owners={d.fixed,d.mhe,d.policy}; colors=[0 .35 .65;.15 .55 .3;.85 .33 .1];
                for k=1:3
                    plot(owners{k}.truth.time_from_score_start_s, ...
                        owners{k}.truth.delta_rad*180/pi,':','Color',colors(k,:), ...
                        'LineWidth',.7,'HandleVisibility','off');
                end
                title('Command / dotted actual');
            end
        end
        if ~d.fixed_complete
            plot(d.fixed.controller.time_from_score_start_s(end), ...
                d.fixed.controller.(fields{row})(end)*scale,'x','Color',[0 .35 .65],'MarkerSize',6);
        end
        if ~d.policy_complete
            plot(d.policy.controller.time_from_score_start_s(end), ...
                d.policy.controller.(fields{row})(end)*scale,'x','Color',[.85 .33 .1],'MarkerSize',6);
        end
        grid on;xlabel('Time (s)');ylabel(units(row));
        if row==1,title(sprintf('%.2f m/s',speeds(v)));end
        if row==1 && v==1
            lg=legend(handles,labels, ...
                'Orientation','horizontal','FontSize',8,'Box','off');
            lg.Layout.Tile='north';
        end
    end
end
sgtitle(titleText,'FontName','Times New Roman','FontSize',11);
finish(f,g,name+"_tracking_errors_commands");
end

function [x,y,curve]=referenceXY(path)
s=linspace(0,path.totalLength,3000);x=zeros(size(s));y=x;kappa=x;
for k=1:numel(s),q=reference_path_eval(path,s(k));x(k)=q.X;y(k)=q.Y;kappa(k)=q.kappa;end
curve=find(abs(kappa)>0.01);
end

function markEndpoint(series,complete,color)
if ~complete
    plot(series.truth.control_point_x_m(end),series.truth.control_point_y_m(end), ...
        'x','Color',color,'MarkerSize',6,'HandleVisibility','off');
end
end

function f=canvas(width,height)
f=figure('Visible','off','Color','w','Units','centimeters','Position',[1,1,width,height]);
end

function finish(f,g,name)
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',8,'LineWidth',0.6);
png=fullfile(g.directory,name+".png");assertWrite(g,png);exportgraphics(f,png,'Resolution',600);
pdf=fullfile(g.directory,name+".pdf");assertWrite(g,pdf);exportgraphics(f,pdf,'ContentType','vector');
end

function assertWrite(g,target)
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
end
