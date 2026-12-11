function report = plot_fixed_mhe_tracking_revision(fixedDir,mheDir)
%PLOT_FIXED_MHE_TRACKING_REVISION Native tracking-only paired publication plots.
% No simulation, smoothing, extrapolation, or writes to source matrices.
root = fileparts(mfilename('fullpath'));
plan = compare_fixed_mhe_path_speed_matrix(fixedDir,mheDir,'plan');
f = plan.fixed_summary; m = plan.mhe_summary;
assert(plan.numerical_mpc_structure_equal_at_t0);
assert(isequal(f.random_seed,m.random_seed) && isequal(f.rho_calpha,m.rho_calpha) && ...
    isequal(f.initial_ey_m,m.initial_ey_m) && isequal(f.initial_epsi_rad,m.initial_epsi_rad));
resultRoot = fullfile(root,'results','fixed_vs_mhe_tracking_revision');
if ~isfolder(resultRoot), mkdir(resultRoot); end
out = fullfile(resultRoot,['run_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
[~,lease] = pfcs_result_lifecycle('create',resultRoot,out, ...
    struct('purpose','NATIVE_TRACKING_COMPARISON','conclusion_allowed',false, ...
    'fixed_source',fixedDir,'mhe_source',mheDir));
cleanup = onCleanup(@() pfcs_result_lifecycle('release',resultRoot,out,lease));
pairs = cell(height(f),2);
metricRebuildError = zeros(height(f),2);
physicalPeaks = zeros(height(f),4);
for j = 1:height(f)
    a = load(fullfile(fixedDir,f.raw_mat_relative_path(j)),'record');
    b = load(fullfile(mheDir,m.raw_mat_relative_path(j)),'record');
    assert(a.record.run.meta.controller_summary.initial_parameter_snapshot_sha256 == ...
        b.record.run.meta.controller_summary.initial_parameter_snapshot_sha256);
    pairs{j,1} = pfcs_performance_series(a.record.run,a.record.metrics);
    pairs{j,2} = pfcs_performance_series(b.record.run,b.record.metrics);
    ma = pfcs_metrics(a.record.run); mb = pfcs_metrics(b.record.run);
    metricRebuildError(j,:) = [abs(ma.tracking_true_ey_rmse_m-f.truth_ey_rmse_m(j)), ...
        abs(mb.tracking_true_ey_rmse_m-m.truth_ey_rmse_m(j))];
    assert(a.record.run.meta.harness.solver == "ode15s" && ...
        b.record.run.meta.harness.solver == "ode15s");
    physicalPeaks(j,:) = [max(abs(a.record.run.logs.truth.values(:,7))), ...
        max(abs(b.record.run.logs.truth.values(:,7))), ...
        max(abs(a.record.run.logs.truth.values(:,8))), ...
        max(abs(b.record.run.logs.truth.values(:,8)))];
end
assert(all(metricRebuildError < 1e-10,'all'));
assert(all(physicalPeaks(:,1:2) <= 33*pi/180+1e-10,'all'));
assert(all(physicalPeaks(:,3:4) <= 16*pi/180+1e-10,'all'));
comparison = table(f.path_id,f.speed_mps,f.termination_reason,m.termination_reason, ...
    f.path_completion_percent,m.path_completion_percent, ...
    f.truth_ey_rmse_m,m.truth_ey_rmse_m, ...
    f.truth_ey_peak_abs_m,m.truth_ey_peak_abs_m, ...
    rad2deg(f.truth_epsi_rmse_rad),rad2deg(m.truth_epsi_rmse_rad), ...
    'VariableNames',{'path_id','speed_mps','fixed_termination','mhe_termination', ...
    'fixed_completion_percent','mhe_completion_percent','fixed_ey_rmse_m','mhe_ey_rmse_m', ...
    'fixed_ey_peak_m','mhe_ey_peak_m','fixed_epsi_rmse_deg','mhe_epsi_rmse_deg'});
comparison.both_path_end = comparison.fixed_termination == "PATH_END_REACHED" & ...
    comparison.mhe_termination == "PATH_END_REACHED";
comparison.ey_rmse_change_percent = 100*(comparison.mhe_ey_rmse_m-comparison.fixed_ey_rmse_m) ...
    ./comparison.fixed_ey_rmse_m;
comparison.ey_rmse_change_percent(~comparison.both_path_end) = NaN;
comparison.fixed_actual_angle_peak_deg = rad2deg(physicalPeaks(:,1));
comparison.mhe_actual_angle_peak_deg = rad2deg(physicalPeaks(:,2));
comparison.fixed_actual_rate_peak_deg_s = rad2deg(physicalPeaks(:,3));
comparison.mhe_actual_rate_peak_deg_s = rad2deg(physicalPeaks(:,4));
target = fullfile(out,'tracking_comparison.csv'); guard(target);
writetable(comparison,target);
paths = unique(f.path_id,'stable');
files = strings(0,1);
for p = 1:numel(paths)
    indices = find(f.path_id == paths(p));
    [~,order] = sort(f.speed_mps(indices)); indices = indices(order);
    name = char(paths(p));
    omega = contains(name,'omega');
    straight = startsWith(name,'straight');
    straightRange = 1;
    if straight
        for jj = indices(:).'
            straightRange = max([straightRange;abs(pairs{jj,1}.truth.control_point_y_m); ...
                abs(pairs{jj,2}.truth.control_point_y_m)]);
        end
    end
    nRows = 2+double(omega)-double(straight);
    fig = figure('Visible','off','Color','w','Units','inches', ...
        'Position',[1 1 10 2.7*nRows]);
    layout = tiledlayout(fig,nRows,3,'TileSpacing','compact','Padding','compact');
    title(layout,pathTitle(name),'Interpreter','none','FontWeight','normal');
    for col = 1:3
        idx = indices(col); a = pairs{idx,1}; b = pairs{idx,2};
        ax = nexttile(layout,col); drawTrajectory(ax,a,b);
        if omega, xlim(ax,[-25 82]); ylim(ax,[-35 40]); end
        title(ax,sprintf('v = %.2f m/s',f.speed_mps(idx)));
        if straight
            axis(ax,'normal'); ylim(ax,1.05*straightRange*[-1 1]);
            title(ax,{sprintf('v = %.2f m/s',f.speed_mps(idx)),'Y-axis expanded'});
        end
        if col == 1, legend(ax,{'Reference','Fixed-MPC','MHE-MPC'},'Location','best'); end
        if ~straight
            ax = nexttile(layout,3+col); drawTrajectory(ax,a,b);
            if omega
                zoomAt(ax,a.reference,1);
                title(ax,'First turn');
                ax = nexttile(layout,6+col); drawTrajectory(ax,a,b);
                zoomAt(ax,a.reference,-1); title(ax,'Second turn');
            else
                xlim(ax,[17 29]);
                if contains(name,'left'), ylim(ax,[-2 10]); else, ylim(ax,[-10 2]); end
                title(ax,'Turn detail');
            end
        end
    end
    files = [files;emit(fig,[name '_trajectory'])]; %#ok<AGROW>
    fig = figure('Visible','off','Color','w','Units','inches','Position',[1 1 10 7]);
    layout = tiledlayout(fig,3,3,'TileSpacing','compact','Padding','compact');
    title(layout,pathTitle(name),'Interpreter','none','FontWeight','normal');
    fields = {'ey_truth_m','epsi_truth_rad','delta_cmd_rad'};
    scales = [1 180/pi 180/pi]; labels = {'e_y (m)','e_\psi (deg)','\delta_{cmd} (deg)'};
    for row = 1:3
        axs = gobjects(3,1);
        peak = 0;
        for col = 1:3
            idx = indices(col); a = pairs{idx,1}; b = pairs{idx,2};
            peak = max([peak;abs(scales(row)*a.controller.(fields{row})); ...
                abs(scales(row)*b.controller.(fields{row}))]);
            ax = nexttile(layout,(row-1)*3+col); axs(col) = ax;
            plot(ax,a.controller.t_s,scales(row)*a.controller.(fields{row}), ...
                '-','Color',[0 .32 .7],'LineWidth',1.3); hold(ax,'on');
            plot(ax,b.controller.t_s,scales(row)*b.controller.(fields{row}), ...
                '--','Color',[.85 .25 .08],'LineWidth',1.3);
            if row == 3
                yline(ax,32,':','Color',[.5 .5 .5],'HandleVisibility','off');
                yline(ax,-32,':','Color',[.5 .5 .5],'HandleVisibility','off');
            else
                yline(ax,0,':','Color',[.6 .6 .6],'HandleVisibility','off');
            end
            if a.summary.path_completion_percent < 99.99
                xline(ax,a.controller.t_s(end),':','Fixed stopped','Color',[0 .32 .7], ...
                    'HandleVisibility','off','LabelVerticalAlignment','bottom', ...
                    'LabelHorizontalAlignment','left');
            end
            if b.summary.path_completion_percent < 99.99
                xline(ax,b.controller.t_s(end),':','MHE stopped','Color',[.85 .25 .08], ...
                    'HandleVisibility','off','LabelVerticalAlignment','top', ...
                    'LabelHorizontalAlignment','left');
            end
            xlim(ax,[0 1.08*max(a.controller.t_s(end),b.controller.t_s(end))]);
            xlabel(ax,'Time (s)'); ylabel(ax,labels{row}); style(ax);
            if row == 1, title(ax,sprintf('v = %.2f m/s',f.speed_mps(idx))); end
            if row == 1 && col == 1, legend(ax,{'Fixed-MPC','MHE-MPC'},'Location','best'); end
        end
        increments = [0.1 5 5];
        limit = increments(row)*ceil(1.08*max(peak,eps)/increments(row));
        if row == 3, limit = max(limit,35); end
        set(axs,'YLim',[-limit limit]);
    end
    files = [files;emit(fig,[name '_responses'])]; %#ok<AGROW>
end
report = struct('directory',out,'fixed_source',fixedDir,'mhe_source',mheDir, ...
    'comparison',comparison,'files',files,'metric_rebuild_error',metricRebuildError, ...
    'conclusion_allowed',false);
% Supplement legacy matrix provenance, which predates the RK4 entry points.
report.integration_source.fixed = fileread(fullfile(root,'src','controller_prediction_step.m'));
report.integration_source.mhe = fileread(fullfile(root,'src','anmpc_prediction_step.m'));
report.harness_source = fileread(fullfile(root,'src','fixed_mpc_scenario_runner.m'));
report.book_pdf = fullfile(out,'tracking_comparison.pdf');
target = fullfile(out,'tracking_data.mat'); guard(target);
save(target,'report','pairs','plan','-v7.3');
report.lifecycle = pfcs_result_lifecycle('seal',resultRoot,out,lease);
disp(out);
    function guard(target)
        pfcs_result_lifecycle('assert_writable',resultRoot,out,lease,target);
    end
    function pathsOut = emit(fig,stem)
        pathsOut = string({fullfile(out,[stem '.png']);fullfile(out,[stem '.pdf'])});
        guard(pathsOut(1)); exportgraphics(fig,pathsOut(1),'Resolution',600);
        guard(pathsOut(2)); exportgraphics(fig,pathsOut(2),'ContentType','vector');
        book = fullfile(out,'tracking_comparison.pdf');
        guard(book); exportgraphics(fig,book,'ContentType','vector','Append',true);
        close(fig);
    end
end

function label = pathTitle(name)
if contains(name,'omega')
    label = 'Double-omega path (3 m row spacing)';
elseif contains(name,'left')
    label = 'Left turn (R = 5.2 m)';
elseif contains(name,'right')
    label = 'Right turn (R = 5.2 m)';
else
    label = 'Straight path (60 m)';
end
end

function drawTrajectory(ax,a,b)
plot(ax,a.reference.x_m,a.reference.y_m,'k:','LineWidth',1.3); hold(ax,'on');
plot(ax,a.truth.control_point_x_m,a.truth.control_point_y_m, ...
    '-','Color',[0 .32 .7],'LineWidth',1.4);
plot(ax,b.truth.control_point_x_m,b.truth.control_point_y_m, ...
    '--','Color',[.85 .25 .08],'LineWidth',1.4);
if a.summary.path_completion_percent < 99.99
    plot(ax,a.truth.control_point_x_m(end),a.truth.control_point_y_m(end),'x', ...
        'Color',[0 .32 .7],'MarkerSize',8,'HandleVisibility','off');
end
if b.summary.path_completion_percent < 99.99
    plot(ax,b.truth.control_point_x_m(end),b.truth.control_point_y_m(end),'x', ...
        'Color',[.85 .25 .08],'MarkerSize',8,'HandleVisibility','off');
end
axis(ax,'equal');
xx = [a.reference.x_m(:);a.truth.control_point_x_m(:);b.truth.control_point_x_m(:)];
yy = [a.reference.y_m(:);a.truth.control_point_y_m(:);b.truth.control_point_y_m(:)];
xpad = max(0.5,0.04*(max(xx)-min(xx)));
ypad = max(0.5,0.04*(max(yy)-min(yy)));
xlim(ax,[min(xx)-xpad max(xx)+xpad]); ylim(ax,[min(yy)-ypad max(yy)+ypad]);
xlabel(ax,'X (m)'); ylabel(ax,'Y (m)'); style(ax);
end

function zoomAt(ax,reference,side)
if side > 0
    [~,idx] = max(reference.x_m);
else
    [~,idx] = min(reference.x_m);
end
cx = reference.x_m(idx)-side*4;
cy = reference.y_m(idx);
xlim(ax,cx+[-9 9]); ylim(ax,cy+[-9 9]);
end

function style(ax)
set(ax,'FontName','Times New Roman','FontSize',10,'LineWidth',0.8, ...
    'Box','on','XGrid','on','YGrid','on','GridAlpha',0.12);
end
