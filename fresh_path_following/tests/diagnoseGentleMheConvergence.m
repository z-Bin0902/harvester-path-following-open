function report = diagnoseGentleMheConvergence()
%DIAGNOSEGENTLEMHECONVERGENCE Saved-data diagnostics only; no estimator replay.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,fullfile(root,'src'));
source=fullfile(root,'results','mhe_anmpc_path_speed_matrix','gentle_final_20260911_154944_449');
fixed=fullfile(root,'results','fixed_mpc_path_speed_matrix','gentle_20260911_144754_812');
z=load(fullfile(source,'report.mat'),'report'); original=z.report;
z=load(fullfile(fixed,'report.mat'),'report'); baseline=z.report;
cfg=mhe_config(init_pfcs18_params());
declaration=struct('source',source,'fixed',fixed,'closed_loop_simulations',0, ...
    'estimator_replays',0,'tail_seconds',10,'bound_margin',cfg.runtime.parameterGate.boundMargin, ...
    'optimality_diagnostic_threshold',cfg.runtime.acceptFirstOrderOptimality, ...
    'scoring','METRICS_POLICY','conclusion_allowed',false, ...
    'note','Descriptive finite-record diagnostics, not an asymptotic convergence test.');
sourceBefore=pfcs_result_lifecycle('inspect',fileparts(source),source);
fixedBefore=pfcs_result_lifecycle('inspect',fileparts(fixed),fixed);
assert(sourceBefore.manifest_verified && fixedBefore.manifest_verified);
protected=original.declaration.protected_sources;
for j=1:height(protected)
    assert(sha(fullfile(root,protected.path(j)))==protected.sha256(j));
end
outRoot=fullfile(root,'results','mhe_convergence_diagnosis');
if ~isfolder(outRoot), mkdir(outRoot); end
out=fullfile(outRoot,"run_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
[~,lease]=pfcs_result_lifecycle('create',outRoot,out,struct('purpose','MHE_SAVED_CONVERGENCE_DIAGNOSIS','conclusion_allowed',false));
cleanup=onCleanup(@()pfcs_result_lifecycle('release',outRoot,out,lease)); %#ok<NASGU>
permit('predeclared.mat'); save(fullfile(out,'predeclared.mat'),'declaration');
rows=struct([]); parameterRows=struct([]); phaseRows=struct([]); curves=cell(12,1);
for n=1:12
    raw=fullfile(source,original.summary.raw_mat_relative_path(n));
    z=load(raw,'record'); rec=z.record;
    z=load(fullfile(fixed,baseline.summary.raw_mat_relative_path(n)),'record'); fixedRecord=z.record;
    metrics=pfcs_metrics(rec.run);
    s=pfcs_performance_series(rec.run,metrics,'METRICS_POLICY');
    assert(abs(sqrt(mean(s.controller.ey_truth_m.^2))-metrics.tracking_true_ey_rmse_m)<1e-10);
    thetaRef=rec.run.meta.controller_summary.mhe_reference_theta0(:)';
    thetaInitial=rec.run.meta.controller_summary.theta0(:)';
    assert(max(abs(thetaInitial-fixedRecord.run.meta.controller_summary.theta0(:)'))<1e-12);
    assert(max(abs(thetaRef-cfg.theta0(:)'))<1e-12);
    assert(rec.run.meta.mhe_shadow.mode=="M4");
    e=rec.run.logs.mhe.estimate; d=rec.run.logs.mhe.diagnostic;
    assert(isequal(e.t,d.t) && numel(unique(d.t))==numel(d.t));
    idx=d.t>=s.scoring.start_time_s-1e-9 & d.t<=s.scoring.end_time_s+1e-9;
    t=d.t(idx); v=d.values(idx,:); theta=e.values(idx,9:12);
    rho=(theta-thetaRef)./abs(thetaRef);
    solved=v(:,5)>0 & v(:,13)>0;
    valid=solved & v(:,2)>0.5 & e.values(idx,2)>0.5;
    assert(all(isfinite(theta(valid,:)),'all'));
    tail=valid & t>=s.scoring.end_time_s-declaration.tail_seconds-1e-9;
    boundary=rho<=cfg.runtime.parameterLower(:)'+declaration.bound_margin | ...
        rho>=cfg.runtime.parameterUpper(:)'-declaration.bound_margin;
    kappa=interp1(s.controller.t_s,s.controller.kappa_ref_per_m,t,'nearest');
    ey=interp1(s.controller.t_s,s.controller.ey_truth_m,t,'nearest');
    [found,sensorIdx]=ismember(round(t*1e8),round(rec.run.logs.sensor.t*1e8));
    assert(all(found));
    sensor=rec.run.logs.sensor.values(sensorIdx,5:7);
    estState=e.values(idx,6:8);
    stateError=estState-sensor;
    row=struct('scenario',string(rec.declaration.scenario_id),'path',string(rec.declaration.path_id), ...
        'speed_mps',rec.declaration.speed_mps,'end_s',s.scoring.end_time_s,'end_reason',s.scoring.end_reason, ...
        'solves',sum(solved),'valid_estimates',sum(valid),'rejected_estimates',sum(solved & ~valid), ...
        'exitflag_zero_pct',100*mean(v(solved,6)==0), ...
        'exitflag_positive_pct',100*mean(v(solved,6)>0), ...
        'iteration_limit_pct',100*mean(v(solved,12)>=cfg.runtime.maxIterations), ...
        'optimality_small_pct',100*mean(v(solved,11)<=declaration.optimality_diagnostic_threshold), ...
        'median_optimality',median(v(solved,11)), ...
        'median_total_cost',median(v(solved,10)), ...
        'any_parameter_bound_pct',100*mean(any(boundary(valid,:),2)), ...
        'tail_any_parameter_bound_pct',100*mean(any(boundary(tail,:),2)), ...
        'full_information_rank_pct',100*mean(v(valid,21)==4), ...
        'tail_full_information_rank_pct',100*mean(v(tail,21)==4), ...
        'median_information_rank',median(v(valid,21)), ...
        'tail_max_rho_range',max(max(rho(tail,:),[],1)-min(rho(tail,:),[],1)), ...
        'tail_max_rho_std',max(std(rho(tail,:),0,1)), ...
        'tail_max_rho_net_change',max(abs(rho(find(tail,1,'last'),:)-rho(find(tail,1,'first'),:))), ...
        'vx_estimate_sensor_rmse_mps',sqrt(mean(stateError(valid,1).^2)), ...
        'vy_estimate_sensor_rmse_mps',sqrt(mean(stateError(valid,2).^2)), ...
        'r_estimate_sensor_rmse_radps',sqrt(mean(stateError(valid,3).^2)), ...
        'tail_total_cost_median',median(v(tail,10)), ...
        'raw_sha256',sha(raw));
    rows=[rows;row]; %#ok<AGROW>
    for p=1:4
        q=struct('scenario',row.scenario,'parameter',p,'reference',thetaRef(p), ...
            'mpc_initial',thetaInitial(p),'last_estimate',theta(find(valid,1,'last'),p), ...
            'bound_pct',100*mean(boundary(valid,p)),'tail_bound_pct',100*mean(boundary(tail,p)), ...
            'tail_rho_mean',mean(rho(tail,p)),'tail_rho_std',std(rho(tail,p)), ...
            'tail_rho_range',max(rho(tail,p))-min(rho(tail,p)), ...
            'tail_rho_net_change',rho(find(tail,1,'last'),p)-rho(find(tail,1,'first'),p));
        parameterRows=[parameterRows;q]; %#ok<AGROW>
    end
    % Contiguous signed-curvature phases; no artificial steady-state claim.
    phase=sign(kappa); phase(abs(kappa)<1e-6)=0;
    edges=[1;find(diff(phase)~=0)+1;numel(t)+1];
    for b=1:numel(edges)-1
        use=false(size(t)); use(edges(b):edges(b+1)-1)=true; use=use & valid;
        if ~any(use), continue; end
        q=struct('scenario',row.scenario,'phase_index',b,'curvature_sign',phase(edges(b)), ...
            'first_valid_s',t(find(use,1)),'last_valid_s',t(find(use,1,'last')), ...
            'sample_count',sum(use),'full_rank_pct',100*mean(v(use,21)==4), ...
            'any_parameter_bound_pct',100*mean(any(boundary(use,:),2)), ...
            'max_rho_range',max(max(rho(use,:),[],1)-min(rho(use,:),[],1)), ...
            'median_total_cost',median(v(use,10)));
        phaseRows=[phaseRows;q]; %#ok<AGROW>
    end
    curves{n}=struct('scenario',row.scenario,'path',row.path,'speed',row.speed_mps, ...
        't',t,'theta',theta,'rho',rho,'valid',valid,'solved',solved,'tail',tail, ...
        'boundary',boundary,'theta_reference',thetaRef,'theta_initial',thetaInitial, ...
        'diagnostic',v,'diagnostic_names',{fieldnames(d.named)}, ...
        'state_error_vs_sensor',stateError,'curvature',kappa,'ey',ey, ...
        'end_reason',row.end_reason,'fixed_tracking', ...
        pfcs_performance_series(fixedRecord.run,fixedRecord.metrics,'METRICS_POLICY'));
end
report=struct('directory',out,'declaration',declaration,'summary',struct2table(rows), ...
    'parameter_summary',struct2table(parameterRows),'phases',struct2table(phaseRows), ...
    'curves',{curves},'missing_evidence', ...
    'Per-channel in-window residual vectors, full window optimum/arrival covariance and held-out prediction errors are not logged. State errors here are posterior endpoint errors, not innovations.', ...
    'conclusion_allowed',false);
permit('summary.csv'); writetable(report.summary,fullfile(out,'summary.csv'));
permit('parameters.csv'); writetable(report.parameter_summary,fullfile(out,'parameters.csv'));
permit('phases.csv'); writetable(report.phases,fullfile(out,'phases.csv'));
pathIds=unique(report.summary.path,'stable');
for k=1:numel(pathIds)
    indexes=find(report.summary.path==pathIds(k));
    f=figure('Visible','off','Color','w','Position',[20 20 1450 1250]);
    tl=tiledlayout(f,6,3,'TileSpacing','compact','Padding','compact');
    for c=1:3
        a=curves{indexes(c)}; plotRho=a.rho; plotRho(~a.valid,:)=NaN;
        for p=1:4
            ax=nexttile(tl,(p-1)*3+c);
            plot(ax,a.t,plotRho(:,p),'Color',[0 .35 .7],'LineWidth',1.05); hold(ax,'on');
            yline(ax,(a.theta_initial(p)-a.theta_reference(p))/abs(a.theta_reference(p)), ...
                '--','Color',[.4 .4 .4],'LineWidth',1);
            yline(ax,-1,':','Color',[.75 .25 .15]); yline(ax,.8,':','Color',[.75 .25 .15]);
            ylim(ax,[-1.1 .9]); xlim(ax,[0 a.t(end)]); grid(ax,'on');
            ylabel(ax,sprintf('\\rho_%d',p));
            if p==1
                suffix=""; if a.end_reason~="PATH_END", suffix=" | failed prefix"; end
                title(ax,sprintf('v = %.2f m/s%s',a.speed,suffix),'FontWeight','normal');
            end
        end
        ax=nexttile(tl,12+c); plot(ax,a.t,a.curvature,'k','LineWidth',1.1);
        grid(ax,'on'); ylabel(ax,'\kappa (m^{-1})'); xlim(ax,[0 a.t(end)]);
        ax=nexttile(tl,15+c); plot(ax,a.t,a.ey,'Color',[0 .35 .7],'LineWidth',1.1); hold(ax,'on');
        fs=a.fixed_tracking.controller; keep=fs.t_s<=a.t(end)+1e-9;
        plot(ax,fs.t_s(keep),fs.ey_truth_m(keep),'--','Color',[.75 .3 .05],'LineWidth',1);
        grid(ax,'on'); ylabel(ax,'e_y (m)'); xlabel(ax,'Time (s)'); xlim(ax,[0 a.t(end)]);
        if c==1, legend(ax,{'MHE-MPC','Fixed-MPC (same time span)'},'Location','best','FontSize',8); end
    end
    title(tl,strrep(pathIds(k),'_',' ') + " | normalized parameter estimates and tracking",'FontWeight','normal');
    subtitle(tl,'Blue: valid estimates; gray dashed: shared MPC initial value; red dotted: estimator bounds. \rho_i=(\theta_i-\theta_{ref,i})/|\theta_{ref,i}|');
    set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',10);
    filename=pathIds(k)+"_parameters.png"; permit(filename);
    exportgraphics(f,fullfile(out,filename),'Resolution',300);
    filename=pathIds(k)+"_parameters.pdf"; permit(filename);
    exportgraphics(f,fullfile(out,filename),'ContentType','vector'); close(f);
end
for j=1:height(protected), assert(sha(fullfile(root,protected.path(j)))==protected.sha256(j)); end
report.source_integrity_after=pfcs_result_lifecycle('inspect',fileparts(source),source);
report.fixed_integrity_after=pfcs_result_lifecycle('inspect',fileparts(fixed),fixed);
assert(report.source_integrity_after.manifest_verified && report.fixed_integrity_after.manifest_verified);
report.protected_sources_unchanged=true;
report.analysis_source_sha256=sha(mfilename('fullpath')+".m");
permit('report.mat'); save(fullfile(out,'report.mat'),'report','-v7.3');
pfcs_result_lifecycle('seal',outRoot,out,lease);
check=pfcs_result_lifecycle('inspect',outRoot,out); assert(check.manifest_verified);
disp(out); disp(report.summary(:,1:23));
    function permit(name)
        pfcs_result_lifecycle('assert_writable',outRoot,out,lease,fullfile(out,name));
    end
end
function result=sha(path)
f=fopen(path,'rb'); assert(f>=0); cleanup=onCleanup(@()fclose(f)); %#ok<NASGU>
bytes=fread(f,Inf,'*uint8'); md=java.security.MessageDigest.getInstance('SHA-256'); md.update(bytes);
result=lower(string(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[])));
end
