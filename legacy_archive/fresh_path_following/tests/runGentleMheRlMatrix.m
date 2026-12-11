function report=runGentleMheRlMatrix(action,mheDir,rlDir)
%RUNGENTLEMHERLMATRIX Approved bounded evaluation; never trains or tunes.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,fullfile(root,'src'));
fixedDir=fullfile(root,'results','fixed_mpc_path_speed_matrix','gentle_20260911_144754_812');
verified(fixedDir);
z=load(fullfile(fixedDir,'report.mat'),'report'); fixed=z.report;
if string(action)=="finalize_saved"
    report=finalizeSaved(root,fixed,mheDir); return;
end
if string(action)=="compare"
    report=compareRuns(root,fixed,mheDir,rlDir); return;
end
assert(ismember(string(action),["mhe","rl"]));
isMhe=string(action)=="mhe";
recovered=[];
if isMhe && nargin>=2 && strlength(string(mheDir))>0
    old=load(fullfile(mheDir,'predeclared.mat'),'declaration');
    assert(isequaln(old.declaration.scenarios,fixed.declaration.scenarios));
    assert(isequal(old.declaration.protected_sources,hashes(root,old.declaration.protected_sources.path)));
    oldFile=fullfile(mheDir,'scenarios','FIXED_MPC_STRAIGHT_L60_V0P80.mat');
    recovered=load(oldFile,'record');
    recovered.origin=hashes(root,string(oldFile));
end
policyDir=fullfile(root,'results','rl_td3_preview_training','run_20260906_005122_991');
policyAudit=verified(policyDir);
selected=load(fullfile(policyDir,'selected_policy.mat'),'state','selected_label');
assert(string(selected.selected_label)=="checkpoint_10");
policy=struct('schema_version',"PFCS_RL_TD3_PREVIEW_POLICY_V1", ...
    'cfg',selected.state.cfg,'actor',selected.state.actor,'UseExplorationPolicy',false);
assert(policy.cfg.Ts==0.2 && policy.cfg.observation_dimension==12);
weights=fixed.declaration.weights;
cfg=anmpc_config(); ccfg=controller_config(); fields=fieldnames(weights);
for k=1:numel(fields), cfg.(fields{k})=weights.(fields{k}); ccfg.(fields{k})=weights.(fields{k}); end
cfg.captureQpSnapshots=false; ccfg.captureQpSnapshots=false;
assert(isequaln(rmfield(cfg,'meta'),rmfield(ccfg,'meta')));
baseFiles=fixed.declaration.protected_sources;
assert(isequal(baseFiles,hashes(root,baseFiles.path)));
extras=["src/anmpc_sfun.m";"src/anmpc_nominal_model.m";"src/mhe_config.m"; ...
    "src/mhe_core_solve.m";"src/rl_td3_scenario_runner.m"; ...
    "src/rl_td3_preview_controller_sfun.m";"src/rl_td3_preview_observation.m"; ...
    "src/rl_td3_preview_action.m";"src/rl_td3_preview_config.m"];
protected=hashes(root,[baseFiles.path;extras]);
folder="mhe_anmpc_path_speed_matrix"; label="MHE-MPC";
if ~isMhe, folder="rl_td3_path_speed_matrix"; label="TD3-RL"; end
resultRoot=fullfile(root,'results',folder);
out=fullfile(resultRoot,"gentle_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,out,struct('purpose','GENTLE_FROZEN_COMPARISON','conclusion_allowed',false));
clean=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,out,lease));
harnessClean=onCleanup(@()fixed_mpc_scenario_runner('reset'));
declaration=struct('fixed_source',fixedDir,'scenarios',{fixed.declaration.scenarios}, ...
    'weights',weights,'controller',label,'mpc_config',cfg,'policy_source',policyDir, ...
    'policy_tree_sha256',policyAudit.content_tree_sha256,'selected_label',selected.selected_label, ...
    'policy_file_sha256',hashes(root,string(fullfile(policyDir,'selected_policy.mat'))), ...
    'protected_sources',protected,'wall_limits_s',fixed.declaration.wall_limits_s, ...
    'stagnation_window_s',60,'stagnation_progress_s',1e-4,'plant_solver',"ode15s", ...
    'training_runs',0,'all_simulations_fresh',true,'conclusion_allowed',false, ...
    'entry_source',fileread([mfilename('fullpath') '.m']));
save(fullfile(out,'predeclared.mat'),'declaration','-v7.3');
mkdir(fullfile(out,'scenarios')); mkdir(fullfile(out,'figures'));
rows=struct([]); series=cell(12,1); stopReason="";
for n=1:12
    d=declaration.scenarios{n}; a=d.row;
    disp("RUN "+label+" "+a.scenario_id);
    timedOut=false; stalled=false; progress=zeros(0,2); wall=tic;
    watchdog=timer('ExecutionMode','fixedSpacing','Period',5,'BusyMode','drop','TimerFcn',@observe);
    timerClean=onCleanup(@()disposeTimer(watchdog)); start(watchdog);
    initial=struct('ey',a.initial_ey_m,'ePsi',a.initial_epsi_rad);
    override=struct('rhoCalpha',a.rho_calpha);
    ctx=struct('tuning_set_id',"PAPER_MODEL_WEIGHT_ONLY_20260910", ...
        'candidate_id',"gentle_tracking",'phase',"NOMINAL_CANDIDATE",'weights',weights);
    try
        if isMhe && n==1 && ~isempty(recovered)
            run=recovered.record.run;
            timedOut=recovered.record.timed_out; stalled=recovered.record.stalled;
            progress=recovered.record.progress;
        elseif isMhe
            options=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC");
            run=fixed_mpc_scenario_runner(d.path,a.speed_mps,a.load_id,a.sensor_profile_id, ...
                a.random_seed,initial,override,a.requested_duration_s,ctx,options);
        else
            artifact=struct('role',"FROZEN_SELECTED_PREVIEW_POLICY",'run_id',"run_20260906_005122_991", ...
                'directory',string(policyDir),'lifecycle_state',"SEALED",'integrity_status',"MATCH", ...
                'content_tree_sha256',string(policyAudit.content_tree_sha256));
            ctx=struct('plant_solver',"ode15s",'wall_clock_limit_s',declaration.wall_limits_s(n), ...
                'training_exploration',false,'policy_artifact',artifact);
            run=rl_td3_scenario_runner(d.path,a.speed_mps,a.load_id,a.sensor_profile_id, ...
                a.random_seed,initial,a.requested_duration_s,policy,override,ctx);
        end
    catch exception
        disposeTimer(watchdog); clear timerClean;
        failure=struct('scenario',a,'identifier',exception.identifier,'message',exception.message, ...
            'stack',exception.stack,'progress',progress,'wall_seconds',toc(wall));
        save(fullfile(out,'execution_failure.mat'),'failure');
        stopReason=string(exception.identifier)+": "+string(exception.message); break;
    end
    disposeTimer(watchdog); clear timerClean;
    record=struct('schema_version',"PFCS_GENTLE_DUAL_MATRIX_RECORD_V1", ...
        'controller_classification',label,'declaration',a,'run_context',ctx,'run',run, ...
        'wall_seconds',toc(wall),'timed_out',timedOut,'stalled',stalled, ...
        'progress',progress,'conclusion_allowed',false);
    record.resumed_saved_simulation=isMhe && n==1 && ~isempty(recovered);
    if record.resumed_saved_simulation
        record.wall_seconds=recovered.record.wall_seconds;
        record.recovery_source=recovered.origin;
    end
    file=fullfile('scenarios',a.scenario_id+".mat");
    save(fullfile(out,file),'record','-v7.3'); % Preserve raw before assertions/analysis.
    metrics=pfcs_metrics(run); s=pfcs_performance_series(run,metrics,"METRICS_POLICY"); series{n}=s;
    cs=run.meta.controller_summary;
    isolation=run.meta.truth_isolation_wiring_verified && ~cs.runtime_truth_reads_allowed && ...
        ~cs.runtime_plant_parameter_reads_allowed;
    assert(isolation);
    source=load(fullfile(fixedDir,fixed.summary.raw_mat_relative_path(n)),'record');
    assert(max(abs(run.logs.truth.values(1,1:18)-source.record.run.logs.truth.values(1,1:18)))<1e-10);
    replayError=NaN; updateCount=NaN; thetaChange=NaN; snapshot="NOT_APPLICABLE";
    if isMhe
        if record.resumed_saved_simulation
            % The failed audit compared provenance labels as if numerical settings.
            % This raw run predates the fix; recover it without another simulation.
            actual=struct(); nom=struct('modelGain',cs.theta0);
            mcfg=mhe_config(init_pfcs18_params());
            expected=pfcs_controller_config_fingerprint(cfg);
            assert(isequaln(cs.behavior_snapshot,expected.behavior_snapshot));
        else
            models=find_system('SearchDepth',0,'Type','block_diagram');
            models=models(startsWith(string(models),'PFCS_FMPSR_')); assert(numel(models)==1);
            mw=get_param(models{1},'ModelWorkspace'); actual=evalin(mw,'fmpsr_anmpc_cfg');
            assert(isequaln(rmfield(actual,'meta'),rmfield(cfg,'meta')));
            nom=evalin(mw,'fmpsr_anmpc_nom'); mcfg=evalin(mw,'fmpsr_mcfg');
        end
        snapshot=string(cs.initial_parameter_snapshot_sha256);
        assert(snapshot==string(source.record.run.meta.controller_summary.initial_parameter_snapshot_sha256));
        assert(isequal(cs.weights,weights) && cs.runtime_parameter_updates_allowed);
        estimates=run.logs.mhe.estimate.values;
        previous=nom.modelGain; has=false; applied=zeros(size(estimates,1),4); used=false(size(estimates,1),1);
        for j=1:size(estimates,1)
            [theta,previous,has,info]=anmpc_parameter_input(estimates(j,:).',mcfg,previous,has,nom.modelGain);
            applied(j,:)=theta.'; used(j)=info.currentEstimateUsable;
        end
        updateCount=sum(used); thetaChange=max(abs(applied-nom.modelGain(:).'),[],'all');
        record.parameter_audit=struct('applied_theta_reconstructed',applied, ...
            'current_estimate_used',used,'actual_mpc_config',actual,'initial_nominal',nom, ...
            'live_harness_config_verified',~record.resumed_saved_simulation);
    else
        assert(~run.meta.training_exploration && run.meta.plant_solver=="ode15s");
        trace=run.logs.policy_trace.values; c=run.logs.controller.values;
        valid=c(:,11)>0.5 & c(:,5)>0.5;
        predicted=double(extractdata(predict(policy.actor,dlarray(single(trace(valid,1:12).'),'CB'))));
        replayError=max(abs(predicted(:)-trace(valid,13))); assert(replayError<5e-6);
        assert(max(abs(trace(:,14)))<=policy.cfg.action_upper_rad+1e-9);
        assert(max(abs(diff([0;trace(:,14)])))<=policy.cfg.action_step_rad+1e-9);
        timedOut=timedOut || run.meta.wall_clock_timeout_observed;
    end
    ct=s.controller; tr=s.truth; tail=ct.t_s>=ct.t_s(end)-10;
    constraints=max(abs(tr.delta_rad))<=deg2rad(33)+1e-8 && ...
        max(abs(tr.delta_dot_rad_s))<=deg2rad(16)+1e-8 && ...
        max(abs(ct.delta_cmd_rad))<=deg2rad(32)+1e-8 && ...
        max(abs(ct.delta_cmd_rate_rad_s))<=deg2rad(16)+1e-8;
    row=struct('scenario_order',n,'path_id',a.path_id,'speed_mps',a.speed_mps, ...
        'controller',label,'outcome_status',string(metrics.outcome_status), ...
        'termination_reason',string(run.termination.logical_reason), ...
        'path_completion_percent',metrics.tracking_path_completion_percent, ...
        'truth_ey_rmse_m',metrics.tracking_true_ey_rmse_m, ...
        'truth_ey_peak_abs_m',metrics.tracking_true_ey_peak_abs_m, ...
        'truth_epsi_rmse_rad',metrics.tracking_true_epsi_rmse_rad, ...
        'tail_ey_rmse_m',sqrt(mean(ct.ey_truth_m(tail).^2)), ...
        'plant_valid',all(tr.valid==1),'constraints_ok',constraints, ...
        'truth_isolation_verified',isolation,'initial_snapshot_sha256',snapshot, ...
        'mhe_usable_updates',updateCount,'max_theta_change',thetaChange, ...
        'frozen_action_max_error',replayError,'qp_success_fraction',NaN,'fallback_count',NaN, ...
        'wall_seconds',record.wall_seconds,'timed_out',timedOut,'stalled',stalled, ...
        'raw_mat_relative_path',string(file),'conclusion_allowed',false);
    if isMhe, row.qp_success_fraction=mean(ct.exitflag==1); row.fallback_count=sum(ct.fallback_code~=0); end
    assert(abs(sqrt(mean(ct.ey_truth_m.^2))-row.truth_ey_rmse_m)<1e-10);
    record.metrics=metrics; record.summary=row; record.timed_out=timedOut;
    save(fullfile(out,file),'record','-v7.3');
    rows=[rows;row]; %#ok<AGROW>
    writetable(struct2table(rows),fullfile(out,'scenario_summary.csv')); disp(jsonencode(row));
    singleFigure(s,label,a,fullfile(out,'figures',a.scenario_id));
    if timedOut || stalled, stopReason="Numerical time/progress guard: "+a.scenario_id; break; end
end
assert(isequal(protected,hashes(root,protected.path)));
verified(policyDir); verified(fixedDir);
report=struct('directory',out,'declaration',declaration,'summary',struct2table(rows), ...
    'series',{series},'complete_coverage',numel(rows)==12,'stop_reason',stopReason, ...
    'protected_sources_unchanged',true,'training_runs',0,'conclusion_allowed',false);
save(fullfile(out,'report.mat'),'report','-v7.3');
pfcs_result_lifecycle('seal',resultRoot,out,lease); verified(out); disp(out);
    function observe(~,~)
        models=find_system('SearchDepth',0,'Type','block_diagram');
        prefix='PFCS_RLTD3_EVAL_'; if isMhe, prefix='PFCS_FMPSR_'; end
        models=models(startsWith(string(models),prefix)); if numel(models)~=1, return; end
        elapsed=toc(wall); time=get_param(models{1},'SimulationTime');
        progress=[progress;elapsed time];
        prior=find(progress(:,1)<=elapsed-60 & progress(:,2)>0,1,'last');
        stalled=~isempty(prior) && time-progress(prior,2)<1e-4;
        timedOut=elapsed>=declaration.wall_limits_s(n);
        if stalled || timedOut, set_param(models{1},'SimulationCommand','stop'); end
    end
end

function report=finalizeSaved(root,fixed,sourceDir)
% Preserve all twelve already-run trajectories; no simulation or tuning.
z=load(fullfile(sourceDir,'predeclared.mat'),'declaration'); declaration=z.declaration;
assert(isequaln(declaration.scenarios,fixed.declaration.scenarios));
assert(isequal(declaration.protected_sources,hashes(root,declaration.protected_sources.path)));
declaration.finalization_source=string(sourceDir);
declaration.finalization_source_hashes=table();
declaration.scoring_selection="METRICS_POLICY";
declaration.analysis_source=hashes(root,"src/pfcs_performance_series.m");
declaration.finalization_entry_source=fileread([mfilename('fullpath') '.m']);
resultRoot=fullfile(root,'results','mhe_anmpc_path_speed_matrix');
out=fullfile(resultRoot,"gentle_final_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,out,struct('purpose','FINALIZE_SAVED_MHE_MATRIX','conclusion_allowed',false));
clean=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,out,lease));
mkdir(fullfile(out,'scenarios')); mkdir(fullfile(out,'figures'));
rows=struct([]); series=cell(12,1);
for n=1:12
    a=declaration.scenarios{n}.row; file=fullfile('scenarios',a.scenario_id+".mat");
    source=fullfile(sourceDir,file); sourceHash=hashes(root,string(source));
    z=load(source,'record'); record=z.record; run=record.run;
    assert(isequaln(record.declaration,a));
    metrics=pfcs_metrics(run); s=pfcs_performance_series(run,metrics,"METRICS_POLICY");
    ct=s.controller; tr=s.truth; cs=run.meta.controller_summary;
    assert(numel(ct.t_s)==metrics.scoring_sample_count);
    assert(abs(sqrt(mean(ct.ey_truth_m.^2))-metrics.tracking_true_ey_rmse_m)<1e-10);
    assert(isequal(cs.weights,declaration.weights) && cs.runtime_parameter_updates_allowed && ...
        ~cs.runtime_truth_reads_allowed && ~cs.runtime_plant_parameter_reads_allowed && run.meta.truth_isolation_wiring_verified);
    if isfield(record,'summary'), row=record.summary; else, row=rows(1); end
    row.scenario_order=n; row.path_id=a.path_id; row.speed_mps=a.speed_mps;
    row.outcome_status=string(metrics.outcome_status); row.termination_reason=string(run.termination.logical_reason);
    row.path_completion_percent=metrics.tracking_path_completion_percent;
    row.truth_ey_rmse_m=metrics.tracking_true_ey_rmse_m;
    row.truth_ey_peak_abs_m=metrics.tracking_true_ey_peak_abs_m;
    row.truth_epsi_rmse_rad=metrics.tracking_true_epsi_rmse_rad;
    row.tail_ey_rmse_m=sqrt(mean(ct.ey_truth_m(ct.t_s>=ct.t_s(end)-10).^2));
    row.plant_valid=all(tr.valid==1);
    row.constraints_ok=max(abs(tr.delta_rad))<=deg2rad(33)+1e-8 && ...
        max(abs(tr.delta_dot_rad_s))<=deg2rad(16)+1e-8 && ...
        max(abs(ct.delta_cmd_rad))<=deg2rad(32)+1e-8 && max(abs(ct.delta_cmd_rate_rad_s))<=deg2rad(16)+1e-8;
    row.initial_snapshot_sha256=string(cs.initial_parameter_snapshot_sha256);
    row.wall_seconds=record.wall_seconds; row.timed_out=record.timed_out; row.stalled=record.stalled;
    row.raw_mat_relative_path=string(file);
    % Solver success is meaningful only when the feedback/reference enables MPC.
    t=run.logs.controller.t; c=run.logs.controller.values;
    eligible=t>=metrics.scoring_start_time_s-1e-9 & t<=metrics.scoring_end_time_s+1e-9 & c(:,11)>.5 & c(:,5)>.5;
    row.qp_success_fraction=mean(c(eligible,7)==1); row.fallback_count=sum(c(eligible,30)~=0);
    if ~isfield(record,'parameter_audit')
        mcfg=mhe_config(init_pfcs18_params()); previous=cs.theta0; has=false;
        estimates=run.logs.mhe.estimate.values; applied=zeros(size(estimates,1),4); used=false(size(estimates,1),1);
        for j=1:size(estimates,1)
            [theta,previous,has,info]=anmpc_parameter_input(estimates(j,:).',mcfg,previous,has,cs.theta0);
            applied(j,:)=theta.'; used(j)=info.currentEstimateUsable;
        end
        record.parameter_audit=struct('applied_theta_reconstructed',applied, ...
            'current_estimate_used',used,'actual_mpc_config',struct(), ...
            'initial_nominal',struct('modelGain',cs.theta0),'live_harness_config_verified',false);
    end
    row.mhe_usable_updates=sum(record.parameter_audit.current_estimate_used);
    row.max_theta_change=max(abs(record.parameter_audit.applied_theta_reconstructed-cs.theta0(:).'),[],'all');
    record.metrics=metrics; record.summary=row; record.finalization_source=sourceHash;
    save(fullfile(out,file),'record','-v7.3');
    assert(isequal(sourceHash,hashes(root,string(source))));
    declaration.finalization_source_hashes=[declaration.finalization_source_hashes;sourceHash];
    rows=[rows;row]; series{n}=s; %#ok<AGROW>
    singleFigure(s,"MHE-MPC",a,fullfile(out,'figures',a.scenario_id));
    disp(jsonencode(row));
end
assert(isequal(declaration.protected_sources,hashes(root,declaration.protected_sources.path)));
report=struct('directory',out,'declaration',declaration,'summary',struct2table(rows), ...
    'series',{series},'complete_coverage',true,'stop_reason',"",'closed_loop_simulations_in_finalization',0, ...
    'protected_sources_unchanged',true,'training_runs',0,'conclusion_allowed',false);
save(fullfile(out,'predeclared.mat'),'declaration','-v7.3');
save(fullfile(out,'report.mat'),'report','-v7.3');
writetable(report.summary,fullfile(out,'scenario_summary.csv'));
pfcs_result_lifecycle('seal',resultRoot,out,lease); verified(out); disp(out);
end

function report=compareRuns(root,fixed,mheDir,rlDir)
verified(mheDir); verified(rlDir);
z=load(fullfile(mheDir,'report.mat'),'report'); mhe=z.report;
z=load(fullfile(rlDir,'report.mat'),'report'); rl=z.report;
assert(isequaln(fixed.declaration.scenarios,mhe.declaration.scenarios) && ...
    isequaln(fixed.declaration.scenarios,rl.declaration.scenarios));
resultRoot=fullfile(root,'results','fixed_mhe_rl_gentle_tracking');
if ~isfolder(resultRoot), mkdir(resultRoot); end
out=fullfile(resultRoot,"run_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,out,struct('purpose','TRACKING_COMPARISON','conclusion_allowed',false));
clean=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,out,lease));
labels=["Fixed-MPC","MHE-MPC","TD3-RL"]; colors=[0 .32 .7;.85 .28 .06;.15 .55 .23];
sets={fixed,mhe,rl}; rows=struct([]);
for n=1:12
    a=fixed.declaration.scenarios{n}.row;
    row=struct('path_id',a.path_id,'speed_mps',a.speed_mps,'fixed_rmse_m',fixed.summary.truth_ey_rmse_m(n), ...
        'mhe_rmse_m',NaN,'rl_rmse_m',NaN,'fixed_completed',true,'mhe_completed',false,'rl_completed',false, ...
        'mhe_completion_percent',NaN,'rl_completion_percent',NaN,'conclusion_allowed',false);
    if height(mhe.summary)>=n
        row.mhe_rmse_m=mhe.summary.truth_ey_rmse_m(n); row.mhe_completed=mhe.summary.outcome_status(n)=="SUCCESS";
        row.mhe_completion_percent=mhe.summary.path_completion_percent(n);
    end
    if height(rl.summary)>=n
        row.rl_rmse_m=rl.summary.truth_ey_rmse_m(n); row.rl_completed=rl.summary.outcome_status(n)=="SUCCESS";
        row.rl_completion_percent=rl.summary.path_completion_percent(n);
    end
    rows=[rows;row]; %#ok<AGROW>
end
for p=1:4
    ids=(p-1)*3+(1:3); pathId=fixed.declaration.scenarios{ids(1)}.row.path_id;
    for kind=["trajectory","response"]
        fig=figure('Visible','off','Color','w','Units','inches','Position',[1 1 12 9]);
        tiledlayout(3,3,'TileSpacing','compact','Padding','compact');
        for col=1:3
            n=ids(col); a=fixed.declaration.scenarios{n}.row;
            for r=1:3
                ax=nexttile((r-1)*3+col); hold(ax,'on');
                if kind=="trajectory"
                    ref=fixed.series{n}.reference; plot(ax,ref.x_m,ref.y_m,'k--','LineWidth',1,'DisplayName','Reference');
                end
                for k=1:3
                    s=sets{k}.series{n}; if isempty(s), continue; end
                    if kind=="trajectory"
                        plot(ax,s.truth.control_point_x_m,s.truth.control_point_y_m,'Color',colors(k,:), ...
                            'LineWidth',1.1,'DisplayName',labels(k));
                        if s.scoring.end_reason~="PATH_END"
                            plot(ax,s.truth.control_point_x_m(end),s.truth.control_point_y_m(end),'x', ...
                                'Color',colors(k,:),'HandleVisibility','off','LineWidth',1.4,'MarkerSize',8);
                        end
                    else
                        drawResponse(ax,s,r,colors(k,:),labels(k));
                    end
                end
                if kind=="trajectory"
                    xlabel(ax,'X (m)'); ylabel(ax,'Y (m)');
                    if p>1, axis(ax,'equal'); end
                    if r>1
                        ref=fixed.series{n}.reference;
                        if p==1
                            if r==2, xlim(ax,[0 20]); else, xlim(ax,[40 60]); end
                        elseif p==4
                            x=ref.x_m; y=ref.y_m;
                            if r==2, xlim(ax,[max(x)-25 max(x)+2]);
                            else, xlim(ax,[min(x)-2 min(x)+25]); end
                            ylim(ax,[min(y)-2 max(y)+2]);
                        else
                            xlim(ax,[17 29]);
                            if p==2
                                if r==2, ylim(ax,[-2 10]); else, ylim(ax,[10 26]); end
                            else
                                if r==2, ylim(ax,[-10 2]); else, ylim(ax,[-26 -10]); end
                            end
                        end
                    end
                else
                    xlabel(ax,'Time (s)');
                    if r==1, ylabel(ax,'e_y (m)'); yline(ax,0,'k:','HandleVisibility','off'); end
                    if r==2, ylabel(ax,'e_{\psi} (deg)'); yline(ax,0,'k:','HandleVisibility','off'); end
                    if r==3, ylabel(ax,'Steering command (deg)'); yline(ax,32,'k:','HandleVisibility','off'); yline(ax,-32,'k:','HandleVisibility','off'); end
                end
                style(ax); if r==1, title(ax,sprintf('v = %.2f m/s',a.speed_mps)); end
                if kind=="trajectory" && r>1
                    if p==1
                        names=["Initial correction","Final straight"];
                    elseif p==4
                        names=["First Omega turn","Second Omega turn"];
                    else
                        names=["Turn detail","Exit straight detail"];
                    end
                    title(ax,names(r-1));
                end
                if r==1 && col==1, legend(ax,'Location','best','FontSize',8); end
            end
        end
        sgtitle(pretty(pathId)+" | "+kind+" | cross = incomplete native endpoint",'Interpreter','none');
        exportFigure(fig,fullfile(out,pathId+"_"+kind));
    end
end
report=struct('directory',out,'fixed_directory',fixed.directory,'mhe_directory',mheDir, ...
    'rl_directory',rlDir,'summary',struct2table(rows),'conclusion_allowed',false, ...
    'entry_source',fileread([mfilename('fullpath') '.m']));
writetable(report.summary,fullfile(out,'tracking_comparison.csv'));
save(fullfile(out,'report.mat'),'report');
pfcs_result_lifecycle('seal',resultRoot,out,lease); verified(out); disp(out); disp(jsonencode(report.summary));
end

function singleFigure(s,label,a,path)
fig=figure('Visible','off','Color','w','Units','inches','Position',[1 1 10 8]);
tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
ax=nexttile; plot(ax,s.reference.x_m,s.reference.y_m,'k--'); hold(ax,'on');
plot(ax,s.truth.control_point_x_m,s.truth.control_point_y_m,'Color',[0 .32 .7]);
if a.path_id~="straight_L60", axis(ax,'equal'); end
xlabel(ax,'X (m)'); ylabel(ax,'Y (m)'); legend(ax,'Reference','Actual','Location','best'); style(ax);
for k=1:5
    ax=nexttile; hold(ax,'on');
    if k<=3
        drawResponse(ax,s,k,[0 .32 .7],label);
        names=["e_y (m)","e_{\psi} (deg)","Steering (deg)"]; ylabel(ax,names(k));
        if k==3, plot(ax,s.truth.t_s,rad2deg(s.truth.delta_rad),'k--','DisplayName','Actual'); legend(ax,'Location','best'); end
    elseif k==4
        plot(ax,s.truth.t_s,rad2deg(s.truth.delta_dot_rad_s)); yline(ax,-16,'k:'); yline(ax,16,'k:'); ylabel(ax,'Actual rate (deg/s)');
    else
        plot(ax,s.truth.t_s,rad2deg(s.truth.yaw_rate_rad_s)); ylabel(ax,'Yaw rate (deg/s)');
    end
    xlabel(ax,'Time (s)'); style(ax);
end
sgtitle(sprintf('%s | %s | %.2f m/s | %s',label,pretty(a.path_id),a.speed_mps,s.scoring.end_reason),'Interpreter','none');
exportFigure(fig,path);
end
function drawResponse(ax,s,k,color,label)
ct=s.controller;
if k==1, y=ct.ey_truth_m; elseif k==2, y=rad2deg(ct.epsi_truth_rad); else, y=rad2deg(ct.delta_cmd_rad); end
plot(ax,ct.t_s,y,'Color',color,'LineWidth',1.1,'DisplayName',label);
if s.scoring.end_reason~="PATH_END", plot(ax,ct.t_s(end),y(end),'x','Color',color,'HandleVisibility','off'); end
end
function exportFigure(fig,path)
exportgraphics(fig,path+".png",'Resolution',450);
exportgraphics(fig,path+".pdf",'ContentType','vector'); close(fig);
end
function style(ax)
set(ax,'FontName','Times New Roman','FontSize',10,'LineWidth',0.8,'Box','on'); grid(ax,'on');
end
function name=pretty(id)
ids=["straight_L60","turn_left_R52","turn_right_R52","compound_omega_L60_S3_R52"];
names=["Straight","Left turn","Right turn","Double Omega (3 m row spacing)"]; name=names(ids==id);
end
function audit=verified(directory)
audit=pfcs_result_lifecycle('inspect',fileparts(directory),directory);
assert(audit.manifest_verified && string(audit.state)=="SEALED");
end
function tbl=hashes(root,paths)
sha=strings(size(paths));
for k=1:numel(paths)
    path=paths(k); if ~isfile(path), path=fullfile(root,path); end
    f=fopen(path,'rb'); assert(f>=0); clean=onCleanup(@()fclose(f)); bytes=fread(f,Inf,'*uint8'); clear clean;
    md=java.security.MessageDigest.getInstance('SHA-256'); md.update(bytes);
    sha(k)=lower(string(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[])));
end
tbl=table(paths,sha,'VariableNames',{'path','sha256'});
end
function disposeTimer(t)
if isvalid(t), stop(t); delete(t); end
end
