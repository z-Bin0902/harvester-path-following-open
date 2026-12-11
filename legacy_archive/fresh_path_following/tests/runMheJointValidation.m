function report=runMheJointValidation(action,checksDir,recoveryDir)
%RUNMHEJOINTVALIDATION Bounded exploratory checks and fresh paired matrix.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,fullfile(root,'src'),fullfile(root,'tests'));
resultRoot=fullfile(root,'results','mhe_joint_validation');
out=fullfile(resultRoot,string(action)+"_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
[~,lease]=pfcs_result_lifecycle("create",resultRoot,out, ...
    struct('purpose',"JOINT_MHE_PAPER_ALIGNMENT",'conclusion_allowed',false));
clean=onCleanup(@()pfcs_result_lifecycle("release",resultRoot,out,lease));
sourceDir=fullfile(root,'results','fixed_mpc_path_speed_matrix','gentle_20260911_144754_812');
pfcs_result_lifecycle("inspect",fileparts(sourceDir),sourceDir);
z=load(fullfile(sourceDir,'report.mat'),'report'); fixed=z.report;
sources=[fixed.declaration.protected_sources.path; ...
    "src/mhe_joint_config.m";"src/mhe_joint_model.m";"src/mhe_joint_solve.m"; ...
    "src/mhe_joint_arrival.m";"src/mhe_joint_runtime.m";"src/mhe_joint_sfun.m"; ...
    "src/mhe_joint_output_schema.m";"src/anmpc_sfun.m"; ...
    "src/anmpc_parameter_input.m";"src/mhe_mpc_scenario_runner.m"; ...
    "src/fixed_mpc_scenario_runner.m";"tests/mheJointEstimatorTest.m"; ...
    "tests/mheJointIntegrationTest.m";"tests/runMheJointValidation.m"];
sourceHashes=hashes(root,unique(sources,'stable'));
declaration=struct('conclusion_allowed',false,'source',sourceDir, ...
    'scenarios',{fixed.declaration.scenarios},'weights',fixed.declaration.weights, ...
    'source_hashes',sourceHashes,'wall_limits_s',fixed.declaration.wall_limits_s, ...
    'stagnation_window_s',60,'configuration_policy',"FIXED_BEFORE_TEST_NO_TUNING", ...
    'initial_snapshot_policy',"SAME_T0_SNAPSHOT_ONLY", ...
    'sensor_scope',"SENS-IDEAL-SYNC_ONLY", ...
    'mhe_config',mhe_joint_config(anmpc_nominal_model(init_pfcs18_params()), ...
        anmpc_config(),sensor_config("SENS-IDEAL-SYNC")));
writeMat('predeclared.mat','declaration',declaration);
disp("OUTPUT "+out);
if string(action)=="tracking_audit"
    pfcs_result_lifecycle("inspect",resultRoot,checksDir);
    report=trackingAudit(root,checksDir);
    report.directory=out; report.declaration=declaration;
    report.sources_unchanged=isequal(sourceHashes,hashes(root,sourceHashes.path));
    assert(report.sources_unchanged);
    writeMat('report.mat','report',report);
    writable(fullfile(out,'independent_audit.csv'));
    writetable(report.summary,fullfile(out,'independent_audit.csv'));
    pfcs_result_lifecycle("seal",resultRoot,out,lease);
    disp(report.summary); disp("AUDIT_FINISHED "+out); return
end
if string(action)=="realtime_audit"
    pfcs_result_lifecycle("inspect",resultRoot,checksDir);
    data=load(fullfile(checksDir,'scenarios','case_1_2.mat'),'record');
    record=data.record; run=record.run; metrics=record.metrics;
    t=run.logs.mhe.diagnostic.t;
    assert(isequal(t,run.logs.controller.t),'Timing streams must be tick aligned.');
    mheMs=run.logs.mhe.diagnostic.values(:,7);
    mpcMs=1000*run.logs.controller.named.solveTime;
    sumMs=mheMs+mpcMs; budgetMs=1000*run.meta.controller_summary.sample_period_s;
    assert(all(isfinite([mheMs;mpcMs])) && all([mheMs;mpcMs]>=0));
    scored=t>=metrics.scoring_start_time_s-1e-9 & t<=metrics.scoring_end_time_s+1e-9;
    report=struct('directory',out,'source',string(checksDir), ...
        'declaration',declaration,'conclusion_allowed',false, ...
        'scope',"LOGGED_MHE_SOLVE_PLUS_MPC_TIME_LOWER_BOUND_NOT_FULL_CALLBACK_LATENCY", ...
        'budget_ms',budgetMs,'complete_cycle_verified',false, ...
        'full_path',timingSummary(t(scored),mheMs(scored),mpcMs(scored),budgetMs), ...
        'full_simulation',timingSummary(t,mheMs,mpcMs,budgetMs), ...
        'termination',run.termination,'timed_out',record.timed_out, ...
        'wall_seconds',record.wall_seconds,'estimation',record.estimation, ...
        'source_hashes_unchanged',isequal(sourceHashes,hashes(root,sourceHashes.path)));
    priorFile=fullfile(resultRoot,'single_20260912_165645_843','scenarios','case_1_2.mat');
    previous=load(priorFile,'record'); old=previous.record.run;
    [~,ia,ib]=intersect(round(t*1e9),round(old.logs.mhe.estimate.t*1e9));
    report.comparison_source=hashes(root,string(priorFile));
    report.common_last_time_s=max(t(ia));
    report.estimate_difference=max(abs(run.logs.mhe.estimate.values(ia,3:10)- ...
        old.logs.mhe.estimate.values(ib,3:10)),[],'all');
    report.command_difference=max(abs(run.logs.controller.named.deltaCmd(ia)- ...
        old.logs.controller.named.deltaCmd(ib)));
    report.tracking_rmse_m=metrics.tracking_true_ey_rmse_m;
    samples=table(t,mheMs,mpcMs,sumMs,sumMs>budgetMs,scored, ...
        'VariableNames',{'time_s','mhe_solve_ms','mpc_logged_ms', ...
        'combined_lower_bound_ms','over_budget','in_scoring_interval'});
    writable(fullfile(out,'timing_samples.csv'));
    writetable(samples,fullfile(out,'timing_samples.csv'));
    writeMat('report.mat','report',report);
    pfcs_result_lifecycle("seal",resultRoot,out,lease);
    disp(report.full_path); disp(report.full_simulation);
    disp("REALTIME_EVIDENCE "+out); return
end
if ismember(string(action),["profile","benchmark","realtime_profile"])
    if string(action)=="profile"
        report=profileNumerics(root);
    elseif string(action)=="realtime_profile"
        pfcs_result_lifecycle("inspect",resultRoot,checksDir);
        report=profileNumerics(root,checksDir);
    else
        report=benchmarkNumerics(root,checksDir);
    end
    report.directory=out; report.declaration=declaration;
    report.conclusion_allowed=false;
    writeMat('report.mat','report',report);
    pfcs_result_lifecycle("seal",resultRoot,out,lease);
    disp("NUMERICAL_EVIDENCE "+out); return
end
if string(action)=="checks"
    previousOutput=getenv('PFCS_JOINT_VALIDATION_OUTPUT');
    envClean=onCleanup(@()setenv('PFCS_JOINT_VALIDATION_OUTPUT',previousOutput));
    setenv('PFCS_JOINT_VALIDATION_OUTPUT',out);
    diaryFile=fullfile(out,'test_log.txt'); writable(diaryFile); diary(diaryFile);
    diaryClean=onCleanup(@()diary('off'));
    results=runtests({'mheJointEstimatorTest','mheJointIntegrationTest', ...
        'paperPredictionAlignmentTest','anmpcIndependentControllerTest'});
    report=struct('directory',out,'declaration',declaration,'results',results, ...
        'passed',all([results.Passed]),'conclusion_allowed',false);
    report.sources_unchanged=isequal(sourceHashes,hashes(root,sourceHashes.path));
    report.passed=report.passed && report.sources_unchanged;
    writeMat('report.mat','report',report);
    disp(table(results)); diary('off'); clear diaryClean;
    pfcs_result_lifecycle("seal",resultRoot,out,lease);
    disp("CHECKS_PASSED "+report.passed); return
end
assert(ismember(string(action),["matrix","single","tracking_matrix"]));
continueScenes=string(action)=="tracking_matrix";
if continueScenes, assert(nargin<3 || strlength(string(recoveryDir))==0, ...
        'The tracking matrix requires 24 fresh simulations.'); end
pfcs_result_lifecycle("inspect",resultRoot,checksDir);
c=load(fullfile(checksDir,'report.mat'),'report');
assert(c.report.passed,'Narrow verification must pass before matrix.');
% Entry-only output-path repair does not alter the tested estimator/harness.
tested=c.report.declaration.source_hashes;
scientific=tested.path~="tests/runMheJointValidation.m";
assert(isequal(tested(scientific,:),sourceHashes(scientific,:)), ...
    'Estimator, controller, or tested harness changed since checks.');
declaration.checks_source=string(checksDir);
recovered=[];
if nargin>=3 && strlength(string(recoveryDir))>0
    recoveryFile=fullfile(recoveryDir,'scenarios','case_1_1.mat');
    recovery=load(recoveryFile,'record'); recovered=recovery.record;
    recoveryDeclaration=load(fullfile(recoveryDir,'predeclared.mat'),'declaration');
    recoveryHashes=recoveryDeclaration.declaration.source_hashes;
    baselineProtected=~contains(recoveryHashes.path,"mhe_joint_") & ...
        ~startsWith(recoveryHashes.path,"tests/");
    assert(isequal(recoveryHashes(baselineProtected,:), ...
        sourceHashes(baselineProtected,:)));
    assert(isequaln(recovered.declaration,declaration.scenarios{1}.row));
    declaration.recovery_source=hashes(root,string(recoveryFile));
end
ac=anmpc_config(); cc=controller_config(); fields=fieldnames(declaration.weights);
for i=1:numel(fields)
    ac.(fields{i})=declaration.weights.(fields{i}); cc.(fields{i})=declaration.weights.(fields{i});
end
ac.captureQpSnapshots=false; cc.captureQpSnapshots=false;
assert(isequaln(rmfield(ac,'meta'),rmfield(cc,'meta')));
writeMat('predeclared.mat','declaration',declaration);
mkdir(fullfile(out,'scenarios'));
rows=struct([]); series=cell(12,2); estimation=cell(12,1);
stopReason=""; wall=[]; progress=[]; timedOut=false; stalled=false;
harnessClean=onCleanup(@()fixed_mpc_scenario_runner("reset"));
scenarioCount=12; if string(action)=="single", scenarioCount=1; end
for n=1:scenarioCount
    d=declaration.scenarios{n}; a=d.row; paired=[];
    for owner=1:2
        label="Fixed-MPC"; if owner==2, label="MHE-MPC"; end
        disp("RUN "+label+" "+a.scenario_id);
        wall=tic; progress=zeros(0,2); timedOut=false; stalled=false;
        timerObject=timer('ExecutionMode','fixedSpacing','Period',5, ...
            'BusyMode','drop','TimerFcn',@observe);
        timerClean=onCleanup(@()dispose(timerObject)); start(timerObject);
        ctx=struct('tuning_set_id',"JOINT_MHE_EXPLORATORY", ...
            'candidate_id',"gentle_tracking",'phase',"NOMINAL_CANDIDATE", ...
            'weights',declaration.weights);
        init=struct('ey',a.initial_ey_m,'ePsi',a.initial_epsi_rad);
        override=struct('rhoCalpha',a.rho_calpha);
        run=[]; failure=[];
        try
        if owner==1 && n==1 && ~isempty(recovered)
            run=recovered.run;
            timedOut=recovered.timed_out; stalled=recovered.stalled;
            progress=recovered.progress;
        elseif owner==1
            run=fixed_mpc_scenario_runner(d.path,a.speed_mps,a.load_id, ...
                a.sensor_profile_id,a.random_seed,init,override,a.requested_duration_s,ctx);
        else
            run=mhe_mpc_scenario_runner(d.path,a.speed_mps,a.load_id, ...
                a.sensor_profile_id,a.random_seed,init,override,a.requested_duration_s, ...
                "M4",ctx,"JOINT_PAPER");
        end
        catch exception
            if ~continueScenes, rethrow(exception); end
            failure=struct('identifier',string(exception.identifier), ...
                'message',string(exception.message),'report',string(getReport(exception,'extended')));
        end
        dispose(timerObject); clear timerClean;
        record=struct('run',run,'declaration',a,'controller',label, ...
            'wall_seconds',toc(wall),'progress',progress,'timed_out',timedOut, ...
            'stalled',stalled,'conclusion_allowed',false);
        record.recovered_saved_simulation=owner==1 && n==1 && ~isempty(recovered);
        if record.recovered_saved_simulation
            record.wall_seconds=recovered.wall_seconds;
            record.recovery_source=declaration.recovery_source;
        end
        file=fullfile('scenarios',"case_"+n+"_"+owner+".mat");
        record.exception=failure;
        writeMat(file,'record',record); % raw evidence precedes all analysis/assertions
        row=struct('scenario_order',n,'path_id',a.path_id,'speed_mps',a.speed_mps, ...
            'controller',label,'outcome_status',"NO_TRAJECTORY", ...
            'termination_reason',"EMPTY_SIMULATION_RECORD",'path_completion_percent',NaN, ...
            'truth_ey_rmse_m',NaN,'truth_ey_peak_abs_m',NaN,'truth_epsi_rmse_rad',NaN, ...
            'constraints_passed',false,'wall_seconds',record.wall_seconds, ...
            'timed_out',timedOut,'stalled',stalled,'raw_mat_relative_path',string(file));
        if isempty(run) || isempty(run.logs.truth.t)
            if ~isempty(failure), row.termination_reason="RUNTIME_EXCEPTION: "+failure.identifier; end
            record.summary=row; writeMat(file,'record',record);
            rows=[rows;row]; %#ok<AGROW>
            checkpoint(); disp(jsonencode(row));
            if ~continueScenes
                stopReason="Empty simulation record: "+label+" "+a.scenario_id; break
            end
            fixed_mpc_scenario_runner("reset");
            if numel(rows)>1 && rows(end-1).termination_reason==row.termination_reason
                stopReason="Repeated unavailable simulation record; infrastructure inspection required."; break
            end
            continue
        end
        metrics=pfcs_metrics(run); s=pfcs_performance_series(run,metrics,"METRICS_POLICY");
        series{n,owner}=s; cs=run.meta.controller_summary;
        assert(run.meta.truth_isolation_wiring_verified && ...
            ~cs.runtime_truth_reads_allowed && ~cs.runtime_plant_parameter_reads_allowed);
        if owner==1
            paired=run;
        else
            if ~isempty(paired)
                assert(isequal(cs.initial_parameter_snapshot_sha256, ...
                    paired.meta.controller_summary.initial_parameter_snapshot_sha256));
                assert(max(abs(run.logs.truth.values(1,1:18)-paired.logs.truth.values(1,1:18)))<1e-10);
            end
            assert(isequal(run.meta.mhe_joint_config.theta0,cs.theta0));
            estimation{n}=estimationAudit(run,s,metrics);
            record.estimation=estimation{n};
        end
        ct=s.controller; tr=s.truth;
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
            'constraints_passed',constraints,'wall_seconds',record.wall_seconds, ...
            'timed_out',timedOut,'stalled',stalled,'raw_mat_relative_path',string(file));
        record.metrics=metrics; record.summary=row;
        writeMat(file,'record',record); rows=[rows;row]; %#ok<AGROW>
        checkpoint();
        disp(jsonencode(row));
        if (timedOut || stalled) && ~continueScenes
            stopReason="Numerical time/progress guard: "+label+" "+a.scenario_id; break
        end
    end
    if strlength(stopReason)>0, break; end
end
report=struct('directory',out,'declaration',declaration,'summary',struct2table(rows), ...
    'series',{series},'estimation',{estimation},'stop_reason',stopReason, ...
    'completed_runs',numel(rows),'conclusion_allowed',false);
report.sources_unchanged=isequal(sourceHashes,hashes(root,sourceHashes.path));
report.all_requested_runs_recorded=numel(rows)==2*scenarioCount;
report.fresh_simulations_required=continueScenes;
assert(report.sources_unchanged);
writeMat('report.mat','report',report);
% Figure generation is an independently invocable analysis of saved evidence.
pfcs_result_lifecycle("seal",resultRoot,out,lease); disp("FINISHED "+out);
    function checkpoint()
        writable(fullfile(out,'scenario_summary.csv'));
        writetable(struct2table(rows),fullfile(out,'scenario_summary.csv'));
        partial=struct('directory',out,'declaration',declaration, ...
            'summary',struct2table(rows),'series',{series},'estimation',{estimation}, ...
            'completed_runs',numel(rows),'conclusion_allowed',false);
        writeMat('partial_report.mat','report',partial);
    end
    function writable(target)
        pfcs_result_lifecycle("assert_writable",resultRoot,out,lease,target);
    end
    function writeMat(relative,name,value)
        destinationFile=fullfile(out,relative); writable(destinationFile);
        payload=struct(); payload.(name)=value; save(destinationFile,'-struct','payload','-v7.3');
    end
    function observe(~,~)
        models=find_system('SearchDepth',0,'Type','block_diagram');
        models=models(startsWith(string(models),'PFCS_FMPSR_'));
        if numel(models)~=1, return; end
        elapsed=toc(wall); t=get_param(models{1},'SimulationTime');
        progress=[progress;elapsed,t];
        prior=find(progress(:,1)<=elapsed-60 & progress(:,2)>0,1,'last');
        stalled=~isempty(prior) && t-progress(prior,2)<1e-4;
        timedOut=elapsed>=declaration.wall_limits_s(n);
        if stalled || timedOut, set_param(models{1},'SimulationCommand','stop'); end
    end
end

function report=trackingAudit(root,sourceDir)
z=load(fullfile(sourceDir,'report.mat'),'report'); source=z.report;
assert(source.all_requested_runs_recorded && height(source.summary)==24);
assert(isequal(source.declaration.source_hashes, ...
    hashes(root,source.declaration.source_hashes.path)));
rows=struct([]);
for n=1:12
    paired=[];
    for owner=1:2
        raw=load(fullfile(sourceDir,'scenarios',"case_"+n+"_"+owner+".mat"),'record');
        record=raw.record; run=record.run;
        assert(~record.recovered_saved_simulation);
        assert(isequaln(record.declaration,source.declaration.scenarios{n}.row));
        mask=source.summary.scenario_order==n & source.summary.controller==record.controller;
        assert(sum(mask)==1 && isequaln(struct2table(record.summary),source.summary(mask,:)));
        metricDifference=NaN; sampleDifference=NaN; pairVerified=false; initialHash="";
        if ~isempty(run) && ~isempty(run.logs.truth.t)
            m=pfcs_metrics(run); s=pfcs_performance_series(run,m,"METRICS_POLICY");
            metricDifference=max(abs([m.tracking_true_ey_rmse_m-record.summary.truth_ey_rmse_m, ...
                m.tracking_true_ey_peak_abs_m-record.summary.truth_ey_peak_abs_m, ...
                m.tracking_true_epsi_rmse_rad-record.summary.truth_epsi_rmse_rad]));
            sampleDifference=abs(sqrt(mean(s.controller.ey_truth_m.^2))-m.tracking_true_ey_rmse_m);
            assert(metricDifference<1e-10 && sampleDifference<1e-10);
            cs=run.meta.controller_summary; initialHash=string(cs.initial_parameter_snapshot_sha256);
            assert(run.meta.truth_isolation_wiring_verified && ...
                ~cs.runtime_truth_reads_allowed && ~cs.runtime_plant_parameter_reads_allowed);
            limits=max(abs(s.truth.delta_rad))<=deg2rad(33)+1e-8 && ...
                max(abs(s.truth.delta_dot_rad_s))<=deg2rad(16)+1e-8 && ...
                max(abs(s.controller.delta_cmd_rad))<=deg2rad(32)+1e-8 && ...
                max(abs(s.controller.delta_cmd_rate_rad_s))<=deg2rad(16)+1e-8;
            assert(limits==record.summary.constraints_passed);
            if owner==1
                paired=run;
            elseif ~isempty(paired)
                assert(isequal(cs.initial_parameter_snapshot_sha256, ...
                    paired.meta.controller_summary.initial_parameter_snapshot_sha256));
                assert(max(abs(run.logs.truth.values(1,1:18)-paired.logs.truth.values(1,1:18)))<1e-10);
                assert(isequal(run.meta.mhe_joint_config.theta0,cs.theta0));
                pairVerified=true;
            end
        end
        row=struct('scenario_order',n,'controller',record.controller, ...
            'metric_difference',metricDifference,'sample_rmse_difference',sampleDifference, ...
            'paired_initial_state_verified',pairVerified,'initial_snapshot_sha256',initialHash, ...
            'fresh_record',~record.recovered_saved_simulation);
        rows=[rows;row]; %#ok<AGROW>
    end
end
report=struct('source',string(sourceDir),'raw_source_hashes', ...
    hashes(root,fullfile(string(sourceDir),source.summary.raw_mat_relative_path)), ...
    'summary',struct2table(rows),'record_count',numel(rows),'conclusion_allowed',false);
end

function s=timingSummary(t,mhe,mpc,budget)
total=mhe+mpc; [peak,index]=max(total);
s=struct('tick_count',numel(t),'mhe_median_ms',median(mhe), ...
    'mhe_max_ms',max(mhe),'mhe_over_budget_count',sum(mhe>budget), ...
    'mpc_median_ms',median(mpc),'mpc_max_ms',max(mpc), ...
    'combined_median_ms',median(total),'combined_max_ms',peak, ...
    'combined_peak_time_s',t(index),'combined_over_budget_count',sum(total>budget), ...
    'combined_over_budget_fraction',mean(total>budget), ...
    'logged_lower_bound_within_budget',all(total<=budget));
end

function audit=estimationAudit(run,s,metrics)
cfg=run.meta.mhe_joint_config;
t=run.logs.mhe.estimate.t; E=run.logs.mhe.estimate.values; D=run.logs.mhe.diagnostic.values;
keep=t>=metrics.scoring_start_time_s-1e-9 & t<=metrics.scoring_end_time_s+1e-9 & E(:,2)>.5;
idx=find(keep); et=t(idx); theta=E(idx,7:10); rho=(theta-cfg.theta0')./abs(cfg.theta0');
trueX=[interp1(s.controller.t_s,s.controller.ey_truth_m,et), ...
    interp1(s.controller.t_s,s.controller.epsi_truth_rad,et), ...
    interp1(run.logs.truth.t,run.logs.truth.values(:,5:6),et)];
stateError=E(idx,3:6)-trueX;
stateError(:,2)=atan2(sin(stateError(:,2)),cos(stateError(:,2)));
prediction=nan(numel(t),4); nominalPrediction=prediction;
for j=1:numel(t)-1
    if E(j,2)>.5
        input=[run.logs.sensor.values(j,8);E(j,15);E(j,13)];
        r=(E(j,7:10)'-cfg.theta0)./abs(cfg.theta0);
        prediction(j+1,:)=mhe_joint_model(E(j,3:6)',r,zeros(2,1),input,cfg)';
        nominalPrediction(j+1,:)=mhe_joint_model(E(j,3:6)',zeros(4,1),zeros(2,1),input,cfg)';
    end
end
measured=[run.logs.controller.values(:,1:2),run.logs.sensor.values(:,6:7)];
residual=prediction-measured; residual(:,2)=atan2(sin(residual(:,2)),cos(residual(:,2)));
nominalResidual=nominalPrediction-measured;
nominalResidual(:,2)=atan2(sin(nominalResidual(:,2)),cos(nominalResidual(:,2)));
tail=et>=max(et)-10;
audit=struct('t',et,'theta',theta,'rho',rho,'state_error',stateError, ...
    'state_rmse',sqrt(mean(stateError.^2,1,'omitnan')), ...
    'parameter_tail_range',max(rho(tail,:),[],1)-min(rho(tail,:),[],1), ...
    'parameter_bound_fraction',mean(any(rho<=-1+1e-3 | rho>=.8-1e-3,2)), ...
    'solver_converged_fraction',mean(D(idx,6)>0), ...
    'solver_optimality_satisfied_fraction',mean(D(idx,13)<=cfg.optimalityTolerance), ...
    'cost_parts',D(idx,10:12),'prediction_t',t(idx), ...
    'prediction_residual',residual(idx,:), ...
    'nominal_prediction_residual',nominalResidual(idx,:), ...
    'prediction_rmse',sqrt(mean(residual(idx,:).^2,1,'omitnan')), ...
    'nominal_prediction_rmse',sqrt(mean(nominalResidual(idx,:).^2,1,'omitnan')), ...
    'true_parameter_identification_claim',false,'conclusion_allowed',false);
end
function dispose(obj)
if ~isempty(obj) && isvalid(obj), stop(obj); delete(obj); end
end
function report=profileNumerics(root,currentSource)
source=fullfile(root,'results','mhe_joint_validation', ...
    'matrix_20260912_162709_200','scenarios','case_1_2.mat');
if nargin>1
    source=fullfile(currentSource,'scenarios','case_1_2.mat');
end
raw=load(source,'record'); run=raw.record.run;
indices=[16,151];
if nargin>1
    d=run.logs.mhe.diagnostic.values;
    keep=run.logs.mhe.diagnostic.t<=run.termination.logical_time_s+1e-9 & ...
        d(:,4)==run.meta.mhe_joint_config.Ne & d(:,2)>.5;
    eligible=find(keep);
    [~,slowest]=max(d(eligible,7)); [~,mostCalls]=max(d(eligible,15));
    indices=unique(eligible([slowest,mostCalls]),'stable');
end
report.source=string(source); report.probes=cell(numel(indices),1);
for i=1:numel(indices)
    p=reconstructWindow(run,indices(i));
    reference=mhe_joint_solve(p.Y,p.U,p.prior,p.cfg,p.seed);
    recorded=run.logs.mhe.estimate.values(indices(i),7:10)';
    assert(norm(reference.theta-recorded,inf)<1e-9,'Window replay must reproduce recorded parameters.');
    elapsed=timeit(@()mhe_joint_solve(p.Y,p.U,p.prior,p.cfg,p.seed));
    p.expected=reference; p.seconds=elapsed; p.tick_index=indices(i);
    report.recorded_solve_seconds(i)=run.logs.mhe.diagnostic.values(indices(i),7)/1000;
    report.probes{i}=p;
    disp(jsonencode(struct('tick',indices(i),'seconds',elapsed, ...
        'recorded_solve_seconds',report.recorded_solve_seconds(i), ...
        'iterations',reference.iterations,'evaluations',reference.functionCount)));
end
p=report.probes{1}; profile clear; profile on;
mhe_joint_solve(p.Y,p.U,p.prior,p.cfg,p.seed);
profile off; report.profile=profile('info');
ft=report.profile.FunctionTable; own=zeros(numel(ft),1);
for i=1:numel(ft)
    own(i)=ft(i).TotalTime-sum([ft(i).Children.TotalTime]);
end
[~,order]=sort(own,'descend'); order=order(1:min(15,numel(order)));
report.hotspots=table(string({ft(order).FunctionName})',own(order), ...
    [ft(order).NumCalls]','VariableNames',{'function_name','self_seconds','calls'});
report.original_model=fileread(fullfile(root,'src','mhe_joint_model.m'));
report.original_solver=fileread(fullfile(root,'src','mhe_joint_solve.m'));
disp(report.hotspots);
end

function p=reconstructWindow(run,k)
cfg=run.meta.mhe_joint_config; N=cfg.Ne;
Y=[run.logs.controller.values(:,1:2), ...
    run.logs.sensor.values(:,6)+cfg.velocityLever*run.logs.sensor.values(:,7), ...
    run.logs.sensor.values(:,7)]';
U=[run.logs.sensor.values(:,8),run.logs.sensor.values(:,5), ...
    run.logs.controller.values(:,4)]';
prior=mhe_joint_arrival("init",cfg); first=k-N;
for j=1:first-1
    prior=mhe_joint_arrival("shift",cfg,prior,Y(:,j),U(:,j));
end
D=run.logs.mhe.diagnostic.values;
assert(norm(prior.covariance-reshape(D(k,23:86),8,8),'fro')<1e-12);
X=reshape(D(k-1,107:150),4,N+1); W=reshape(D(k-1,87:106),2,N);
rho=(run.logs.mhe.estimate.values(k-1,7:10)'-cfg.theta0)./abs(cfg.theta0);
p=struct('Y',Y(:,first:k),'U',U(:,first:k-1),'prior',prior,'cfg',cfg, ...
    'seed',[X(:,2);rho;reshape([W(:,2:end),zeros(2,1)],[],1)]);
end

function report=benchmarkNumerics(root,source)
pfcs_result_lifecycle("inspect",fullfile(root,'results','mhe_joint_validation'),source);
data=load(fullfile(source,'report.mat'),'report'); baseline=data.report;
report.source=string(source); report.results=cell(size(baseline.probes));
for i=1:numel(baseline.probes)
    p=baseline.probes{i};
    actual=mhe_joint_solve(p.Y,p.U,p.prior,p.cfg,p.seed);
    seconds=timeit(@()mhe_joint_solve(p.Y,p.U,p.prior,p.cfg,p.seed));
    problem=rmfield(p,{'seed','expected','seconds','tick_index'});
    samePoint=mhe_joint_solve("evaluate",problem,p.expected.z);
    difference=struct('trajectory',norm(actual.X-p.expected.X,inf), ...
        'parameters',norm(actual.theta-p.expected.theta,inf), ...
        'cost',abs(actual.cost-p.expected.cost), ...
        'same_point_cost',abs(samePoint.cost-p.expected.cost), ...
        'same_point_gradient',norm(samePoint.gradient-p.expected.gradient,inf), ...
        'same_point_constraints',norm(samePoint.c-p.expected.c,inf));
    assert(difference.same_point_cost<1e-10 && difference.same_point_gradient<1e-9 && ...
        difference.same_point_constraints<1e-12,'Mathematical problem changed.');
    assert(difference.trajectory<1e-8 && difference.parameters<1e-7 && ...
        difference.cost<1e-9 && actual.usable && actual.optimality<=p.cfg.optimalityTolerance, ...
        'Numerical equivalence or original optimality condition failed.');
    item=struct('seconds',seconds,'baseline_seconds',p.seconds, ...
        'speedup',p.seconds/seconds,'difference',difference, ...
        'iterations',actual.iterations,'evaluations',actual.functionCount, ...
        'optimality',actual.optimality,'actual',actual);
    report.results{i}=item;
    disp(jsonencode(rmfield(item,'actual')));
end
report.passed=true;
end

function T=hashes(root,paths)
paths=string(paths(:)); digest=strings(size(paths));
for k=1:numel(paths)
    file=paths(k); if ~isfile(file), file=fullfile(root,file); end
    fid=fopen(file,'rb'); assert(fid>=0,'Missing source: %s',file);
    bytes=fread(fid,inf,'*uint8'); fclose(fid);
    md=java.security.MessageDigest.getInstance('SHA-256'); md.update(bytes);
    digest(k)=lower(string(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[])));
end
T=table(paths,digest,'VariableNames',{'path','sha256'});
end
