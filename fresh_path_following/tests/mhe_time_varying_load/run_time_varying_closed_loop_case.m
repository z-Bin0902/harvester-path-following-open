function summary = run_time_varying_closed_loop_case(root, out, caseId)
%RUN_TIME_VARYING_CLOSED_LOOP_CASE One reserved, non-retriable exploratory trajectory.
% The Python launcher reserves each attempt before creating a clean MATLAB
% process and owns the 300 s per-process and 1800 s global hard deadlines.
% This entry never retries or selects weights/parameters from its outcome.
root=char(root); out=char(out);
assert(isnumeric(caseId) && isscalar(caseId) && ...
    ismember(caseId,1:2),'PFCS:TimeVaryingClosedLoop:Case','caseId must be 1..2.');
addpath(root,fullfile(root,'src'));
assert(strcmp(which('mhe_joint_solve'),fullfile(root,'src','mhe_joint_solve.m')), ...
    'PFCS:TimeVaryingClosedLoop:SolverShadow','The production solver must resolve from src.');
caseDir=fullfile(out,sprintf('case_%02d',caseId));
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:TimeVaryingClosedLoop:RepeatedAttempt', ...
    'This MATLAB case was already started; retries are forbidden.');
summary=struct('case_id',caseId,'execution_status',"NOT_STARTED", ...
    'analysis_status',"NOT_STARTED",'outcome_status',"NO_TRAJECTORY", ...
    'failure_reason',"NOT_STARTED",'path_completed',false, ...
    'path_completion_percent',NaN,'performance_comparison_eligible',false, ...
    'conclusion_allowed',false,'wall_seconds',NaN);
writeJson(startedFile,struct('case_id',caseId,'started_utc',utcNow(), ...
    'retry_allowed',false));
wall=tic; run=[]; declaration=[]; exception=[];
cleanup=onCleanup(@resetHarness);
try
    armIndex=caseId;
    speed=2; duration=64;
    arms=["JOINT","NARROW_BOUNDS"];
    condition="TIME_VARYING_PAYLOAD_100_TO_300KG";
    payloadScheduleTime=[0;5;25]; payloadScheduleKg=[100;100;300];
    summary.speed_mps=speed;
    summary.condition=condition;
    summary.arm=arms(armIndex);
    summary.payload_schedule_time_s=payloadScheduleTime;
    summary.payload_schedule_kg=payloadScheduleKg;
    summary.requested_duration_s=duration;
    weightFile=fullfile(root,'results','fixed_mpc_path_speed_matrix', ...
        'gentle_20260911_144754_812','report.mat');
    saved=load(weightFile,'report');
    weights=saved.report.declaration.weights;
    p=init_pfcs18_params();
    [fixedNom,fixedAudit]=fixed_mpc_initial_parameter_snapshot(p);
    [adaptiveNom,adaptiveAudit]=anmpc_nominal_model(p);
    assert(isequal(fixedAudit.parameter_snapshot,adaptiveAudit.parameter_snapshot), ...
        'PFCS:TimeVaryingClosedLoop:InitialSnapshot','Initial prediction snapshots differ.');
    cc=controller_config(); ac=anmpc_config();
    names=fieldnames(weights);
    for k=1:numel(names)
        cc.(names{k})=weights.(names{k}); ac.(names{k})=weights.(names{k});
    end
    cc.captureQpSnapshots=false; ac.captureQpSnapshots=false;
    assert(isequaln(rmfield(cc,'meta'),rmfield(ac,'meta')), ...
        'PFCS:TimeVaryingClosedLoop:MpcConfiguration','Independent MPC settings differ.');
    fixedFingerprint=pfcs_controller_config_fingerprint(cc);
    adaptiveFingerprint=pfcs_controller_config_fingerprint(ac);
    sc=sensor_config("SENS-IDEAL-SYNC");
    jointCfg=mhe_joint_config(adaptiveNom,ac,sc);
    assert(jointCfg.arrivalPenaltyMode=="joint");
    mode="joint"; if armIndex>1, mode="state_marginal"; end
    rateLimit=[]; parameterBounds=[];
    shadow=struct('enabled',true,'mode',"M4", ...
        'controller_authority',"MHE_MPC",'estimator_profile',"JOINT_PAPER", ...
        'arrival_penalty_mode',mode,'stop_at_path_end',true, ...
        'parameter_rate_limit_per_s',rateLimit,'parameter_bounds',parameterBounds);
    if armIndex==2
        parameterBounds=[-.5 .8;-.3 .8;-.8 .8;-.1 .8];
        shadow.parameter_bounds=parameterBounds;
    end
    actualBounds=[jointCfg.runtime.parameterLower,jointCfg.runtime.parameterUpper];
    if ~isempty(parameterBounds), actualBounds=parameterBounds; end
    pathOptions=struct('radius',5.2,'arcAngle',pi/2, ...
        'leadIn',20,'insert',10,'leadOut',20);
    path=reference_path_library("s_bend",pathOptions);
    ctx=struct('tuning_set_id',"MHE_TIME_VARYING_LOAD_CLOSED_LOOP_20261023", ...
        'candidate_id',"gentle_tracking",'phase',"NOMINAL_CANDIDATE", ...
        'weights',weights);
    initial=struct('ey',.4,'ePsi',0);
    plantVariant=plant_time_varying_mismatch(p,payloadScheduleTime,payloadScheduleKg);
    loadId="variant";
    assert(isequal(plantVariant.nominal_pfcs.plant.Calpha0,p.plant.Calpha0));
    assert(plantVariant.initial_nominal_payload_kg==0 && ...
        plantVariant.controller_parameter_source=="FIXED_NOMINAL_CONFIGURATION_NOT_SCENARIO_TRUTH");
    summary.controller_nominal_payload_kg=plantVariant.initial_nominal_payload_kg;
    declaration=struct('schema_version',"MHE_TIME_VARYING_LOAD_CASE_V1", ...
        'case_id',caseId,'arm',arms(armIndex),'condition',condition, ...
        'speed_mps',speed,'payload_schedule_time_s',payloadScheduleTime, ...
        'payload_schedule_kg',payloadScheduleKg, ...
        'controller_nominal_payload_kg',plantVariant.initial_nominal_payload_kg, ...
        'payload_interpolation',"LINEAR_ENDPOINT_HOLD_QUASISTATIC", ...
        'requested_duration_s',duration,'random_seed',2026082501, ...
        'initial_errors',initial,'sensor_profile',"SENS-IDEAL-SYNC", ...
        'path_options',pathOptions,'path',path,'initial_reference_station_m',2, ...
        'remaining_path_length_m',path.totalLength-2,'weights',weights, ...
        'weights_source',string(weightFile),'run_context',ctx,'shadow_options',shadow, ...
        'parameter_penalty_mode',mode,'parameter_rate_limit_per_s',rateLimit, ...
        'parameter_bounds',actualBounds, ...
        'parameter_bounds_scope',"STATIC_NORMALIZED_PARAMETER_FEASIBLE_SET", ...
        'parameter_rate_constraint_enabled',false, ...
        'fixed_config',cc,'anmpc_config',ac, ...
        'fixed_config_fingerprint',fixedFingerprint, ...
        'anmpc_config_fingerprint',adaptiveFingerprint, ...
        'mhe_joint_baseline_config',jointCfg,'nominal_fixed',fixedNom, ...
        'nominal_anmpc',adaptiveNom,'nominal_snapshot',fixedAudit.parameter_snapshot, ...
        'nominal_snapshot_sha256',fixedAudit.sha256, ...
        'load_id',loadId,'plant_variant',plantVariant,'conclusion_allowed',false, ...
        'phase',"EXPLORATORY_CLOSED_LOOP_COMPARISON", ...
        'fresh_process_required',true,'retry_allowed',false, ...
        'per_case_wall_limit_s',300,'global_wall_limit_s',1800, ...
        'metrics_policy',struct('controllerTsS',cc.Ts, ...
            'solverMaxIterations',cc.solverMaxIterations,'eySoftMaxM',cc.eySoftMax), ...
        'scoring_selection',"METRICS_POLICY", ...
        'segment_classification',"TRUE_REFERENCE_STATION_CURVATURE");
    save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7');
    declarationJson=declaration;
    for configName={"fixed_config","anmpc_config"}
        owner=char(configName{1});
        if isfield(declarationJson.(owner),'solverOptions')
            declarationJson.(owner).solverOptionsClass= ...
                string(class(declarationJson.(owner).solverOptions));
            declarationJson.(owner)=rmfield(declarationJson.(owner),'solverOptions');
        end
    end
    declarationJson.solver_options_serialization="COMPLETE_OBJECTS_IN_PREDECLARED_MAT";
    writeJson(fullfile(caseDir,'predeclared.json'),declarationJson);
    fprintf('CASE_START %02d %s %s %.2f\n',caseId,arms(armIndex), ...
        condition,speed);
    run=fixed_mpc_scenario_runner(path,speed,loadId, ...
        "SENS-IDEAL-SYNC",2026082501,initial,struct(),duration, ...
        ctx,shadow,plantVariant);
catch ME
    exception=exceptionRecord(ME);
end
% Raw simulation and any exception are persisted before checking or scoring.
wallSeconds=toc(wall);
save(fullfile(caseDir,'run.mat'),'run','declaration','exception','wallSeconds','-v7');
summary.wall_seconds=wallSeconds;
if ~isempty(exception)
    summary.execution_status="FAILED"; summary.analysis_status="NO_TRAJECTORY";
    summary.failure_reason="RUNTIME_EXCEPTION: "+exception.identifier;
    summary.exception=exception;
    writeJson(fullfile(caseDir,'summary.json'),summary);
    fprintf('CASE_FINISH %s\n',jsonencode(summary)); return;
end
summary.execution_status=string(run.execution_status);
summary.termination=run.termination;
if summary.execution_status~="COMPLETED" || isempty(run.logs.truth.t)
    summary.analysis_status="NO_TRAJECTORY";
    summary.failure_reason=string(run.termination.logical_reason);
    if isfield(run,'error'), summary.exception=run.error; end
    writeJson(fullfile(caseDir,'summary.json'),summary);
    fprintf('CASE_FINISH %s\n',jsonencode(summary)); return;
end
try
    writeRawCsv(caseDir,run);
    cs=run.meta.controller_summary;
    assert(run.meta.truth_isolation_wiring_verified && ...
        ~cs.runtime_truth_reads_allowed && ~cs.runtime_plant_parameter_reads_allowed, ...
        'PFCS:TimeVaryingClosedLoop:TruthIsolation','Controller information isolation failed.');
    assert(isequaln(orderfields(cs.weights),orderfields(declaration.weights)) && ...
        isequal(cs.initial_parameter_snapshot_sha256,declaration.nominal_snapshot_sha256) && ...
        isequal(cs.theta0,declaration.nominal_anmpc.modelGain), ...
        'PFCS:TimeVaryingClosedLoop:Configuration','Configured weights/nominal snapshot differ.');
    assert(abs(run.meta.plant_summary.payload_kg-declaration.payload_schedule_kg(1))<1e-10, ...
        'PFCS:TimeVaryingClosedLoop:InitialPayload','Initial payload differs from the declared schedule.');
    summary.actual_payload=payloadSummary(run,declaration,caseDir);
    expected=jointCfg; expected.arrivalPenaltyMode=declaration.parameter_penalty_mode;
    expected.runtime.parameterRateLimitPerS=declaration.parameter_rate_limit_per_s;
    expected=mhe_joint_apply_parameter_bounds(expected,declaration.shadow_options.parameter_bounds);
    assert(isempty(expected.runtime.parameterRateLimitPerS), ...
        'PFCS:TimeVaryingClosedLoop:RateEnabled','Parameter rate bounds must be disabled.');
    assert(isequal([expected.runtime.parameterLower,expected.runtime.parameterUpper], ...
        declaration.parameter_bounds),'PFCS:TimeVaryingClosedLoop:Bounds','Declared parameter bounds differ.');
    assert(isequaln(run.meta.mhe_joint_config,expected), ...
        'PFCS:TimeVaryingClosedLoop:MheConfiguration','MHE configuration differs from declaration.');
    metrics=pfcs_metrics(run,declaration.metrics_policy);
    series=pfcs_performance_series(run,metrics,"METRICS_POLICY");
    c=series.controller; trueKappa=zeros(size(c.t_s));
    for k=1:numel(trueKappa)
        q=reference_path_eval(run.path,c.sstar_truth_m(k)); trueKappa(k)=q.kappa;
    end
    summary.analysis_status="COMPLETED";
    summary.outcome_status=string(metrics.outcome_status);
    summary.failure_reason=string(metrics.failure_primary_reason);
    summary.path_completed=logical(metrics.path_completed);
    summary.path_completion_percent=metrics.tracking_path_completion_percent;
    summary.controller_path_end_reached=logical(run.termination.path_end_reached);
    summary.initial_reference_station_m=run.analysis_meta.path_start_s;
    summary.remaining_path_length_m=run.path.totalLength-run.analysis_meta.path_start_s;
    summary.performance_comparison_eligible=summary.path_completed && ...
        summary.outcome_status=="SUCCESS";
    summary.scoring=series.scoring;
    summary.analysis_meta=run.analysis_meta;
    summary.reference_config=run.refCfg;
    summary.full=trackingStats(c.ey_truth_m,c.epsi_truth_rad,true(size(c.t_s)));
    summary.straight=trackingStats(c.ey_truth_m,c.epsi_truth_rad,abs(trueKappa)<1e-12);
    summary.curve=trackingStats(c.ey_truth_m,c.epsi_truth_rad,abs(trueKappa)>=1e-12);
    summary.constraints=prefixFields(metrics,"constraint_");
    summary.mpc=prefixFields(metrics,"solver_");
    summary.mhe=mheSummary(run);
    summary.actual_controller_snapshot=cs.initial_parameter_snapshot;
    summary.actual_controller_snapshot_sha256=cs.initial_parameter_snapshot_sha256;
    summary.actual_weights=cs.weights;
    summary.actual_plant=run.meta.plant_summary;
    summary.truth_isolation_verified=run.meta.truth_isolation_wiring_verified;
    summary.parameter_penalty_mode=declaration.parameter_penalty_mode;
    summary.parameter_rate_limit_per_s=declaration.parameter_rate_limit_per_s;
    summary.parameter_bounds=declaration.parameter_bounds;
    summary.parameter_rate_constraint_enabled=false;
    series.controller.true_station_kappa_per_m=trueKappa;
    trace=table(c.t_s,c.ey_truth_m,c.epsi_truth_rad,c.sstar_truth_m,trueKappa, ...
        c.ey_feedback_m,c.epsi_feedback_rad,c.delta_cmd_rad, ...
        c.delta_cmd_rate_rad_s,c.exitflag,c.solve_time_s,c.fallback_code,c.fault, ...
        'VariableNames',{'time_s','ey_truth_m','epsi_truth_rad','s_truth_m', ...
        'kappa_at_true_s_per_m','ey_feedback_m','epsi_feedback_rad','delta_cmd_rad', ...
        'delta_cmd_rate_rad_s','mpc_exitflag','mpc_solve_time_s','mpc_fallback_code','controller_fault'});
    writetable(trace,fullfile(caseDir,'tracking_series.csv'));
    save(fullfile(caseDir,'analysis.mat'),'metrics','series','summary','-v7');
catch ME
    summary.analysis_status="FAILED";
    summary.performance_comparison_eligible=false;
    summary.analysis_exception=exceptionRecord(ME);
    writeJson(fullfile(caseDir,'analysis_failure.json'),summary.analysis_exception);
end
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(summary));
end

function s=payloadSummary(run,declaration,caseDir)
% Analysis-only Truth check. No payload values are exposed to either control arm.
t=run.logs.truth.t; actual=run.logs.truth.values(:,43);
time=declaration.payload_schedule_time_s; payload=declaration.payload_schedule_kg;
assert(~isempty(t) && numel(t)==numel(actual) && all(isfinite(t)) && all(isfinite(actual)), ...
    'PFCS:TimeVaryingClosedLoop:PayloadLog','Finite raw payload trajectory required.');
boundedTime=min(max(t,time(1)),time(end));
expected=interp1(time,payload,boundedTime,'linear');
s=struct('initial_kg',actual(1),'final_kg',actual(end), ...
    'min_kg',min(actual),'max_kg',max(actual),'range_kg',max(actual)-min(actual), ...
    'schedule_max_abs_error_kg',max(abs(actual-expected)), ...
    'nonconstant',max(actual)-min(actual)>1e-8,'sample_count',numel(actual));
writetable(table(t,actual,expected,'VariableNames', ...
    {'time_s','actual_payload_kg','scheduled_payload_kg'}),fullfile(caseDir,'payload_series.csv'));
assert(s.schedule_max_abs_error_kg<=1e-8 && s.nonconstant && ...
    abs(s.initial_kg-payload(1))<=1e-8 && abs(s.final_kg-payload(end))<=1e-8, ...
    'PFCS:TimeVaryingClosedLoop:ActualPayload','Truth does not follow the full declared payload schedule.');
end

function value=trackingStats(ey,epsi,mask)
ey=ey(mask); epsi=epsi(mask);
value=struct('sample_count',numel(ey),'nonfinite_count', ...
    sum(~isfinite(ey))+sum(~isfinite(epsi)),'available',false, ...
    'ey_rmse_m',NaN,'ey_p95_abs_m',NaN,'ey_peak_abs_m',NaN,'epsi_rmse_rad',NaN);
value.available=~isempty(ey) && value.nonfinite_count==0;
if value.available
    value.ey_rmse_m=sqrt(mean(ey.^2)); value.ey_p95_abs_m=percentile(abs(ey),95);
    value.ey_peak_abs_m=max(abs(ey)); value.epsi_rmse_rad=sqrt(mean(epsi.^2));
end
end

function s=mheSummary(run)
s=struct('enabled',true,'attempt_count',0,'usable_count',0, ...
    'infeasible_count',0,'nonpositive_exit_count',0,'optimality_above_tolerance_count',0, ...
    'published_parameter_bound_hit_tick_count',0,'solve_time_mean_ms',NaN, ...
    'solve_time_p95_ms',NaN,'solve_time_max_ms',NaN);
if ~s.enabled, return; end
d=run.logs.mhe.diagnostic.values; cfg=run.meta.mhe_joint_config;
t=run.logs.mhe.diagnostic.t; e=run.logs.mhe.estimate.values;
assert(isequal(t,run.logs.mhe.estimate.t));
attempt=d(:,4)>=1 & d(:,5)>=8 & d(:,22)>.5 & ...
    t<=run.termination.logical_time_s+1e-9;
valid=attempt & d(:,2)>.5;
s.attempt_count=sum(attempt); s.usable_count=sum(valid);
s.infeasible_count=sum(attempt & (~isfinite(d(:,16)) | d(:,16)>cfg.runtime.constraintTolerance));
s.nonpositive_exit_count=sum(attempt & (~isfinite(d(:,6)) | d(:,6)<=0));
s.optimality_above_tolerance_count=sum(attempt & ...
    (~isfinite(d(:,13)) | d(:,13)>cfg.optimalityTolerance));
rho=(e(:,7:10)-cfg.theta0')./abs(cfg.theta0');
hits=abs(rho-cfg.runtime.parameterLower')<=1e-6 | ...
    abs(rho-cfg.runtime.parameterUpper')<=1e-6;
s.published_parameter_bound_hit_tick_count=sum(valid & any(hits,2));
s.published_parameter_bound_hit_per_parameter=sum(hits(valid,:),1);
s.bound_hit_tolerance=1e-6;
v=d(attempt,7);
if ~isempty(v) && all(isfinite(v))
    s.solve_time_mean_ms=mean(v); s.solve_time_p95_ms=percentile(v,95);
    s.solve_time_max_ms=max(v);
end
s.config=cfg;
s.diagnostic_scope="ATTEMPTED_SOLVES_THROUGH_LOGICAL_END";
s.bound_hit_scope="USABLE_PUBLISHED_PARAMETERS_ONLY";
end

function selected=prefixFields(source,prefix)
selected=struct(); names=fieldnames(source);
for k=1:numel(names)
    if startsWith(names{k},prefix), selected.(names{k})=source.(names{k}); end
end
end

function writeRawCsv(caseDir,run)
rawNames={'truth','sensor','controller','applied'};
for k=1:numel(rawNames)
    log=run.logs.(rawNames{k});
    writematrix([log.t,log.values],fullfile(caseDir,[rawNames{k},'_raw.csv']));
end
if isfield(run.logs,'mhe') && run.logs.mhe.enabled
    log=run.logs.mhe.diagnostic; schema=mhe_joint_output_schema();
    a=array2table([log.t,log.values],'VariableNames',[{'time_s'},schema.diagnosticNames]);
    writetable(a,fullfile(caseDir,'mhe_diagnostic.csv'));
    log=run.logs.mhe.estimate;
    a=array2table([log.t,log.values],'VariableNames',[{'time_s'},schema.estimateNames]);
    writetable(a,fullfile(caseDir,'mhe_estimate.csv'));
end
end

function v=percentile(a,p)
a=sort(a(:)); position=1+(numel(a)-1)*p/100;
lo=floor(position); hi=ceil(position); w=position-lo;
v=(1-w)*a(lo)+w*a(hi);
end

function value=exceptionRecord(e)
value=struct('identifier',string(e.identifier),'message',string(e.message), ...
    'report',string(getReport(e,'extended','hyperlinks','off')));
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:TimeVaryingClosedLoop:Overwrite','Refusing to overwrite %s.',file);
fid=fopen(file,'w'); assert(fid>=0,'Unable to create %s',file);
clean=onCleanup(@()fclose(fid)); fprintf(fid,'%s\n',jsonencode(value,PrettyPrint=true));
end

function value=utcNow()
value=string(datetime('now','TimeZone','UTC','Format',"yyyy-MM-dd'T'HH:mm:ss.SSS'Z'"));
end

function resetHarness()
try
    fixed_mpc_scenario_runner("reset");
catch
end
end
