function report = run_rl_td3_local_action_diagnosis(sourceDirectory, action)
%RUN_RL_TD3_LOCAL_ACTION_DIAGNOSIS Frozen first-action intervention; no learning.
% This file also hosts an isolated S-function. The production runner and
% controller are copied below with only audited diagnostic routing changes.
if isa(sourceDirectory,'Simulink.MSFcnRunTimeBlock')
    localController(sourceDirectory); report=[]; return;
end
if nargin<2,action="run";end
if ismember(string(action),["small_joint","small_joint_preflight"])
    report=runSmallJointExperiment(sourceDirectory,string(action)=="small_joint_preflight"); return;
end
if string(action)=="bounded_actor"
    report=runBoundedActorExperiment(sourceDirectory); return;
end
if string(action)=="actor_direction_gate"
    report=runActorDirectionGate(sourceDirectory); return;
end
if ismember(string(action),["pair_calibrate","pair_preflight"])
    report=runPairedCalibration(sourceDirectory,string(action)=="pair_preflight"); return;
end
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
before=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
d=load(fullfile(sourceDirectory,'declaration.mat'));
files=["warmup.mat","round_1.mat","round_2.mat"]; labels=["BC","TD3_first","TD3_second"];
states=cell(1,3); snapshots=cell(1,3);
for v=1:3
    z=load(fullfile(sourceDirectory,files(v)),'state'); states{v}=z.state;
    snapshots{v}=localNetworkVector(z.state);
end
% Runtime inputs, reward and controller-visible state must agree.
cfg=states{1}.cfg;
for v=2:3,assert(isequaln(cfg,states{v}.cfg));end
assert(abs(cfg.Ts-.2)<1e-12 && cfg.protocol.plant_solver=="ode15s");
sourceNames=string({d.source_files.name});
keep=startsWith(sourceNames,"rl_td3") | startsWith(sourceNames,"src/rl_td3") | ...
    sourceNames=="src/plant_known_18state_sfun.m";
runtime=struct('path',{},'text',{});
for k=find(keep)
    name=sourceNames(k); if ~startsWith(name,"src/"),name="src/"+name;end
    value=string(fileread(fullfile(root,name)));
    assert(value==d.source_files(k).text,'Frozen runtime source changed: %s',name);
    runtime(end+1)=struct('path',name,'text',value); %#ok<AGROW>
end
% Snapshot other actual harness dependencies for between-run protection.
extras=["init_pfcs18_params.m","src/pfcs_mass_properties.m", ...
    "src/sensor_sfun.m","src/sensor_config.m","src/reference_config.m", ...
    "src/reference_error.m","src/reference_path_eval.m","src/reference_path_validate.m", ...
    "src/sensor_measurement_model.m","src/sensor_synchronizer.m", ...
    "src/sensor_provenance_schema.m","src/sensor_provenance_build.m", ...
    "src/sensor_mhe_batch_schema.m","src/sensor_mhe_batch_build.m"];
for name=extras
    runtime(end+1)=struct('path',name,'text',string(fileread(fullfile(root,name)))); %#ok<AGROW>
end
copyAudit=verifyDiagnosticCopies(root);
ids=[1,4;7,10;13,16]; baseline=cell(3,2); plan=table();
for v=1:3
    for j=1:2
        raw=load(fullfile(sourceDirectory,sprintf('raw_%03d.mat',ids(v,j))));
        assert(~raw.run.meta.training_exploration && raw.run.logs.policy_trace.t(1)==0);
        assert(raw.run.config.vx_ref_mps==.8 && abs(abs(raw.run.config.initial_ey_m)-.7)<1e-10);
        assert(raw.run.config.random_seed==2026091500+[1,4]*[j==1;j==2]);
        assert(raw.run.config.initial_s_m==2 && raw.run.meta.truth_isolation_wiring_verified);
        assert(string(raw.run.meta.plant_solver)=="ode15s");
        tr=raw.run.logs.policy_trace.values; x=tr(1,1:12).';
        own=localPredict(states{v}.actor,x); alternative=1;
        if v==1,alternative=2;end
        substitute=localPredict(states{alternative}.actor,x);
        assert(abs(own-tr(1,13))<5e-6 && abs(own-substitute)>1e-5);
        if v>1
            b=baseline{1,j}.run;
            assert(isequaln(raw.run.path,b.path) && isequaln(raw.run.config,b.config));
            assert(isequaln(raw.run.logs.truth.values(1,:),b.logs.truth.values(1,:)));
            assert(isequaln(raw.run.logs.sensor.values(1,:),b.logs.sensor.values(1,:)));
            assert(isequaln(raw.run.logs.policy_trace.values(1,1:12),b.logs.policy_trace.values(1,1:12)));
        end
        baseline{v,j}=raw;
        q1=localPredict(states{v}.critic1,[x,x;own,substitute]);
        q2=localPredict(states{v}.critic2,[x,x;own,substitute]);
        plan=[plan;table(height(plan)+1,v,j,ids(v,j),labels(v),labels(alternative), ...
            raw.run.config.initial_ey_m,own,substitute,q1(1),q1(2),q2(1),q2(2), ...
            'VariableNames',{'pair_id','checkpoint','condition','baseline_id','continuation_policy', ...
            'first_action_source','initial_ey_m','baseline_action','substitute_action', ...
            'q1_baseline','q1_substitute','q2_baseline','q2_substitute'})]; %#ok<AGROW>
    end
end
assert(height(plan)==6);
if string(action)=="preflight"
    report=struct('plan',plan,'copy_audit',copyAudit,'source_integrity',before);
    disp(plan); fprintf('LOCAL_ACTION_PREFLIGHT_PASS\n'); return;
end
assert(string(action)=="run");
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(resultRoot,char("local_action_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('schema_version',"PFCS_RL_LOCAL_ACTION_V1",'source_directory',string(sourceDirectory), ...
    'source_sha256',before.content_tree_sha256,'status',"EXPLORATORY_NOT_OFFICIAL", ...
    'conclusion_allowed',false,'max_new_trajectories',6,'optimizer_updates',0, ...
    'initial_tolerance',1e-10,'policy_tolerance',5e-6,'return_tolerance',1e-8, ...
    'first_action_semantics',"SUBSTITUTE_FIRST_REQUEST_ONLY_THEN_ORIGINAL_FROZEN_POLICY", ...
    'numerical_ranking_floor',1e-4,'checkpoints',files);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
localSave(g,'declaration.mat',struct('identity',identity,'plan',plan,'cfg',cfg, ...
    'runtime',runtime,'copy_audit',copyAudit,'source_text',string(fileread(mfilename('fullpath')+".m"))));
localCsv(g,'predeclared_pairs.csv',plan);
oldRng=rng; restoreRng=onCleanup(@()rng(oldRng)); %#ok<NASGU>
fprintf('LOCAL_ACTION_DIRECTORY=%s\n',directory);
rows=table(); exceptionText=""; count=0; stopReason="COMPLETED";
try
    for k=1:height(plan)
        item=plan(k,:); v=item.checkpoint; j=item.condition;
        base=baseline{v,j}.run; policy=rl_td3_preview_learner('policy',states{v});
        policy.first_action=item.substitute_action;
        policy.expected_initial_observation=base.logs.policy_trace.values(1,1:12).';
        context=struct('wall_clock_limit_s',base.meta.wall_clock_limit_s, ...
            'training_exploration',false,'plant_solver',base.meta.plant_solver, ...
            'study_purpose',"FROZEN_FIRST_ACTION_COUNTERFACTUAL_DIAGNOSTIC");
        initial=struct('ey',base.config.initial_ey_m,'ePsi',base.config.initial_epsi_rad,'s',base.config.initial_s_m);
        rng(base.config.random_seed,'twister'); count=count+1;
        run=localRollout(base.path,.8,'empty','SENS-IDEAL-SYNC',base.config.random_seed, ...
            initial,base.config.requested_duration_s,policy,struct('rhoCalpha',base.config.rho_calpha),context);
        % Persist the raw trajectory before any post-run assertion.
        localSave(g,sprintf('raw_pair_%02d.mat',k),struct('run',run,'pair',item));
        assert(~run.meta.wall_clock_timeout_observed,'A wall-clock timeout cannot be ranked.');
        assert(~ismember(string(run.termination.logical_reason),["WALL_CLOCK_TIMEOUT","SIMULATION_STOPPED_EARLY"]));
        proof=verifyPair(run,base,states{v},item,identity);
        clean=struct('path',run.path,'refCfg',run.refCfg,'termination',run.termination, ...
            'logs',struct('sensor',run.logs.sensor,'controller',run.logs.controller, ...
            'applied',run.logs.applied,'policy_trace',run.logs.policy_trace));
        batch=rl_td3_preview_transitions(clean,cfg,false);
        assert(sum(batch.done)==1 && batch.done(end),'Truncation is not a complete return.');
        returns=rl_td3_preview_learner('complete_returns',batch,cfg.learn.gamma);
        m=pfcs_metrics(run,struct('controllerTsS',cfg.Ts));
        series=pfcs_performance_series(run,m,"METRICS_POLICY");
        localSave(g,sprintf('trajectory_pair_%02d.mat',k),struct('batch',batch,'returns',returns, ...
            'metrics',m,'series',series,'proof',proof,'pair',item));
        row=item; row.reason=string(run.termination.logical_reason);
        row.completion_percent=m.tracking_path_completion_percent;
        row.ey_rmse_m=m.tracking_true_ey_rmse_m; row.actual_return=returns(1);
        rows=[rows;row]; %#ok<AGROW>
        fprintf('PAIR %d/6 %s ey=%+.2f: %s, return=%.9g, ey RMSE=%.6g\n', ...
            k,item.continuation_policy,item.initial_ey_m,row.reason,row.actual_return,row.ey_rmse_m);
    end
catch err
    stopReason="STOPPED_WITH_EVIDENCE"; exceptionText=string(getReport(err,'extended','hyperlinks','off'));
    fprintf(2,'%s\n',exceptionText);
end
unchanged=true;
for k=1:numel(runtime)
    unchanged=unchanged && runtime(k).text==string(fileread(fullfile(root,runtime(k).path)));
end
for v=1:3,unchanged=unchanged && isequaln(snapshots{v},localNetworkVector(states{v}));end
after=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
unchanged=unchanged && string(after.integrity_status)=="MATCH" && ...
    before.content_tree_sha256==after.content_tree_sha256;
report=struct('directory',string(directory),'identity',identity,'rows',rows, ...
    'attempted_trajectories',count,'verified_pairs',height(rows),'stop_reason',stopReason, ...
    'exception',exceptionText,'networks_and_sources_unchanged',unchanged,'conclusion_allowed',false);
localSave(g,'report.mat',struct('report',report)); localCsv(g,'tracking_summary.csv',rows);
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
assert(unchanged && stopReason=="COMPLETED",'Frozen-pair diagnostic stopped; original evidence retained.');
end

function proof=verifyPair(run,base,state,item,identity)
assert(isequaln(run.config,base.config) && isequaln(run.path,base.path) && isequaln(run.refCfg,base.refCfg));
for name=["plant_summary","sensor_summary","plant_solver_settings"]
    assert(isequaln(run.meta.(name),base.meta.(name)));
end
truthError=max(abs(run.logs.truth.values(1,:)-base.logs.truth.values(1,:)));
sensorError=max(abs(run.logs.sensor.values(1,:)-base.logs.sensor.values(1,:)));
trace=run.logs.policy_trace.values; t=run.logs.policy_trace.t;
observationError=max(abs(trace(1,1:12)-base.logs.policy_trace.values(1,1:12)));
assert(max([truthError,sensorError,observationError])<identity.initial_tolerance && t(1)==0);
c=run.logs.controller.values;
assert(isequal(run.logs.controller.t,t) && c(1,11)>.5 && c(1,5)>.5);
active=c(:,11)>.5 & c(:,5)>.5;
predicted=zeros(size(t));
predicted(active)=localPredict(state.actor,trace(active,1:12).').';
expected=predicted; expected(abs(t)<1e-10)=item.substitute_action;
expected=min(max(expected,-1),1);
policyError=max(abs(expected-trace(:,13)));
firstError=abs(trace(1,13)-item.substitute_action);
assert(sum(abs(t)<1e-10)==1 && policyError<identity.policy_tolerance && firstError<1e-10);
cfg=state.cfg;
prior=[0;trace(1:end-1,14)];
commands=min(max(prior+cfg.action_step_rad*trace(:,13),cfg.action_lower_rad),cfg.action_upper_rad);
publicationError=max(abs(commands-trace(:,14)));
assert(publicationError<1e-9 && ~run.meta.training_exploration);
proof=struct('initial_truth_error',truthError,'initial_sensor_error',sensorError, ...
    'initial_observation_error',observationError,'frozen_policy_error',policyError, ...
    'first_action_error',firstError,'publication_error',publicationError, ...
    'substitution_count',1,'configuration_equal',true,'first_action_source',item.first_action_source);
end

function report=verifyDiagnosticCopies(root)
text=string(fileread(fullfile(root,'run_rl_td3_local_action_diagnosis.m')));
text=replace(text,sprintf('\r\n'),sprintf('\n'));
a=string(fileread(fullfile(root,'src','rl_td3_scenario_runner.m')));
a=replace(a,sprintf('\r\n'),sprintf('\n'));
a=replace(a,"function run = rl_td3_scenario_runner(","function run = localRollout(");
a=replace(a,"rootDir = fileparts(fileparts(mfilename('fullpath')));","rootDir = fileparts(mfilename('fullpath'));");
a=replace(a,"'rl_td3_preview_controller_sfun'","'run_rl_td3_local_action_diagnosis'");
b=string(fileread(fullfile(root,'src','rl_td3_preview_controller_sfun.m')));
b=replace(b,sprintf('\r\n'),sprintf('\n'));
b=replace(b,"function rl_td3_preview_controller_sfun(block)","function localController(block)");
insertion=join(["        % Diagnostic intervention only; cached Outputs commits it once at t=0."; ...
    "        if abs(b.CurrentTime) < 1e-10"; ...
    "            assert(max(abs(obs(:)-policy.expected_initial_observation(:))) < 1e-10, ..."; ...
    "                'PFCS:LocalAction:InitialObservation','Initial observation differs from the paired source.');"; ...
    "            a = policy.first_action;"; "        end"; ""],newline);
b=replace(b,"        if policy.UseExplorationPolicy"+newline,insertion+"        if policy.UseExplorationPolicy"+newline);
runnerCopy=extractBetween(text,"% BEGIN EXACT DIAGNOSTIC RUNNER COPY"+newline,newline+"% END EXACT DIAGNOSTIC RUNNER COPY");
controllerCopy=extractBetween(text,"% BEGIN EXACT DIAGNOSTIC CONTROLLER COPY"+newline,newline+"% END EXACT DIAGNOSTIC CONTROLLER COPY");
assert(isscalar(runnerCopy) && strip(runnerCopy)==strip(a));
assert(isscalar(controllerCopy) && strip(controllerCopy)==strip(b));
report=struct('runner_copy_equal_except_declared_routing',true, ...
    'controller_copy_equal_except_first_action_intervention',true);
end

function y=localPredict(net,x)
y=double(extractdata(predict(net,dlarray(single(x),'CB'))));
end

function v=localNetworkVector(s)
v=[];
for name=["actor","critic1","critic2","target_actor","target_critic1","target_critic2"]
    p=s.(name).Learnables;
    for k=1:height(p),v=[v;double(extractdata(p.Value{k}(:)))];end %#ok<AGROW>
end
end

function localSave(g,name,value)
target=fullfile(g.directory,name);
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
save(target,'-struct','value','-v7.3');
end

function localCsv(g,name,value)
target=fullfile(g.directory,name);
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
writetable(value,target);
end

function report=runPairedCalibration(sourceDirectory,preflight)
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
sourceBefore=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(sourceBefore.state)=="SEALED" && string(sourceBefore.integrity_status)=="MATCH");
saved=load(fullfile(sourceDirectory,'warmup.mat'),'state'); initialState=saved.state; state=initialState;
cfg=state.cfg;
assert(state.actor_step==0 && state.step==300 && cfg.learn.hidden_units==64 && ...
    cfg.learn.batch_size==128 && abs(cfg.learn.critic_rate-3e-4)<1e-12 && ...
    abs(cfg.Ts-.2)<1e-12 && cfg.protocol.plant_solver=="ode15s");
diagnosticDirectory=fullfile(root,'results','rl_td3_preview_result_audit','local_action_20260914_162612_265');
diagnosticBefore=pfcs_result_lifecycle('inspect',fileparts(diagnosticDirectory),diagnosticDirectory);
assert(string(diagnosticBefore.integrity_status)=="MATCH");
old=load(fullfile(diagnosticDirectory,'declaration.mat'),'runtime');
runtime=old.runtime;
for k=1:numel(runtime)
    current=string(fileread(fullfile(root,runtime(k).path)));
    if runtime(k).path~="src/rl_td3_preview_learner.m"
        assert(current==runtime(k).text,'Unapproved runtime change: %s',runtime(k).path);
    end
    runtime(k).text=current;
end
copyAudit=verifyDiagnosticCopies(root);
plan=table(); ey=[-.4,.4,-.9,.9,-.65,.65]; offsets=[0,-.05,.05];
for group=1:6
    role="TRAIN"; heading=sign(ey(group))*deg2rad(3);
    if group>4,role="VALIDATION";heading=-sign(ey(group))*deg2rad(4);end
    for branch=1:3
        plan=[plan;table(height(plan)+1,group,role,ey(group),heading,offsets(branch), ...
            2026092000+group,'VariableNames',{'trajectory_id','group_id','role','initial_ey_m', ...
            'initial_epsi_rad','action_offset','seed'})]; %#ok<AGROW>
    end
end
assert(height(plan)==18 && sum(plan.role=="TRAIN")==12 && sum(plan.role=="VALIDATION")==6);
if preflight
    report=struct('plan',plan,'copy_audit',copyAudit,'cfg',cfg);
    disp(plan); fprintf('PAIR_CALIBRATION_PREFLIGHT_PASS\n'); return;
end
resultRoot=fullfile(root,'results','rl_td3_preview_training');
directory=fullfile(resultRoot,char("pair_calibration_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('schema_version',"PFCS_RL_PAIRED_VALUE_CALIBRATION_V1", ...
    'source_directory',string(sourceDirectory),'source_sha256',sourceBefore.content_tree_sha256, ...
    'diagnostic_directory',string(diagnosticDirectory),'diagnostic_sha256',diagnosticBefore.content_tree_sha256, ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false,'max_trajectories',18, ...
    'critic_updates_each',3000,'actor_updates',0,'training_rng_seed',2026092101, ...
    'ranking_tolerance',1e-4,'absolute_rmse_max_ratio',1.10, ...
    'scaling',"TRAIN_TARGET_RMS_FLOOR_ONE",'objective_weights',[1,1], ...
    'absolute_sampling',"UNIFORM_TRANSITIONS_BATCH_128",'difference_sampling',"ALL_EIGHT_TRAIN_PAIRS", ...
    'absolute_metric',"POOLED_TRANSITION_RMSE",'checkpoint_selection',"FIXED_FINAL_3000", ...
    'initial_tolerance',1e-10,'policy_tolerance',5e-6,'return_tolerance',1e-8);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
localSave(g,'declaration.mat',struct('identity',identity,'plan',plan,'cfg',cfg,'runtime',runtime, ...
    'copy_audit',copyAudit,'source_text',string(fileread(mfilename('fullpath')+".m"))));
localSave(g,'initial_state.mat',struct('state',initialState)); localCsv(g,'trajectory_plan.csv',plan);
oldRng=rng; restoreRng=onCleanup(@()rng(oldRng)); %#ok<NASGU>
fprintf('PAIR_CALIBRATION_DIRECTORY=%s\n',directory);
rows=table(); attempted=0; stopReason="COMPLETED"; exceptionText="";
trainingBefore=[]; trainingAfter=[]; validationBefore=[]; validationAfter=[]; acceptance=false;
try
    for group=1:4
        [groupRows,attempted]=collectPairedGroup(initialState,plan(plan.group_id==group,:),g,identity,attempted);
        rows=[rows;groupRows]; %#ok<AGROW>
    end
    training=makePairedDataset(directory,plan(plan.role=="TRAIN",:),"TRAIN");
    scales=rl_td3_preview_learner('pair_calibration_scales',training);
    assert(numel(training.pairs.base_index)==8);
    trainingBefore=pairedEvaluation(initialState,training,identity);
    localSave(g,'training_data.mat',struct('data',training,'scales',scales, ...
        'training_before',trainingBefore,'frozen_before_updates',true));
    rng(identity.training_rng_seed,'twister');
    allLosses=[];
    for checkpoint=1:6
        [state,losses,detail]=rl_td3_preview_learner('calibrate_action_pairs',state,training,500);
        allLosses=[allLosses;losses]; %#ok<AGROW>
        assert(isequaln(rmfield(state,{'critic1','critic2','pair_calibration_optimizer'}), ...
            rmfield(initialState,{'critic1','critic2'})));
        localSave(g,sprintf('checkpoint_%04d.mat',500*checkpoint), ...
            struct('state',state,'losses',losses,'detail',detail));
        fprintf('Paired Critic calibration %d/3000 per critic; Actor unchanged\n',500*checkpoint);
    end
    trainingAfter=pairedEvaluation(state,training,identity);
    localSave(g,'calibrated_state.mat',struct('state',state,'losses',allLosses, ...
        'training_after',trainingAfter,'validation_not_yet_collected',true));
    for group=5:6
        [groupRows,attempted]=collectPairedGroup(initialState,plan(plan.group_id==group,:),g,identity,attempted);
        rows=[rows;groupRows]; %#ok<AGROW>
    end
    validation=makePairedDataset(directory,plan(plan.role=="VALIDATION",:),"VALIDATION");
    assert(numel(validation.pairs.base_index)==4);
    localSave(g,'validation_data.mat',struct('data',validation));
    validationBefore=pairedEvaluation(initialState,validation,identity);
    validationAfter=pairedEvaluation(state,validation,identity);
    acceptance=all(validationAfter.difference_rmse<validationBefore.difference_rmse) && ...
        all(validationAfter.return_rmse<=identity.absolute_rmse_max_ratio*validationBefore.return_rmse) && ...
        validationAfter.resolved_pairs>0 && ...
        all(validationAfter.correct_pairs==validationAfter.resolved_pairs);
catch err
    stopReason="STOPPED_WITH_EVIDENCE"; exceptionText=string(getReport(err,'extended','hyperlinks','off'));
    fprintf(2,'%s\n',exceptionText);
end
updates=0;
if isfield(state,'pair_calibration_optimizer'),updates=state.pair_calibration_optimizer.step;end
attempted=numel(dir(fullfile(directory,'attempt_*.mat')));
protected=state;
if isfield(protected,'pair_calibration_optimizer'),protected=rmfield(protected,'pair_calibration_optimizer');end
protectedUnchanged=isequaln(rmfield(protected,{'critic1','critic2'}),rmfield(initialState,{'critic1','critic2'}));
runtimeUnchanged=true;
for k=1:numel(runtime)
    runtimeUnchanged=runtimeUnchanged && runtime(k).text==string(fileread(fullfile(root,runtime(k).path)));
end
sourceAfter=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
diagnosticAfter=pfcs_result_lifecycle('inspect',fileparts(diagnosticDirectory),diagnosticDirectory);
assert(sourceBefore.content_tree_sha256==sourceAfter.content_tree_sha256 && string(sourceAfter.integrity_status)=="MATCH");
assert(diagnosticBefore.content_tree_sha256==diagnosticAfter.content_tree_sha256 && string(diagnosticAfter.integrity_status)=="MATCH");
report=struct('directory',string(directory),'identity',identity,'rows',rows,'attempted_trajectories',attempted, ...
    'critic_updates_each',updates,'training_before',trainingBefore,'training_after',trainingAfter, ...
    'validation_before',validationBefore,'validation_after',validationAfter,'acceptance_pass',acceptance, ...
    'protected_state_unchanged',protectedUnchanged,'runtime_unchanged',runtimeUnchanged, ...
    'stop_reason',stopReason,'exception',exceptionText,'actor_updates',0,'conclusion_allowed',false);
localSave(g,'report.mat',struct('report',report)); localCsv(g,'tracking_summary.csv',rows);
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
assert(protectedUnchanged && runtimeUnchanged && stopReason=="COMPLETED", ...
    'Paired calibration stopped; completed evidence retained, no automatic retry.');
fprintf('PAIR_CALIBRATION_ACCEPTANCE=%d\n',acceptance);
disp(validationBefore); disp(validationAfter);
end

function [rows,attempted]=collectPairedGroup(state,plan,g,identity,attempted)
cfg=state.cfg; path=rl_td3_build_path('straight'); duration=(path.totalLength-2)/.8+30;
context=struct('wall_clock_limit_s',max(cfg.protocol.wall_clock_limit_s,2*duration), ...
    'training_exploration',false,'plant_solver',cfg.protocol.plant_solver, ...
    'study_purpose',"PAIRED_ACTION_VALUE_CALIBRATION_WITH_FROZEN_BC");
rows=table(); baseline=[];
for k=1:height(plan)
    item=plan(k,:); assert(attempted<identity.max_trajectories);
    initial=struct('ey',item.initial_ey_m,'ePsi',item.initial_epsi_rad,'s',2);
    policy=rl_td3_preview_learner('policy',state); rng(item.seed,'twister');
    attempted=attempted+1;
    localSave(g,sprintf('attempt_%03d.mat',item.trajectory_id),struct('declaration',item));
    if item.action_offset==0
        run=rl_td3_scenario_runner(path,.8,'empty','SENS-IDEAL-SYNC',item.seed,initial,duration, ...
            policy,struct('rhoCalpha',cfg.protocol.rho_calpha),context);
        baseline=run;
        requested=run.logs.policy_trace.values(1,13);
    else
        x=baseline.logs.policy_trace.values(1,1:12).';
        requested=min(max(localPredict(state.actor,x)+item.action_offset,-1),1);
        policy.first_action=requested; policy.expected_initial_observation=x;
        run=localRollout(path,.8,'empty','SENS-IDEAL-SYNC',item.seed,initial,duration, ...
            policy,struct('rhoCalpha',cfg.protocol.rho_calpha),context);
    end
    localSave(g,sprintf('raw_%03d.mat',item.trajectory_id),struct('run',run,'declaration',item));
    assert(~run.meta.wall_clock_timeout_observed && ...
        ~ismember(string(run.termination.logical_reason),["WALL_CLOCK_TIMEOUT","SIMULATION_STOPPED_EARLY"]));
    pair=struct('substitute_action',requested,'first_action_source',"BC_PLUS_DECLARED_OFFSET");
    proof=verifyPair(run,baseline,state,pair,identity);
    proof.substitution_count=double(item.action_offset~=0);
    clean=struct('path',run.path,'refCfg',run.refCfg,'termination',run.termination, ...
        'logs',struct('sensor',run.logs.sensor,'controller',run.logs.controller, ...
        'applied',run.logs.applied,'policy_trace',run.logs.policy_trace));
    batch=rl_td3_preview_transitions(clean,cfg,false);
    assert(sum(batch.done)==1 && batch.done(end),'Incomplete returns cannot enter calibration.');
    returns=rl_td3_preview_learner('complete_returns',batch,cfg.learn.gamma);
    m=pfcs_metrics(run,struct('controllerTsS',cfg.Ts));
    series=pfcs_performance_series(run,m,"METRICS_POLICY");
    localSave(g,sprintf('trajectory_%03d.mat',item.trajectory_id), ...
        struct('batch',batch,'returns',returns,'metrics',m,'series',series,'proof',proof,'declaration',item));
    row=item; row.first_action=requested; row.reason=string(run.termination.logical_reason);
    row.completed=string(m.outcome_status)=="SUCCESS"; row.completion_percent=m.tracking_path_completion_percent;
    row.ey_rmse_m=m.tracking_true_ey_rmse_m; row.actual_return=returns(1);
    row.constraint_violations=m.constraint_command_angle_sample_count+m.constraint_command_rate_sample_count+ ...
        m.constraint_physical_angle_sample_count+m.constraint_physical_rate_sample_count;
    rows=[rows;row]; %#ok<AGROW>
    fprintf('Pair calibration trajectory %d/18 %s ey=%+.2f offset=%+.2f: %s\n', ...
        item.trajectory_id,item.role,item.initial_ey_m,item.action_offset,row.reason);
end
end

function data=makePairedDataset(directory,plan,role)
data=struct('role',string(role),'obs',zeros(12,0,'single'),'action',zeros(1,0,'single'), ...
    'returns',zeros(1,0),'time',zeros(1,0),'intervened',false(1,0),'trajectory_id',zeros(1,0), ...
    'pairs',struct('base_index',zeros(1,0),'alt_index',zeros(1,0)));
baseIndex=0; group=0;
for k=1:height(plan)
    p=plan(k,:); assert(p.role==role);
    z=load(fullfile(directory,sprintf('trajectory_%03d.mat',p.trajectory_id)),'batch','returns','declaration');
    assert(isequaln(z.declaration,p));
    start=size(data.obs,2)+1; n=size(z.batch.obs,2);
    assert(n>0 && sum(z.batch.done)==1 && z.batch.done(end));
    if p.action_offset==0
        baseIndex=start; group=p.group_id;
    else
        assert(p.group_id==group && baseIndex>0);
        data.pairs.base_index(end+1)=baseIndex;
        data.pairs.alt_index(end+1)=start;
    end
    data.obs=[data.obs,z.batch.obs]; data.action=[data.action,z.batch.action]; %#ok<AGROW>
    data.returns=[data.returns,z.returns]; data.time=[data.time,(0:n-1)*.2]; %#ok<AGROW>
    data.intervened=[data.intervened,p.action_offset~=0,false(1,n-1)]; %#ok<AGROW>
    data.trajectory_id=[data.trajectory_id,repmat(p.trajectory_id,1,n)]; %#ok<AGROW>
end
end

function report=pairedEvaluation(state,data,identity)
i=data.pairs.base_index; j=data.pairs.alt_index; target=data.returns(j)-data.returns(i);
resolved=abs(target)>identity.ranking_tolerance;
report=struct('return_rmse',zeros(1,2),'difference_rmse',zeros(1,2), ...
    'correct_pairs',zeros(1,2),'resolved_pairs',sum(resolved),'difference_target',target, ...
    'difference_prediction',zeros(2,numel(i)),'samples',size(data.obs,2),'pairs',numel(i));
for critic=1:2
    name="critic"+critic;
    q=localPredict(state.(name),[data.obs;data.action]);
    predicted=q(j)-q(i);
    report.return_rmse(critic)=sqrt(mean((q-data.returns).^2));
    report.difference_rmse(critic)=sqrt(mean((predicted-target).^2));
    report.correct_pairs(critic)=sum(sign(predicted(resolved))==sign(target(resolved)));
    report.difference_prediction(critic,:)=predicted;
end
end


% BEGIN BOUNDED ACTOR ADMISSION
function report=runActorDirectionGate(sourceDirectory)
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
before=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
auditDirectory=fullfile(root,'results','rl_td3_preview_result_audit','pair_calibration_20260914_171456_339');
auditBefore=pfcs_result_lifecycle('inspect',fileparts(auditDirectory),auditDirectory);
assert(string(auditBefore.state)=="SEALED" && string(auditBefore.integrity_status)=="MATCH");
z=load(fullfile(auditDirectory,'report.mat'),'report');
assert(z.report.acceptance_pass,'PFCS:RLPreview:SourceAcceptance','Source calibration did not pass its audit.');
assert(replace(string(z.report.identity.source_directory),char(92),'/')== ...
    replace(string(sourceDirectory),char(92),'/'), ...
    'PFCS:RLPreview:SourceIdentity','Audit and requested calibration directories differ.');
z=load(fullfile(sourceDirectory,'calibrated_state.mat'),'state'); state=z.state;
z=load(fullfile(sourceDirectory,'training_data.mat'),'data'); data=z.data;
assert(state.pair_calibration_optimizer.step==3000 && state.actor_step==0 && ...
    isequaln(data,state.pair_calibration_optimizer.training_data));
old=load(fullfile(sourceDirectory,'declaration.mat'),'runtime','plan');
runtime=old.runtime;
for k=1:numel(runtime)
    current=string(fileread(fullfile(root,runtime(k).path)));
    if runtime(k).path~="src/rl_td3_preview_learner.m"
        assert(current==runtime(k).text,'Protected runtime changed: %s',runtime(k).path);
    end
    runtime(k).text=current;
end
plan=table(); ey=[-.55,.55,-.8,.8];
for group=1:4
    for policy=["BC","BOUNDED_ACTOR"]
        plan=[plan;table(height(plan)+1,group,policy,ey(group), ...
            -sign(ey(group))*deg2rad(5),2026092200+group, ...
            'VariableNames',{'trajectory_id','group_id','policy','initial_ey_m','initial_epsi_rad','seed'})]; %#ok<AGROW>
    end
end
identity=struct('schema_version',"PFCS_RL_BOUNDED_ACTOR_ADMISSION_V1", ...
    'source_directory',string(sourceDirectory),'source_sha256',before.content_tree_sha256, ...
    'audit_directory',string(auditDirectory),'audit_sha256',auditBefore.content_tree_sha256, ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'max_actor_attempts',30,'actor_learning_rate',2e-5,'max_command_drift_deg',.08, ...
    'max_new_trajectories',8,'speed_m_s',.8,'max_mean_ey_rmse_ratio',.99, ...
    'max_individual_ey_rmse_ratio',1.05,'max_individual_peak_ey_ratio',1.05, ...
    'gradient_probe_offsets',[-.025,0,.025],'resolved_pair_tolerance',1e-4, ...
    'direction_rule',"BOTH_CRITICS_ALL_TRAIN_PAIRS_ALL_THREE_PROBES", ...
    'direction_mismatch_action',"STOP_WITHOUT_ACTOR_UPDATE_OR_NEW_SIMULATION", ...
    'validation_selection',"FREEZE_CANDIDATE_BEFORE_VALIDATION");
resultRoot=fullfile(root,'results','rl_td3_preview_training');
directory=fullfile(resultRoot,char("bounded_actor_admission_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
localSave(g,'declaration.mat',struct('identity',identity,'validation_plan',plan,'runtime',runtime, ...
    'source_text',string(fileread(mfilename('fullpath')+".m"))));
localCsv(g,'planned_validation.csv',plan);
% All conditions and limits above are saved BEFORE evaluating real gradients.
snapshot=state;
direction=rl_td3_preview_learner('actor_direction_check',state,data);
stopReason="DIRECTION_NOT_ADMITTED";
if direction.pass,stopReason="DIRECTION_ADMITTED";end
unchanged=isequaln(state,snapshot);
for k=1:numel(runtime)
    unchanged=unchanged && runtime(k).text==string(fileread(fullfile(root,runtime(k).path)));
end
after=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
auditAfter=pfcs_result_lifecycle('inspect',fileparts(auditDirectory),auditDirectory);
assert(unchanged && string(after.integrity_status)=="MATCH" && ...
    after.content_tree_sha256==before.content_tree_sha256 && ...
    string(auditAfter.integrity_status)=="MATCH" && auditAfter.content_tree_sha256==auditBefore.content_tree_sha256);
report=struct('directory',string(directory),'identity',identity,'direction',direction, ...
    'stop_reason',stopReason,'actor_updates',0,'critic_updates',0, ...
    'attempted_trajectories',0,'protected_state_unchanged',unchanged, ...
    'conclusion_allowed',false);
localSave(g,'report.mat',struct('report',report));
localCsv(g,'training_action_directions.csv',direction.rows);
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
fprintf('BOUNDED_ACTOR_ADMISSION_DIRECTORY=%s\n',directory);
fprintf('BOUNDED_ACTOR_DIRECTION_PASS=%d\n',direction.pass);
disp(direction.rows(direction.rows.probe_offset==0,:));
end
% END BOUNDED ACTOR ADMISSION

% BEGIN BOUNDED ACTOR EXPERIMENT
function report=runBoundedActorExperiment(admissionDirectory)
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
admissionBefore=pfcs_result_lifecycle('inspect',fileparts(admissionDirectory),admissionDirectory);
assert(string(admissionBefore.state)=="SEALED" && string(admissionBefore.integrity_status)=="MATCH");
z=load(fullfile(admissionDirectory,'report.mat'),'report'); admitted=z.report;
assert(admitted.direction.pass && admitted.stop_reason=="DIRECTION_ADMITTED");
d=load(fullfile(admissionDirectory,'declaration.mat')); identity=d.identity;
sourceDirectory=char(identity.source_directory);
sourceBefore=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(sourceBefore.integrity_status)=="MATCH" && sourceBefore.content_tree_sha256==identity.source_sha256);
z=load(fullfile(sourceDirectory,'calibrated_state.mat'),'state'); initialState=z.state;
z=load(fullfile(sourceDirectory,'training_data.mat'),'data'); data=z.data;
assert(isequaln(data,initialState.pair_calibration_optimizer.training_data));
runtime=d.runtime;
for k=1:numel(runtime)
    current=string(fileread(fullfile(root,runtime(k).path)));
    if runtime(k).path~="src/rl_td3_preview_learner.m"
        assert(current==runtime(k).text,'Protected runtime changed: %s',runtime(k).path);
    end
    runtime(k).text=current;
end
identity.schema_version="PFCS_RL_BOUNDED_ACTOR_EXPERIMENT_V1";
identity.admission_directory=string(admissionDirectory);
identity.admission_sha256=admissionBefore.content_tree_sha256;
identity.actor_objective="NEGATIVE_MEAN_FOUR_START_Q1_DIV_TRAIN_RETURN_RMS_PLUS_MEAN_ALL_TRAIN_ACTION_DRIFT_DIV_LIMIT_SQUARED";
identity.critic_updates=0; identity.target_updates=0;
identity.optimizer="DEDICATED_ADAM_FULL_BATCH_NO_TD3_STATE_RESET";
identity.candidate_selection="LAST_ACCEPTED_UPDATE_BEFORE_ANY_VALIDATION";
resultRoot=fullfile(root,'results','rl_td3_preview_training');
directory=fullfile(resultRoot,char("bounded_actor_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
plan=d.validation_plan; cfg=initialState.cfg;
localSave(g,'declaration.mat',struct('identity',identity,'plan',plan,'runtime',runtime, ...
    'source_text',string(fileread(mfilename('fullpath')+".m"))));
localSave(g,'initial_state.mat',struct('state',initialState));
localCsv(g,'planned_validation.csv',plan);
state=initialState; rows=table(); updateRows=table(); reason="COMPLETED"; exceptionText="";
acceptance=false; attempted=0;
try
    state=rl_td3_preview_learner('bounded_actor_init',state,data);
    localSave(g,'initialized_state.mat',struct('state',state));
    for step=1:30
        [state,record]=rl_td3_preview_learner('bounded_actor_step',state);
        assert(isequaln(rmfield(state,{'actor','bounded_actor_optimizer'}),rmfield(initialState,'actor')));
        localSave(g,sprintf('actor_attempt_%03d.mat',step),struct('state',state,'record',record));
        updateRows=[updateRows;table(step,record.accepted,record.accepted_count,record.loss_before, ...
            record.candidate_command_drift_deg,'VariableNames',{'attempt','accepted','accepted_count', ...
            'loss_before','candidate_command_drift_deg'})]; %#ok<AGROW>
        fprintf('Bounded Actor attempt %d/30 accepted=%d command drift=%.6f deg\n', ...
            step,record.accepted,record.candidate_command_drift_deg);
        if ~record.accepted,reason="COMMAND_DRIFT_LIMIT";break;end
    end
    localSave(g,'candidate_state.mat',struct('state',state,'validation_not_yet_collected',true));
    if state.bounded_actor_optimizer.accepted>0
        path=rl_td3_build_path('straight'); duration=(path.totalLength-2)/.8+30;
        context=struct('wall_clock_limit_s',max(cfg.protocol.wall_clock_limit_s,2*duration), ...
            'training_exploration',false,'plant_solver',cfg.protocol.plant_solver, ...
            'study_purpose',"BOUNDED_ACTOR_FROZEN_INDEPENDENT_VALIDATION");
        baseline=[];
        for k=1:height(plan)
            item=plan(k,:); whichState=state;
            if item.policy=="BC",whichState=initialState;end
            policy=rl_td3_preview_learner('policy',whichState); rng(item.seed,'twister');
            initial=struct('ey',item.initial_ey_m,'ePsi',item.initial_epsi_rad,'s',2);
            attempted=attempted+1;
            localSave(g,sprintf('attempt_%03d.mat',k),struct('declaration',item));
            run=rl_td3_scenario_runner(path,.8,'empty','SENS-IDEAL-SYNC',item.seed,initial,duration, ...
                policy,struct('rhoCalpha',cfg.protocol.rho_calpha),context);
            localSave(g,sprintf('raw_%03d.mat',k),struct('run',run,'declaration',item));
            assert(~run.meta.wall_clock_timeout_observed && ...
                ~ismember(string(run.termination.logical_reason),["WALL_CLOCK_TIMEOUT","SIMULATION_STOPPED_EARLY"]));
            if item.policy=="BC",baseline=run;end
            itemProof=struct('substitute_action',run.logs.policy_trace.values(1,13),'first_action_source',item.policy);
            tolerance=struct('initial_tolerance',1e-10,'policy_tolerance',5e-6);
            proof=verifyPair(run,baseline,whichState,itemProof,tolerance);
            proof.substitution_count=0;
            clean=struct('path',run.path,'refCfg',run.refCfg,'termination',run.termination, ...
                'logs',struct('sensor',run.logs.sensor,'controller',run.logs.controller, ...
                'applied',run.logs.applied,'policy_trace',run.logs.policy_trace));
            batch=rl_td3_preview_transitions(clean,cfg,false);
            returns=rl_td3_preview_learner('complete_returns',batch,cfg.learn.gamma);
            m=pfcs_metrics(run,struct('controllerTsS',cfg.Ts));
            series=pfcs_performance_series(run,m,"METRICS_POLICY");
            localSave(g,sprintf('trajectory_%03d.mat',k),struct('batch',batch,'returns',returns, ...
                'metrics',m,'series',series,'proof',proof,'declaration',item));
            row=item; row.reason=string(run.termination.logical_reason);
            row.completed=string(m.outcome_status)=="SUCCESS";
            row.completion_percent=m.tracking_path_completion_percent;
            row.ey_rmse_m=m.tracking_true_ey_rmse_m;
            row.peak_ey_m=max(abs(series.controller.ey_truth_m)); row.actual_return=returns(1);
            row.constraint_violations=m.constraint_command_angle_sample_count+m.constraint_command_rate_sample_count+ ...
                m.constraint_physical_angle_sample_count+m.constraint_physical_rate_sample_count;
            rows=[rows;row]; %#ok<AGROW>
            fprintf('Bounded validation %d/8 %s ey=%+.2f: %s RMSE=%.6f m\n', ...
                k,item.policy,item.initial_ey_m,row.reason,row.ey_rmse_m);
        end
        b=rows(rows.policy=="BC",:); a=rows(rows.policy=="BOUNDED_ACTOR",:);
        acceptance=all(rows.completed) && all(rows.constraint_violations==0) && ...
            mean(a.ey_rmse_m)<=.99*mean(b.ey_rmse_m) && ...
            all(a.ey_rmse_m<=1.05*b.ey_rmse_m) && all(a.peak_ey_m<=1.05*b.peak_ey_m);
    else
        reason="NO_ACCEPTED_ACTOR_UPDATE";
    end
catch err
    reason="STOPPED_WITH_EVIDENCE"; exceptionText=string(getReport(err,'extended','hyperlinks','off'));
    fprintf(2,'%s\n',exceptionText);
end
protected=state;
if isfield(protected,'bounded_actor_optimizer'),protected=rmfield(protected,'bounded_actor_optimizer');end
unchanged=isequaln(rmfield(protected,'actor'),rmfield(initialState,'actor'));
for k=1:numel(runtime)
    unchanged=unchanged && runtime(k).text==string(fileread(fullfile(root,runtime(k).path)));
end
after=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
admissionAfter=pfcs_result_lifecycle('inspect',fileparts(admissionDirectory),admissionDirectory);
assert(unchanged && string(after.integrity_status)=="MATCH" && after.content_tree_sha256==sourceBefore.content_tree_sha256 && ...
    string(admissionAfter.integrity_status)=="MATCH" && admissionAfter.content_tree_sha256==admissionBefore.content_tree_sha256);
report=struct('directory',string(directory),'identity',identity,'rows',rows,'updates',updateRows, ...
    'attempted_trajectories',numel(dir(fullfile(directory,'attempt_*.mat'))), ...
    'acceptance_pass',acceptance,'stop_reason',reason,'exception',exceptionText, ...
    'protected_state_unchanged',unchanged,'policy_replaced',false,'conclusion_allowed',false);
localSave(g,'report.mat',struct('report',report)); localCsv(g,'tracking_summary.csv',rows);
localCsv(g,'actor_update_summary.csv',updateRows);
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
fprintf('BOUNDED_ACTOR_DIRECTORY=%s\nBOUNDED_ACTOR_ACCEPTANCE=%d\n',directory,acceptance);
assert(reason~="STOPPED_WITH_EVIDENCE",'Bounded experiment stopped; evidence retained without automatic retry.');
end
% END BOUNDED ACTOR EXPERIMENT

% BEGIN SMALL JOINT EXPERIMENT
function report=runSmallJointExperiment(sourceDirectory,preflight)
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
before=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
z=load(fullfile(sourceDirectory,'calibrated_state.mat'),'state'); initialState=z.state;
z=load(fullfile(sourceDirectory,'training_data.mat'),'data'); data=z.data;
assert(isequaln(data,initialState.pair_calibration_optimizer.training_data) && ...
    initialState.pair_calibration_optimizer.step==3000 && initialState.actor_step==0);
auditDirectory=fullfile(root,'results','rl_td3_preview_result_audit','pair_calibration_20260914_171456_339');
auditBefore=pfcs_result_lifecycle('inspect',fileparts(auditDirectory),auditDirectory);
z=load(fullfile(auditDirectory,'report.mat'),'report');
assert(string(auditBefore.integrity_status)=="MATCH" && z.report.acceptance_pass && ...
    replace(string(z.report.identity.source_directory),char(92),'/')==replace(string(sourceDirectory),char(92),'/'));
old=load(fullfile(sourceDirectory,'declaration.mat'),'runtime'); runtime=old.runtime;
for k=1:numel(runtime)
    current=string(fileread(fullfile(root,runtime(k).path)));
    if runtime(k).path~="src/rl_td3_preview_learner.m"
        assert(current==runtime(k).text,'Protected runtime changed: %s',runtime(k).path);
    end
    runtime(k).text=current;
end
cfg=initialState.cfg;
assert(cfg.Ts==.2 && cfg.protocol.plant_solver=="ode15s" && cfg.learn.critic_rate==3e-4);
plan=table(); trainingEy=[-.4,.4,-.9,.9]; validationEy=[-.6,.6,-.75,.75];
for round=1:3
    for group=1:4
        plan=[plan;table(height(plan)+1,"TRAIN",round,group,trainingEy(group), ...
            sign(trainingEy(group))*deg2rad(3),2026092300+10*round+group, ...
            'VariableNames',{'trajectory_id','role','round','group_id','initial_ey_m','initial_epsi_rad','seed'})]; %#ok<AGROW>
    end
end
for round=0:3
    for group=1:4
        plan=[plan;table(height(plan)+1,"VALIDATION",round,group,validationEy(group), ...
            -sign(validationEy(group))*deg2rad(4.5),2026092400+group, ...
            'VariableNames',{'trajectory_id','role','round','group_id','initial_ey_m','initial_epsi_rad','seed'})]; %#ok<AGROW>
    end
end
identity=struct('schema_version',"PFCS_RL_SMALL_JOINT_V1",'source_directory',string(sourceDirectory), ...
    'source_sha256',before.content_tree_sha256,'audit_directory',string(auditDirectory), ...
    'audit_sha256',auditBefore.content_tree_sha256,'status',"EXPLORATORY_NOT_OFFICIAL", ...
    'conclusion_allowed',false,'max_rounds',3,'training_trajectories_per_round',4, ...
    'critic_updates_per_round',20,'actor_attempts_per_round',10,'max_trajectories',28, ...
    'max_critic_updates',60,'max_actor_attempts',30,'actor_learning_rate',2e-5, ...
    'max_command_drift_deg',.08,'max_mean_ey_rmse_ratio',1.01, ...
    'max_individual_ey_rmse_ratio',1.05,'max_individual_peak_ey_ratio',1.05, ...
    'critic_loss_weights',[1,1,1],'speed_m_s',.8,'joint_policy_delay',2, ...
    'training_seed',2026092500,'exploration',cfg.learn.exploration_noise, ...
    'checkpoint_rule',"ALL_FIXED_ROUND_ENDPOINTS_SAVED_BEFORE_ANY_VALIDATION_NO_SELECTION", ...
    'stop_rule',"STOP_LEARNING_ON_TRAIN_FAILURE_OR_COMMAND_DRIFT_NO_RETRY_EVALUATE_SAVED_ENDPOINTS", ...
    'actor_objective',"REPLAY_Q1_DIV_RETURN_RMS_PLUS_ALL_OLD_NEW_TRAIN_FROZEN_POLICY_PROXIMITY", ...
    'critic_objective',"NORMALIZED_TD_PLUS_FIXED_COMPLETE_RETURN_PLUS_FIXED_PAIRED_DIFFERENCE");
if preflight
    state=rl_td3_preview_learner('joint_init',initialState,data);
    assert(isequaln(state.cfg,cfg) && isempty(state.replay.action));
    report=struct('identity',identity,'plan',plan,'cfg',cfg,'source_integrity',before);
    disp(plan); fprintf('SMALL_JOINT_PREFLIGHT_PASS\n'); return;
end
resultRoot=fullfile(root,'results','rl_td3_preview_training');
directory=fullfile(resultRoot,char("small_joint_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
localSave(g,'declaration.mat',struct('identity',identity,'plan',plan,'cfg',cfg,'runtime',runtime, ...
    'source_text',string(fileread(mfilename('fullpath')+".m"))));
localCsv(g,'trajectory_plan.csv',plan); localSave(g,'initial_state.mat',struct('state',initialState));
oldRng=rng; restoreRng=onCleanup(@()rng(oldRng)); %#ok<NASGU>
state=initialState; rows=table(); updateRows=table(); comparisons=table();
reason="COMPLETED"; exceptionText=""; endpoints=[]; attempted=0;
fprintf('SMALL_JOINT_DIRECTORY=%s\n',directory);
try
    state=rl_td3_preview_learner('joint_init',state,data);
    localSave(g,'initialized_state.mat',struct('state',state));
    for round=1:3
        for group=1:4
            item=plan(plan.role=="TRAIN" & plan.round==round & plan.group_id==group,:);
            attempted=attempted+1;
            [row,batch]=collectJointTrajectory(state,item,g,[]);
            rows=[rows;row]; %#ok<AGROW>
            if ~row.completed || row.constraint_violations>0 || isempty(batch.action) || ~batch.done(end)
                reason="TRAINING_TRAJECTORY_FAILURE"; break;
            end
            state=rl_td3_preview_learner('joint_append',state,batch,"TRAIN");
        end
        if reason~="COMPLETED",break;end
        rng(identity.training_seed+round,'twister');
        localSave(g,sprintf('round_%d_before_updates.mat',round),struct('state',state));
        for step=1:20
            [state,record]=rl_td3_preview_learner('joint_step',state);
            localSave(g,sprintf('update_%03d.mat',state.step),struct('state',state,'record',record,'round',round));
            updateRows=[updateRows;table(round,state.step,record.actor_attempted,record.actor_accepted, ...
                state.actor_step,record.critic_loss(1),record.critic_loss(2),record.actor_loss, ...
                record.command_drift_deg,'VariableNames',{'round','critic_step','actor_attempted','actor_accepted', ...
                'actor_updates','critic1_loss','critic2_loss','actor_loss','command_drift_deg'})]; %#ok<AGROW>
            if record.stop_reason~="NONE",reason=record.stop_reason;break;end
        end
        endpoints(end+1)=round; %#ok<AGROW>
        localSave(g,sprintf('round_%d.mat',round),struct('state',state,'validation_not_yet_collected',true));
        fprintf('Joint round %d saved: Critic each=%d, Actor accepted=%d, stop=%s\n', ...
            round,state.step,state.actor_step,reason);
        if reason~="COMPLETED",break;end
    end
    % Validation cannot affect replay, optimization, early stopping or endpoint selection.
    localSave(g,'final_state.mat',struct('state',state,'endpoints',endpoints,'validation_not_yet_collected',true));
    baselines=cell(1,4);
    for round=[0,endpoints]
        whichState=initialState;
        if round>0,z=load(fullfile(directory,sprintf('round_%d.mat',round)),'state');whichState=z.state;end
        for group=1:4
            item=plan(plan.role=="VALIDATION" & plan.round==round & plan.group_id==group,:);
            attempted=attempted+1;
            [row,~,run]=collectJointTrajectory(whichState,item,g,baselines{group});
            if round==0,baselines{group}=run;end
            rows=[rows;row]; %#ok<AGROW>
        end
    end
    b=rows(rows.role=="VALIDATION" & rows.round==0,:);
    for round=endpoints
        a=rows(rows.role=="VALIDATION" & rows.round==round,:);
        pass=all(a.completed & b.completed) && all([a.constraint_violations;b.constraint_violations]==0) && ...
            mean(a.ey_rmse_m)<=1.01*mean(b.ey_rmse_m) && all(a.ey_rmse_m<=1.05*b.ey_rmse_m) && ...
            all(a.peak_ey_m<=1.05*b.peak_ey_m);
        comparisons=[comparisons;table(round,mean(b.ey_rmse_m),mean(a.ey_rmse_m), ...
            100*(1-mean(a.ey_rmse_m)/mean(b.ey_rmse_m)),pass, ...
            'VariableNames',{'round','baseline_mean_rmse_m','candidate_mean_rmse_m','improvement_percent','no_material_degradation'})]; %#ok<AGROW>
    end
catch err
    reason="STOPPED_WITH_EVIDENCE"; exceptionText=string(getReport(err,'extended','hyperlinks','off'));
    fprintf(2,'%s\n',exceptionText);
end
unchanged=isequaln(state.cfg,cfg);
for k=1:numel(runtime)
    unchanged=unchanged && runtime(k).text==string(fileread(fullfile(root,runtime(k).path)));
end
after=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
auditAfter=pfcs_result_lifecycle('inspect',fileparts(auditDirectory),auditDirectory);
unchanged=unchanged && string(after.integrity_status)=="MATCH" && after.content_tree_sha256==before.content_tree_sha256 && ...
    string(auditAfter.integrity_status)=="MATCH" && auditAfter.content_tree_sha256==auditBefore.content_tree_sha256;
report=struct('directory',string(directory),'identity',identity,'rows',rows,'updates',updateRows, ...
    'comparisons',comparisons,'stop_reason',reason,'exception',exceptionText,'endpoints',endpoints, ...
    'attempted_trajectories',attempted,'critic_updates_each',state.step,'actor_updates',state.actor_step, ...
    'runtime_and_source_unchanged',unchanged,'policy_replaced',false,'conclusion_allowed',false);
localSave(g,'report.mat',struct('report',report)); localCsv(g,'tracking_summary.csv',rows);
localCsv(g,'update_summary.csv',updateRows); localCsv(g,'round_comparison.csv',comparisons);
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
fprintf('SMALL_JOINT_FINISHED=%s\n',reason); disp(comparisons);
assert(unchanged && reason~="STOPPED_WITH_EVIDENCE",'Joint experiment stopped; evidence retained, no automatic retry.');
end

function [row,batch,run]=collectJointTrajectory(state,item,g,baseline)
cfg=state.cfg; path=rl_td3_build_path('straight'); duration=(path.totalLength-2)/.8+30;
training=item.role=="TRAIN";
context=struct('wall_clock_limit_s',max(cfg.protocol.wall_clock_limit_s,2*duration), ...
    'training_exploration',training,'plant_solver',cfg.protocol.plant_solver, ...
    'study_purpose',"SMALL_JOINT_TRAIN_OR_FROZEN_VALIDATION");
policy=rl_td3_preview_learner('policy',state); policy.UseExplorationPolicy=training;
initial=struct('ey',item.initial_ey_m,'ePsi',item.initial_epsi_rad,'s',2);
localSave(g,sprintf('attempt_%03d.mat',item.trajectory_id),struct('declaration',item));
rng(item.seed,'twister');
run=rl_td3_scenario_runner(path,.8,'empty','SENS-IDEAL-SYNC',item.seed,initial,duration, ...
    policy,struct('rhoCalpha',cfg.protocol.rho_calpha),context);
localSave(g,sprintf('raw_%03d.mat',item.trajectory_id),struct('run',run,'declaration',item));
assert(run.meta.truth_isolation_wiring_verified && run.meta.training_exploration==training);
proof=struct('role',item.role,'truth_excluded_from_learning',true);
if ~training
    if isempty(baseline),baseline=run;end
    itemProof=struct('substitute_action',run.logs.policy_trace.values(1,13),'first_action_source',"NO_SUBSTITUTION");
    proof=verifyPair(run,baseline,state,itemProof,struct('initial_tolerance',1e-10,'policy_tolerance',5e-6));
    proof.substitution_count=0;
end
clean=struct('path',run.path,'refCfg',run.refCfg,'termination',run.termination, ...
    'logs',struct('sensor',run.logs.sensor,'controller',run.logs.controller, ...
    'applied',run.logs.applied,'policy_trace',run.logs.policy_trace));
batch=rl_td3_preview_transitions(clean,cfg,false); returns=[];
if sum(batch.done)==1 && batch.done(end)
    returns=rl_td3_preview_learner('complete_returns',batch,cfg.learn.gamma);
end
m=pfcs_metrics(run,struct('controllerTsS',cfg.Ts)); series=pfcs_performance_series(run,m,"METRICS_POLICY");
localSave(g,sprintf('trajectory_%03d.mat',item.trajectory_id),struct('batch',batch,'returns',returns, ...
    'metrics',m,'series',series,'proof',proof,'declaration',item));
row=item; row.reason=string(run.termination.logical_reason);
row.completed=string(m.outcome_status)=="SUCCESS"; row.completion_percent=m.tracking_path_completion_percent;
row.ey_rmse_m=m.tracking_true_ey_rmse_m; row.peak_ey_m=max(abs(series.controller.ey_truth_m));
row.actual_return=NaN; if ~isempty(returns),row.actual_return=returns(1);end
row.constraint_violations=m.constraint_command_angle_sample_count+m.constraint_command_rate_sample_count+ ...
    m.constraint_physical_angle_sample_count+m.constraint_physical_rate_sample_count;
fprintf('Joint trajectory %d/28 %s round=%d ey=%+.2f: %s RMSE=%.6f m\n', ...
    item.trajectory_id,item.role,item.round,item.initial_ey_m,row.reason,row.ey_rmse_m);
end
% END SMALL JOINT EXPERIMENT

% BEGIN EXACT DIAGNOSTIC RUNNER COPY
function run = localRollout(path, vxRef, loadId, sensorProfile, ...
        seed, initialErrors, tEnd, agent, plantOverride, runContext)
%RL_TD3_SCENARIO_RUNNER Plant-Known closed-loop runner for one TD3 policy.
%
% This runner is deliberately independent of fixed_mpc_scenario_runner.
% The controller receives Sensor/1 only; Plant Truth is connected only to
% Sensor and Analysis logs.  It creates an in-memory harness per scenario
% and never changes Fixed-MPC, MHE, Plant-Known or Sensor configuration.
% Optional PLANTOVERRIDE currently accepts only rhoCalpha.  Optional
% RUNCONTEXT supplies immutable exploratory labels and sealed-policy
% provenance; neither optional input is connected to the controller port.

if nargin < 9 || isempty(plantOverride)
    plantOverride = struct();
end
if nargin < 10 || isempty(runContext)
    runContext = struct();
end

rootDir = fileparts(mfilename('fullpath'));
addpath(rootDir, fullfile(rootDir, 'src'));
validateattributes(vxRef, {'numeric'}, {'real','finite','scalar','positive'}, ...
    mfilename, 'vxRef');
validateattributes(seed, {'numeric'}, {'real','finite','scalar','nonnegative','integer'}, ...
    mfilename, 'seed');
validateattributes(tEnd, {'numeric'}, {'real','finite','scalar','positive'}, ...
    mfilename, 'tEnd');
if ~isstruct(initialErrors) || ~isscalar(initialErrors) || ...
        ~isfield(initialErrors, 'ey') || ~isfield(initialErrors, 'ePsi')
    error('PFCS:RLTD3Runner:InitialErrors', ...
        'initialErrors must declare finite ey and ePsi scalars.');
end
validateattributes(initialErrors.ey, {'numeric'}, {'real','finite','scalar'});
validateattributes(initialErrors.ePsi, {'numeric'}, {'real','finite','scalar'});
initialProgressM = 2.0;
if isfield(initialErrors, 's')
    validateattributes(initialErrors.s, {'numeric'}, ...
        {'real','finite','scalar','nonnegative'});
    initialProgressM = double(initialErrors.s);
end
loadId = lower(string(loadId));
if loadId ~= "empty"
    error('PFCS:RLTD3Runner:Load', ...
        'This approved RL evaluation runner accepts only the empty load.');
end

refCfg = reference_config();
pathReport = reference_path_validate(path, refCfg);
if ~pathReport.pass
    error('PFCS:RLTD3Runner:Path', 'Reference-path validation failed.');
end
cfg = rl_td3_config();
isPreview = isstruct(agent) && isfield(agent, 'schema_version') && ...
    string(agent.schema_version) == "PFCS_RL_TD3_PREVIEW_POLICY_V1";
if isPreview
    cfg = agent.cfg;
end
scfg = sensor_config(sensorProfile);
if abs(cfg.Ts - scfg.Tsync) > 1e-12
    error('PFCS:RLTD3Runner:SampleTime', ...
        'RL-TD3 and Sensor/1 synchronization periods must agree.');
end

base = init_pfcs18_params();
[plant, overrideInfo] = applyPlantOverride(base.plant, plantOverride);
plant = initializePlant(plant, path, double(vxRef), initialErrors, refCfg, ...
    double(tEnd), initialProgressM);
runContext = normalizeRunContext(runContext);
previousExploration = agent.UseExplorationPolicy;
agent.UseExplorationPolicy = runContext.training_exploration;
variables = struct('plant', plant, 'scfg', scfg, 'seed', double(seed), ...
    'tEnd', double(tEnd), 'path', path, 'refCfg', refCfg, 'cfg', cfg, ...
    'agent', agent, 'vxRef', double(vxRef), ...
    'muX', base.environment.mu_x, 'muY', base.environment.mu_y, ...
    'initialErrors', initialErrors, 'loadId', loadId, ...
    'initialProgressM', initialProgressM, ...
    'overrideInfo', overrideInfo, 'runContext', runContext);

model = uniqueModelName();
cleanupExploration = onCleanup(@() restoreExploration( ...
    agent, previousExploration));
try
    buildHarness(model, variables);
    cleanupModel = onCleanup(@() closeHarness(model));
    simulation = Simulink.SimulationInput(model);
    simulation = simulation.setModelParameter('StartTime', '0', ...
        'StopTime', num2str(tEnd, '%.15g'), 'SimulationMode', 'normal');
    [watchdog, watchdogKey] = startWallClockGuard( ...
        model, runContext.wall_clock_limit_s);
    cleanupWatchdog = onCleanup(@() closeWallClockGuard( ...
        watchdog, watchdogKey));
    wallTimer = tic;
    simOut = sim(simulation);
    wallClockS = toc(wallTimer);
    timeoutObserved = wallClockGuardFired(watchdogKey);
    runtimeInfo = struct('wall_clock_s', wallClockS, ...
        'wall_clock_limit_s', runContext.wall_clock_limit_s, ...
        'wall_clock_timeout_observed', timeoutObserved, ...
        'training_exploration', runContext.training_exploration);
    logs = parseLogs(simOut);
    if isPreview
        logs.policy_trace = readLog(simOut, 'rleval_policy_trace', 14);
    end
    run = makeRun(logs, path, refCfg, cfg, variables, pathReport, ...
        runtimeInfo);
    if isPreview
        run.meta.policy_schema = agent.schema_version;
        run.meta.policy_trace_schema = "OBS12_REQUESTED_INCREMENT_APPLIED_COMMAND";
    end
    clear cleanupWatchdog;
    closeWallClockGuard(watchdog, watchdogKey);
    clear cleanupModel;
    closeHarness(model);
catch exception
    closeHarness(model);
    rethrow(exception);
end
clear cleanupExploration;
restoreExploration(agent, previousExploration);
end

function [plant, info] = applyPlantOverride(basePlant, rawOverride)
if isempty(rawOverride)
    rawOverride = struct();
end
if ~isstruct(rawOverride) || ~isscalar(rawOverride)
    error('PFCS:RLTD3Runner:PlantOverride', ...
        'plantOverride must be empty or a scalar struct.');
end
fieldNames = string(fieldnames(rawOverride));
unsupported = setdiff(fieldNames, "rhoCalpha");
if ~isempty(unsupported)
    error('PFCS:RLTD3Runner:PlantOverrideField', ...
        'Unsupported plantOverride field %s.', unsupported(1));
end
rho = 1.0;
if isfield(rawOverride, 'rhoCalpha')
    validateattributes(rawOverride.rhoCalpha, {'numeric'}, ...
        {'real','finite','scalar','positive'}, mfilename, ...
        'plantOverride.rhoCalpha');
    rho = double(rawOverride.rhoCalpha);
end
plant = basePlant;
plant.Calpha0 = rho * plant.Calpha0;
if any(~isfinite(plant.Calpha0(:))) || any(plant.Calpha0(:) >= 0)
    error('PFCS:RLTD3Runner:CorneringStiffness', ...
        'The overridden Plant must preserve finite negative Calpha0 values.');
end
info = struct('rho_calpha', rho, ...
    'runtime_plant_parameter_reads_allowed', false, ...
    'runtime_truth_reads_allowed', false);
end

function context = normalizeRunContext(raw)
if ~isstruct(raw) || ~isscalar(raw)
    error('PFCS:RLTD3Runner:RunContext', ...
        'runContext must be empty or a scalar struct.');
end
context = struct('status', "EXPLORATORY_NOT_OFFICIAL", ...
    'dataset_role', "DIAGNOSTIC_ONLY", ...
    'study_purpose', "RL_TD3_CONTROLLER_EVALUATION", ...
    'conclusion_allowed', false, ...
    'policy_artifact', defaultPolicyArtifact(), ...
    'wall_clock_limit_s', inf, 'training_exploration', false, ...
    'plant_solver', "ode23t");
names = {'status','dataset_role','study_purpose','conclusion_allowed', ...
    'policy_artifact'};
for k = 1:numel(names)
    if isfield(raw, names{k})
        context.(names{k}) = raw.(names{k});
    end
end
context.status = requireTextScalar(context.status, 'runContext.status');
context.dataset_role = requireTextScalar(context.dataset_role, ...
    'runContext.dataset_role');
context.study_purpose = requireTextScalar(context.study_purpose, ...
    'runContext.study_purpose');
if ~islogical(context.conclusion_allowed) || ...
        ~isscalar(context.conclusion_allowed) || context.conclusion_allowed
    error('PFCS:RLTD3Runner:RunContextConclusion', ...
        'runContext.conclusion_allowed must be scalar logical false.');
end
context.policy_artifact = normalizePolicyArtifact(context.policy_artifact);
% Explicit evaluation-only alignment; historical callers retain ode23t.
if isfield(raw, 'plant_solver')
    context.plant_solver = requireTextScalar(raw.plant_solver, 'plant_solver');
    if ~ismember(context.plant_solver, ["ode23t", "ode15s"])
        error('PFCS:RLTD3Runner:PlantSolver', 'Unsupported Plant solver.');
    end
end
if isfield(raw, 'wall_clock_limit_s')
    validateattributes(raw.wall_clock_limit_s, {'numeric'}, ...
        {'real','scalar','positive'});
    context.wall_clock_limit_s = double(raw.wall_clock_limit_s);
end
if isfield(raw, 'training_exploration')
    if ~islogical(raw.training_exploration) || ...
            ~isscalar(raw.training_exploration)
        error('PFCS:RLTD3Runner:TrainingExploration', ...
            'training_exploration must be scalar logical.');
    end
    context.training_exploration = raw.training_exploration;
end
end

function artifact = normalizePolicyArtifact(raw)
if ~isstruct(raw) || ~isscalar(raw)
    error('PFCS:RLTD3Runner:PolicyArtifact', ...
        'runContext.policy_artifact must be a scalar struct.');
end
artifact = defaultPolicyArtifact();
names = fieldnames(artifact);
for k = 1:numel(names)
    if isfield(raw, names{k})
        artifact.(names{k}) = raw.(names{k});
    end
    artifact.(names{k}) = requireTextScalar(artifact.(names{k}), ...
        "runContext.policy_artifact." + names{k});
end
end

function artifact = defaultPolicyArtifact()
artifact = struct('role', "UNSPECIFIED_TD3_POLICY", 'run_id', "", ...
    'directory', "", 'lifecycle_state', "", 'integrity_status', "", ...
    'content_tree_sha256', "", 'training_config_sha256', "");
end

function value = requireTextScalar(value, label)
if ~((ischar(value) && isrow(value)) || ...
        (isstring(value) && isscalar(value)))
    error('PFCS:RLTD3Runner:TextScalar', '%s must be a text scalar.', label);
end
value = string(value);
end

function plant = initializePlant(plant, path, vxRef, errors, refCfg, tEnd, ...
        initialProgressM)
% Keep the same Plant-Known empty-load initialization as the RL trainer.
plant.massModel.time = [0; tEnd];
plant.massModel.payload = [0; 0];
props = pfcs_mass_properties(plant.massModel, 0);
maximumProgress = max(0.0, path.totalLength - refCfg.tolEdge);
if initialProgressM > maximumProgress
    error('PFCS:RLTD3Runner:InitialProgress', ...
        'Initial path progress must lie inside the declared path.');
end
q0 = reference_path_eval(path, initialProgressM);
psi0 = q0.psi + double(errors.ePsi);
Xc0 = q0.X - double(errors.ey) * sin(q0.psi);
Yc0 = q0.Y + double(errors.ey) * cos(q0.psi);
controlPointLever = refCfg.controlPointX - props.lr;
x0 = zeros(18, 1);
x0(1) = Xc0 - controlPointLever * cos(psi0);
x0(2) = Yc0 - controlPointLever * sin(psi0);
x0(3) = psi0;
x0(4) = vxRef;
wheelRadius = double(plant.wheelRadius(:));
if isscalar(wheelRadius)
    wheelRadius = repmat(wheelRadius, 4, 1);
end
if numel(wheelRadius) ~= 4 || any(~isfinite(wheelRadius)) || ...
        any(wheelRadius <= 0)
    error('PFCS:RLTD3Runner:WheelRadius', ...
        'Plant-Known wheel radii must be four positive finite values.');
end
x0(7:10) = vxRef ./ wheelRadius;
plant.x0 = x0;
plant.m = props.m;
plant.lf = props.lf;
plant.lr = props.lr;
plant.hG = props.hG;
plant.Iz = props.Iz;
end

function model = uniqueModelName()
[~, token] = fileparts(tempname);
token = regexprep(token, '[^A-Za-z0-9_]', '_');
model = ['PFCS_RLTD3_EVAL_' token];
end

function buildHarness(model, v)
new_system(model);
mw = get_param(model, 'ModelWorkspace');
assignin(mw, 'rleval_plant', v.plant);
assignin(mw, 'rleval_scfg', v.scfg);
assignin(mw, 'rleval_seed', v.seed);
assignin(mw, 'rleval_tEnd', v.tEnd);
assignin(mw, 'rleval_path', v.path);
assignin(mw, 'rleval_refCfg', v.refCfg);
assignin(mw, 'rleval_cfg', v.cfg);
assignin(mw, 'rleval_agent', v.agent);
assignin(mw, 'rleval_vxRef', v.vxRef);
assignin(mw, 'rleval_muX', v.muX);
assignin(mw, 'rleval_muY', v.muY);
set_param(model, 'SolverType', 'Variable-step', 'Solver', char(v.runContext.plant_solver), ...
    'MaxStep', '0.01', 'RelTol', '1e-6', 'AbsTol', '1e-8', ...
    'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'off', ...
    'FastRestart', 'off', 'SimulationMode', 'normal');

add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/Plant'], 'FunctionName', 'plant_known_18state_sfun', ...
    'Parameters', 'rleval_plant', 'Position', [650 180 830 280]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/Sensor'], 'FunctionName', 'sensor_sfun', ...
    'Parameters', 'rleval_scfg,rleval_seed,rleval_tEnd', ...
    'Position', [650 350 830 430]);
controllerFunction = 'rl_td3_controller_sfun';
if isstruct(v.agent)
    controllerFunction = 'run_rl_td3_local_action_diagnosis';
end
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/RL TD3 Controller'], 'FunctionName', controllerFunction, ...
    'Parameters', 'rleval_agent,rleval_path,rleval_refCfg,rleval_cfg', ...
    'Position', [340 350 540 450]);
add_block('simulink/Sources/Constant', [model '/vxRef'], ...
    'Value', 'rleval_vxRef', 'Position', [420 140 480 160]);
for k = 1:5
    add_block('simulink/Sources/Constant', [model sprintf('/Disturbance %d', k)], ...
        'Value', '0', 'Position', [420 170 + 25*k 480 190 + 25*k]);
end
add_block('simulink/Sources/Constant', [model '/muX'], ...
    'Value', 'rleval_muX', 'Position', [420 320 480 340]);
add_block('simulink/Sources/Constant', [model '/muY'], ...
    'Value', 'rleval_muY', 'Position', [420 345 480 365]);
add_block('simulink/Signal Routing/Mux', [model '/Plant Inputs'], ...
    'Inputs', '8', 'Position', [550 170 560 340]);
addLog(model, 'Truth Log', 'rleval_truth', [890 190 1010 220]);
addLog(model, 'Sensor Log', 'rleval_sensor', [890 360 1010 390]);
addLog(model, 'Controller Log', 'rleval_controller', [570 450 700 480]);
addLog(model, 'Applied Log', 'rleval_applied', [510 100 630 130]);
addLog(model, 'Provenance Log', 'rleval_provenance', [890 400 1030 430]);
addFailureStop(model);

add_line(model, 'RL TD3 Controller/1', 'Plant/1', 'autorouting', 'on');
add_line(model, 'RL TD3 Controller/1', 'Applied Log/1', 'autorouting', 'on');
add_line(model, 'RL TD3 Controller/2', 'Controller Log/1', 'autorouting', 'on');
if isstruct(v.agent)
    addLog(model, 'Policy Trace Log', 'rleval_policy_trace', [570 640 700 670]);
    add_line(model, 'RL TD3 Controller/3', 'Policy Trace Log/1', 'autorouting', 'on');
end
add_line(model, 'vxRef/1', 'Plant Inputs/1', 'autorouting', 'on');
for k = 1:5
    add_line(model, sprintf('Disturbance %d/1', k), ...
        sprintf('Plant Inputs/%d', k + 1), 'autorouting', 'on');
end
add_line(model, 'muX/1', 'Plant Inputs/7', 'autorouting', 'on');
add_line(model, 'muY/1', 'Plant Inputs/8', 'autorouting', 'on');
add_line(model, 'Plant Inputs/1', 'Plant/2', 'autorouting', 'on');
add_line(model, 'Plant/1', 'Sensor/1', 'autorouting', 'on');
add_line(model, 'Plant/1', 'Truth Log/1', 'autorouting', 'on');
add_line(model, 'Sensor/1', 'RL TD3 Controller/1', 'autorouting', 'on');
add_line(model, 'Sensor/1', 'Sensor Log/1', 'autorouting', 'on');
add_line(model, 'Sensor/2', 'Provenance Log/1', 'autorouting', 'on');
add_line(model, 'Plant/1', 'Failure Truth Demux/1', 'autorouting', 'on');
add_line(model, 'RL TD3 Controller/2', ...
    'Failure Controller Demux/1', 'autorouting', 'on');
assertHarnessIntegrity(model, controllerFunction);
end

function addFailureStop(model)
% Stop only after a failure event that already closes the scoring window.
% No path-end or time-horizon event is shortened by this monitor.
add_block('simulink/Signal Routing/Demux', ...
    [model '/Failure Truth Demux'], 'Outputs', '43', ...
    'Position', [1060 170 1065 350]);
add_block('simulink/Signal Routing/Demux', ...
    [model '/Failure Controller Demux'], 'Outputs', '30', ...
    'Position', [760 450 765 610]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
    [model '/Plant Invalid'], 'const', '0.5', 'relop', '<=', ...
    'Position', [1120 280 1190 310]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
    [model '/Reference Invalid'], 'const', '0.5', 'relop', '<=', ...
    'Position', [820 470 900 500]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
    [model '/Controller Fault'], 'const', '0.5', 'relop', '>', ...
    'Position', [820 525 900 555]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
    [model '/Sensor Enabled'], 'const', '0.5', 'relop', '>', ...
    'Position', [820 580 900 610]);
add_block('simulink/Logic and Bit Operations/Logical Operator', ...
    [model '/Enabled Reference Invalid'], 'Operator', 'AND', ...
    'Inputs', '2', 'Position', [940 470 990 515]);
add_block('simulink/Logic and Bit Operations/Logical Operator', ...
    [model '/Any Failure'], 'Operator', 'OR', 'Inputs', '3', ...
    'Position', [1230 430 1280 500]);
add_block('simulink/Sinks/Stop Simulation', ...
    [model '/Stop On Failure'], 'Position', [1320 440 1400 490]);

add_line(model, 'Failure Truth Demux/31', 'Plant Invalid/1', ...
    'autorouting', 'on');
add_line(model, 'Failure Controller Demux/5', 'Reference Invalid/1', ...
    'autorouting', 'on');
add_line(model, 'Failure Controller Demux/10', 'Controller Fault/1', ...
    'autorouting', 'on');
add_line(model, 'Failure Controller Demux/11', 'Sensor Enabled/1', ...
    'autorouting', 'on');
add_line(model, 'Reference Invalid/1', ...
    'Enabled Reference Invalid/1', 'autorouting', 'on');
add_line(model, 'Sensor Enabled/1', ...
    'Enabled Reference Invalid/2', 'autorouting', 'on');
add_line(model, 'Plant Invalid/1', 'Any Failure/1', 'autorouting', 'on');
add_line(model, 'Controller Fault/1', 'Any Failure/2', ...
    'autorouting', 'on');
add_line(model, 'Enabled Reference Invalid/1', 'Any Failure/3', ...
    'autorouting', 'on');
add_line(model, 'Any Failure/1', 'Stop On Failure/1', ...
    'autorouting', 'on');
end

function addLog(model, name, variableName, position)
add_block('simulink/Sinks/To Workspace', [model '/' name], ...
    'VariableName', variableName, 'SaveFormat', 'Structure With Time', ...
    'Decimation', '1', 'MaxDataPoints', 'inf', 'Position', position);
end

function assertHarnessIntegrity(model, controllerFunction)
expected = {'Plant','plant_known_18state_sfun'; 'Sensor','sensor_sfun'; ...
    'RL TD3 Controller',controllerFunction};
for k = 1:size(expected, 1)
    if ~strcmp(get_param([model '/' expected{k,1}], 'FunctionName'), expected{k,2})
        error('PFCS:RLTD3Runner:HarnessFunction', ...
            'Unexpected S-function for %s.', expected{k,1});
    end
end
plant = get_param([model '/Plant'], 'PortHandles');
sensor = get_param([model '/Sensor'], 'PortHandles');
controller = get_param([model '/RL TD3 Controller'], 'PortHandles');
if sourceOf(controller.Inport(1)) ~= string([model '/Sensor']) || ...
        sourceOf(plant.Inport(1)) ~= string([model '/RL TD3 Controller']) || ...
        sourceOf(sensor.Inport(1)) ~= string([model '/Plant'])
    error('PFCS:RLTD3Runner:TruthIsolation', ...
        'The controller must see only Sensor/1; Truth is Analysis-only.');
end
expectedOutputCount = 2 + strcmp(controllerFunction, 'run_rl_td3_local_action_diagnosis');
if numel(sensor.Outport) ~= 3 || numel(controller.Outport) ~= expectedOutputCount
    error('PFCS:RLTD3Runner:PortSchema', ...
        'The Sensor and RL controller port schemas are inconsistent.');
end
end

function name = sourceOf(inputPort)
line = get_param(inputPort, 'Line');
if line == -1
    name = "";
else
    name = string(get_param(get_param(line, 'SrcPortHandle'), 'Parent'));
end
end

function logs = parseLogs(simOut)
logs.truth = readLog(simOut, 'rleval_truth', 43);
logs.controller = readLog(simOut, 'rleval_controller', 30);
logs.sensor = readLog(simOut, 'rleval_sensor', 12);
logs.applied = readLog(simOut, 'rleval_applied', 1);
logs.provenance = readLog(simOut, 'rleval_provenance', []);
end

function channel = readLog(simOut, name, width)
raw = simOut.get(name);
if ~isstruct(raw) || ~isfield(raw, 'time') || ~isfield(raw, 'signals') || ...
        ~isfield(raw.signals, 'values')
    error('PFCS:RLTD3Runner:LogFormat', '%s is not a Structure With Time log.', name);
end
t = double(raw.time(:));
v = squeeze(double(raw.signals.values));
if isempty(width)
    width = numel(v) / max(numel(t), 1);
end
if width == 1
    v = v(:);
elseif ismatrix(v) && size(v, 1) == numel(t) && size(v, 2) == width
    % already time-by-channel
elseif ismatrix(v) && size(v, 2) == numel(t) && size(v, 1) == width
    v = v.';
elseif numel(t) == 1 && numel(v) == width
    v = reshape(v, 1, width);
else
    error('PFCS:RLTD3Runner:LogWidth', ...
        '%s has an unexpected logged signal orientation.', name);
end
if isempty(t) || any(~isfinite(t)) || any(diff(t) < 0) || ...
        size(v, 1) ~= numel(t) || size(v, 2) ~= width
    error('PFCS:RLTD3Runner:LogData', '%s log is incomplete or malformed.', name);
end
channel.t = t;
channel.values = v;
end

function run = makeRun(logs, path, refCfg, cfg, v, pathReport, runtimeInfo)
props = pfcs_mass_properties(v.plant.massModel, 0);
termination = determineLogicalTermination(logs, path, refCfg, v.tEnd, ...
    runtimeInfo);
analysisMeta = struct('run_status', "COMPLETED", ...
    'logical_end_time', termination.logical_time_s, ...
    'requested_duration', v.tEnd, ...
    'path_length', path.totalLength, ...
    'path_start_s', v.initialProgressM, ...
    'mu_x', v.muX, 'mu_y', v.muY, ...
    'uMax', cfg.action_upper_rad, ...
    'rateMax', v.plant.deltaRateMax, ...
    'deltaPhysicalMax', v.plant.deltaMax, ...
    'physicalRateMax', v.plant.deltaRateMax, ...
    'budgetSeconds', cfg.Ts);
run.status = v.runContext.status;
run.dataset_role = v.runContext.dataset_role;
run.study_purpose = v.runContext.study_purpose;
run.conclusion_allowed = v.runContext.conclusion_allowed;
run.execution_status = "COMPLETED";
run.path = path;
run.refCfg = refCfg;
run.logs = logs;
run.analysis_meta = analysisMeta;
run.config = struct('vx_ref_mps', v.vxRef, 'load_id', v.loadId, ...
    'sensor_profile', string(v.scfg.profile), 'random_seed', v.seed, ...
    'rho_calpha', v.overrideInfo.rho_calpha, ...
    'initial_ey_m', double(v.initialErrors.ey), ...
    'initial_epsi_rad', double(v.initialErrors.ePsi), ...
    'initial_s_m', v.initialProgressM, ...
    'requested_duration_s', v.tEnd, ...
    'policy_training_run', v.runContext.policy_artifact.run_id, ...
    'policy_content_tree_sha256', ...
        v.runContext.policy_artifact.content_tree_sha256);
run.meta = struct('status', run.status, 'dataset_role', run.dataset_role, ...
    'study_purpose', run.study_purpose, ...
    'conclusion_allowed', run.conclusion_allowed, ...
    'path_summary', struct('profile_id', string(path.name), ...
        'total_length_m', path.totalLength, 'validation_pass', pathReport.pass), ...
    'sensor_summary', struct('profile_id', v.scfg.profile, ...
        'sync_period_s', v.scfg.Tsync), ...
    'plant_summary', struct('mass_kg', props.m, 'payload_kg', props.mg, ...
        'yaw_inertia_kg_m2', props.Iz, 'lf_m', props.lf, 'lr_m', props.lr, ...
        'calpha0_n_per_rad', double(v.plant.Calpha0(:)).', ...
        'rho_calpha', v.overrideInfo.rho_calpha), ...
    'controller_summary', struct('sample_period_s', cfg.Ts, ...
        'ey_soft_limit_m', refCfg.eyMax, 'controller_classification', "RL-TD3", ...
        'solver_semantics', "NOT_APPLICABLE", ...
        'inference_timing_semantics', ...
            "RL_POLICY_INFERENCE_SECONDS_DIAGNOSTIC_FIELD_8", ...
        'inference_timing_available', true, ...
        'controller_runtime_dependency', "INDEPENDENT_RL_TD3_STACK", ...
        'runtime_plant_parameter_reads_allowed', false, ...
        'runtime_truth_reads_allowed', false, ...
        'action_lower_rad', cfg.action_lower_rad, ...
        'action_upper_rad', cfg.action_upper_rad, ...
        'action_rate_limit_rad_s', cfg.action_rate_limit_rad_s, ...
        'policy_content_tree_sha256', ...
            v.runContext.policy_artifact.content_tree_sha256), ...
    'agent_artifact_role', v.runContext.policy_artifact.role, ...
    'policy_artifact', v.runContext.policy_artifact, ...
    'failure_stop_policy', ...
        "STOP_AFTER_PLANT_CONTROLLER_OR_REFERENCE_FAILURE", ...
    'wall_clock_limit_s', runtimeInfo.wall_clock_limit_s, ...
    'wall_clock_s', runtimeInfo.wall_clock_s, ...
    'wall_clock_timeout_observed', ...
        runtimeInfo.wall_clock_timeout_observed, ...
    'training_exploration', runtimeInfo.training_exploration, ...
    'logical_termination_reason', termination.logical_reason, ...
    'truth_isolation_wiring_verified', true);
run.termination = termination;
run.meta.plant_solver = v.runContext.plant_solver;
run.meta.plant_solver_settings = struct('MaxStep',0.01,'RelTol',1e-6,'AbsTol',1e-8);
end

function termination = determineLogicalTermination(logs, path, refCfg, ...
        requestedTEnd, runtimeInfo)
truthValues = logs.truth.values;
controllerValues = logs.controller.values;
plantInvalidTime = firstEventTime(logs.truth.t, truthValues(:, 31) <= 0.5);
controllerFaultTime = firstEventTime(logs.controller.t, ...
    controllerValues(:, 10) > 0.5);
referenceInvalidTime = firstEventTime(logs.controller.t, ...
    controllerValues(:, 11) > 0.5 & controllerValues(:, 5) <= 0.5);
pathEndTime = firstEventTime(logs.controller.t, ...
    controllerValues(:, 3) >= path.totalLength - refCfg.tolEdge);
sensorEnabled = any(controllerValues(:, 11) > 0.5);
simulationFinalTime = max([logs.truth.t(end), logs.controller.t(end), ...
    logs.sensor.t(end), logs.applied.t(end)]);
earlyStop = simulationFinalTime < requestedTEnd - ...
    1e-9 * max(1, requestedTEnd);
if sensorEnabled
    sensorNeverTime = inf;
else
    sensorNeverTime = simulationFinalTime;
end
if runtimeInfo.wall_clock_timeout_observed
    horizonReason = "WALL_CLOCK_TIMEOUT";
elseif earlyStop
    horizonReason = "SIMULATION_STOPPED_EARLY";
else
    horizonReason = "TIME_HORIZON_REACHED";
end
eventTimes = [plantInvalidTime, controllerFaultTime, ...
    referenceInvalidTime, pathEndTime, sensorNeverTime, simulationFinalTime];
eventReasons = ["PLANT_INVALID", "CONTROLLER_FAULT", ...
    "REFERENCE_INVALID", "PATH_END_REACHED", "SENSOR_NEVER_ENABLED", ...
    horizonReason];
[logicalTime, eventIndex] = min(eventTimes);
termination = struct('logical_reason', eventReasons(eventIndex), ...
    'logical_time_s', logicalTime, ...
    'requested_stop_time_s', requestedTEnd, ...
    'simulation_final_time_s', simulationFinalTime, ...
    'path_end_reached', isfinite(pathEndTime), ...
    'path_end_time_s', finiteOrNaN(pathEndTime), ...
    'plant_invalid_observed', isfinite(plantInvalidTime), ...
    'controller_fault_observed', isfinite(controllerFaultTime), ...
    'reference_invalid_observed', isfinite(referenceInvalidTime), ...
    'sensor_ever_enabled', sensorEnabled, 'detail', "");
end

function [watchdog, key] = startWallClockGuard(model, limitS)
watchdog = [];
key = "";
if ~isfinite(limitS)
    return;
end
[~, token] = fileparts(tempname);
key = "PFCS_RLTD3_WATCHDOG_" + string(token);
setappdata(0, char(key), false);
watchdog = timer('ExecutionMode', 'singleShot', ...
    'StartDelay', limitS, 'TimerFcn', ...
    @(~,~) requestWallClockStop(model, key));
start(watchdog);
end

function requestWallClockStop(model, key)
if strlength(key) > 0
    setappdata(0, char(key), true);
end
if bdIsLoaded(model)
    try
        status = string(get_param(model, 'SimulationStatus'));
        if status ~= "stopped"
            set_param(model, 'SimulationCommand', 'stop');
        end
    catch
        % The synchronous simulation reports any primary failure itself.
    end
end
end

function fired = wallClockGuardFired(key)
fired = false;
if strlength(key) > 0 && isappdata(0, char(key))
    fired = logical(getappdata(0, char(key)));
end
end

function closeWallClockGuard(watchdog, key)
if ~isempty(watchdog) && isvalid(watchdog)
    stop(watchdog);
    delete(watchdog);
end
if strlength(key) > 0 && isappdata(0, char(key))
    rmappdata(0, char(key));
end
end

function restoreExploration(agent, value)
if isa(agent, 'rl.agent.rlTD3Agent') && isvalid(agent)
    agent.UseExplorationPolicy = value;
end
end

function time = firstEventTime(t, mask)
index = find(mask, 1, 'first');
if isempty(index)
    time = inf;
else
    time = t(index);
end
end

function value = finiteOrNaN(value)
if ~isfinite(value)
    value = NaN;
end
end

function closeHarness(model)
if bdIsLoaded(model)
    set_param(model, 'Dirty', 'off');
    close_system(model, 0);
end
end
% END EXACT DIAGNOSTIC RUNNER COPY

% BEGIN EXACT DIAGNOSTIC CONTROLLER COPY
function localController(block)
%RL_TD3_PREVIEW_CONTROLLER_SFUN Independent TD3; no MPC or truth input.
% Outputs: physical command; unchanged Analysis diag30; trace [obs12;a;u].
block.NumDialogPrms = 4;
block.DialogPrmsTunable = repmat({'Nontunable'}, 1, 4);
block.NumInputPorts = 1;
block.NumOutputPorts = 3;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions = 12;
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode = 'Sample';
widths = [1, 30, 14];
for k = 1:3
    block.OutputPort(k).Dimensions = widths(k);
    block.OutputPort(k).SamplingMode = 'Sample';
end
block.SampleTimes = [block.DialogPrm(4).Data.Ts 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('PostPropagationSetup', @postProp);
block.RegBlockMethod('InitializeConditions', @initialize);
block.RegBlockMethod('Outputs', @outputs);
block.RegBlockMethod('Update', @update);
end

function postProp(b)
b.NumDworks = 4;
names = {'committed_history','pending_history','last_tick','cached_outputs'};
widths = [7, 7, 1, 45];
for k = 1:4
    b.Dwork(k).Name = names{k};
    b.Dwork(k).Dimensions = widths(k);
    b.Dwork(k).DatatypeID = 0;
    b.Dwork(k).Complexity = 'Real';
    b.Dwork(k).UsedAsDiscState = k == 1;
end
end

function initialize(b)
b.Dwork(1).Data = zeros(7,1);
b.Dwork(2).Data = zeros(7,1);
b.Dwork(3).Data = -inf;
b.Dwork(4).Data = zeros(45,1);
end

function outputs(b)
if ~isfinite(b.Dwork(3).Data) || abs(b.CurrentTime-b.Dwork(3).Data) > 1e-10
    policy = b.DialogPrm(1).Data;
    path = b.DialogPrm(2).Data;
    refCfg = b.DialogPrm(3).Data;
    cfg = b.DialogPrm(4).Data;
    sensor = b.InputPort(1).Data;
    h = b.Dwork(1).Data;
    state = [];
    if h(1) > 0.5
        state = struct('initialized',true,'sPrev',h(2), ...
            'suspectCount',h(3),'latchedInvalid',h(4)>0.5);
    end
    [obs,ref,state,enabled] = rl_td3_preview_observation( ...
        sensor,path,state,refCfg,cfg,h(5),h(6),h(7)>0.5);
    a = 0;
    inference = 0;
    if enabled && ref.refValid > 0.5
        watch = tic;
        a = double(extractdata(predict(policy.actor,dlarray(single(obs),'CB'))));
        % Diagnostic intervention only; cached Outputs commits it once at t=0.
        if abs(b.CurrentTime) < 1e-10
            assert(max(abs(obs(:)-policy.expected_initial_observation(:))) < 1e-10, ...
                'PFCS:LocalAction:InitialObservation','Initial observation differs from the paired source.');
            a = policy.first_action;
        end
        if policy.UseExplorationPolicy
            a = a + cfg.learn.exploration_noise*randn;
        end
        inference = toc(watch);
    end
    [u,a] = rl_td3_preview_action(a,h(5),cfg);
    diag = zeros(30,1);
    diag(1:5) = [ref.ey;ref.ePsi;ref.sStar;ref.kappaRef;ref.refValid];
    diag(7) = 1;
    diag(8) = inference;
    diag(11) = enabled;
    diag(13) = u;
    next = h;
    if ~isempty(state)
        next(1:4) = [state.initialized;state.sPrev;state.suspectCount;state.latchedInvalid];
    end
    next(5:7) = [u;sensor(8);enabled];
    b.Dwork(2).Data = next;
    b.Dwork(3).Data = b.CurrentTime;
    b.Dwork(4).Data = [u;diag;obs;a;u];
end
cached = b.Dwork(4).Data;
b.OutputPort(1).Data = cached(1);
b.OutputPort(2).Data = cached(2:31);
b.OutputPort(3).Data = cached(32:45);
end

function update(b)
b.Dwork(1).Data = b.Dwork(2).Data;
end
% END EXACT DIAGNOSTIC CONTROLLER COPY
