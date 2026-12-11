function report = run_rl_td3_preview_training(action, source, profile)
%RUN_RL_TD3_PREVIEW_TRAINING Bounded BC -> high-fidelity TD3 -> tracking test.
% New artifacts only; sealed legacy policies/results are never overwritten.
% 'pretrain' saves the BC gate; 'continue' resumes that gate; 'run' does both.
% All outputs are exploratory. Known twelve scenes are regression, not an
% unseen test set. Changed initial conditions are labelled holdout separately.
if nargin < 1, action = "run"; end
if nargin < 2, source = ""; end
if nargin < 3, profile = "legacy_fixed"; end
if string(action)=="micro_tune"
    assert(string(profile)=="joint_mhe",'Micro-tuning requires the approved joint-MHE source.');
    report=microTuneEvaluation(source); return;
end
if string(action)=="calibrate"
    assert(string(profile)=="joint_mhe",'Calibration requires the approved joint-MHE BC source.');
    report=calibrateEvaluation(source); return;
end
assert(any(string(action)==["run","pretrain","continue","recheck","check_teacher"]));
assert(any(string(profile)==["legacy_fixed","joint_mhe"]));
root = fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'));
cfg = rl_td3_preview_config();
if string(profile)=="joint_mhe"
    cfg.protocol.plant_solver = "ode15s";
    cfg.protocol.stop_on_completion_regression = true;
end
resultRoot = fullfile(root,'results','rl_td3_preview_training');
if ~isfolder(resultRoot), mkdir(resultRoot); end
directory = fullfile(resultRoot,char("run_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity = struct('schema_version',"PFCS_RL_TD3_PREVIEW_TRAINING_V1", ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'configuration',cfg,'continuation_source',string(source),'teacher_profile',string(profile), ...
    'wall_clock_policy',"MAX_120_SECONDS_OR_TWICE_REQUESTED_SIMULATION_DURATION");
[~,lease] = pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup = onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease));
guard = struct('root',resultRoot,'directory',directory,'lease',lease);
previousRng = rng;
cleanupRng = onCleanup(@()rng(previousRng));
rng(cfg.learn.seed,'twister');
fprintf('PREVIEW_RESULT_DIRECTORY=%s\n',directory);
startSources=sourceSnapshot(root,profile);
put(guard,'declaration.mat',struct('identity',identity, ...
    'training_schedule',schedule(cfg),'source_files',startSources));
if any(string(action)==["continue","recheck"])
    info = pfcs_result_lifecycle('inspect',resultRoot,source);
    assert(string(info.state)=="SEALED" && string(info.integrity_status)=="MATCH");
    saved = load(fullfile(source,'bc_checkpoint.mat'));
    state = saved.state; expert = saved.expert; validation = saved.validation;
    bcRows = saved.bcRows; pretraining = saved.pretraining;
    teacherInfo = saved.teacherInfo;
    assert(isequaln(state.cfg,cfg),'Configuration changed across continuation.');
    put(guard,'teacher_data.mat',struct('expert',expert,'validation',validation,'teacherInfo',teacherInfo));
    if string(profile)=="joint_mhe"
        assert(isequaln(teacherInfo.runtime_source_hashes, ...
            sourceHashes(root,teacherInfo.runtime_source_hashes.path)), ...
            'Scientific runtime changed across continuation.');
    end
    rng(state.rng);
    if string(action)=="recheck"
        % Only computationally truncated cases can be retried here. Preserve
        % every accepted outcome and the sealed source identity explicitly.
        retry = find(~bcRows.completed);
        assert(all(bcRows.reason(retry)=="WALL_CLOCK_TIMEOUT"), ...
            'Recheck cannot bypass a physical tracking failure.');
        for k=retry.'
            newRow=evaluate(state,cfg,guard,"bc_gate",bcRows.speed(k), ...
                false,false,bcRows.path(k));
            bcRows(k,:)=newRow;
        end
        put(guard,'bc_checkpoint.mat',struct('state',state,'expert',expert, ...
            'validation',validation,'teacherInfo',teacherInfo, ...
            'pretraining',pretraining,'bcRows',bcRows, ...
            'reused_bc_source',string(source),'reused_source_integrity',info));
    end
else
    [expert,validation,teacherInfo] = teacherData(root,cfg,profile);
    put(guard,'teacher_data.mat',struct('expert',expert,'validation',validation,'teacherInfo',teacherInfo));
    fprintf('Preview teacher: %d training, %d validation transitions.\n', ...
        size(expert.obs,2),size(validation.obs,2));
    if string(action)=="check_teacher"
        report=struct('directory',string(directory),'teacherInfo',teacherInfo, ...
            'training_completed',false,'test_completed',false,'conclusion_allowed',false);
        put(guard,'report.mat',struct('report',report));
        pfcs_result_lifecycle('seal',resultRoot,directory,lease);
        disp(teacherInfo.scenario_audit); return;
    end
    state = rl_td3_preview_learner('create',cfg);
    [state,pretraining] = rl_td3_preview_learner('pretrain',state,expert,validation);
    put(guard,'teacher_pretraining.mat',struct('state',state,'expert',expert, ...
        'validation',validation,'teacherInfo',teacherInfo,'pretraining',pretraining));
    bcRows = evaluate(state,cfg,guard,"bc_gate",0.8,false,false);
    put(guard,'bc_checkpoint.mat',struct('state',state,'expert',expert, ...
        'validation',validation,'teacherInfo',teacherInfo, ...
        'pretraining',pretraining,'bcRows',bcRows));
end
bcPassed = all(bcRows.completed) && all(bcRows.ey_rmse_m<0.5);
report = struct('directory',string(directory),'bc_gate_passed',bcPassed, ...
    'training_completed',false,'test_completed',false,'conclusion_allowed',false);
if any(string(action)==["pretrain","recheck"]) || ~bcPassed
    if ~bcPassed
        report.reason = "BC_CLOSED_LOOP_GATE_FAILED_NO_BLIND_TD3_CONTINUATION";
    else
        report.reason = "BC_GATE_READY_FOR_CONTINUATION";
    end
    put(guard,'report.mat',struct('report',report));
    assert(isequaln(startSources,sourceSnapshot(root,profile)),'Runtime sources changed.');
    pfcs_result_lifecycle('seal',resultRoot,directory,lease);
    disp(report); return;
end
state = rl_td3_preview_learner('append',state,expert);
[state,criticWarmup] = rl_td3_preview_learner('update',state,expert, ...
    cfg.learn.critic_warmup_steps,true);
bestState = state;
baseline = evaluate(state,cfg,guard,"validation_bc",cfg.protocol.speeds_mps,true,false);
bestKey = selectionKey(baseline);
bestLabel = "BC";
allValidation = baseline;
trainingRows = table();
episodes = schedule(cfg);
assert(height(episodes)==30,'Declared curriculum must contain exactly thirty episodes.');
stopReason = "EPISODE_BUDGET_COMPLETED";
for e = 1:height(episodes)
    d = episodes(e,:);
    p = rl_td3_build_path(d.path);
    initial = struct('ey',d.ey,'ePsi',d.epsi,'s',d.start_s);
    rng(cfg.protocol.training_seed+e,'twister');
    policy = rl_td3_preview_learner('policy',state);
    run = rollout(policy,p,d.speed,initial,d.duration,cfg.protocol.training_seed+e,cfg,true);
    batch = rl_td3_preview_transitions(run,cfg,false);
    row = runRow(run,"train",d.path,d.speed,e);
    trainingRows = [trainingRows;row]; %#ok<AGROW>
    losses = [];
    if ~any(string(run.termination.logical_reason)== ...
            ["WALL_CLOCK_TIMEOUT","SIMULATION_STOPPED_EARLY"])
        state = rl_td3_preview_learner('append',state,batch);
        [state,losses] = rl_td3_preview_learner('update',state,expert, ...
            size(batch.obs,2)*cfg.learn.updates_per_transition);
    end
    state.rng = rng;
    put(guard,sprintf('training_%03d.mat',e),struct('run',run,'batch',batch, ...
        'declaration',d,'losses',losses));
    put(guard,'resumable_state.mat',struct('state',state,'expert',expert, ...
        'episode_completed',e,'bestState',bestState,'bestLabel',bestLabel, ...
        'bestKey',bestKey,'trainingRows',trainingRows));
    fprintf('TD3 episode %d/%d %s %.2f: %s, ey RMS %.4f\n', ...
        e,height(episodes),d.path,d.speed,row.reason,row.ey_rmse_m);
    if e==height(episodes) || episodes.speed(e+1)~=d.speed
        label = "checkpoint_"+string(e);
        rows = evaluate(state,cfg,guard,label,cfg.protocol.speeds_mps,true,false);
        allValidation = [allValidation;rows]; %#ok<AGROW>
        candidate = selectionKey(rows);
        completionRegressed = candidate(1)<bestKey(1);
        if lexBetter(candidate,bestKey)
            bestState=state; bestKey=candidate; bestLabel=label;
        end
        put(guard,char(label+".mat"),struct('state',state,'rows',rows, ...
            'candidate_key',candidate,'selected',bestLabel));
        fprintf('Selected policy after validation: %s\n',bestLabel);
        if isfield(cfg.protocol,'stop_on_completion_regression') && ...
                cfg.protocol.stop_on_completion_regression && completionRegressed
            stopReason="VALIDATION_COMPLETION_REGRESSION";
            break;
        end
    end
end
put(guard,'resumable_state.mat',struct('state',state,'expert',expert, ...
    'episode_completed',e,'bestState',bestState,'bestLabel',bestLabel, ...
    'bestKey',bestKey,'trainingRows',trainingRows,'stop_reason',stopReason));
put(guard,'selected_policy.mat',struct('state',bestState,'selected_label',bestLabel, ...
    'validation',allValidation,'training',trainingRows,'critic_warmup',criticWarmup));
regression = evaluate(bestState,cfg,guard,"regression",cfg.protocol.speeds_mps,false,false);
holdout = evaluate(bestState,cfg,guard,"holdout",cfg.protocol.speeds_mps,true,true);
report.training_completed=true; report.test_completed=true;
report.training_episodes=height(trainingRows); report.training_stop_reason=stopReason;
report.teacherInfo=teacherInfo;
report.selected_label=bestLabel; report.regression=regression; report.holdout=holdout;
report.reason="BOUNDED_TRAINING_AND_FROZEN_TEST_COMPLETED_PERFORMANCE_REPORTED_SEPARATELY";
report.sources_unchanged=isequaln(startSources,sourceSnapshot(root,profile));
assert(report.sources_unchanged,'Runtime sources changed during training/testing.');
put(guard,'report.mat',struct('report',report));
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
disp(report);
end

function [train,validation,info] = teacherData(root,cfg,profile)
if string(profile)=="joint_mhe"
    [train,validation,info]=jointTeacherData(root,cfg); return;
end
source = fullfile(root,'results','fixed_mpc_path_speed_matrix','run_20260826_175936_888');
legacy = rl_td3_fixed_teacher_dataset([],source);
info = rmfield(legacy,{'samples','training','validation','diagnostic'});
manifest = readtable(fullfile(source,'predeclared_scenario_manifest.csv'),'TextType','string');
train=[]; validation=[];
for k = 1:height(manifest)
    audit = legacy.scenario_audit.scenario_id==manifest.scenario_id(k);
    if legacy.scenario_audit.outcome(audit)~="SUCCESS", continue; end
    saved = load(fullfile(source,'scenarios',manifest.scenario_id(k),'raw_scenario_record.mat'),'record');
    r=saved.record.run;
    % Explicit whitelist: full source Truth remains Analysis-only.
    selected = struct('path',r.path,'refCfg',r.refCfg, ...
        'logs',struct('sensor',r.logs.sensor,'controller',r.logs.controller, ...
        'applied',r.logs.applied),'termination',r.termination);
    d=rl_td3_preview_transitions(selected,cfg,true);
    if abs(manifest.speed_mps(k)-1.25)<1e-9
        validation=join(validation,d);
    else
        train=join(train,d);
    end
end
end

function [train,validation,info]=jointTeacherData(root,cfg)
source=fullfile(root,'results','mhe_joint_validation','tracking_matrix_20260912_183857_680');
before=pfcs_result_lifecycle('inspect',fileparts(source),source);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
saved=load(fullfile(source,'report.mat'),'report'); report=saved.report;
protected=report.declaration.source_hashes;
protected=protected(startsWith(protected.path,"src/"),:);
assert(isequaln(protected,sourceHashes(root,protected.path)), ...
    'Current scientific runtime differs from the declared teacher baseline.');
rows=report.summary(report.summary.controller=="MHE-MPC",:);
assert(height(rows)==12 && all(rows.outcome_status=="SUCCESS") && ...
    all(rows.constraints_passed) && ~any(rows.timed_out | rows.stalled));
train=[]; validation=[]; auditRows=table();
for k=1:height(rows)
    saved=load(fullfile(source,rows.raw_mat_relative_path(k)),'record');
    r=saved.record.run;
    d=report.declaration.scenarios{rows.scenario_order(k)};
    cs=r.meta.controller_summary;
    assert(~cs.runtime_truth_reads_allowed && ~cs.runtime_plant_parameter_reads_allowed);
    assert(cs.sample_period_s==cfg.Ts && ...
        abs(cs.command_limit_rad-cfg.action_upper_rad)<1e-12 && ...
        abs(cs.command_rate_limit_rad_s-cfg.action_rate_limit_rad_s)<1e-12);
    assert(d.row.load_id=="empty" && d.row.sensor_profile_id=="SENS-IDEAL-SYNC" && ...
        d.row.rho_calpha==cfg.protocol.rho_calpha && ...
        d.row.random_seed==cfg.protocol.regression_seed);
    publicPath=rl_td3_build_path(d.row.path_library_name);
    assert(abs(r.path.totalLength-publicPath.totalLength)<1e-10 && ...
        isequaln(r.refCfg,reference_config()));
    for s=linspace(0,r.path.totalLength,200)
        a=reference_path_eval(r.path,s); b=reference_path_eval(publicPath,s);
        assert(max(abs([a.X-b.X,a.Y-b.Y,a.psi-b.psi,a.kappa-b.kappa]))<1e-10, ...
            'Teacher and RL public path geometry differs.');
    end
    % Only measured observations, public references and applied commands
    % cross the teacher boundary. No MHE states/parameters or Truth fields.
    selected=struct('path',r.path,'refCfg',r.refCfg, ...
        'logs',struct('sensor',r.logs.sensor,'controller',r.logs.controller, ...
        'applied',r.logs.applied),'termination',r.termination);
    [batch,a]=rl_td3_preview_transitions(selected,cfg,true);
    assert(~isempty(batch.action) && a.command_publication_error<1e-10 && ...
        a.observation_feedback_error<1e-8 && all(batch.expert));
    assert(all(isfinite([batch.obs(:);batch.next(:);batch.action(:);batch.reward(:)])));
    role="TRAIN";
    if abs(rows.speed_mps(k)-1.25)<1e-9
        validation=join(validation,batch); role="BC_VALIDATION";
    else
        train=join(train,batch);
    end
    auditRows=[auditRows;table(rows.scenario_order(k),rows.path_id(k),rows.speed_mps(k), ...
        role,a.transitions,a.raw_ticks-a.retained_ticks,a.last_retained_time_s, ...
        a.command_publication_error,a.observation_feedback_error, ...
        'VariableNames',{'scenario_order','path','speed','role','transitions', ...
        'post_end_ticks_excluded','last_teacher_time_s','command_error','observation_error'})]; %#ok<AGROW>
end
after=pfcs_result_lifecycle('inspect',fileparts(source),source);
assert(string(after.integrity_status)=="MATCH" && ...
    string(after.content_tree_sha256)==string(before.content_tree_sha256));
info=struct('teacher_profile',"JOINT_MHE_MPC",'source_directory',string(source), ...
    'source_content_tree_sha256',before.content_tree_sha256,'scenario_audit',auditRows, ...
    'training_samples',size(train.obs,2),'validation_samples',size(validation.obs,2), ...
    'split_policy',"WHOLE_TRAJECTORY_0P8_AND_2_TRAIN_1P25_VALIDATION", ...
    'runtime_truth_or_parameter_input',false,'conclusion_allowed',false);
info.runtime_source_hashes=protected;
end

function output=sourceHashes(root,paths)
paths=string(paths(:)); digest=strings(size(paths));
for k=1:numel(paths)
    fid=fopen(fullfile(root,paths(k)),'rb'); assert(fid>=0);
    bytes=fread(fid,inf,'*uint8'); fclose(fid);
    md=java.security.MessageDigest.getInstance('SHA-256'); md.update(bytes);
    digest(k)=lower(string(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[])));
end
output=table(paths,digest,'VariableNames',{'path','sha256'});
end

function combined = join(a,b)
if isempty(a), combined=b; return; end
combined=a;
names=fieldnames(a);
for k=1:numel(names), combined.(names{k})=[a.(names{k}),b.(names{k})]; end
end

function episodes = schedule(cfg)
rows = {};
for speed = cfg.protocol.speeds_mps
    % Retain low-speed experiences in replay; add each harder speed next.
    for repetition=1:cfg.protocol.repetitions_per_speed
        for name=cfg.protocol.path_names
            p=rl_td3_build_path(name);
            grid=linspace(0,p.totalLength,1500);
            curved=false(size(grid));
            for k=1:numel(grid)
                q=reference_path_eval(p,grid(k)); curved(k)=abs(q.kappa)>0.01;
            end
            begin=find(diff([false,curved])==1);
            finish=find(diff([curved,false])==-1);
            if isempty(begin)
                starts=2; ends=min(p.totalLength,2+speed*20);
            else
                % Geometric starts exercise every curved group, including
                % both Omega turnarounds. No fixed path-fraction shortcut.
                starts=max(2,grid(begin)-max(4,2.6*speed));
                ends=min(p.totalLength,grid(finish)+6);
                % Merge contiguous curvature lobes belonging to one Omega.
                keep=true(size(starts));
                for k=2:numel(starts)
                    prev=find(keep(1:k-1),1,'last');
                    if starts(k)<=ends(prev)
                        ends(prev)=ends(k); keep(k)=false;
                    end
                end
                starts=starts(keep); ends=ends(keep);
            end
            for k=1:numel(starts)
                signError=(-1)^repetition;
                rows(end+1,:)={name,speed,starts(k), ...
                    (ends(k)-starts(k))/speed+4,signError*0.3,signError*deg2rad(3)}; %#ok<AGROW>
            end
        end
    end
end
episodes=cell2table(rows,'VariableNames',{'path','speed','start_s','duration','ey','epsi'});
end

function rows = evaluate(state,cfg,guard,label,speeds,changedInitial,isHoldout,names)
if nargin < 8, names=cfg.protocol.path_names; end
rows=table();
policy=rl_td3_preview_learner('policy',state);
for name=names(:).'
    for speed=speeds
        p=rl_td3_build_path(name);
        seed=cfg.protocol.regression_seed;
        initial=struct('ey',0.4,'ePsi',0,'s',2);
        if changedInitial
            seed=cfg.protocol.validation_seed;
            initial.ey=cfg.protocol.validation_ey_m;
            initial.ePsi=cfg.protocol.validation_epsi_rad;
        end
        if isHoldout
            seed=cfg.protocol.holdout_seed;
            initial.ey=cfg.protocol.holdout_ey_m;
            initial.ePsi=cfg.protocol.holdout_epsi_rad;
        end
        rng(seed,'twister');
        run=rollout(policy,p,speed,initial,(p.totalLength-2)/speed+30,seed,cfg,false);
        row=runRow(run,label,name,speed,0);
        rows=[rows;row]; %#ok<AGROW>
        tag=char(label+"_"+name+"_v"+replace(string(speed),'.','p'));
        metrics=pfcs_metrics(run);
        series=pfcs_performance_series(run,metrics);
        put(guard,[tag '.mat'],struct('run',run,'metrics',metrics,'series',series,'row',row));
        trackingPlot(run,series,guard,tag);
        fprintf('%s %s %.2f: %s, completion %.2f%%, ey RMS %.4f m\n', ...
            label,name,speed,row.reason,row.completion_percent,row.ey_rmse_m);
    end
end
target=fullfile(guard.directory,char(label+"_summary.csv"));
pfcs_result_lifecycle('assert_writable',guard.root,guard.directory,guard.lease,target);
writetable(rows,target);
end

function run = rollout(policy,path,speed,initial,duration,seed,cfg,explore)
context=struct('wall_clock_limit_s',max(cfg.protocol.wall_clock_limit_s,2*duration), ...
    'training_exploration',logical(explore),'study_purpose',"RL_PREVIEW_EXPLORATORY_TRAINING_VALIDATION");
if isfield(cfg.protocol,'plant_solver'),context.plant_solver=cfg.protocol.plant_solver;end
run=rl_td3_scenario_runner(path,speed,'empty','SENS-IDEAL-SYNC', ...
    seed,initial,duration,policy,struct('rhoCalpha',cfg.protocol.rho_calpha),context);
end

function row = runRow(run,label,path,speed,episode,m)
if nargin<6,m=pfcs_metrics(run);end
row=table(string(label),string(path),double(speed),double(episode), ...
    string(run.termination.logical_reason), ...
    logical(run.termination.path_end_reached && string(m.outcome_status)=="SUCCESS"), ...
    m.tracking_path_completion_percent,m.tracking_true_ey_rmse_m, ...
    m.tracking_true_epsi_rmse_rad,run.meta.wall_clock_s, ...
    'VariableNames',{'phase','path','speed','episode','reason','completed', ...
    'completion_percent','ey_rmse_m','epsi_rmse_rad','wall_clock_s'});
end

function key=selectionKey(rows)
% Lexicographic actual completion count, then completion fraction, then
% tracking accuracy. A failing high-reward checkpoint cannot replace BC.
key=[sum(rows.completed),mean(rows.completion_percent),-mean(rows.ey_rmse_m)];
end

function yes=lexBetter(candidate,current)
index=find(abs(candidate-current)>1e-9,1);
yes=~isempty(index) && candidate(index)>current(index);
end

function put(g,name,value)
target=fullfile(g.directory,name);
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
save(target,'-struct','value','-v7.3');
end

function sources=sourceSnapshot(root,profile)
files=dir(fullfile(root,'src','rl_td3_preview_*.m'));
sources=struct('name',{},'text',{});
for k=1:numel(files)
    sources(k)=struct('name',string(files(k).name),'text', ...
        string(fileread(fullfile(files(k).folder,files(k).name))));
end
sources(end+1)=struct('name',"run_rl_td3_preview_training.m", ...
    'text',string(fileread(mfilename('fullpath')+".m")));
sources(end+1)=struct('name',"rl_td3_scenario_runner.m", ...
    'text',string(fileread(fullfile(root,'src','rl_td3_scenario_runner.m'))));
if string(profile)=="joint_mhe"
    saved=load(fullfile(root,'results','mhe_joint_validation', ...
        'tracking_matrix_20260912_183857_680','report.mat'),'report');
    paths=saved.report.declaration.source_hashes.path;
    paths=unique([paths(startsWith(paths,"src/")); ...
        "src/rl_td3_config.m";"src/rl_td3_observation.m";"src/rl_td3_build_path.m"]);
    for k=1:numel(paths)
        sources(end+1)=struct('name',paths(k),'text',string(fileread(fullfile(root,paths(k))))); %#ok<AGROW>
    end
end
end

function trackingPlot(run,s,g,tag)
f=figure('Visible','off','Color','w','Units','centimeters','Position',[1,1,18,15]);
cleanup=onCleanup(@()close(f));
tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
nexttile;
gridS=linspace(0,run.path.totalLength,2500); x=zeros(size(gridS));y=x;
for k=1:numel(gridS),q=reference_path_eval(run.path,gridS(k));x(k)=q.X;y(k)=q.Y;end
plot(x,y,'k--','LineWidth',1);hold on;
plot(s.truth.control_point_x_m,s.truth.control_point_y_m,'Color',[0 .35 .7],'LineWidth',1.2);
if ~run.termination.path_end_reached
    plot(s.truth.control_point_x_m(end),s.truth.control_point_y_m(end),'x','Color',[0 .35 .7],'MarkerSize',7);
end
axis equal;grid on;xlabel('X (m)');ylabel('Y (m)');legend('Reference','RL','Location','best');
nexttile;plot(s.controller.time_from_score_start_s,s.controller.ey_truth_m,'LineWidth',1.1);grid on;xlabel('Time (s)');ylabel('Lateral error (m)');
nexttile;plot(s.controller.time_from_score_start_s,rad2deg(s.controller.epsi_truth_rad),'LineWidth',1.1);grid on;xlabel('Time (s)');ylabel('Heading error (deg)');
nexttile;plot(s.controller.time_from_score_start_s,rad2deg(s.controller.delta_cmd_rad),'LineWidth',1.1);grid on;xlabel('Time (s)');ylabel('Rear-steering command (deg)');
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',9,'LineWidth',0.6);
sgtitle(sprintf('%s, %.2f m/s — %s',run.path.name,run.config.vx_ref_mps, ...
    run.termination.logical_reason),'Interpreter','none','FontSize',10);
for extension=["png","pdf"]
    target=fullfile(g.directory,tag+"."+extension);
    pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
    if extension=="png",exportgraphics(f,target,'Resolution',600);
    else,exportgraphics(f,target,'ContentType','vector');end
end
end

function report=calibrateEvaluation(source)
% Separate exploratory branch: twelve new low-speed straight trajectories,
% then at most 3000 MC updates of online critics; Actor and TD3 targets freeze.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
resultRoot=fullfile(root,'results','rl_td3_preview_training');
before=pfcs_result_lifecycle('inspect',resultRoot,source);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
saved=load(fullfile(source,'selected_policy.mat'),'state','selected_label');
assert(string(saved.selected_label)=="BC" && saved.state.step==300);
state=saved.state; initialState=state; cfg=state.cfg;
assert(cfg.protocol.plant_solver=="ode15s" && cfg.observation_dimension==12);
plan=calibrationPlan(); maxUpdates=3000;
directory=fullfile(resultRoot,char("critic_calibration_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('schema_version',"PFCS_RL_CRITIC_CALIBRATION_V1", ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'source_directory',string(source),'source_content_tree_sha256',before.content_tree_sha256, ...
    'configuration',cfg,'plan',plan,'max_critic_updates',maxUpdates, ...
    'actor_frozen',true,'exploration',false,'old_validation_used_for_training',false, ...
    'selection',"FIXED_3000_UPDATES_NO_VALIDATION_CHECKPOINT_SELECTION", ...
    'calibration_acceptance',"BOTH_CRITICS_HELDOUT_RMSE_LOWER_THAN_INITIAL; FAILURE_COVERAGE_REPORTED_SEPARATELY");
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
oldRng=rng; restoreRng=onCleanup(@()rng(oldRng)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
sources=sourceSnapshot(root,"joint_mhe");
put(g,'declaration.mat',struct('identity',identity,'source_files',sources));
put(g,'initial_state.mat',struct('state',state));
target=fullfile(directory,'predeclared_trajectory_plan.csv');
pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target); writetable(plan,target);
fprintf('CALIBRATION_DIRECTORY=%s\n',directory);
training=[]; validation=[]; rows=table(); stopReason="COLLECTION_COMPLETE";
p=rl_td3_build_path('straight'); policy=rl_td3_preview_learner('policy',state);
for k=1:height(plan)
    d=plan(k,:); rng(d.seed,'twister');
    initial=struct('ey',d.ey_m,'ePsi',d.epsi_rad,'s',2);
    try
        run=rollout(policy,p,0.8,initial,(p.totalLength-2)/0.8+30,d.seed,cfg,false);
    catch ex
        stopReason="SIMULATION_EXCEPTION_NO_RETRY";
        put(g,sprintf('failed_trajectory_%03d.mat',k), ...
            struct('declaration',d,'identifier',string(ex.identifier),'message',string(ex.message)));
        break;
    end
    metrics=pfcs_metrics(run);
    % Persist raw evidence before deriving samples; no failed run is hidden.
    put(g,sprintf('raw_%03d.mat',k),struct('run',run,'metrics',metrics,'declaration',d));
    clean=struct('path',run.path,'refCfg',run.refCfg,'termination',run.termination, ...
        'logs',struct('sensor',run.logs.sensor,'controller',run.logs.controller, ...
        'applied',run.logs.applied,'policy_trace',run.logs.policy_trace));
    batch=rl_td3_preview_transitions(clean,cfg,false);
    reason=string(run.termination.logical_reason);
    physical=any(reason==["PATH_END_REACHED","REFERENCE_INVALID","CONTROLLER_FAULT","PLANT_INVALID"]);
    eligible=physical && ~isempty(batch.action) && sum(batch.done)==1 && batch.done(end);
    returns=[];
    if eligible
        returns=rl_td3_preview_learner('complete_returns',batch,cfg.learn.gamma);
        n=numel(returns);
        part=struct('obs',batch.obs,'action',batch.action,'returns',returns, ...
            'trajectory_id',repmat(k,1,n));
        if d.role=="TRAIN",training=join(training,part);else,validation=join(validation,part);end
    end
    put(g,sprintf('trajectory_%03d.mat',k),struct('batch',batch,'returns',returns, ...
        'declaration',d,'eligible',eligible));
    row=runRow(run,d.role,"straight",0.8,k);
    row.eligible=eligible; row.samples=numel(batch.action);
    row.initial_ey_m=d.ey_m; row.initial_epsi_rad=d.epsi_rad;
    rows=[rows;row]; %#ok<AGROW>
    fprintf('Calibration collection %d/12 %s ey=%+.2f: %s, RMSE %.4f m\n', ...
        k,d.role,d.ey_m,reason,row.ey_rmse_m);
    if any(reason==["WALL_CLOCK_TIMEOUT","SIMULATION_STOPPED_EARLY"])
        stopReason="NUMERICAL_TRUNCATION_NO_RETRY"; break;
    end
end
report=struct('directory',string(directory),'identity',identity,'collection',rows, ...
    'stop_reason',stopReason,'critic_updates',0,'actor_updates',0, ...
    'calibration_completed',false,'conclusion_allowed',false,'ready_for_actor_updates',false);
ready=height(rows)==12 && all(rows.eligible) && ~isempty(training) && ~isempty(validation);
if ready
    training.role="TRAIN"; validation.role="VALIDATION";
    assert(isempty(intersect(unique(training.trajectory_id),unique(validation.trajectory_id))));
    put(g,'calibration_dataset.mat',struct('training',training,'validation',validation));
    % Exactly the predeclared budget, never select/continue using validation.
    rng(2026091420,'twister'); losses=[];
    for k=1:6
        [state,l]=rl_td3_preview_learner('calibrate_critics',state,training,500);
        losses=[losses;l]; %#ok<AGROW>
        put(g,sprintf('critic_checkpoint_%04d.mat',k*500),struct('state',state, ...
            'updates',k*500,'actor_updates',0,'eligible_for_online_resume',false));
        fprintf('Critic-only calibration %d/3000, training MSE %.5g / %.5g\n', ...
            k*500,mean(l(:,1)),mean(l(:,2)));
    end
    assert(isequaln(rmfield(state,{'critic1','critic2','calibration_optimizer'}), ...
        rmfield(initialState,{'critic1','critic2'})),'A protected Actor/target/TD3 field changed.');
    put(g,'calibrated_state.mat',struct('state',state,'losses',losses, ...
        'eligible_for_online_resume',false));
    report.critic_updates=state.calibration_optimizer.step;
    report.calibration_completed=true;
    report.stop_reason="PREDECLARED_3000_UPDATES_COMPLETED";
else
    report.stop_reason=stopReason+"_INCOMPLETE_TERMINAL_DATA_NO_CALIBRATION";
end
report.actor_and_targets_unchanged=true;
report.sources_unchanged=isequaln(sources,sourceSnapshot(root,"joint_mhe"));
assert(report.sources_unchanged);
after=pfcs_result_lifecycle('inspect',resultRoot,source);
assert(string(after.integrity_status)=="MATCH" && ...
    string(after.content_tree_sha256)==string(before.content_tree_sha256));
report.source_unchanged=true;
target=fullfile(directory,'collection_summary.csv');
pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target); writetable(rows,target);
put(g,'report.mat',struct('report',report));
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
disp(report);
end

function plan=calibrationPlan()
% This whole-trajectory split is fixed before collecting any outcomes.
id=(1:12).'; role=[repmat("TRAIN",8,1);repmat("VALIDATION",4,1)];
ey=[-1;-.6;-.35;-.15;.15;.35;.6;1;-.8;-.25;.25;.8];
heading=[sign(ey(1:8))*deg2rad(3);-sign(ey(9:12))*deg2rad(4)];
seed=2026091400+id;
plan=table(id,role,ey,heading,seed,'VariableNames', ...
    {'trajectory_id','role','ey_m','epsi_rad','seed'});
end

function report=microTuneEvaluation(source)
% Bounded opt-in experiment: at most 6 collection episodes, 1800 critic
% updates, 375 Actor updates and 30 new trajectories. No holdout feedback.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
resultRoot=fullfile(root,'results','rl_td3_preview_training');
before=pfcs_result_lifecycle('inspect',resultRoot,source);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
z=load(fullfile(source,'report.mat'),'report');
reuseSource=""; reuseInfo=struct();
if z.report.identity.schema_version=="PFCS_RL_MICRO_TUNE_V1"
    % Resume only the saved, untrained baseline after the evidenced metric
    % period correction. No extra simulations, altered limits or rerolls.
    assert(z.report.stop_reason=="BC_DEVELOPMENT_BASELINE_NOT_READY" && ...
        z.report.actor_updates==0 && z.report.critic_updates==0 && height(z.report.rows)==4);
    reuseSource=string(source); reuseInfo=before;
    source=z.report.identity.source_directory;
    before=pfcs_result_lifecycle('inspect',resultRoot,source);
    assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
    z=load(fullfile(source,'report.mat'),'report');
end
assert(z.report.calibration_completed && z.report.critic_updates==3000);
bcSource=z.report.identity.source_directory;
bcBefore=pfcs_result_lifecycle('inspect',resultRoot,bcSource);
assert(string(bcBefore.state)=="SEALED" && string(bcBefore.integrity_status)=="MATCH");
saved=load(fullfile(source,'calibrated_state.mat'),'state');
original=load(fullfile(bcSource,'selected_policy.mat'),'state','selected_label');
teacher=load(fullfile(bcSource,'teacher_data.mat'),'expert','teacherInfo');
assert(original.selected_label=="BC" && isequaln(original.state.actor,saved.state.actor));
protected=teacher.teacherInfo.runtime_source_hashes;
assert(isequaln(protected,sourceHashes(root,protected.path)),'Protected runtime changed.');
training=[]; replayOrigin=[];
for k=1:8
    d=load(fullfile(source,sprintf('trajectory_%03d.mat',k)),'batch','declaration','eligible');
    assert(d.declaration.role=="TRAIN" && d.eligible && ~any(d.batch.expert));
    training=join(training,d.batch);
    replayOrigin=[replayOrigin,-k*ones(1,numel(d.batch.action))]; %#ok<AGROW>
end
oldRng=rng; restoreRng=onCleanup(@()rng(oldRng)); %#ok<NASGU>
rng(2026091450,'twister');
state=rl_td3_preview_learner('micro_init',saved.state,training,"TRAIN");
cfg=state.cfg; bc=original.state; bc.cfg=cfg;
plan=microPlan(); sources=sourceSnapshot(root,"joint_mhe");
directory=fullfile(resultRoot,char("micro_tune_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('schema_version',"PFCS_RL_MICRO_TUNE_V1", ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'source_directory',string(source),'source_content_tree_sha256',before.content_tree_sha256, ...
    'bc_source_directory',bcSource,'bc_source_content_tree_sha256',bcBefore.content_tree_sha256, ...
    'configuration',cfg,'options',state.micro_tune,'plan',plan, ...
    'max_trajectories',30,'max_training_episodes',6,'warmup_updates',300, ...
    'updates_per_round',500,'max_rounds',3,'training_seed',2026091450, ...
    'replay_sources',"CALIBRATION_TRAIN_1_TO_8_PLUS_NEW_TRAIN_ONLY", ...
    'cloning_source',"ORIGINAL_MHE_TEACHER_EXPERT_TRAIN_ONLY", ...
    'selection',"DEVELOPMENT_COMPLETION_THEN_MEAN_EY_RMSE; BC_RETAINED_IF_NOT_BETTER", ...
    'stop',"ANY_DEVELOPMENT_COMPLETION_REGRESSION_OR_CONSTRAINT_VIOLATION; NUMERICAL_STOP_NO_RETRY", ...
    'holdout_policy',"FIX_BEST_TRAINED_CANDIDATE_BEFORE_FINAL_TEST; NEVER_TRAIN_OR_SELECT_USING_HOLDOUT");
identity.reused_baseline_directory=reuseSource;
identity.reused_baseline_integrity=reuseInfo;
identity.metrics_controller_period_s=cfg.Ts;
identity.metric_correction="FIRST_COMMAND_RATE_U0_DIVIDED_BY_ACTUAL_CONTROLLER_TS; LIMITS_UNCHANGED";
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
put(g,'declaration.mat',struct('identity',identity,'source_files',sources,'protected_hashes',protected));
put(g,'initial_state.mat',struct('state',state,'bc',bc,'replay_origin',replayOrigin));
microCsv(g,'predeclared_trajectory_plan.csv',plan);
fprintf('MICRO_TUNE_DIRECTORY=%s\n',directory);
rows=table(); stopReason="THREE_ROUND_BUDGET_COMPLETED"; candidateLabel="NONE";
candidateRows=table(); candidate=state; selectedLabel="BC"; selected=bc;
try
    baseline=microEvaluate(bc,plan(plan.phase=="DEV_BC",:),g,"BC",reuseSource);
    rows=[rows;baseline];
    ready=all(baseline.completed) && all(baseline.constraint_violations==0);
    if ~ready,stopReason="BC_DEVELOPMENT_BASELINE_NOT_READY";end
    if ready
        rng(identity.training_seed,'twister');
        [state,losses,detail]=rl_td3_preview_learner('micro_update',state,teacher.expert,300,true);
        put(g,'warmup.mat',struct('state',state,'losses',losses,'detail',detail, ...
            'replay_origin',replayOrigin));
        for round=1:3
            trainPlan=plan(plan.phase=="TRAIN" & plan.round==round,:);
            for j=1:height(trainPlan)
                d=trainPlan(j,:);
                behaviorLabel="round_"+string(round-1);
                if round==1,behaviorLabel="BC";end
                [row,batch]=microRollout(state,d,g,behaviorLabel);
                rows=[rows;row]; %#ok<AGROW>
                if microNumerical(row)
                    ready=false; stopReason="TRAIN_NUMERICAL_STOP_NO_RETRY"; break;
                end
                state=rl_td3_preview_learner('append',state,batch);
                replayOrigin=[replayOrigin,d.trajectory_id*ones(1,numel(batch.action))]; %#ok<AGROW>
            end
            if ~ready,break;end
            rng(identity.training_seed+round,'twister');
            [state,losses,detail]=rl_td3_preview_learner('micro_update',state,teacher.expert,500,false);
            label="round_"+string(round);
            put(g,char(label+".mat"),struct('state',state,'losses',losses,'detail',detail, ...
                'replay_origin',replayOrigin));
            dev=microEvaluate(state,plan(plan.phase=="DEV" & plan.round==round,:),g,label);
            rows=[rows;dev]; %#ok<AGROW>
            if isempty(candidateRows) || microBetter(dev,candidateRows)
                candidate=state; candidateRows=dev; candidateLabel=label;
            end
            if all(dev.completed) && all(dev.constraint_violations==0) && microBetter(dev,baseline)
                if selectedLabel=="BC" || microBetter(dev,selectedRows)
                    selected=state; selectedLabel=label; selectedRows=dev;
                end
            end
            if microNumerical(dev)
                stopReason="DEV_NUMERICAL_STOP_NO_RETRY"; break;
            end
            if any(baseline.completed & ~dev.completed) || any(dev.constraint_violations>0)
                stopReason="DEVELOPMENT_REGRESSION_STOPPED_ACTOR_UPDATES"; break;
            end
        end
    end
    % This file is written BEFORE any final holdout rollout.
    put(g,'candidate_policy.mat',struct('state',candidate,'label',candidateLabel,'development',candidateRows));
    put(g,'selected_policy.mat',struct('state',selected,'selected_label',selectedLabel, ...
        'selection_uses_holdout',false));
    numerical=microNumerical(rows);
    if candidateLabel~="NONE" && ~numerical
        finalBC=microEvaluate(bc,plan(plan.phase=="FINAL_BC",:),g,"BC");
        rows=[rows;finalBC];
        if ~microNumerical(finalBC)
            finalCandidate=microEvaluate(candidate,plan(plan.phase=="FINAL_CANDIDATE",:),g,candidateLabel);
            rows=[rows;finalCandidate];
            if height(finalCandidate)==4
                for k=1:4
                    microComparisonPlot(g,finalBC.trajectory_id(k),finalCandidate.trajectory_id(k),k);
                end
            end
        end
    end
catch ex
    put(g,'execution_exception.mat',struct('identifier',string(ex.identifier), ...
        'message',string(ex.message),'stack',ex.stack,'rows',rows,'state',state));
    stopReason="EXCEPTION_STOP_NO_AUTOMATIC_RETRY";
end
trainingCount=0; finalCount=0;
if ~isempty(rows),trainingCount=sum(rows.phase=="TRAIN");finalCount=sum(rows.phase=="FINAL_CANDIDATE");end
report=struct('directory',string(directory),'identity',identity,'rows',rows, ...
    'stop_reason',stopReason,'critic_updates',state.step,'actor_updates',state.actor_step, ...
    'training_episodes',trainingCount,'new_trajectories',height(rows)-4*double(strlength(reuseSource)>0), ...
    'package_total_trajectories',height(rows), ...
    'candidate_label',candidateLabel,'selected_label',selectedLabel, ...
    'holdout_completed',finalCount==4, ...
    'conclusion_allowed',false,'old_results_overwritten',false);
report.sources_unchanged=isequaln(sources,sourceSnapshot(root,"joint_mhe")) && ...
    isequaln(protected,sourceHashes(root,protected.path));
after=pfcs_result_lifecycle('inspect',resultRoot,source);
bcAfter=pfcs_result_lifecycle('inspect',resultRoot,bcSource);
report.original_artifacts_unchanged=string(after.integrity_status)=="MATCH" && ...
    string(bcAfter.integrity_status)=="MATCH" && ...
    string(after.content_tree_sha256)==string(before.content_tree_sha256) && ...
    string(bcAfter.content_tree_sha256)==string(bcBefore.content_tree_sha256);
if strlength(reuseSource)>0
    reuseAfter=pfcs_result_lifecycle('inspect',resultRoot,reuseSource);
    assert(string(reuseAfter.integrity_status)=="MATCH" && ...
        string(reuseAfter.content_tree_sha256)==string(reuseInfo.content_tree_sha256));
end
assert(report.sources_unchanged && report.original_artifacts_unchanged);
assert(state.step<=1800 && state.actor_step<=375 && height(rows)<=30);
put(g,'last_state.mat',struct('state',state,'replay_origin',replayOrigin));
microCsv(g,'tracking_summary.csv',rows);
put(g,'report.mat',struct('report',report));
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
disp(report);
end

function plan=microPlan()
% Disjoint whole-trajectory initial conditions. Repeated DEV conditions are
% intentional checkpoint comparisons, never added to either training pool.
rows={}; id=0;
devEy=[-.7,-.2,.2,.7]; finalEy=[-.85,-.3,.3,.85];
for k=1:4
    id=id+1; rows(end+1,:)={id,"DEV_BC",0,k,devEy(k),-sign(devEy(k))*deg2rad(2),2026091500+k}; %#ok<AGROW>
end
for round=1:3
    magnitudes=[.45,.9,.12];
    for j=1:2
        id=id+1; ey=(-1)^j*magnitudes(round);
        rows(end+1,:)={id,"TRAIN",round,j,ey,sign(ey)*deg2rad(3),2026091600+id}; %#ok<AGROW>
    end
    for k=1:4
        id=id+1; rows(end+1,:)={id,"DEV",round,k,devEy(k),-sign(devEy(k))*deg2rad(2),2026091500+k}; %#ok<AGROW>
    end
end
for phase=["FINAL_BC","FINAL_CANDIDATE"]
    for k=1:4
        id=id+1; rows(end+1,:)={id,phase,0,k,finalEy(k),-sign(finalEy(k))*deg2rad(5),2026091700+k}; %#ok<AGROW>
    end
end
plan=cell2table(rows,'VariableNames',{'trajectory_id','phase','round','condition_id','ey_m','epsi_rad','seed'});
assert(height(plan)==30);
end

function rows=microEvaluate(state,plan,g,label,reuseSource)
if nargin<5,reuseSource="";end
rows=table();
for k=1:height(plan)
    row=microRollout(state,plan(k,:),g,label,reuseSource);
    rows=[rows;row]; %#ok<AGROW>
    if microNumerical(row),break;end
end
end

function [row,batch]=microRollout(state,d,g,label,reuseSource)
if nargin<5,reuseSource="";end
p=rl_td3_build_path('straight'); cfg=state.cfg;
initial=struct('ey',d.ey_m,'ePsi',d.epsi_rad,'s',2); rng(d.seed,'twister');
if strlength(reuseSource)>0
    reused=load(fullfile(reuseSource,sprintf('raw_%03d.mat',d.trajectory_id)));
    assert(d.phase=="DEV_BC" && label=="BC" && isequaln(reused.declaration,d));
    run=reused.run;
    trace=run.logs.policy_trace.values; active=run.logs.controller.values(:,11)>.5 & run.logs.controller.values(:,5)>.5;
    predicted=double(extractdata(predict(state.actor,dlarray(single(trace(active,1:12).'),'CB'))));
    assert(max(abs(predicted(:)-trace(active,13)))<5e-6 && ~run.meta.training_exploration);
else
    run=rollout(rl_td3_preview_learner('policy',state),p,0.8,initial, ...
        (p.totalLength-2)/0.8+30,d.seed,cfg,d.phase=="TRAIN");
end
assert(abs(cfg.Ts-run.meta.controller_summary.sample_period_s)<1e-12);
metrics=pfcs_metrics(run,struct('controllerTsS',cfg.Ts));
put(g,sprintf('raw_%03d.mat',d.trajectory_id),struct('run',run,'metrics',metrics, ...
    'declaration',d,'policy_label',label,'reused_baseline_directory',reuseSource));
clean=struct('path',run.path,'refCfg',run.refCfg,'termination',run.termination, ...
    'logs',struct('sensor',run.logs.sensor,'controller',run.logs.controller, ...
    'applied',run.logs.applied,'policy_trace',run.logs.policy_trace));
batch=rl_td3_preview_transitions(clean,cfg,false);
series=pfcs_performance_series(run,metrics);
row=runRow(run,d.phase,"straight",0.8,d.round,metrics);
row.trajectory_id=d.trajectory_id; row.condition_id=d.condition_id;
row.initial_ey_m=d.ey_m; row.initial_epsi_rad=d.epsi_rad; row.policy_label=label;
row.ey_peak_m=metrics.tracking_true_ey_peak_abs_m;
row.epsi_peak_rad=metrics.tracking_true_epsi_peak_abs_rad;
row.command_peak_rad=metrics.control_command_delta_peak_abs_rad;
row.command_rate_peak_rad_s=metrics.control_command_delta_dot_peak_abs_rad_s;
row.actual_angle_peak_rad=metrics.control_actual_delta_peak_abs_rad;
row.actual_rate_peak_rad_s=metrics.control_actual_delta_dot_peak_abs_rad_s;
row.constraint_violations=metrics.constraint_command_angle_sample_count+ ...
    metrics.constraint_command_rate_sample_count+metrics.constraint_physical_angle_sample_count+ ...
    metrics.constraint_physical_rate_sample_count;
row.samples=numel(batch.action);
put(g,sprintf('trajectory_%03d.mat',d.trajectory_id), ...
    struct('batch',batch,'series',series,'row',row,'declaration',d));
fprintf('Micro %d/30 %s %s ey=%+.2f: %s, RMSE %.5f m\n', ...
    d.trajectory_id,d.phase,label,d.ey_m,row.reason,row.ey_rmse_m);
end

function yes=microNumerical(rows)
if isempty(rows),yes=false;return;end
yes=any(ismember(rows.reason,["WALL_CLOCK_TIMEOUT","SIMULATION_STOPPED_EARLY"]));
end

function yes=microBetter(a,b)
ka=[sum(a.completed),-mean(a.ey_rmse_m)]; kb=[sum(b.completed),-mean(b.ey_rmse_m)];
j=find(abs(ka-kb)>1e-6,1); yes=~isempty(j) && ka(j)>kb(j);
end

function microCsv(g,name,value)
target=fullfile(g.directory,name);
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
writetable(value,target);
end

function microComparisonPlot(g,bcId,candidateId,condition)
b=load(fullfile(g.directory,sprintf('trajectory_%03d.mat',bcId)));
c=load(fullfile(g.directory,sprintf('trajectory_%03d.mat',candidateId)));
f=figure('Visible','off','Color','w','Units','centimeters','Position',[1,1,19,19]);
cleanup=onCleanup(@()close(f)); %#ok<NASGU>
tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
colors=[0,.35,.7;.85,.33,.1]; styles={'-','--'};
nexttile; plot(b.series.reference.x_m,b.series.reference.y_m,'k:','LineWidth',1); hold on;
for j=1:2
    z={b,c}; s=z{j}.series;
    plot(s.truth.control_point_x_m,s.truth.control_point_y_m,styles{j},'Color',colors(j,:),'LineWidth',1.2);
end
xlabel('X (m)');ylabel('Y (m)');grid on; title('Full tracking trajectory');
legend('Reference','BC','TD3 candidate','Location','best');
% Straight path shown in unequal scales for readable submeter lateral error.
nexttile; hold on;
for j=1:2
    z={b,c}; s=z{j}.series; mask=s.truth.control_point_x_m<=12;
    plot(s.truth.control_point_x_m(mask),s.truth.control_point_y_m(mask),styles{j}, ...
        'Color',colors(j,:),'LineWidth',1.2);
end
yline(0,'k:','HandleVisibility','off');grid on;xlabel('X (m)');ylabel('Y (m)');title('Initial recovery (X \leq 12 m)');
for panel=1:4
    nexttile;hold on;
    for j=1:2
        z={b,c};s=z{j}.series; t=s.controller.time_from_score_start_s;
        switch panel
            case 1, y=s.controller.ey_truth_m; name='Lateral error (m)';
            case 2, y=rad2deg(s.controller.epsi_truth_rad); name='Heading error (deg)';
            case 3, y=rad2deg(s.controller.delta_cmd_rad); name='Steering (deg)';
            case 4, y=rad2deg(s.controller.delta_cmd_rate_rad_s); name='Steering rate (deg/s)';
        end
        plot(t,y,styles{j},'Color',colors(j,:),'LineWidth',1.1);
        if panel>=3
            if panel==3,y=rad2deg(s.truth.delta_rad);else,y=rad2deg(s.truth.delta_dot_rad_s);end
            plot(s.truth.time_from_score_start_s,y,':','Color',colors(j,:),'LineWidth',.9,'HandleVisibility','off');
        end
    end
    if panel>=3
        if panel==3,limit=rad2deg(s.limits.command_angle_rad);else,limit=rad2deg(s.limits.command_rate_rad_s);end
        yline(limit,'k:','HandleVisibility','off'); yline(-limit,'k:','HandleVisibility','off');
        title('Command: main line; actual: dotted');
    end
    xlabel('Time (s)');ylabel(name);grid on;
end
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',9,'LineWidth',.6);
sgtitle(sprintf('Straight, 0.8 m/s | e_y(0)=%+.2f m, heading(0)=%+.0f deg\nBC RMSE=%.4f m | TD3 RMSE=%.4f m', ...
    b.row.initial_ey_m,rad2deg(b.row.initial_epsi_rad),b.row.ey_rmse_m,c.row.ey_rmse_m),'FontSize',10);
for extension=["png","pdf"]
    target=fullfile(g.directory,sprintf('tracking_comparison_%d.%s',condition,extension));
    pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
    if extension=="png",exportgraphics(f,target,'Resolution',600);
    else,exportgraphics(f,target,'ContentType','vector');end
end
end
