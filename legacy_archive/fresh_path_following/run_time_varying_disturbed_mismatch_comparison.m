function report=run_time_varying_disturbed_mismatch_comparison(action,varargin)
% Explicit peak force is required; there is no default experiment amplitude.
if string(action)=="force_schedule"
    report=forceSchedule(varargin{:});return;
end
assert(isscalar(string(action)) && ismember(string(action),["preflight","run"]), ...
    'PFCS:DisturbedComparison:Action','Use preflight, run, or force_schedule.');
assert(numel(varargin)==1,'PFCS:DisturbedComparison:Amplitude','Explicit peak force required.');
peakForceN=varargin{1};
validateattributes(peakForceN,{'numeric'},{'real','scalar','finite','positive'});
% Frozen controllers, unchanged payload ramp, and two body-frame lateral force events.
% User-approved diagnostic matrix; no learning, tuning, or formal conclusions.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
entryStatic=checkcode(mfilename('fullpath'),'-id'); assert(isempty(entryStatic),'Static checks must pass before simulation.');
varyingDir=fullfile(root,'results','plant_mismatch','time_varying_mismatch','payload_ramp_1200_to_2300_20260915_201604_868');
policyDir=fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527');
varyingSeal=verified(varyingDir,"report.mat"); policySeal=verified(policyDir,"final_state.mat");
assert(varyingSeal.content_tree_sha256=="60f8e2ef456f5c41c49b1a4909a9897f43167f526aa2a9d99756649f5540c398");
z=load(fullfile(varyingDir,'report.mat'),'report'); baseline=z.report;
assert(height(baseline.metrics)==36 && all(baseline.metrics.outcome=="SUCCESS"));
z=load(fullfile(policyDir,'final_state.mat'),'state'); state=z.state;
assert(state.actor_step==30 && state.cfg.Ts==.2 && state.cfg.protocol.plant_solver=="ode15s");
policy=struct('schema_version',"PFCS_RL_TD3_PREVIEW_POLICY_V1",'cfg',state.cfg, ...
    'actor',state.actor,'UseExplorationPolicy',false);
actorBefore=policy.actor;
policyHash=fileHash(fullfile(policyDir,'final_state.mat'));
assert(policyHash=="d9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6");
sources=baseline.declaration.protected_sources;
assert(isequal(sources,hashes(root,sources.path)),'Runtime sources differ from the sealed varying-load study.');
protected=hashes(root,unique([sources.path;"src/plant_time_varying_disturbed_mismatch.m"; ...
    "run_time_varying_disturbed_mismatch_comparison.m";"tests/timeVaryingDisturbedComparisonTest.m"],'stable'));
nominalPFCS=baseline.declaration.variants{1}.nominal_pfcs;
[nom,nominalAudit]=fixed_mpc_initial_parameter_snapshot(nominalPFCS);
assert(nominalAudit.sha256=="df5c341aa2aaca23dee6fa1ecb2771f631c3331584d0bdcf9ef4e542c50ebc6f");
actual=pfcs_mass_properties(baseline.declaration.variants{1}.plant.massModel,0);
assert(nom.m==7800 && actual.m==9000 && actual.mg==1200);
scenarios=baseline.declaration.scenarios; assert(numel(scenarios)==12);
initial=struct('ey',.4,'ePsi',0,'s',2);
initials=cell(12,1); initialTable=table(); variants=cell(12,1); schedules=table(); forceSchedules=table();
for n=1:12
    a=scenarios{n}.row;
    assert(a.scenario_order==n && a.rho_calpha==1.10 && a.initial_ey_m==.4 && a.initial_epsi_rad==0);
    assert(a.sensor_profile_id=="SENS-IDEAL-SYNC" && ismember(a.speed_mps,[.8,1.25,2]));
    rate=7*a.speed_mps;
    oldVariant=baseline.declaration.variants{n};
    times=oldVariant.time_s;payload=oldVariant.payload_kg;
    disturbance=forceSchedule(a.speed_mps,a.requested_duration_s,peakForceN);
    variant=plant_time_varying_disturbed_mismatch(nominalPFCS,times,payload,disturbance);
    assert(isequaln(variant.plant,oldVariant.plant) && isequaln(variant.nominal_pfcs,oldVariant.nominal_pfcs));
    variants{n}=variant;
    fs=table(repmat(n,numel(disturbance.time_s),1),repmat(string(a.path_id),numel(disturbance.time_s),1), ...
        repmat(a.speed_mps,numel(disturbance.time_s),1),disturbance.time_s,disturbance.time_s*a.speed_mps, ...
        disturbance.lateral_force_n,repmat(disturbance.application_height_m,numel(disturbance.time_s),1), ...
        'VariableNames',{'scenario_order','path_id','speed_mps','time_s','nominal_travel_m','lateral_force_n','height_m'});
    forceSchedules=[forceSchedules;fs]; %#ok<AGROW>
    probe=unique([linspace(0,a.requested_duration_s,101).';times]);
    scheduleError=max(abs(interp1(times,payload,probe,'linear')-min(2300,1200+rate*probe)));
    assert(scheduleError<1e-9 && payload(1)==1200 && payload(end)>1200);
    props=pfcs_mass_properties(variant.plant.massModel,times);
    schedule=table(repmat(n,numel(times),1),repmat(string(a.path_id),numel(times),1), ...
        repmat(a.speed_mps,numel(times),1),times,payload,props.m(:),props.lf(:),props.lr(:),props.hG(:),props.Iz(:), ...
        'VariableNames',{'scenario_order','path_id','speed_mps','time_s','payload_kg','mass_kg', ...
        'lf_m','lr_m','cg_height_m','yaw_inertia_kg_m2'});
    schedules=[schedules;schedule]; %#ok<AGROW>
    [~,~,forcing]=pfcs_mismatch_plant_bind(variant,a.requested_duration_s);
    assert(isequal(forcing.lateral_force_data,[disturbance.time_s,disturbance.lateral_force_n]) && forcing.height_m==1);
    initials{n}=declaredInitial(scenarios{n}.path,a.speed_mps,variant);
    assert(isequaln(initials{n},baseline.declaration.initializations{n}),'Initial state differs from the varying-load study.');
    x=initials{n}.state18(:).';
    t=table(n,string(a.path_id),a.speed_mps,2,.4,0,initials{n}.control_point_xy_m(1), ...
        initials{n}.control_point_xy_m(2),'VariableNames',{'scenario_order','path_id','speed_mps', ...
        'initial_station_m','initial_ey_m','initial_epsi_rad','control_point_x_m','control_point_y_m'});
    stateNames={'cg_x_m','cg_y_m','psi_rad','vx_mps','vy_mps','yaw_rate_rad_s', ...
        'wheel_fl_rad_s','wheel_fr_rad_s','wheel_rl_rad_s','wheel_rr_rad_s', ...
        'alpha_fl_rad','alpha_fr_rad','alpha_rl_rad','alpha_rr_rad', ...
        'delta_rad','delta_rate_rad_s','steering_hysteresis_state','speed_integrator'};
    initialTable=[initialTable;[t,array2table(x,'VariableNames',stateNames)]]; %#ok<AGROW>
end
parameters=table(["nominal";"actual_initial"],[nom.m;actual.m],[0;actual.mg],[nom.lf;actual.lf], ...
    [nom.lr;actual.lr],[variant.nominal_pfcs.plant.hG;actual.hG], ...
    [variant.nominal_pfcs.plant.Iz;actual.Iz], ...
    'VariableNames',{'role','mass_kg','payload_kg','lf_m','lr_m','cg_height_m','yaw_inertia_kg_m2'});
resultRoot=fullfile(root,'results','plant_mismatch','time_varying_disturbed_mismatch');
assert(isfolder(resultRoot));
directory=fullfile(resultRoot,"payload_ramp_force_"+string(peakForceN)+"N_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
labels=["Fixed-MPC","MHE-MPC","冻结 RL"];
declaration=struct('purpose',"TIME_VARYING_PAYLOAD_PLUS_DISTURBANCE_DIAGNOSIS", ...
    'dataset_role',"KNOWN_PATHS_TIME_VARYING_DISTURBED_DIAGNOSTIC",'conclusion_allowed',false, ...
    'undisturbed_source',string(varyingDir),'undisturbed_tree_sha256',varyingSeal.content_tree_sha256, ...
    'static_check_passed',true,'payload_initial_kg',1200,'payload_cap_kg',2300,'payload_per_nominal_m_kg',7, ...
    'policy_source',string(policyDir),'policy_tree_sha256',policySeal.content_tree_sha256, ...
    'policy_file_sha256',policyHash,'protected_sources',protected, ...
    'scenarios',{scenarios},'initial',initial,'initializations',{initials}, ...
    'variants',{variants},'nominal_snapshot_sha256',nominalAudit.sha256,'parameters',parameters, ...
    'payload_schedules',schedules,'force_schedules',forceSchedules,'peak_lateral_force_n',peakForceN, ...
    'force_height_m',1,'reference_speed_drives_schedule',true, ...
    'weights',baseline.declaration.weights,'new_simulations',36,'reused_simulations',0, ...
    'actor_updates',0,'critic_updates',0,'failure_policy',"PRESERVE_AND_STOP_ON_EXECUTION_OR_INTEGRITY_FAILURE_NO_RETRY_REPORT_NONCOMPLETION", ...
    'constraint_policy',"REPORT_UNCHANGED_LIMITS_NO_RETUNING",'wall_limits_s',baseline.declaration.wall_limits_s);
if string(action)=="preflight"
    report=struct('preflight_pass',true,'declaration',declaration,'initial_states',initialTable, ...
        'new_simulations',0,'training_updates',0);return;
end
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,declaration);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease));
harnessCleanup=onCleanup(@()fixed_mpc_scenario_runner('reset'));
g=struct('root',resultRoot,'directory',directory,'lease',lease,'peakForceN',peakForceN);
put(g,'declaration.mat',struct('declaration',declaration));
writeCsv(g,'initial_states.csv',initialTable); writeCsv(g,'plant_parameters.csv',parameters);
writeCsv(g,'payload_schedule.csv',schedules); writeCsv(g,'disturbance_schedule.csv',forceSchedules);
put(g,'static_checks.mat',struct('issues',{entryStatic}));
fprintf('DISTURBED_MISMATCH_DIRECTORY=%s\n',directory); disp(parameters);
rows=table(); proofs=cell(12,3); curves=cell(12,3); comparison=table(); changes=table();
figureFiles=strings(4,1);
try
    for n=1:12
        d=scenarios{n}; a=d.row; variant=variants{n}; referenceTruth=[]; referenceSensor=[];
        for k=1:3
            ctx=struct('tuning_set_id',"TIME_VARYING_DISTURBED_DIAGNOSTIC",'candidate_id',"gentle_tracking", ...
                'phase',"NOMINAL_CANDIDATE",'weights',baseline.declaration.weights);
            fprintf('DISTURBED_MISMATCH_START %d/36 path=%s speed=%.2f controller=%s\n', ...
                (n-1)*3+k,string(a.path_id),a.speed_mps,labels(k));
            put(g,sprintf('attempt_%02d_%d.mat',n,k),struct('scenario',a,'controller',labels(k),'initial',initial));
            switch k
                case 1
                    run=fixed_mpc_scenario_runner(d.path,a.speed_mps,"variant",a.sensor_profile_id, ...
                        a.random_seed,initial,struct(),a.requested_duration_s,ctx,[],variant);
                case 2
                    run=mhe_mpc_scenario_runner(d.path,a.speed_mps,"variant",a.sensor_profile_id, ...
                        a.random_seed,initial,struct(),a.requested_duration_s,"M4",ctx,"JOINT_PAPER",variant);
                case 3
                    artifact=struct('role',"USER_ADOPTED_FINAL_ACTOR",'run_id',"small_joint_20260914_212745_527", ...
                        'directory',string(policyDir),'lifecycle_state',"SEALED",'integrity_status',"MATCH", ...
                        'content_tree_sha256',string(policySeal.content_tree_sha256));
                    ctx=struct('training_exploration',false,'plant_solver',"ode15s", ...
                        'wall_clock_limit_s',declaration.wall_limits_s(n),'policy_artifact',artifact, ...
                        'study_purpose',"TIME_VARYING_PAYLOAD_PLUS_DISTURBANCE_DIAGNOSIS",'conclusion_allowed',false);
                    run=rl_td3_scenario_runner(d.path,a.speed_mps,"variant",a.sensor_profile_id, ...
                        a.random_seed,initial,a.requested_duration_s,policy,struct(),ctx,variant);
            end
            put(g,sprintf('raw_%02d_%d.mat',n,k),struct('run',run,'scenario',a,'controller',labels(k)));
            assert(~isempty(run.logs.truth.t),'Empty trajectory; preserve failed run and stop.');
            if k==1
                referenceTruth=run.logs.truth.values(1,:);
                referenceSensor=run.logs.sensor.values(1,:);
            end
            proofs{n,k}=verifyRun(run,k,referenceTruth,referenceSensor,initials{n}, ...
                policy,variant,nom,nominalAudit,baseline.declaration.weights);
            m=pfcs_metrics(run,struct('controllerTsS',policy.cfg.Ts));
            curves{n,k}=pfcs_performance_series(run,m,"METRICS_POLICY");
            row=metricRow(a,labels(k),m,run);
            row.payload_initial_kg=run.logs.truth.values(1,43);
            row.payload_at_log_end_kg=run.logs.truth.values(end,43);
            row.logical_end_time_s=run.termination.logical_time_s;
            row.payload_at_logical_end_kg=interp1(run.logs.truth.t,run.logs.truth.values(:,43),row.logical_end_time_s,'linear');
            assert(abs(row.payload_at_logical_end_kg-min(2300,1200+7*a.speed_mps*row.logical_end_time_s))<1e-8);
            et=run.logs.environment.t;ef=run.logs.environment.values(:,3);
            beforeEnd=et<=row.logical_end_time_s+1e-9;
            row.force_peak_before_logical_end_n=max(abs(ef(beforeEnd)));
            row.both_force_events_completed=row.logical_end_time_s>=45/a.speed_mps;
            row.force_at_logical_end_n=interp1(et,ef,row.logical_end_time_s,'linear');
            row.payload_min_kg=min(run.logs.truth.values(:,43));
            row.payload_max_kg=max(run.logs.truth.values(:,43));
            row.payload_rate_kg_s=7*a.speed_mps;
            row.observed_duration_s=run.logs.truth.t(end);
            rows=[rows;row]; %#ok<AGROW>
            old=baseline.metrics(baseline.metrics.scenario_order==n & baseline.metrics.controller==labels(k),:);
            assert(height(old)==1);
            change=table(n,string(a.path_id),a.speed_mps,labels(k),old.lateral_rmse_m,row.lateral_rmse_m, ...
                row.lateral_rmse_m-old.lateral_rmse_m,100*(row.lateral_rmse_m/old.lateral_rmse_m-1), ...
                old.lateral_peak_m,row.lateral_peak_m,old.outcome=="SUCCESS" && row.outcome=="SUCCESS", ...
                'VariableNames',{'scenario_order','path_id','speed_mps','controller','undisturbed_rmse_m', ...
                'disturbed_rmse_m','rmse_change_m','rmse_change_percent','undisturbed_peak_m','disturbed_peak_m','full_path_comparable'});
            changes=[changes;change]; %#ok<AGROW>
            assert(abs(sqrt(mean(curves{n,k}.controller.ey_truth_m.^2))-row.lateral_rmse_m)<1e-10);
            put(g,sprintf('analysis_%02d_%d.mat',n,k), ...
                struct('metrics',m,'series',curves{n,k},'proof',proofs{n,k}));
            writeCsv(g,'tracking_metrics.csv',rows); writeCsv(g,'comparison_to_undisturbed.csv',changes);
            fprintf('DISTURBED_MISMATCH_DONE %d/36 outcome=%s completion=%.6f RMSE=%.9f\n', ...
                (n-1)*3+k,row.outcome,row.completion_percent,row.lateral_rmse_m);
            assert(row.termination~="SIMULATION_EXCEPTION", ...
                'Execution failure; preserve the original record and stop without retry.');
            % A returned noncompletion is retained, never replaced by a rerun.
        end
        r=rows(rows.scenario_order==n,:);
        comparison=[comparison;table(n,string(a.path_id),a.speed_mps, ...
            r.lateral_rmse_m(1),r.lateral_rmse_m(2),r.lateral_rmse_m(3), ...
            r.lateral_peak_m(1),r.lateral_peak_m(2),r.lateral_peak_m(3), ...
            all(r.outcome=="SUCCESS"),'VariableNames',{'scenario_order','path_id','speed_mps', ...
            'fixed_rmse_m','mhe_rmse_m','rl_rmse_m','fixed_peak_m','mhe_peak_m','rl_peak_m','full_path_comparable'})]; %#ok<AGROW>
        writeCsv(g,'tracking_comparison.csv',comparison);
        if mod(n,3)==0
            p=n/3; figureFiles(p)=drawPath(g,curves,labels,p,scenarios);
            fprintf('DISTURBED_MISMATCH_FIGURE=%s\n',figureFiles(p));
        end
    end
    assert(height(rows)==36 && isequaln(actorBefore,policy.actor));
    assert(policyHash==fileHash(fullfile(policyDir,'final_state.mat')));
    assert(isequal(protected,hashes(root,protected.path)));
    finalVarying=verified(varyingDir,"report.mat"); finalPolicy=verified(policyDir,"final_state.mat");
    assert(finalVarying.content_tree_sha256==varyingSeal.content_tree_sha256 && ...
        finalPolicy.content_tree_sha256==policySeal.content_tree_sha256);
    put(g,'comparison_data.mat',struct('curves',{curves},'metrics',rows,'comparison',comparison, ...
        'comparison_to_undisturbed',changes,'proofs',{proofs}));
    report=struct('directory',string(directory),'declaration',declaration,'metrics',rows, ...
        'comparison',comparison,'comparison_to_undisturbed',changes,'proofs',{proofs},'figures',figureFiles,'new_simulations',36, ...
        'source_and_runtime_unchanged',true,'actor_updates',0,'critic_updates',0,'conclusion_allowed',false);
    put(g,'report.mat',struct('report',report)); writeReadme(g,rows,comparison,peakForceN);
    pfcs_result_lifecycle('seal',resultRoot,directory,lease);
    disp(comparison); fprintf('DISTURBED_MISMATCH_COMPLETE simulations=36 training=0\n');
catch err
    put(g,'stopped.mat',struct('metrics',rows,'comparison',comparison,'comparison_to_undisturbed',changes,'proofs',{proofs}, ...
        'exception',string(getReport(err,'extended','hyperlinks','off'))));
    pfcs_result_lifecycle('seal',resultRoot,directory,lease); rethrow(err);
end
end

function i=declaredInitial(path,vx,variant)
q=reference_path_eval(path,2); r=reference_config();
p=pfcs_mass_properties(variant.plant.massModel,0);
point=[q.X-.4*sin(q.psi),q.Y+.4*cos(q.psi)];
x=zeros(18,1); x(1:2)=point(:)-(r.controlPointX-p.lr)*[cos(q.psi);sin(q.psi)];
x(3)=q.psi; x(4)=vx; x(7:10)=vx./variant.plant.wheelRadius(:);
i=struct('reference_station_m',2,'control_point_xy_m',point,'state18',x);
end

function proof=verifyRun(run,owner,truth,sensor,initial,policy,variant,nom,audit,weights)
assert(run.meta.truth_isolation_wiring_verified);
cs=run.meta.controller_summary;
assert(~cs.runtime_truth_reads_allowed && ~cs.runtime_plant_parameter_reads_allowed);
truthError=max(abs(run.logs.truth.values(1,:)-truth));
sensorError=max(abs(run.logs.sensor.values(1,:)-sensor));
assert(truthError<1e-10 && sensorError<1e-10);
expectedPayload=min(2300,1200+7*run.config.vx_ref_mps*run.logs.truth.t);
payloadError=max(abs(run.logs.truth.values(:,43)-expectedPayload));
assert(max(run.logs.truth.values(:,43))>1200 && max(run.logs.truth.values(:,43))<=2300+1e-9);
env=run.logs.environment;
expectedForce=interp1(variant.disturbance.time_s,variant.disturbance.lateral_force_n,env.t,'linear');
forceError=max(abs(env.values(:,3)-expectedForce));
heightError=max(abs(env.values(:,6)-variant.disturbance.application_height_m));
otherForceError=max(abs(env.values(:,[2,4,5])),[],'all');
assert(payloadError<1e-9 && forceError<1e-8 && heightError==0 && otherForceError==0);
assert(isequaln(run.meta.plant_variant,rmfield(variant,{'plant','nominal_pfcs'})));
assert(run.meta.plant_summary.mass_kg==9000 && run.meta.plant_summary.payload_kg==1200);
stateError=0; actionError=0; commandError=0;
if owner<=2
    stateError=max(abs(run.meta.initialization.state18-initial.state18));
    assert(stateError<1e-12 && cs.nominal_mass_kg==7800 && ...
        cs.frozen_before_plant_override && ~cs.initial_parameters_copied_from_plant_t0);
    assert(cs.initial_parameter_snapshot_sha256==audit.sha256 && norm(cs.theta0-nom.modelGain,inf)<1e-12);
    assert(isequaln(orderfields(cs.weights),orderfields(weights)));
    h=run.meta.harness;
    assert(h.solver=="ode15s" && h.max_step_s==.01 && h.relative_tolerance==1e-6 && h.absolute_tolerance==1e-8);
else
    assert(~run.meta.training_exploration && run.meta.plant_solver=="ode15s");
    log=run.logs.controller.values; trace=run.logs.policy_trace.values;
    active=log(:,11)>.5 & log(:,5)>.5;
    expected=double(extractdata(predict(policy.actor,dlarray(single(trace(active,1:12).'),'CB'))));
    actionError=max(abs(expected(:)-trace(active,13)));
    prior=[0;trace(1:end-1,14)]; cfg=policy.cfg;
    command=min(max(prior+cfg.action_step_rad*trace(:,13),cfg.action_lower_rad),cfg.action_upper_rad);
    commandError=max(abs(command(active)-trace(active,14)));
    assert(actionError<5e-6 && commandError<1e-9);
end
proof=struct('initial_truth_error',truthError,'initial_sensor_error',sensorError, ...
    'declared_initial_state_error',stateError,'payload_error_kg',payloadError,'external_force_error',forceError, ...
    'force_height_error_m',heightError,'other_force_error',otherForceError, ...
    'frozen_action_error',actionError,'active_command_error',commandError, ...
    'nominal_isolation_verified',true,'truth_only_analysis',true,'learning_updates',0);
end

function row=metricRow(a,label,m,run)
row=table(a.scenario_order,string(a.path_id),a.speed_mps,string(label),string(m.outcome_status), ...
    string(run.termination.logical_reason),m.tracking_path_completion_percent,m.tracking_true_ey_rmse_m, ...
    m.tracking_true_ey_peak_abs_m,rad2deg(m.tracking_true_epsi_rmse_rad), ...
    rad2deg(m.control_command_delta_peak_abs_rad),rad2deg(m.control_actual_delta_peak_abs_rad), ...
    rad2deg(m.control_actual_delta_dot_peak_abs_rad_s),m.constraint_command_angle_sample_count, ...
    m.constraint_command_rate_sample_count,m.constraint_physical_angle_sample_count,m.constraint_physical_rate_sample_count, ...
    'VariableNames',{'scenario_order','path_id','speed_mps','controller','outcome','termination','completion_percent', ...
    'lateral_rmse_m','lateral_peak_m','heading_rmse_deg','command_peak_deg','actual_angle_peak_deg','actual_rate_peak_deg_s', ...
    'command_angle_violations','command_rate_violations','physical_angle_violations','physical_rate_violations'});
end

function png=drawPath(g,curves,labels,p,scenarios)
fig=figure('Visible','off','Color','w','Position',[30,30,1500,1650]);
cleanup=onCleanup(@()close(fig));
layout=tiledlayout(fig,6,3,'TileSpacing','compact','Padding','compact');
names=["直线","左弯","右弯","双 Ω 复合路径"];
title(layout,names(p)+"｜时变失配＋侧向扰动：Fixed-MPC、MHE-MPC、冻结 RL", ...
    'FontName','Microsoft YaHei','FontSize',18);
subtitle(layout,"载荷 1200→2300 kg（7v kg/s）；侧向力 ±"+string(g.peakForceN)+" N，高度 1 m；三列速度 0.8 / 1.25 / 2.0 m/s；已有路径诊断", ...
    'FontName','Microsoft YaHei','FontSize',11);
colors=[0,.35,.7;.1,.55,.3;.87,.24,.08]; styles={'-','--','-.'};
ylabels=["Y / m","横向误差 / m","航向误差 / °","转角命令 / °","实际转角 / °","实际转角速率 / (°/s)"];
for panel=1:6
    for j=1:3
        n=(p-1)*3+j; ax=nexttile(layout); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
        set(ax,'FontName','Microsoft YaHei','FontSize',10);
        if panel==1
            s=curves{n,1}; plot(ax,s.reference.x_m,s.reference.y_m,':','Color',[.25,.25,.25], ...
                'LineWidth',1,'DisplayName','参考');
        else
            yline(ax,0,':','Color',[.65,.65,.65],'HandleVisibility','off');
        end
        for k=1:3
            s=curves{n,k}; x=s.controller.time_from_score_start_s;
            switch panel
                case 1,x=s.truth.control_point_x_m; y=s.truth.control_point_y_m;
                case 2,y=s.controller.ey_truth_m;
                case 3,y=rad2deg(s.controller.epsi_truth_rad);
                case 4,y=rad2deg(s.controller.delta_cmd_rad);
                case 5,x=s.truth.time_from_score_start_s; y=rad2deg(s.truth.delta_rad);
                case 6,x=s.truth.time_from_score_start_s; y=rad2deg(s.truth.delta_dot_rad_s);
            end
            plot(ax,x,y,styles{k},'Color',colors(k,:),'LineWidth',1.25,'DisplayName',labels(k));
        end
        if panel==1
            xlabel(ax,'X / m'); note="";
            if p==1,note="（纵向放大）";else,axis(ax,'equal');end
            title(ax,string(scenarios{n}.row.speed_mps)+" m/s "+note);
            if j==1,legend(ax,'Location','best','FontSize',9);end
        else
            xlabel(ax,'时间 / s');
            offset=curves{n,1}.scoring.start_time_s;
            for eventTime=[15,25,35,45]/scenarios{n}.row.speed_mps-offset
                xline(ax,eventTime,':','Color',[.76,.76,.76],'HandleVisibility','off');
            end
            if panel>=4
                limits=[32,33,16]; lim=limits(panel-3);
                yline(ax,lim,':','Color',[.5,.5,.5],'HandleVisibility','off');
                yline(ax,-lim,':','Color',[.5,.5,.5],'HandleVisibility','off');
            end
        end
        ylabel(ax,ylabels(panel));
    end
end
png=fullfile(g.directory,sprintf('tracking_%d.png',p));
pdf=fullfile(g.directory,sprintf('tracking_%d.pdf',p));
writable(g,png); writable(g,pdf);
exportgraphics(fig,png,'Resolution',240); exportgraphics(fig,pdf,'ContentType','vector');
end

function writeReadme(g,rows,comparison,peakForceN)
file=fullfile(g.directory,'README.md');writable(g,file);f=fopen(file,'w','n','UTF-8');assert(f>=0);
cleanup=onCleanup(@()fclose(f));
fprintf(f,'# 时变未知载荷与侧向扰动：三控制器全场景验证\n\n');
fprintf(f,'载荷完全沿用上一组 min(2300,1200+7*v_ref*t) kg；初始真实总质量9000 kg，名义总质量7800 kg。唯一新增环境因素是车体系侧向力：峰值±%g N，作用高度1 m。由参考速度预生成两段梯形脉冲，名义行驶15–25 m为正向、35–45 m为反向，分别在15–17／23–25 m及35–37／43–45 m线性进入／退出；其余时段为零。这里的行驶距离为v_ref*t，不读取实际进度。该强度是探索性测试值，没有实测风力标定含义。\n\n',peakForceN);
fprintf(f,'四路径×0.8／1.25／2.0 m/s×Fixed-MPC／MHE-MPC／冻结RL，共36次独立仿真。初始进度2 m、横向偏差+0.4 m、航向偏差0，完整十八状态与上一组一致；理想同步测量、侧偏刚度倍率1.10、5Hz、ode15s、权重和约束保持。RL使用用户采用的原第30次Actor更新策略，没有训练或检查点选择。\n\n');
fprintf(f,'实际保存%d条，成功%d条，完整同条件对照%d组；路径完成前两段扰动均已完成的轨迹%d条。终止原因、完成率、误差及四类转向约束见tracking_metrics.csv。失败不重跑，不降低扰动或改变控制器。\n\n',height(rows),sum(rows.outcome=="SUCCESS"),sum(comparison.full_path_comparable),sum(rows.both_force_events_completed));
fprintf(f,'initial_states.csv保存全部初值，plant_parameters.csv保存名义／真实初始参数，payload_schedule.csv与disturbance_schedule.csv保存逐场精确时间表；三控制器共享。payload_at_logical_end_kg是逻辑终止时刻载荷，payload_at_log_end_kg是完整日志末尾载荷，二者明确区分。\n\n');
fprintf(f,'tracking_1至tracking_4分别为直线、左弯、右弯、双Ω，每张含三速度的实际轨迹、横向／航向误差、控制命令、实际转角和速率。时间图灰色竖线标出两段外扰的起止。不平滑、不删峰、不用损失或耗时替代控制效果。\n\n');
fprintf(f,'comparison_to_undisturbed.csv与上一组同路径／速度／控制器配对；仅full_path_comparable为true的行可作完整路径比较。RMSE变化为正表示误差增加，不重跑或覆盖上一组。不得以未完成轨迹的截断RMSE排名。\n\n');
fprintf(f,'控制器运行时只接Sensor；Truth及环境输入日志只用于Analysis。名义参数隔离、RL动作复现、环境时序及受保护源码哈希已核对。已有路径曾用于训练／诊断，本批不称最终盲测，不进入梯度或检查点选择。conclusion_allowed=false，正式资格未推进。\n');
end

function disturbance=forceSchedule(speed,tEnd,peakForceN)
validateattributes(speed,{'numeric'},{'real','scalar','finite','positive'});
validateattributes(tEnd,{'numeric'},{'real','scalar','finite','positive'});
validateattributes(peakForceN,{'numeric'},{'real','scalar','finite','positive'});
assert(tEnd>45/speed,'PFCS:DisturbedComparison:Horizon','Both full force events must fit the declared horizon.');
distance=[0;15;17;23;25;35;37;43;45];
disturbance=struct('time_s',[distance/speed;tEnd], ...
    'lateral_force_n',peakForceN*[0;0;1;1;0;0;-1;-1;0;0],'application_height_m',1);
end

function info=verified(directory,name)
z=load(fullfile(directory,'run_lifecycle.mat'),'run_lifecycle');life=z.run_lifecycle;
assert(life.state=="SEALED" && ~isfolder([char(directory),'.writer.lock']));
at=find(string({life.manifest.relative_path})==name);assert(isscalar(at));
assert(fileHash(fullfile(directory,name))==life.manifest(at).sha256);
info=struct('content_tree_sha256',life.content_tree_sha256);
end
function t=hashes(root,paths)
digest=strings(size(paths));
for k=1:numel(paths),digest(k)=fileHash(fullfile(root,paths(k)));end
t=table(paths,digest,'VariableNames',{'path','sha256'});
end
function value=fileHash(path)
f=fopen(path,'rb'); assert(f>=0,'Missing declared source: %s',path);
cleanup=onCleanup(@()fclose(f));
h=java.security.MessageDigest.getInstance('SHA-256'); h.update(fread(f,inf,'*uint8'));
value=string(lower(reshape(dec2hex(typecast(h.digest(),'uint8'),2).',1,[])));
end
function writable(g,path)
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,path);
end
function put(g,name,value)
target=fullfile(g.directory,name); writable(g,target); save(target,'-struct','value','-v7.3');
end
function writeCsv(g,name,value)
target=fullfile(g.directory,name); writable(g,target); writetable(value,target);
end
