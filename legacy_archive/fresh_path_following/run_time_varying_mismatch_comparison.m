function report=run_time_varying_mismatch_comparison()
%RUN_TIME_VARYING_MISMATCH_COMPARISON Frozen controllers and a capped payload ramp.
% User-approved diagnostic matrix; no learning, tuning, or formal conclusions.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
entryStatic=checkcode(mfilename('fullpath'),'-id'); assert(isempty(entryStatic),'Static checks must pass before simulation.');
fixedDir=fullfile(root,'results','plant_mismatch','fixed_parameter_mismatch','payload_1200kg_20260915_181617_848');
policyDir=fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527');
fixedSeal=verified(fixedDir); policySeal=verified(policyDir);
assert(fixedSeal.content_tree_sha256=="68550365cf1f727a6b33c5787856f70182f68f3a0e9a5cc69ea6ed9bc98570c1");
z=load(fullfile(fixedDir,'report.mat'),'report'); baseline=z.report;
assert(height(baseline.metrics)==36 && all(baseline.metrics.outcome=="SUCCESS"));
z=load(fullfile(policyDir,'final_state.mat'),'state'); state=z.state;
assert(state.actor_step==30 && state.cfg.Ts==.2 && state.cfg.protocol.plant_solver=="ode15s");
policy=struct('schema_version',"PFCS_RL_TD3_PREVIEW_POLICY_V1",'cfg',state.cfg, ...
    'actor',state.actor,'UseExplorationPolicy',false);
actorBefore=policy.actor;
policyHash=fileHash(fullfile(policyDir,'final_state.mat'));
assert(policyHash=="d9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6");
sources=baseline.declaration.protected_sources;
assert(isequal(sources,hashes(root,sources.path)),'Sources differ from the sealed constant-load study.');
protected=hashes(root,unique([sources.path;"src/plant_time_varying_mismatch.m"; ...
    "run_time_varying_mismatch_comparison.m"],'stable'));
nominalPFCS=baseline.declaration.variant.nominal_pfcs;
[nom,nominalAudit]=fixed_mpc_initial_parameter_snapshot(nominalPFCS);
assert(nominalAudit.sha256=="df5c341aa2aaca23dee6fa1ecb2771f631c3331584d0bdcf9ef4e542c50ebc6f");
actual=pfcs_mass_properties(baseline.declaration.variant.plant.massModel,0);
assert(nom.m==7800 && actual.m==9000 && actual.mg==1200);
scenarios=baseline.declaration.scenarios; assert(numel(scenarios)==12);
initial=struct('ey',.4,'ePsi',0,'s',2);
initials=cell(12,1); initialTable=table(); variants=cell(12,1); schedules=table();
for n=1:12
    a=scenarios{n}.row;
    assert(a.scenario_order==n && a.rho_calpha==1.10 && a.initial_ey_m==.4 && a.initial_epsi_rad==0);
    assert(a.sensor_profile_id=="SENS-IDEAL-SYNC" && ismember(a.speed_mps,[.8,1.25,2]));
    rate=7*a.speed_mps; capTime=(2300-1200)/rate;
    times=unique([0;min(capTime,a.requested_duration_s);a.requested_duration_s]);
    payload=min(2300,1200+rate*times);
    variant=plant_time_varying_mismatch(nominalPFCS,times,payload); variants{n}=variant;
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
    assert(all(forcing.lateral_force_data(:,2)==0) && forcing.height_m==0);
    initials{n}=declaredInitial(scenarios{n}.path,a.speed_mps,variant);
    assert(isequaln(initials{n},baseline.declaration.initializations{n}),'Initial state differs from the fixed-load study.');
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
resultRoot=fullfile(root,'results','plant_mismatch','time_varying_mismatch');
assert(isfolder(resultRoot));
directory=fullfile(resultRoot,"payload_ramp_1200_to_2300_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
labels=["Fixed-MPC","MHE-MPC","冻结 RL"];
declaration=struct('purpose',"TIME_VARYING_UNKNOWN_PAYLOAD_TRACKING_DIAGNOSIS", ...
    'dataset_role',"KNOWN_PATHS_TIME_VARYING_PAYLOAD_DIAGNOSTIC",'conclusion_allowed',false, ...
    'fixed_load_source',string(fixedDir),'fixed_load_tree_sha256',fixedSeal.content_tree_sha256, ...
    'static_check_passed',true,'payload_initial_kg',1200,'payload_cap_kg',2300,'payload_per_nominal_m_kg',7, ...
    'policy_source',string(policyDir),'policy_tree_sha256',policySeal.content_tree_sha256, ...
    'policy_file_sha256',policyHash,'protected_sources',protected, ...
    'scenarios',{scenarios},'initial',initial,'initializations',{initials}, ...
    'variants',{variants},'nominal_snapshot_sha256',nominalAudit.sha256,'parameters',parameters, ...
    'payload_schedules',schedules,'reference_speed_drives_schedule',true, ...
    'weights',baseline.declaration.weights,'new_simulations',36,'reused_simulations',0, ...
    'actor_updates',0,'critic_updates',0,'failure_policy',"PRESERVE_AND_STOP_ON_FIRST_EXECUTION_OR_INTEGRITY_FAILURE_NO_RETRY", ...
    'constraint_policy',"REPORT_UNCHANGED_LIMITS_NO_RETUNING",'wall_limits_s',baseline.declaration.wall_limits_s);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,declaration);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease));
harnessCleanup=onCleanup(@()fixed_mpc_scenario_runner('reset'));
g=struct('root',resultRoot,'directory',directory,'lease',lease);
put(g,'declaration.mat',struct('declaration',declaration));
writeCsv(g,'initial_states.csv',initialTable); writeCsv(g,'plant_parameters.csv',parameters);
writeCsv(g,'payload_schedule.csv',schedules); put(g,'static_checks.mat',struct('issues',{entryStatic}));
fprintf('TIME_VARYING_MISMATCH_DIRECTORY=%s\n',directory); disp(parameters);
rows=table(); proofs=cell(12,3); curves=cell(12,3); comparison=table(); changes=table();
figureFiles=strings(4,1);
try
    for n=1:12
        d=scenarios{n}; a=d.row; variant=variants{n}; referenceTruth=[]; referenceSensor=[];
        for k=1:3
            ctx=struct('tuning_set_id',"TIME_VARYING_PAYLOAD_DIAGNOSTIC",'candidate_id',"gentle_tracking", ...
                'phase',"NOMINAL_CANDIDATE",'weights',baseline.declaration.weights);
            fprintf('TIME_VARYING_MISMATCH_START %d/36 path=%s speed=%.2f controller=%s\n', ...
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
                        'study_purpose',"TIME_VARYING_UNKNOWN_PAYLOAD_TRACKING_DIAGNOSIS",'conclusion_allowed',false);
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
            row.payload_final_kg=run.logs.truth.values(end,43);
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
                'VariableNames',{'scenario_order','path_id','speed_mps','controller','constant_rmse_m', ...
                'varying_rmse_m','rmse_change_m','rmse_change_percent','constant_peak_m','varying_peak_m','full_path_comparable'});
            changes=[changes;change]; %#ok<AGROW>
            assert(abs(sqrt(mean(curves{n,k}.controller.ey_truth_m.^2))-row.lateral_rmse_m)<1e-10);
            put(g,sprintf('analysis_%02d_%d.mat',n,k), ...
                struct('metrics',m,'series',curves{n,k},'proof',proofs{n,k}));
            writeCsv(g,'tracking_metrics.csv',rows); writeCsv(g,'comparison_to_constant.csv',changes);
            fprintf('TIME_VARYING_MISMATCH_DONE %d/36 outcome=%s completion=%.6f RMSE=%.9f\n', ...
                (n-1)*3+k,row.outcome,row.completion_percent,row.lateral_rmse_m);
            assert(row.termination=="PATH_END_REACHED", ...
                'A trajectory did not reach the path end; preserve results without retry or retuning.');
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
            fprintf('TIME_VARYING_MISMATCH_FIGURE=%s\n',figureFiles(p));
        end
    end
    assert(height(rows)==36 && isequaln(actorBefore,policy.actor));
    assert(policyHash==fileHash(fullfile(policyDir,'final_state.mat')));
    assert(isequal(protected,hashes(root,protected.path)));
    finalFixed=verified(fixedDir); finalPolicy=verified(policyDir);
    assert(finalFixed.content_tree_sha256==fixedSeal.content_tree_sha256 && ...
        finalPolicy.content_tree_sha256==policySeal.content_tree_sha256);
    put(g,'comparison_data.mat',struct('curves',{curves},'metrics',rows,'comparison',comparison, ...
        'comparison_to_constant',changes,'proofs',{proofs}));
    report=struct('directory',string(directory),'declaration',declaration,'metrics',rows, ...
        'comparison',comparison,'comparison_to_constant',changes,'proofs',{proofs},'figures',figureFiles,'new_simulations',36, ...
        'source_and_runtime_unchanged',true,'actor_updates',0,'critic_updates',0,'conclusion_allowed',false);
    put(g,'report.mat',struct('report',report)); writeReadme(g,rows,comparison);
    pfcs_result_lifecycle('seal',resultRoot,directory,lease);
    disp(comparison); fprintf('TIME_VARYING_MISMATCH_COMPLETE simulations=36 training=0\n');
catch err
    put(g,'stopped.mat',struct('metrics',rows,'comparison',comparison,'comparison_to_constant',changes,'proofs',{proofs}, ...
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
forceError=max(abs(env.values(:,2:6)),[],'all');
assert(payloadError<1e-9 && forceError==0);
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
title(layout,names(p)+"｜时变参数失配：Fixed-MPC、MHE-MPC、冻结 RL", ...
    'FontName','Microsoft YaHei','FontSize',18);
subtitle(layout,'载荷初始 1200 kg、上限 2300 kg，增长率 7v kg/s；三列速度 0.8 / 1.25 / 2.0 m/s；诊断验证', ...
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

function writeReadme(g,rows,comparison)
file=fullfile(g.directory,'README.md'); writable(g,file); f=fopen(file,'w','n','UTF-8'); assert(f>=0);
cleanup=onCleanup(@()fclose(f));
fprintf(f,'# 时变未知参数失配：1200 kg 起始载荷的渐增验证\n\n');
fprintf(f,'用户批准工况：载荷按 min(2300,1200+7*v_ref*t) kg 变化，初始总质量 9000 kg，最大 10100 kg；两套 MPC 初始名义总质量 7800 kg。原质量模型统一计算质心、惯量和轴距分配，无附加外力。7 kg/m 为批准的仿真测试值，不是实测装载率。\n\n');
fprintf(f,'四路径 × 0.8、1.25、2.0 m/s × 三种控制器，全部为新仿真；路径进度初值 2 m、横向偏差 +0.4 m、航向偏差 0。理想同步测量、侧偏刚度倍率 1.10、ode15s 及原权重约束。\n\n');
fprintf(f,'完整十八状态初值及名义／初始实际参数见 initial_states.csv、plant_parameters.csv；每个工况的载荷节点与对应质量属性见 payload_schedule.csv。跟踪点沿参考法线偏移 0.4 m，再按实际载荷质心换算全局质心坐标；横向速度、横摆角速度、转角和转角速率初始为零，车轮转速按车速除轮径设置。\n\n');
fprintf(f,'Fixed-MPC 保持原名义模型；MHE-MPC 使用原独立控制核心和联合估计版本；RL 使用用户最终采用的第 30 次 Actor 更新策略。零训练、零检查点选择，控制器运行时只接测量信息。原运行器沿用权重上下文的历史元数据标签，本次用途以本声明的时变载荷诊断为准，未进行权重搜索。\n\n');
fprintf(f,'本次保存 %d 条轨迹，成功 %d 条，完整可比配对 %d 组。逐场 RMSE、峰值、完成率及四类约束违反见 tracking_metrics.csv；配对表见 tracking_comparison.csv。\n\n', ...
    height(rows),sum(rows.outcome=="SUCCESS"),sum(comparison.full_path_comparable));
fprintf(f,'tracking_1 至 tracking_4 为直线、左弯、右弯、双 Ω。每张包含三速度的实际轨迹、横向／航向误差、命令、实际转角和速率；直线纵向放大已注明，弯道等比例，不平滑、删峰或补齐数据。\n\n');
fprintf(f,'载荷时间表在仿真前由参考速度生成，三控制器共用，不读取实际进度或跟踪表现。到达终点时刻不同可产生不同的终点载荷；tracking_metrics.csv 保存各轨迹实际载荷范围及终点值。\n');
fprintf(f,'\ncomparison_to_constant.csv 与上一组同路径／速度／控制器配对，rmse_change_percent 为正表示误差增加；不重跑或覆盖上一组。两组后续载荷大小也不同，差异不能单独归因于变化率。\n\n');
fprintf(f,'这些路径已有诊断及教师数据用途，本次不称最终盲测。载荷测试值不替代实车参数验证；单一增长曲线不代表全部时变不确定性，也不证明其他参数失配或外扰鲁棒性。conclusion_allowed=false。\n');
end

function info=verified(directory)
info=pfcs_result_lifecycle('inspect',fileparts(directory),directory);
assert(info.state=="SEALED" && info.integrity_status=="MATCH" && ~info.writer_lock_present);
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
