function report=run_rl_td3_current_tracking_simulation()
%RUN_RL_TD3_CURRENT_TRACKING_SIMULATION Two fresh closed loops, no learning.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
source=fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527');
files=["initial_state.mat","final_state.mat"]; states=cell(1,2); sourceHash=strings(1,2);
for k=1:2
    sourceHash(k)=fileHash(fullfile(source,files(k)));
    z=load(fullfile(source,files(k)),'state'); states{k}=z.state;
end
cfg=states{2}.cfg;
assert(isequaln(states{1}.cfg,cfg) && states{1}.actor_step==0 && states{2}.actor_step==30);
assert(cfg.Ts==.2 && cfg.protocol.plant_solver=="ode15s");
path=rl_td3_build_path('straight'); speed=.8; seed=2026091501;
initial=struct('ey',.75,'ePsi',deg2rad(-4.5),'s',2);
duration=(path.totalLength-initial.s)/speed+30;
labels=["BC 基线","最新 RL 策略"];
identity=struct('source_directory',string(source),'source_files',files,'source_file_sha256',sourceHash, ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'path',"straight",'speed_m_s',speed,'initial',initial,'seed',seed, ...
    'max_simulations',2,'actor_updates',0,'critic_updates',0, ...
    'purpose',"FRESH_CLOSED_LOOP_CURRENT_RL_VS_BC_NO_LEARNING", ...
    'stop_rule',"PRESERVE_FAILURE_NO_AUTOMATIC_SIMULATION_RETRY");
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(resultRoot,char("current_tracking_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
runtimeFiles=["src/rl_td3_scenario_runner.m","src/rl_td3_preview_controller_sfun.m", ...
    "src/rl_td3_preview_learner.m","src/rl_td3_preview_observation.m", ...
    "src/rl_td3_observation.m","src/rl_td3_preview_action.m", ...
    "src/pfcs_metrics.m","src/pfcs_performance_series.m","src/rl_td3_build_path.m"];
runtimeHash=strings(size(runtimeFiles));
for k=1:numel(runtimeFiles),runtimeHash(k)=fileHash(fullfile(root,runtimeFiles(k)));end
put(g,'declaration.mat',struct('identity',identity,'cfg',cfg,'labels',labels, ...
    'runtime_files',runtimeFiles,'runtime_sha256',runtimeHash));
originalRng=rng; restoreRng=onCleanup(@()rng(originalRng)); %#ok<NASGU>
rows=table(); runs=cell(1,2); curves=cell(1,2); proofs=cell(1,2);
fprintf('CURRENT_TRACKING_DIRECTORY=%s\n',directory);
try
    for k=1:2
        policy=rl_td3_preview_learner('policy',states{k}); actorBefore=policy.actor;
        context=struct('training_exploration',false,'plant_solver',cfg.protocol.plant_solver, ...
            'wall_clock_limit_s',max(cfg.protocol.wall_clock_limit_s,2*duration), ...
            'study_purpose',"CURRENT_RL_AND_BC_FRESH_TRACKING",'conclusion_allowed',false, ...
            'policy_artifact',struct('role',"FROZEN_"+string(k),'run_id',"small_joint_20260914_212745_527", ...
            'directory',string(source)));
        put(g,sprintf('attempt_%d.mat',k),struct('policy_label',labels(k),'source_file',files(k),'initial',initial));
        fprintf('FRESH_TRACKING_START policy=%d/2 actor_updates=0\n',k);
        rng(seed,'twister');
        run=rl_td3_scenario_runner(path,speed,'empty','SENS-IDEAL-SYNC',seed,initial,duration, ...
            policy,struct('rhoCalpha',cfg.protocol.rho_calpha),context);
        put(g,sprintf('raw_%d.mat',k),struct('run',run,'policy_label',labels(k),'source_file',files(k)));
        assert(isequaln(actorBefore,policy.actor));
        proof=verifyPolicy(run,policy);
        m=pfcs_metrics(run,struct('controllerTsS',cfg.Ts));
        series=pfcs_performance_series(run,m,"METRICS_POLICY");
        put(g,sprintf('analysis_%d.mat',k),struct('metrics',m,'series',series,'proof',proof));
        rows=[rows;table(labels(k),string(m.outcome_status),string(run.termination.logical_reason), ...
            m.tracking_path_completion_percent,m.tracking_true_ey_rmse_m, ...
            rad2deg(m.tracking_true_epsi_rmse_rad),rad2deg(m.control_command_delta_peak_abs_rad), ...
            rad2deg(m.control_actual_delta_peak_abs_rad),rad2deg(m.control_actual_delta_dot_peak_abs_rad_s), ...
            m.constraint_command_angle_sample_count+m.constraint_command_rate_sample_count+ ...
            m.constraint_physical_angle_sample_count+m.constraint_physical_rate_sample_count, ...
            'VariableNames',{'policy','outcome','termination','completion_percent','lateral_rmse_m', ...
            'heading_rmse_deg','peak_command_deg','peak_actual_angle_deg','peak_actual_rate_deg_s','constraint_violations'})]; %#ok<AGROW>
        runs{k}=run; curves{k}=series; proofs{k}=proof;
        fprintf('FRESH_TRACKING_FINISHED policy=%d outcome=%s lateral_RMSE=%.12g\n',k,string(m.outcome_status),m.tracking_true_ey_rmse_m);
    end
    initialTruthError=max(abs(runs{1}.logs.truth.values(1,:)-runs{2}.logs.truth.values(1,:)));
    initialSensorError=max(abs(runs{1}.logs.sensor.values(1,:)-runs{2}.logs.sensor.values(1,:)));
    assert(isequaln(runs{1}.config,runs{2}.config) && isequaln(runs{1}.path,runs{2}.path) && ...
        isequaln(runs{1}.meta.plant_summary,runs{2}.meta.plant_summary) && ...
        isequaln(runs{1}.meta.plant_solver_settings,runs{2}.meta.plant_solver_settings) && ...
        max(initialTruthError,initialSensorError)<1e-10);
    for k=1:2,assert(fileHash(fullfile(source,files(k)))==sourceHash(k));end
    for k=1:numel(runtimeFiles),assert(fileHash(fullfile(root,runtimeFiles(k)))==runtimeHash(k));end
    png=drawTracking(g,curves,labels);
    report=struct('directory',string(directory),'identity',identity,'metrics',rows,'proofs',{proofs}, ...
        'initial_truth_error',initialTruthError,'initial_sensor_error',initialSensorError, ...
        'same_conditions',true,'source_and_runtime_unchanged',true,'new_simulations',2, ...
        'actor_updates',0,'critic_updates',0,'policy_replaced',false,'conclusion_allowed',false, ...
        'lateral_improvement_percent',100*(1-rows.lateral_rmse_m(2)/rows.lateral_rmse_m(1)), ...
        'tracking_png',string(png));
    put(g,'report.mat',struct('report',report));
    target=fullfile(directory,'tracking_metrics.csv'); writable(g,target); writetable(rows,target);
    target=fullfile(directory,'README.md'); writable(g,target);
    f=fopen(target,'w','n','UTF-8'); assert(f>=0); closeFile=onCleanup(@()fclose(f));
    fprintf(f,'# 最新 RL 与 BC 的新路径跟踪仿真\n\n');
    fprintf(f,'本次真实运行两条新闭环轨迹：60 m 直线，0.8 m/s，从 s=2 m、横向 +0.75 m、航向 -4.5 度开始。\n\n');
    fprintf(f,'策略来自已封存小规模联合训练的 initial_state.mat 与 final_state.mat；本次 Actor 和 Critic 更新均为零。\n\n');
    fprintf(f,'BC 横向 RMSE %.12g m；RL %.12g m；变化 %.9g%%。均使用既有评分口径。\n\n', ...
        rows.lateral_rmse_m(1),rows.lateral_rmse_m(2),report.lateral_improvement_percent);
    fprintf(f,'同条件初始化、冻结策略命令复现、控制器 Truth 隔离接线、来源与运行源码未变检查通过。约束、完成及失败原样记录。\n\n');
    fprintf(f,'图中包含实际轨迹、真实横向／航向误差、命令、实际转角与速率；XY 不等比例并已注明，失败后不补线。图来自本次 raw_1.mat 和 raw_2.mat，不复用旧曲线。\n\n');
    fprintf(f,'本次为诊断仿真，不是最终盲测，不替换策略，不证明 Critic 修正带来控制收益，conclusion_allowed=false。\n');
    clear closeFile;
    pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);
    disp(rows); fprintf('CURRENT_TRACKING_COMPLETE\n');
catch err
    failure=struct('exception',string(getReport(err,'extended','hyperlinks','off')), ...
        'metrics',rows,'actor_updates',0,'critic_updates',0,'conclusion_allowed',false);
    put(g,'stopped.mat',struct('report',failure));
    pfcs_result_lifecycle('seal',g.root,g.directory,g.lease); rethrow(err);
end
end

function proof=verifyPolicy(run,policy)
c=run.logs.controller.values; trace=run.logs.policy_trace.values;
active=c(:,11)>.5 & c(:,5)>.5; expected=zeros(size(trace,1),1);
expected(active)=double(extractdata(predict(policy.actor,dlarray(single(trace(active,1:12).'),'CB')))).';
actionError=max(abs(expected-trace(:,13)));
prior=[0;trace(1:end-1,14)]; cfg=policy.cfg;
command=min(max(prior+cfg.action_step_rad*trace(:,13),cfg.action_lower_rad),cfg.action_upper_rad);
commandError=max(abs(command-trace(:,14)));
assert(actionError<5e-6 && commandError<1e-9 && ~run.meta.training_exploration && ...
    run.meta.truth_isolation_wiring_verified);
proof=struct('frozen_policy_error',actionError,'command_publication_error',commandError, ...
    'runtime_truth_input',false,'exploration',false,'learning_updates',0);
end

function png=drawTracking(g,curves,labels)
fig=figure('Visible','off','Color','w','Position',[80,80,1500,1200]);
cleanup=onCleanup(@()close(fig)); %#ok<NASGU>
layout=tiledlayout(fig,3,2,'TileSpacing','compact','Padding','compact');
title(layout,'本次路径跟踪仿真：最新 RL 与 BC｜0.8 m/s，初始横向 +0.75 m', ...
    'FontName','Microsoft YaHei','FontSize',17);
colors=[.08,.35,.75;.86,.25,.09]; styles={'-','--'};
for panel=1:6
    ax=nexttile(layout); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
    set(ax,'FontName','Microsoft YaHei','FontSize',12);
    if panel==1
        plot(ax,curves{1}.reference.x_m,curves{1}.reference.y_m,':','Color',[.25,.25,.25],'LineWidth',1.3,'DisplayName','参考路径');
    else
        yline(ax,0,':','Color',[.45,.45,.45],'HandleVisibility','off');
    end
    for k=1:2
        s=curves{k}; x=s.controller.time_from_score_start_s;
        switch panel
            case 1,x=s.truth.control_point_x_m; y=s.truth.control_point_y_m;
            case 2,y=s.controller.ey_truth_m;
            case 3,y=rad2deg(s.controller.epsi_truth_rad);
            case 4,y=rad2deg(s.controller.delta_cmd_rad);
            case 5,x=s.truth.time_from_score_start_s; y=rad2deg(s.truth.delta_rad);
            case 6,x=s.truth.time_from_score_start_s; y=rad2deg(s.truth.delta_dot_rad_s);
        end
        plot(ax,x,y,styles{k},'Color',colors(k,:),'LineWidth',1.7,'DisplayName',labels(k));
        if string(s.summary.outcome_status)~="SUCCESS"
            plot(ax,x(end),y(end),'x','Color',colors(k,:),'MarkerSize',10,'LineWidth',2,'HandleVisibility','off');
        end
    end
    if panel==1
        xlabel(ax,'X / m'); ylabel(ax,'Y / m'); title(ax,'实际轨迹（横纵比例不同）'); legend(ax,'Location','northeast');
    else
        xlabel(ax,'时间 / s');
        names={'','横向误差 / m','航向误差 / °','转角命令 / °','实际转角 / °','实际转角速率 / (°/s)'};
        ylabel(ax,names{panel});
    end
end
png=fullfile(g.directory,'tracking_comparison.png'); pdf=fullfile(g.directory,'tracking_comparison.pdf');
writable(g,png); writable(g,pdf);
exportgraphics(fig,png,'Resolution',400); exportgraphics(fig,pdf,'ContentType','vector');
end

function writable(g,path)
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,path);
end

function put(g,name,value)
target=fullfile(g.directory,name); writable(g,target); save(target,'-struct','value','-v7.3');
end

function value=fileHash(path)
f=fopen(path,'rb'); assert(f>=0,'Missing declared file: %s',path);
cleanup=onCleanup(@()fclose(f)); %#ok<NASGU>
h=java.security.MessageDigest.getInstance('SHA-256'); h.update(fread(f,inf,'*uint8'));
value=string(lower(reshape(dec2hex(typecast(h.digest(),'uint8'),2).',1,[])));
end
