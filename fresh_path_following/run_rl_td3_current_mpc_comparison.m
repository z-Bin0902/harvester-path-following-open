function report=run_rl_td3_current_mpc_comparison()
%RUN_RL_TD3_CURRENT_MPC_COMPARISON Frozen latest actor, current paired MPCs.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
mpcDir=fullfile(root,'results','mhe_joint_validation','tracking_matrix_20260912_183857_680');
policyDir=fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527');
mpcSeal=verified(mpcDir); policySeal=verified(policyDir);
z=load(fullfile(mpcDir,'report.mat'),'report'); baseline=z.report;
z=load(fullfile(policyDir,'final_state.mat'),'state'); state=z.state;
assert(state.actor_step==30 && state.cfg.Ts==.2 && state.cfg.protocol.plant_solver=="ode15s");
policy=struct('schema_version',"PFCS_RL_TD3_PREVIEW_POLICY_V1",'cfg',state.cfg, ...
    'actor',state.actor,'UseExplorationPolicy',false);
policyHash=fileHash(fullfile(policyDir,'final_state.mat')); actorBefore=policy.actor;
sources=baseline.declaration.source_hashes;
sources=sources(~startsWith(sources.path,"tests/"),:);
assert(isequal(sources,hashes(root,sources.path)),'Current MPC/Plant sources differ from sealed baseline.');
extras=["src/rl_td3_scenario_runner.m";"src/rl_td3_preview_controller_sfun.m"; ...
    "src/rl_td3_preview_observation.m";"src/rl_td3_observation.m"; ...
    "src/rl_td3_preview_action.m";"src/pfcs_metrics.m";"src/pfcs_performance_series.m"; ...
    "src/reference_config.m";"src/sensor_config.m";"run_rl_td3_current_mpc_comparison.m"];
protected=hashes(root,unique([sources.path;extras],'stable'));
assert(height(baseline.summary)==24 && numel(baseline.declaration.scenarios)==12);
labels=["Fixed-MPC","MHE-MPC","最新 RL"];
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(resultRoot,"current_mpc_tracking_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
declaration=struct('mpc_source',string(mpcDir),'mpc_tree_sha256',mpcSeal.content_tree_sha256, ...
    'policy_source',string(policyDir),'policy_tree_sha256',policySeal.content_tree_sha256, ...
    'policy_file_sha256',policyHash,'actor_step',state.actor_step,'protected_sources',protected, ...
    'scenarios',{baseline.declaration.scenarios},'wall_limits_s',baseline.declaration.wall_limits_s, ...
    'new_rl_simulations',12,'reused_mpc_simulations',24,'actor_updates',0,'critic_updates',0, ...
    'dataset_role',"KNOWN_SCENARIO_DIAGNOSTIC_REGRESSION",'conclusion_allowed',false, ...
    'failure_policy',"KEEP_FAILURE_NO_RETRY_CONTINUE_OTHER_PREDECLARED_SCENARIOS");
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,declaration);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease));
g=struct('root',resultRoot,'directory',directory,'lease',lease);
put(g,'declaration.mat',struct('declaration',declaration));
fprintf('CURRENT_MPC_COMPARISON_DIRECTORY=%s\n',directory);
rows=table(); proofs=cell(12,1); curves=cell(12,3); failureCount=0;
try
    for n=1:12
        d=declaration.scenarios{n}; a=d.row;
        assert(a.rho_calpha==policy.cfg.protocol.rho_calpha && a.initial_ey_m==.4 && a.initial_epsi_rad==0);
        refs=cell(1,2);
        for owner=1:2
            file=fullfile(mpcDir,'scenarios',sprintf('case_%d_%d.mat',n,owner));
            z=load(file,'record'); refs{owner}=z.record.run;
            assert(isequaln(z.record.declaration,a) && isequaln(refs{owner}.meta.request.path,d.path));
            h=refs{owner}.meta.harness;
            assert(h.solver=="ode15s" && h.max_step_s==.01 && h.relative_tolerance==1e-6 && h.absolute_tolerance==1e-8);
            cs=refs{owner}.meta.controller_summary;
            assert(refs{owner}.meta.truth_isolation_wiring_verified && ~cs.runtime_truth_reads_allowed && ...
                ~cs.runtime_plant_parameter_reads_allowed);
            assert(isequaln(orderfields(cs.weights),orderfields(baseline.declaration.weights)));
            m=pfcs_metrics(refs{owner},struct('controllerTsS',policy.cfg.Ts));
            curves{n,owner}=pfcs_performance_series(refs{owner},m,"METRICS_POLICY");
            row=metricRow(a,labels(owner),m,refs{owner});
            old=baseline.summary(baseline.summary.scenario_order==n & baseline.summary.controller==labels(owner),:);
            assert(height(old)==1 && abs(old.truth_ey_rmse_m-row.lateral_rmse_m)<1e-10);
            assert(abs(sqrt(mean(curves{n,owner}.controller.ey_truth_m.^2))-row.lateral_rmse_m)<1e-10);
            rows=[rows;row]; %#ok<AGROW>
        end
        assert(isequaln(refs{1}.config,refs{2}.config) && ...
            max(abs(refs{1}.logs.truth.values(1,:)-refs{2}.logs.truth.values(1,:)))<1e-10);
        initial=struct('ey',a.initial_ey_m,'ePsi',a.initial_epsi_rad,'s',2);
        artifact=struct('role',"FROZEN_FINAL_ACTOR_STEP_30",'run_id',"small_joint_20260914_212745_527", ...
            'directory',string(policyDir),'lifecycle_state',"SEALED",'integrity_status',"MATCH", ...
            'content_tree_sha256',string(policySeal.content_tree_sha256));
        context=struct('training_exploration',false,'plant_solver',"ode15s", ...
            'wall_clock_limit_s',declaration.wall_limits_s(n),'policy_artifact',artifact, ...
            'study_purpose',"CURRENT_RL_MPC_KNOWN_SCENARIO_COMPARISON",'conclusion_allowed',false);
        put(g,sprintf('attempt_%02d.mat',n),struct('scenario',a,'context',context,'initial',initial));
        fprintf('RL_START %d/12 path=%s speed=%.2f\n',n,string(a.path_id),a.speed_mps);
        run=[];
        try
            run=rl_td3_scenario_runner(d.path,a.speed_mps,a.load_id,a.sensor_profile_id,a.random_seed, ...
                initial,a.requested_duration_s,policy,struct('rhoCalpha',a.rho_calpha),context);
        catch err
            failureCount=failureCount+1;
            put(g,sprintf('execution_failure_%02d.mat',n),struct('scenario',a, ...
                'exception',string(getReport(err,'extended','hyperlinks','off'))));
            if failureCount>=2, rethrow(err); end
        end
        if isempty(run), continue; end
        put(g,sprintf('raw_rl_%02d.mat',n),struct('run',run,'scenario',a));
        proofs{n}=verifyPair(run,refs,policy,a,d.path);
        m=pfcs_metrics(run,struct('controllerTsS',policy.cfg.Ts));
        curves{n,3}=pfcs_performance_series(run,m,"METRICS_POLICY");
        row=metricRow(a,labels(3),m,run); rows=[rows;row]; %#ok<AGROW>
        assert(abs(sqrt(mean(curves{n,3}.controller.ey_truth_m.^2))-row.lateral_rmse_m)<1e-10);
        put(g,sprintf('analysis_%02d.mat',n),struct('metrics',m,'series',{curves(n,:)},'proof',proofs{n}));
        writable(g,fullfile(directory,'tracking_metrics.csv')); writetable(rows,fullfile(directory,'tracking_metrics.csv'));
        fprintf('RL_DONE %d/12 outcome=%s completion=%.6f RMSE=%.9f\n',n,row.outcome,row.completion_percent,row.lateral_rmse_m);
    end
    assert(isequaln(actorBefore,policy.actor) && policyHash==fileHash(fullfile(policyDir,'final_state.mat')));
    assert(isequal(protected,hashes(root,protected.path)));
    finalMpc=verified(mpcDir); finalPolicy=verified(policyDir);
    assert(finalMpc.content_tree_sha256==mpcSeal.content_tree_sha256 && finalPolicy.content_tree_sha256==policySeal.content_tree_sha256);
    comparison=table();
    for n=1:12
        r=rows(rows.scenario_order==n,:); a=declaration.scenarios{n}.row;
        if height(r)~=3, continue; end
        comparison=[comparison;table(n,string(a.path_id),a.speed_mps,r.lateral_rmse_m(1),r.lateral_rmse_m(2),r.lateral_rmse_m(3), ...
            r.completion_percent(1),r.completion_percent(2),r.completion_percent(3),r.outcome(3),all(r.outcome=="SUCCESS"), ...
            'VariableNames',{'scenario_order','path_id','speed_mps','fixed_rmse_m','mhe_rmse_m','rl_rmse_m', ...
            'fixed_completion_percent','mhe_completion_percent','rl_completion_percent','rl_outcome','full_path_comparable'})]; %#ok<AGROW>
    end
    put(g,'comparison_data.mat',struct('curves',{curves},'metrics',rows,'comparison',comparison,'proofs',{proofs}));
    writable(g,fullfile(directory,'tracking_comparison.csv')); writetable(comparison,fullfile(directory,'tracking_comparison.csv'));
    figureFiles=strings(4,1);
    for p=1:4, figureFiles(p)=drawPath(g,curves,labels,p,declaration.scenarios); end
    report=struct('directory',string(directory),'declaration',declaration,'metrics',rows,'comparison',comparison, ...
        'proofs',{proofs},'new_simulations',sum(rows.controller==labels(3)),'reused_simulations',24, ...
        'figures',figureFiles,'source_and_runtime_unchanged',true,'actor_updates',0,'critic_updates',0, ...
        'conclusion_allowed',false,'infrastructure_failures',failureCount);
    put(g,'report.mat',struct('report',report));
    writeReadme(g,comparison);
    pfcs_result_lifecycle('seal',resultRoot,directory,lease);
    disp(comparison); fprintf('CURRENT_MPC_COMPARISON_COMPLETE\n');
catch err
    put(g,'stopped.mat',struct('metrics',rows,'exception',string(getReport(err,'extended','hyperlinks','off'))));
    pfcs_result_lifecycle('seal',resultRoot,directory,lease); rethrow(err);
end
end

function proof=verifyPair(run,refs,policy,a,path)
assert(isequaln(run.path,path) && ~run.meta.training_exploration && run.meta.truth_isolation_wiring_verified);
c=run.config; assert(c.vx_ref_mps==a.speed_mps && c.random_seed==a.random_seed && ...
    c.sensor_profile==a.sensor_profile_id && c.rho_calpha==a.rho_calpha);
truthError=max(abs(run.logs.truth.values(1,:)-refs{1}.logs.truth.values(1,:)));
sensorError=max(abs(run.logs.sensor.values(1,:)-refs{1}.logs.sensor.values(1,:)));
assert(truthError<1e-10 && sensorError<1e-10);
assert(run.meta.plant_solver==refs{1}.meta.harness.solver);
cs=run.meta.controller_summary;
assert(~cs.runtime_truth_reads_allowed && ~cs.runtime_plant_parameter_reads_allowed);
t=run.logs.policy_trace.values; log=run.logs.controller.values; active=log(:,11)>.5 & log(:,5)>.5;
expected=double(extractdata(predict(policy.actor,dlarray(single(t(active,1:12).'),'CB'))));
actionError=max(abs(expected(:)-t(active,13)));
prior=[0;t(1:end-1,14)]; cfg=policy.cfg;
command=min(max(prior+cfg.action_step_rad*t(:,13),cfg.action_lower_rad),cfg.action_upper_rad);
commandError=max(abs(command(active)-t(active,14)));
assert(actionError<5e-6 && commandError<1e-9);
proof=struct('initial_truth_error',truthError,'initial_sensor_error',sensorError, ...
    'frozen_action_error',actionError,'active_command_error',commandError, ...
    'same_scenario_seed_solver_initialization',true,'truth_only_analysis',true,'learning_updates',0);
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
title(layout,names(p)+"｜当前 Fixed-MPC、联合 MHE-MPC、最新冻结 RL",'FontName','Microsoft YaHei','FontSize',18);
subtitle(layout,'三列速度：0.8 / 1.25 / 2.0 m/s；初始横向 0.4 m；已有场景回归，非盲测','FontName','Microsoft YaHei','FontSize',12);
colors=[0,.35,.7;.1,.55,.3;.87,.24,.08]; styles={'-','--','-.'};
ylabels=["Y / m","横向误差 / m","航向误差 / °","转角命令 / °","实际转角 / °","实际转角速率 / (°/s)"];
for panel=1:6
    for j=1:3
        n=(p-1)*3+j; ax=nexttile(layout); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
        set(ax,'FontName','Microsoft YaHei','FontSize',10);
        if panel==1
            s=curves{n,1}; plot(ax,s.reference.x_m,s.reference.y_m,':','Color',[.25,.25,.25],'LineWidth',1,'DisplayName','参考');
        else
            yline(ax,0,':','Color',[.65,.65,.65],'HandleVisibility','off');
        end
        for k=1:3
            s=curves{n,k}; if isempty(s), continue; end
            x=s.controller.time_from_score_start_s;
            switch panel
                case 1,x=s.truth.control_point_x_m; y=s.truth.control_point_y_m;
                case 2,y=s.controller.ey_truth_m;
                case 3,y=rad2deg(s.controller.epsi_truth_rad);
                case 4,y=rad2deg(s.controller.delta_cmd_rad);
                case 5,x=s.truth.time_from_score_start_s; y=rad2deg(s.truth.delta_rad);
                case 6,x=s.truth.time_from_score_start_s; y=rad2deg(s.truth.delta_dot_rad_s);
            end
            plot(ax,x,y,styles{k},'Color',colors(k,:),'LineWidth',1.25,'DisplayName',labels(k));
            if string(s.summary.outcome_status)~="SUCCESS"
                plot(ax,x(end),y(end),'x','Color',colors(k,:),'MarkerSize',9,'LineWidth',2,'HandleVisibility','off');
            end
        end
        if panel==1
            xlabel(ax,'X / m');
            note=""; if p==1, note="（纵向放大）"; else, axis(ax,'equal'); end
            title(ax,string(scenarios{n}.row.speed_mps)+" m/s "+note);
            if j==1, legend(ax,'Location','best','FontSize',9); end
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
png=fullfile(g.directory,sprintf('tracking_%d.png',p)); pdf=fullfile(g.directory,sprintf('tracking_%d.pdf',p));
writable(g,png); writable(g,pdf);
exportgraphics(fig,png,'Resolution',240); exportgraphics(fig,pdf,'ContentType','vector');
end

function writeReadme(g,comparison)
file=fullfile(g.directory,'README.md'); writable(g,file); f=fopen(file,'w','n','UTF-8'); assert(f>=0);
cleanup=onCleanup(@()fclose(f));
fprintf(f,'# 最新独立 RL 与当前两套 MPC 的路径跟踪对照\n\n');
fprintf(f,'四路径 × 0.8、1.25、2.0 m/s，空载、理想同步测量、侧偏刚度倍率 1.10；s=2 m、横向偏差 0.4 m、航向偏差 0。\n\n');
fprintf(f,'两套 MPC 复用 2026-09-12 联合估计版本的 24 条封存原始记录。最新 RL 使用 2026-09-14 小规模联合训练 final_state.mat 的第 30 次 Actor 更新结果，新运行最多 12 条；本次无训练、无策略选择或替换。\n\n');
fprintf(f,'共享 Plant/MPC 源码与来源哈希一致；同路径、速度、测量、初值、种子、失配及 ode15s 积分设置。控制器保持独立，Truth 只用于 Analysis。原始评分样本重新计算，失败前缀不与完整轨迹排名。\n\n');
fprintf(f,'当前具有三控制器结果的配对数：%d；全部到达终点的配对数：%d。完整指标见 tracking_metrics.csv，配对表见 tracking_comparison.csv。\n\n',height(comparison),sum(comparison.full_path_comparable));
fprintf(f,'四张图各含三速度的实际轨迹、横向／航向误差、命令、实际转角及实际速率。直线 XY 纵向放大已注明；弯道等比例，未平滑、删峰或补齐失败之后的轨迹。\n\n');
fprintf(f,'该矩阵曾用于诊断及 MHE 教师数据构造，属于已有场景回归，不能称为最终盲测。Critic 专用输入修正尚未形成新的 Actor；本次不证明再训练退化已根治。conclusion_allowed=false。\n');
end

function info=verified(directory)
info=pfcs_result_lifecycle('inspect',fileparts(directory),directory);
assert(info.state=="SEALED" && info.integrity_status=="MATCH" && ~info.writer_lock_present);
end
function t=hashes(root,paths)
digest=strings(size(paths)); for k=1:numel(paths),digest(k)=fileHash(fullfile(root,paths(k)));end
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
