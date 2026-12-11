function report=run_rl_mhe_state_comparison(action,recoveredFirstCase)
%RUN_RL_MHE_STATE_COMPARISON Frozen Actor; only four observations use MHE.
% Reuses the twelve sealed disturbed-load RL baselines. No learning/tuning.
assert(ismember(string(action),["preflight","run"]));
if nargin<2,recoveredFirstCase="";end
recoveredFirstCase=string(recoveredFirstCase);
assert(isscalar(recoveredFirstCase));
root=fileparts(mfilename('fullpath'));addpath(root,fullfile(root,'src'));
sourceDir=fullfile(root,'results','plant_mismatch','time_varying_disturbed_mismatch', ...
    'payload_ramp_force_1000N_20260917_205346_358');
policyDir=fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527');
sourceSeal=verified(sourceDir,"report.mat");policySeal=verified(policyDir,"final_state.mat");
z=load(fullfile(sourceDir,'report.mat'),'report');baseline=z.report;
z=load(fullfile(policyDir,'final_state.mat'),'state');state=z.state;
assert(state.actor_step==30 && state.cfg.Ts==.2);
policy=struct('schema_version',"PFCS_RL_TD3_PREVIEW_POLICY_V1",'cfg',state.cfg, ...
    'actor',state.actor,'UseExplorationPolicy',false);
policyHash=fileHash(fullfile(policyDir,'final_state.mat'));
assert(policyHash=="d9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6");
protected=baseline.declaration.protected_sources;
assert(isequal(protected,hashes(root,protected.path)), ...
    'Protected sources changed since the reference results; do not run.');
newSources=["run_rl_mhe_state_comparison.m";"src/rl_td3_mhe_state_scenario_runner.m"; ...
    "src/rl_td3_mhe_state_controller_sfun.m";"src/rl_td3_mhe_state_observation.m"; ...
    "tests/rlMheStateObservationTest.m"];
for k=1:numel(newSources)
    issues=checkcode(fullfile(root,newSources(k)),'-id');
    assert(isempty(issues),'Static checks must pass: %s',newSources(k));
end
protected=[protected;hashes(root,newSources)];
z=load(fullfile(sourceDir,'raw_01_2.mat'),'run');mheCfg=z.run.meta.mhe_joint_config;
nominalPFCS=baseline.declaration.variants{1}.nominal_pfcs;
[nom,~]=anmpc_nominal_model(nominalPFCS);
assert(isequal(mheCfg.theta0,nom.modelGain(:)) && mheCfg.nom.lr==nom.lr);
assert(mheCfg.Ne==10 && mheCfg.Tsync==.2 && nominalPFCS.plant.m==7800);
scenarios=baseline.declaration.scenarios;assert(numel(scenarios)==12);
sourceFiles=string({fullfile(sourceDir,'report.mat');fullfile(sourceDir,'raw_01_2.mat'); ...
    fullfile(policyDir,'final_state.mat')});
for n=1:12
    verified(sourceDir,string(sprintf('raw_%02d_3.mat',n)));
    sourceFiles(end+1)=fullfile(sourceDir,sprintf('raw_%02d_3.mat',n)); %#ok<AGROW>
end
if strlength(recoveredFirstCase)>0
    [recoveredDirectory,recoveredName,recoveredExt]=fileparts(recoveredFirstCase);
    verified(recoveredDirectory,recoveredName+recoveredExt);
    sourceFiles(end+1)=recoveredFirstCase;
end
sourceHashes=hashes('',sourceFiles);
artifact=struct('role',"USER_ADOPTED_FINAL_ACTOR",'run_id',"small_joint_20260914_212745_527", ...
    'directory',string(policyDir),'lifecycle_state',"SEALED",'integrity_status',"MATCH", ...
    'content_tree_sha256',string(policySeal.content_tree_sha256));
declaration=struct('purpose',"FROZEN_RL_WITH_CAUSAL_JOINT_MHE_STATE_ABLATION", ...
    'conclusion_allowed',false,'dataset_role',"KNOWN_PATH_DIAGNOSTIC_NOT_BLIND", ...
    'source_directory',string(sourceDir),'source_tree_sha256',sourceSeal.content_tree_sha256, ...
    'source_files',sourceHashes,'policy_file_sha256',policyHash,'actor_step',30, ...
    'mhe_config',mheCfg,'mhe_config_source',fullfile(sourceDir,'raw_01_2.mat'), ...
    'protected_sources',protected,'scenarios',{scenarios}, ...
    'variants',{baseline.declaration.variants},'initial',baseline.declaration.initial, ...
    'wall_limits_s',baseline.declaration.wall_limits_s,'new_simulations',12,'reused_simulations',12, ...
    'replaced_observation_slots',[1 2 4 5],'retained_observation_slots',[3 6:12], ...
    'velocity_mapping',"vy_RL=vy_MHE-velocityLever*r_MHE", ...
    'unusable_estimate_policy',"KEEP_ORIGINAL_SENSOR_OBSERVATION", ...
    'recovered_first_case',recoveredFirstCase, ...
    'actor_updates',0,'critic_updates',0,'parameters_enter_actor',false);
if string(action)=="preflight"
    report=struct('pass',true,'declaration',declaration);return;
end
resultRoot=fullfile(root,'results','rl_mhe_state_comparison');
if ~isfolder(resultRoot),mkdir(resultRoot);end
directory=fullfile(resultRoot,string(action)+"_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,declaration);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease));
g=struct('root',resultRoot,'directory',directory,'lease',lease);
put(g,'declaration.mat',struct('declaration',declaration));
fprintf('RL_MHE_DIRECTORY=%s\n',directory);
rows=table();comparison=table();curves=cell(12,2);proofs=cell(12,1);figures=strings(4,1);
try
    for n=1:12
        d=scenarios{n};a=d.row;
        z=load(fullfile(sourceDir,sprintf('raw_%02d_3.mat',n)),'run');original=z.run;
        assert(original.config.sensor_profile=="SENS-IDEAL-SYNC");
        assert(original.config.random_seed==a.random_seed);
        fprintf('RL_MHE_START %d/12 path=%s speed=%.2f\n',n,string(a.path_id),a.speed_mps);
        ctx=context(artifact,baseline.declaration.wall_limits_s(n));
        if n==1 && strlength(recoveredFirstCase)>0
            z=load(recoveredFirstCase,'run');run=z.run;
            assert(isequaln(run.meta.mhe_joint_config,mheCfg));
            assert(run.config.vx_ref_mps==a.speed_mps && run.config.random_seed==a.random_seed);
            assert(run.meta.policy_artifact.content_tree_sha256==policySeal.content_tree_sha256);
            fprintf('REUSED_COMPLETED_FIRST_CASE=%s\n',recoveredFirstCase);
        else
            run=rl_td3_mhe_state_scenario_runner(d.path,a.speed_mps,"variant",a.sensor_profile_id, ...
                a.random_seed,baseline.declaration.initial,a.requested_duration_s,policy,struct(),ctx, ...
                baseline.declaration.variants{n},mheCfg);
        end
        put(g,sprintf('raw_%02d.mat',n),struct('run',run,'scenario',a));
        proof=checkBridge(run,policy,mheCfg);
        proof.initial_truth_error=max(abs(original.logs.truth.values(1,:)-run.logs.truth.values(1,:)));
        proof.initial_sensor_error=max(abs(original.logs.sensor.values(1,:)-run.logs.sensor.values(1,:)));
        assert(proof.initial_truth_error<1e-10 && proof.initial_sensor_error<1e-10);
        forceSchedule=baseline.declaration.variants{n}.disturbance;
        nativeTime=run.logs.environment.t;
        expectedForcing=repmat(original.logs.environment.values(1,:),numel(nativeTime),1);
        expectedForcing(:,3)=interp1(forceSchedule.time_s,forceSchedule.lateral_force_n,nativeTime,'linear');
        proof.same_environment_error=max(abs(expectedForcing-run.logs.environment.values),[],'all');
        assert(proof.same_environment_error<1e-9);
        oldForce=interp1(forceSchedule.time_s,forceSchedule.lateral_force_n,original.logs.environment.t,'linear');
        assert(max(abs(oldForce-original.logs.environment.values(:,3)))<1e-9);
        oldMetrics=pfcs_metrics(original,struct('controllerTsS',policy.cfg.Ts));
        metrics=pfcs_metrics(run,struct('controllerTsS',policy.cfg.Ts));
        curves{n,1}=pfcs_performance_series(original,oldMetrics,"METRICS_POLICY");
        curves{n,2}=pfcs_performance_series(run,metrics,"METRICS_POLICY");
        proofs{n}=proof;
        oldRow=metricRow(a,"原独立 RL",oldMetrics,original);
        newRow=metricRow(a,"RL + MHE 状态",metrics,run);
        rows=[rows;oldRow;newRow]; %#ok<AGROW>
        row=table(n,string(a.path_id),a.speed_mps,oldRow.lateral_rmse_m,newRow.lateral_rmse_m, ...
            100*(newRow.lateral_rmse_m/oldRow.lateral_rmse_m-1), ...
            oldRow.lateral_peak_m,newRow.lateral_peak_m,oldRow.heading_rmse_deg,newRow.heading_rmse_deg, ...
            newRow.completion_percent,newRow.outcome,proof.mhe_used_samples,proof.mhe_fallback_samples, ...
            oldRow.outcome=="SUCCESS" && newRow.outcome=="SUCCESS", ...
            'VariableNames',{'scenario_order','path_id','speed_mps','original_rmse_m','mhe_state_rmse_m', ...
            'rmse_change_percent','original_peak_m','mhe_state_peak_m','original_heading_rmse_deg', ...
            'mhe_state_heading_rmse_deg','completion_percent','outcome','mhe_used_samples', ...
            'fallback_samples','full_path_comparable'});
        comparison=[comparison;row]; %#ok<AGROW>
        put(g,sprintf('analysis_%02d.mat',n),struct('original_metrics',oldMetrics, ...
            'metrics',metrics,'proof',proof));
        writeCsv(g,'tracking_metrics.csv',rows);writeCsv(g,'tracking_comparison.csv',comparison);
        fprintf('RL_MHE_DONE %d/12 outcome=%s oldRMSE=%.9f newRMSE=%.9f change=%+.4f%% MHEused=%d\n', ...
            n,newRow.outcome,oldRow.lateral_rmse_m,newRow.lateral_rmse_m,row.rmse_change_percent,proof.mhe_used_samples);
        if mod(n,3)==0,figures(n/3)=drawPath(g,curves,n/3,scenarios);end
    end
    assert(isequal(protected,hashes(root,protected.path)));
    assert(isequal(sourceHashes,hashes('',sourceHashes.path)));
    assert(isequaln(policy.actor,state.actor) && ~policy.UseExplorationPolicy);
    report=struct('directory',directory,'declaration',declaration,'metrics',rows, ...
        'comparison',comparison,'proofs',{proofs},'figures',figures,'new_simulations',12, ...
        'new_simulations_in_this_run',12-double(strlength(recoveredFirstCase)>0), ...
        'actor_updates',0,'critic_updates',0,'protected_unchanged',true,'conclusion_allowed',false);
    put(g,'comparison_data.mat',struct('curves',{curves},'comparison',comparison));
    put(g,'report.mat',struct('report',report));writeReadme(g,comparison);
    pfcs_result_lifecycle('seal',resultRoot,directory,lease);
    disp(comparison);fprintf('RL_MHE_COMPLETE simulations=12 training=0\n');
catch exception
    put(g,'stopped.mat',struct('metrics',rows,'comparison',comparison,'proofs',{proofs}, ...
        'exception',string(getReport(exception,'extended','hyperlinks','off'))));
    pfcs_result_lifecycle('seal',resultRoot,directory,lease);rethrow(exception);
end
end

function ctx=context(artifact,wallLimit)
ctx=struct('training_exploration',false,'plant_solver',"ode15s", ...
    'wall_clock_limit_s',wallLimit,'policy_artifact',artifact, ...
    'study_purpose',"FROZEN_RL_CAUSAL_MHE_STATE_ABLATION",'conclusion_allowed',false);
end

function proof=checkBridge(run,policy,mheCfg)
b=run.logs.observation_bridge.values;e=run.logs.mhe_estimate.values;
assert(isequal(run.logs.observation_bridge.t,run.logs.mhe_estimate.t));
raw=b(:,1:12);used=b(:,13:24);active=b(:,25)>.5;
assert(max(abs(raw(:,[3 6:12])-used(:,[3 6:12])),[],'all')==0);
expected=raw;
expected(active,[1 2 4 5])=[e(active,3)/policy.cfg.scale.ey_m, ...
    e(active,4)/policy.cfg.scale.epsi_rad, ...
    (e(active,5)-mheCfg.velocityLever*e(active,6))/policy.cfg.scale.vy_m_s, ...
    e(active,6)/policy.cfg.scale.yaw_rate_rad_s];
mappingError=max(abs(used-expected),[],'all');assert(mappingError<1e-12);
assert(all(active==(e(:,2)>.5 & e(:,14)>.5)));
trace=run.logs.policy_trace.values;
assert(max(abs(trace(:,1:12)-used),[],'all')==0);
actions=double(extractdata(predict(policy.actor,dlarray(single(used.'),'CB')))).';
enabled=run.logs.controller.values(:,11)>.5 & run.logs.controller.values(:,5)>.5;
actions(~enabled)=0;
actionError=max(abs(actions-trace(:,13)));assert(actionError<1e-6);
commands=zeros(size(actions));prev=0;
for i=1:numel(actions)
    [commands(i),~]=rl_td3_preview_action(trace(i,13),prev,policy.cfg);prev=commands(i);
end
commandError=max(abs(commands-trace(:,14)));assert(commandError<1e-12);
proof=struct('mapping_error',mappingError,'frozen_actor_error',actionError, ...
    'command_error',commandError,'mhe_used_samples',sum(active), ...
    'mhe_fallback_samples',sum(~active),'unchanged_slots_error',0, ...
    'truth_only_analysis',run.meta.truth_isolation_wiring_verified,'learning_updates',0);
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

function png=drawPath(g,curves,p,scenarios)
labels=["原独立 RL","RL + MHE 状态"];
fig=figure('Visible','off','Color','w','Position',[30,30,1500,1650]);
cleanup=onCleanup(@()close(fig));
layout=tiledlayout(fig,6,3,'TileSpacing','compact','Padding','compact');
names=["直线","左弯","右弯","双 Ω 复合路径"];
title(layout,names(p)+"｜时变失配＋侧向扰动：冻结 RL：原测量状态与 MHE 估计状态", ...
    'FontName','Microsoft YaHei','FontSize',18);
subtitle(layout,"载荷 1200→2300 kg（7v kg/s）；侧向力 ±"+string(1000)+" N，高度 1 m；三列速度 0.8 / 1.25 / 2.0 m/s；已有路径诊断", ...
    'FontName','Microsoft YaHei','FontSize',11);
colors=[.87,.24,.08;0,.35,.7]; styles={'-','--'};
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
        for k=1:2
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

function writeReadme(g,comparison)
file=fullfile(g.directory,'README.md');writable(g,file);
f=fopen(file,'w','n','UTF-8');assert(f>=0);cleanup=onCleanup(@()fclose(f));
fprintf(f,'# 冻结 RL 接入 MHE 估计状态的配对测试\n\n');
fprintf(f,'第三类失配，四路径×三速度，共12次新闭环；与原封存独立RL的12条轨迹配对。载荷1200→2300kg、侧向力±1000N、理想同步测量和5Hz保持。Actor仍为原第30次更新检查点，训练更新0。\n\n');
fprintf(f,'仅替换观测中的横向误差、航向误差、横向速度、横摆角速度。横向速度先从MHE名义质心换回原RL传感器结构参考点。其余八维观测定义、预瞄、归一化、Actor、动作尺度与物理约束不改。MHE参数和过程残差不输入Actor。\n\n');
fprintf(f,'联合MHE使用旧MHE-MPC记录中的冻结配置，随新RL轨迹在线运行；不读取旧MHE轨迹估计值。无可用估计时保留原测量观测并记录回退。Truth仅用于Analysis，没有MPC命令叠加。该实验不代表论文残差融合，也不是以MHE输入重新训练的策略。\n\n');
fprintf(f,'|路径|速度m/s|原RL横向RMSE m|MHE状态RL横向RMSE m|变化%%|完成率%%|\n|---|---:|---:|---:|---:|---:|\n');
for k=1:height(comparison)
    r=comparison(k,:);fprintf(f,'|%s|%.2f|%.9f|%.9f|%+.5f|%.6f|\n',r.path_id, ...
        r.speed_mps,r.original_rmse_m,r.mhe_state_rmse_m,r.rmse_change_percent,r.completion_percent);
end
fprintf(f,'\n只在两者都完整到达终点时比较整段RMSE；失败若出现照实保留。四张tracking图包含实际轨迹、横向／航向误差、命令、实际转角与速率，不平滑或删峰。\n\n');
fprintf(f,'观测替换、坐标映射、冻结Actor输出、命令复现、相同初态与外扰逐场核对；受保护源码、原始轨迹和采用策略前后指纹相同。已有路径用于诊断，不是最终盲测。conclusion_allowed=false。\n');
end
