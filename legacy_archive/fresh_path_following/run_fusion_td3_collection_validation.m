function report=run_fusion_td3_collection_validation()
%RUN_FUSION_TD3_COLLECTION_VALIDATION Two frozen-Actor cases, no optimizers.
root=fileparts(mfilename('fullpath')); oldPath=path;
restore=onCleanup(@() path(oldPath)); addpath(fullfile(root,'src'));
relative=["src/fusion_td3_collect.m";"src/fusion_td3_replay.m"; ...
    "src/fusion_td3_transition.m";"src/fusion_scenario_runner.m"; ...
    "tests/fusionTd3CollectionTest.m";"run_fusion_td3_collection_validation.m"];
protected=["src/fusion_runtime.m";"src/fusion_output_schema.m";"src/fusion_controller_sfun.m"; ...
    "src/fusion_td3_config.m";"src/fusion_td3_context.m";"src/fusion_td3_projection.m"; ...
    "src/fusion_td3_networks.m";"src/pfcs_result_lifecycle.m";"tests/fusionTd3TrainingTest.m"; ...
    "run_fusion_closed_loop_validation.m"];
source=fullfile(root,'results','fusion_closed_loop_validation','checks_20260921_213419_658');
sourceFiles=[string(fullfile(source,'configuration.mat'));string(fullfile(source,'run_lifecycle.mat'))];
files=fullfile(root,[relative;protected]); before=fingerprints([files;sourceFiles]);
sealed=load(sourceFiles(2),'run_lifecycle');
manifest=sealed.run_lifecycle.manifest;
which=string({manifest.relative_path})=="configuration.mat";
assert(sealed.run_lifecycle.state=="SEALED" && nnz(which)==1 && ...
    before.sha256(end-1)==string(manifest(which).sha256),'PFCS:FusionCollect:Source','Frozen configuration hash mismatch.');
loaded=load(sourceFiles(1),'c','v'); c=loaded.c; v=loaded.v;
cfg=fusion_td3_config(c.fusion); networks=fusion_td3_networks(cfg,1729);
actor=networks.actor; actorBefore=parameters(actor);
assert(networks.actor_updates==0 && networks.critic_updates==0 && networks.target_updates==0);
actorSha=hashBytes(typecast(actorBefore(:),'uint8')); clear networks;
resultRoot=fullfile(root,'results','fusion_td3_collection_validation');
if ~isfolder(resultRoot), mkdir(resultRoot); end
outDir=fullfile(resultRoot,['checks_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
identity=struct('schema_version',"PFCS_FUSION_COLLECTION_ACCEPTANCE_V1", ...
    'data_role',"COLLECTION_ACCEPTANCE_ONLY",'conclusion_allowed',false, ...
    'actor_sha256',actorSha,'source_configuration_sha256',before.sha256(end-1), ...
    'maximum_simulations',2,'maximum_environment_intervals',80,'optimizer_calls',0);
[~,lease]=pfcs_result_lifecycle("create",resultRoot,outDir,identity);
release=onCleanup(@() pfcs_result_lifecycle("release",resultRoot,outDir,lease));
report=struct('directory',string(outDir),'passed',false,'conclusion_allowed',false, ...
    'simulations_started',0,'simulations_completed',0,'environment_intervals',0, ...
    'sample_count',0,'transition_count',0,'actor_updates',0,'critic1_updates',0, ...
    'critic2_updates',0,'target_updates',0,'optimizer_calls',0,'test_count',0,'tests_passed',0, ...
    'static_issue_count',0,'source_unchanged',false,'actor_parameter_max_change',0, ...
    'exception_identifier',"",'exception_report',"");
failure=[]; cases=cell(2,1); pool=fusion_td3_replay("init",80);
try
    static=table('Size',[0,4],'VariableTypes',{'string','double','string','string'}, ...
        'VariableNames',{'file','line','id','message'});
    for k=1:numel(relative)
        issues=checkcode(char(fullfile(root,relative(k))),'-id');
        for j=1:numel(issues)
            static(end+1,:)={relative(k),issues(j).line,string(issues(j).id),string(issues(j).message)}; %#ok<AGROW>
        end
    end
    writetable(static,checked('static_analysis.csv'),'Encoding','UTF-8');
    report.static_issue_count=height(static);
    assert(isempty(static),'PFCS:FusionCollect:Static','Resolve static issues before simulation.');
    suite=testsuite(fullfile(root,'tests','fusionTd3CollectionTest.m'));
    legacy=testsuite(fullfile(root,'tests','fusionTd3TrainingTest.m'));
    keep=contains(string({legacy.Name}),["networksStartAtZeroResidualAndIndependentCritics", ...
        "contextContainsDeclaredScalesWithoutClipping","truthFieldRejected", ...
        "unsafeBaselineRejected","projectionMatchesExistingRuntime", ...
        "transitionUsesEndMeasurementsAndExecutedResidual"]);
    legacy=legacy(keep); testResults=run([suite(:);legacy(:)]);
    testTable=table(string({testResults.Name}).',[testResults.Passed].',[testResults.Failed].', ...
        [testResults.Incomplete].','VariableNames',{'test','passed','failed','incomplete'});
    writetable(testTable,checked('test_results.csv'),'Encoding','UTF-8');
    save(checked('test_results.mat'),'testResults','testTable');
    report.test_count=numel(testResults); report.tests_passed=sum([testResults.Passed]);
    assert(all([testResults.Passed]),'PFCS:FusionCollect:Tests','Collection preflight failed.');
    % Frozen source already includes nominal and actual configurations. Do
    % not invoke the old configuration loader or reopen old raw trajectories.
    assert(c.path.name=="straight" && c.path.totalLength==60 && c.mpc.Np==13 && ...
        c.fusion.Ts==.2 && v.tEnd==8 && v.wallLimit==120 && v.initial_ey==.4 && ...
        v.initial_s==2 && v.initial_epsi==0 && v.vxRef==1.25 && v.plant.x0(2)==.4 && ...
        v.plant.x0(3)==0,'PFCS:FusionCollect:Configuration','Unexpected frozen scenario.');
    save(checked('configuration.mat'),'c','v','cfg','identity');
    signs=[.4,-.4];
    reference=struct('path',c.path,'config',c.reference,'horizon',c.mpc.Np);
    for k=1:2
        scenario=v; scenario.initial_ey=signs(k); scenario.plant.x0(2)=signs(k);
        scenario.policy_role="FROZEN_ZERO_NETWORK_COLLECTION_ACCEPTANCE";
        report.simulations_started=report.simulations_started+1;
        fprintf('COLLECTION_START=%d INITIAL_EY=%.1f\n',k,signs(k));
        runRecord=fusion_scenario_runner("simulate_collection",c,scenario,actor);
        save(checked(sprintf('raw_%02d.mat',k)),'runRecord','-v7.3');
        report.environment_intervals=report.environment_intervals+numel(unique(runRecord.logs.trace.t))-1;
        assert(runRecord.completed,'PFCS:FusionCollect:RunFailed','Short closed loop failed; no replacement run.');
        % This explicit boundary prevents the collector from receiving Truth,
        % actual Plant parameters, complete run objects or hidden states.
        measured=struct('sensor',runRecord.logs.sensor,'controller',runRecord.logs.controller, ...
            'trace',runRecord.logs.trace,'applied',runRecord.logs.applied);
        meta=struct('source_id',string(outDir),'episode_id',"case_"+string(k), ...
            'policy_version',"ZERO_ACTOR_SHA256_"+actorSha,'end_reason',"TIME_LIMIT");
        collection=fusion_td3_collect(measured,reference,cfg,meta);
        assert(collection.sample_count==41 && collection.transition_count==40);
        pool=fusion_td3_replay("append",pool,collection.records,cfg);
        save(checked(sprintf('collection_%02d.mat',k)),'collection');
        signals=transitionTable(collection);
        writetable(signals,checked(sprintf('transitions_%02d.csv',k)),'Encoding','UTF-8');
        analysis=analyze(runRecord);
        save(checked(sprintf('analysis_%02d.mat',k)),'analysis');
        writetable(analysis.samples,checked(sprintf('signals_%02d.csv',k)),'Encoding','UTF-8');
        writetable(runRecord.wiring,checked(sprintf('wiring_%02d.csv',k)),'Encoding','UTF-8');
        assert(analysis.passed,'PFCS:FusionCollect:PhysicalAudit','Physical/command or Sensor agreement check failed.');
        report.sample_count=report.sample_count+collection.sample_count;
        report.transition_count=report.transition_count+collection.transition_count;
        report.simulations_completed=k;
        report.actor_parameter_max_change=max(abs(parameters(actor)-actorBefore));
        assert(report.actor_parameter_max_change==0,'PFCS:FusionCollect:FrozenActor','Actor changed during collection.');
        cases{k}=struct('analysis',analysis,'collection',collection);
        fprintf('COLLECTION_COMPLETE=%d TRANSITIONS=%d FINAL_EY=%.9f\n',k,collection.transition_count,analysis.metrics.final_ey_m);
    end
    batch=fusion_td3_replay("read",pool,1:80,cfg);
    assert(pool.count==80 && numel(unique(batch.transition_keys))==80 && ...
        nnz(batch.truncated)==2 && ~any(batch.terminal) && all(batch.data_role=="COLLECTION_ACCEPTANCE_ONLY"));
    save(checked('replay.mat'),'pool','batch');
    metrics=struct2table([cases{1}.analysis.metrics;cases{2}.analysis.metrics]);
    writetable(metrics,checked('metrics.csv'),'Encoding','UTF-8');
    f=trackingFigure(cases); figureGuard=onCleanup(@() close(f));
    exportgraphics(f,checked('tracking.png'),'Resolution',170);
    exportgraphics(f,checked('tracking.pdf'),'ContentType','vector'); clear figureGuard;
    report.passed=true;
catch exception
    failure=exception; report.exception_identifier=string(exception.identifier);
    report.exception_report=string(getReport(exception,'extended','hyperlinks','off'));
    fprintf(2,'%s\n',report.exception_report);
end
after=fingerprints([files;sourceFiles]); report.source_unchanged=isequal(before,after);
report.passed=report.passed && report.source_unchanged;
writetable(before,checked('source_fingerprints.csv'),'Encoding','UTF-8');
for k=1:numel(relative)
    target=checked(fullfile('source_snapshot',relative(k)));
    parent=fileparts(target); if ~isfolder(parent), mkdir(parent); end
    copyfile(fullfile(root,relative(k)),target);
end
save(checked('report.mat'),'report','identity');
description=sprintf(['# 真实5Hz采集与回放接线验收\n\n' ...
    '通过=%d；定向测试%d/%d；六份新增或修改文件静态提示%d。\n\n' ...
    '实际启动%d次、完成%d次8秒闭环，采样点%d，转移%d，实际环境区间%d。' ...
    '直线、1.25m/s、初始s=2m、横向±0.4m、航向0、空载、无外扰，沿用冻结Plant/MHE/MPC配置。' ...
    '零输出Actor固定，无探索噪声。每次120秒墙钟上限；没有按效果替换或追加轨迹。\n\n' ...
    '采集器仅接Sensor、控制诊断、融合trace、实际下发命令与Reference。Truth只在独立Analysis' ...
    '核对实际轨迹、转角与速率，不进入上下文或奖励。曲率预瞄由日志中已计算的进度作纯参考查表，' ...
    '未再次推进MHE/MPC/信任或重新投影位置。正常41个时刻对应40条0.2s转移，末条是时间截断，' ...
    '不是路径终止；保留合法下一状态。41拍命令中的末拍仅提供下一状态上下文，不虚构其后经验。\n\n' ...
    'COLLECTION_ACCEPTANCE_ONLY有独立记录/批次schema；现有学习批次入口继续拒绝它。' ...
    '回放无随机抽样，容量80，禁止重复、篡改与静默覆盖；本包没有训练或验证选模。' ...
    '现有合成批次规则的非更新定向回归保留，不运行上一包的优化器测试。\n\n' ...
    'Actor/Critic/目标网络更新与优化器调用全部0；Actor最大参数变化%.12g。' ...
    '新建网络仅用于冻结推理，没有输出可部署策略检查点。旧训练/验证轨迹未载入。' ...
    '来源配置单文件封存SHA-256核对通过，源码/来源前后指纹保持=%d。\n\n' ...
    'tracking.png/PDF提供六项真实控制响应；这是短窗接线验收，不是完整路径、' ...
    '训练收益或控制器排名结果。conclusion_allowed=false。失败标识：%s\n\n%s\n'], ...
    report.passed,report.tests_passed,report.test_count,report.static_issue_count, ...
    report.simulations_started,report.simulations_completed,report.sample_count, ...
    report.transition_count,report.environment_intervals,report.actor_parameter_max_change, ...
    report.source_unchanged,report.exception_identifier,report.exception_report);
fid=fopen(checked('README.md'),'w','n','UTF-8'); assert(fid>=0);
fileGuard=onCleanup(@() fclose(fid)); fprintf(fid,'%s',description); clear fileGuard;
info=pfcs_result_lifecycle("seal",resultRoot,outDir,lease);
assert(info.state=="SEALED" && info.integrity_status=="MATCH"); clear release;
fprintf('COLLECTION_RESULT_DIRECTORY=%s\nCOLLECTION_PASSED=%d\n',outDir,report.passed);
if ~isempty(failure), rethrow(failure); end
assert(report.passed,'PFCS:FusionCollect:Validation','Collection validation did not pass.');
clear restore;
    function target=checked(name)
        target=fullfile(outDir,name);
        pfcs_result_lifecycle("assert_writable",resultRoot,outDir,lease,target);
    end
end

function t=transitionTable(c)
b=c.batch; r=c.records;
t=table(b.time_s.',b.next_time_s.',b.reward.',b.terminal.',b.truncated.', ...
    b.context(9,:).',b.next_context(9,:).',b.context(20,:).',b.next_context(20,:).', ...
    b.action.',b.transition_keys.',string(arrayfun(@(x) x.meta.end_reason,r,'UniformOutput',false)).', ...
    'VariableNames',{'time_s','next_time_s','reward','terminal','truncated', ...
    'previous_command_normalized','next_previous_command_normalized','remaining_fraction', ...
    'next_remaining_fraction','executed_residual_normalized','transition_key','end_reason'});
end

function a=analyze(r)
% Truth is used only here, after collection, to score the physical response.
[time,index]=unique(r.logs.truth.t,'last'); truth=r.logs.truth.values(index,:);
[tc,index]=unique(r.logs.trace.t,'last'); trace=r.logs.trace.values(index,:);
[ts,index]=unique(r.logs.sensor.t,'last'); sensor=r.logs.sensor.values(index,:);
[td,index]=unique(r.logs.controller.t,'last'); diag=r.logs.controller.values(index,:);
c=r.configuration; v=r.scenario; tol=1e-10;
assert(max(abs(truth(1,[1:6,9:16,7:8]).'-v.plant.x0(1:16)))<tol);
assert(all(isfinite(truth),'all') && isequal(ts,tc) && isequal(td,tc));
actual=interp1(time,truth,tc,'linear');
x=actual(:,1)+v.controlPointLever*cos(actual(:,3));
y=actual(:,2)+v.controlPointLever*sin(actual(:,3));
heading=atan2(sin(actual(:,3)),cos(actual(:,3)));
command=trace(:,11); prior=[c.fusion.initial_history_rad(1);command(1:end-1)];
a.sensor_truth_angle_error=max(abs(actual(:,7)-sensor(:,8)));
a.sensor_truth_error_error=max(abs([y-diag(:,1);heading-diag(:,2)]));
a.command_writeback_error=max(abs(trace(:,13)-command));
a.command_history_error=max(abs(trace(:,12)-prior));
a.sum_error=max(abs(command-trace(:,4)-trace(:,10)));
a.command_violations=sum(abs(command)>c.fusion.command_max_rad+tol);
a.increment_violations=sum(abs(command-prior)>c.fusion.command_increment_max_rad+tol);
a.base_violations=sum(abs(trace(:,4))>c.fusion.base_command_max_rad+tol);
a.base_increment_violations=sum(abs(trace(:,4)-prior)>c.fusion.command_increment_max_rad+tol);
a.actual_angle_violations=sum(abs(truth(:,7))>c.fusion.physical_angle_max_rad+tol);
a.actual_rate_violations=sum(abs(truth(:,8))>c.fusion.physical_rate_max_rad_s+tol);
a.passed=all([a.sensor_truth_angle_error,a.sensor_truth_error_error,a.command_writeback_error, ...
    a.command_history_error,a.sum_error]<=tol) && ...
    all([a.command_violations,a.increment_violations,a.base_violations,a.base_increment_violations, ...
    a.actual_angle_violations,a.actual_rate_violations]==0);
a.samples=table(tc,x,y,y,rad2deg(heading),rad2deg(command), ...
    rad2deg(actual(:,7)),rad2deg(actual(:,8)),rad2deg(trace(:,4)), ...
    rad2deg(trace(:,10)),trace(:,8),trace(:,16), ...
    'VariableNames',{'time_s','X_m','Y_m','ey_m','epsi_deg','command_deg', ...
    'actual_angle_deg','actual_rate_deg_s','base_command_deg','weighted_residual_deg','alpha','mhe_state_used'});
a.metrics=struct('initial_ey_m',v.initial_ey,'duration_s',time(end),'samples',numel(tc), ...
    'transitions',numel(tc)-1,'short_window_ey_rmse_m',sqrt(mean(y.^2)), ...
    'final_ey_m',y(end),'final_epsi_deg',rad2deg(heading(end)), ...
    'max_command_deg',rad2deg(max(abs(command))), ...
    'max_actual_angle_deg',rad2deg(max(abs(truth(:,7)))), ...
    'max_actual_rate_deg_s',rad2deg(max(abs(truth(:,8)))), ...
    'constraint_violations',a.command_violations+a.increment_violations+a.base_violations+ ...
    a.base_increment_violations+a.actual_angle_violations+a.actual_rate_violations, ...
    'passed',a.passed,'conclusion_allowed',false);
end

function f=trackingFigure(cases)
f=figure('Visible','off','Color','w','Position',[40 40 1420 1120]);
layout=tiledlayout(f,3,2,'TileSpacing','compact','Padding','compact');
labels={'实际路径（纵向放大）','横向误差','航向误差','转角命令','实际转角','实际转角速率'};
units={'Y / m','横向误差 / m','航向误差 / °','转角命令 / °','实际转角 / °','实际速率 / (°/s)'};
cols={'Y_m','ey_m','epsi_deg','command_deg','actual_angle_deg','actual_rate_deg_s'};
styles={'-','--'}; colors=[0 .35 .75;.88 .25 .10];
for p=1:6
    ax=nexttile(layout); hold(ax,'on');
    for k=1:2
        d=cases{k}.analysis.samples; xx=d.time_s;
        if p==1, xx=d.X_m; end
        if p==4
            stairs(ax,xx,d.(cols{p}),styles{k},'Color',colors(k,:),'LineWidth',1.5);
        else
            plot(ax,xx,d.(cols{p}),styles{k},'Color',colors(k,:),'LineWidth',1.5);
        end
    end
    yline(ax,0,':','Color',[.3 .3 .3],'HandleVisibility','off');
    title(ax,labels{p}); ylabel(ax,units{p}); grid(ax,'on');
    set(ax,'FontName','Microsoft YaHei','FontSize',11);
    if p==1, xlabel(ax,'X / m'); else, xlabel(ax,'时间 / s'); xlim(ax,[0 8]); end
    if p==1, legend(ax,{'初始横向 +0.4 m','初始横向 -0.4 m'},'Location','northeast'); end
end
title(layout,{'融合控制：真实5 Hz采集接线验收', ...
    '直线 1.25 m/s，8秒短窗；零输出Actor冻结，未训练残差策略'}, ...
    'FontName','Microsoft YaHei','FontSize',16);
end

function p=parameters(net)
values=cellfun(@(x) double(extractdata(x(:))),net.Learnables.Value,'UniformOutput',false);
p=vertcat(values{:});
end

function records=fingerprints(files)
hash=strings(numel(files),1);
for k=1:numel(files)
    fid=fopen(char(files(k)),'rb'); assert(fid>=0); cleanup=onCleanup(@() fclose(fid));
    bytes=fread(fid,inf,'*uint8'); clear cleanup; hash(k)=hashBytes(bytes);
end
records=table(files(:),hash,'VariableNames',{'file','sha256'});
end

function hash=hashBytes(bytes)
digest=java.security.MessageDigest.getInstance('SHA-256'); digest.update(bytes);
hash=string(lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[])));
end
