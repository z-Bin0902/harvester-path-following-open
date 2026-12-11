function report=run_fusion_closed_loop_validation(resumeDirectory)
%RUN_FUSION_CLOSED_LOOP_VALIDATION Approved tests and two eight-second cases.
root=fileparts(mfilename('fullpath')); oldPath=path;
if nargin==0, resumeDirectory=""; end
pathGuard=onCleanup(@() path(oldPath)); addpath(fullfile(root,'src'));
mpcNames=["config";"nominal_model";"preprocess";"parameter_input";"core_step"; ...
    "nl_dynamics";"prediction_step";"prediction_linearize";"terminal_weight";"qp";"warm_start"];
relative=["src/fusion_mpc_"+mpcNames+".m";"src/fusion_mhe_feedback.m"; ...
    "src/fusion_runtime.m";"src/fusion_output_schema.m";"src/fusion_controller_sfun.m"; ...
    "src/fusion_scenario_runner.m";"tests/fusionClosedLoopTest.m";string(mfilename)+".m"];
files=fullfile(root,relative);
protected=[fullfile(root,"src/anmpc_"+mpcNames+".m"); ...
    fullfile(root,"src/mhe_joint_sfun.m");fullfile(root,"src/mhe_joint_runtime.m"); ...
    fullfile(root,"src/mhe_joint_output_schema.m"); ...
    fullfile(root,"src/rl_td3_mhe_state_scenario_runner.m"); ...
    fullfile(root,"src/pfcs_result_lifecycle.m"); ...
    fullfile(root,"src/fusion_"+["config";"observation";"trust_step";"residual_action";"reward";"step"]+".m")];
before=fingerprints([files;protected]);
resume=struct();
if strlength(resumeDirectory)>0
    resumeDirectory=string(resumeDirectory);
    allowed=string(fullfile(root,'results','fusion_closed_loop_validation'))+filesep;
    assert(startsWith(resumeDirectory,allowed) && ~contains(resumeDirectory,'..'));
    resume=load(fullfile(resumeDirectory,'report.mat'),'report');
    assert(resume.report.exception_identifier=="PFCS:Fusion:TruthLayout" && resume.report.tests_passed==14);
    recorded=readtable(fullfile(resumeDirectory,'source_fingerprints.csv'),'TextType','string');
    unchanged=before.file~=fullfile(root,string(mfilename)+".m");
    [found,where]=ismember(before.file(unchanged),recorded.file);
    assert(all(found) && isequal(before.sha256(unchanged),recorded.sha256(where)), ...
        'PFCS:Fusion:ResumeSource','Runtime/test sources changed; cannot reuse prior checks.');
    resume.tests=load(fullfile(resumeDirectory,'test_results.mat'));
    resume.first=load(fullfile(resumeDirectory,'raw_01.mat'),'runRecord');
    assert(resume.first.runRecord.completed && resume.first.runRecord.actor_normalized_output==0);
end
[c,v]=fusion_scenario_runner("configuration");
sourceFiles=[v.source_file;fullfile(fileparts(v.source_file),'run_lifecycle.mat')];
sourceBefore=fingerprints(sourceFiles);
resultRoot=fullfile(root,'results','fusion_closed_loop_validation');
if ~isfolder(resultRoot), mkdir(resultRoot); end
outDir=fullfile(resultRoot,['checks_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
identity=struct('schema_version',"PFCS_FUSION_CLOSED_LOOP_VALIDATION_V1", ...
    'data_role',"SHORT_SYNTHETIC_WIRING_CHECK_NOT_PERFORMANCE", ...
    'source_sha256',sourceBefore.sha256,'conclusion_allowed',false,'training_updates',0);
[~,lease]=pfcs_result_lifecycle("create",resultRoot,outDir,identity);
release=onCleanup(@() pfcs_result_lifecycle("release",resultRoot,outDir,lease));
report=struct('directory',string(outDir),'passed',false,'conclusion_allowed',false, ...
    'actor_updates',0,'critic_updates',0,'simulations_started',0,'simulations_completed',0, ...
    'test_count',0,'tests_passed',0,'static_issues',0,'source_unchanged',false, ...
    'exception_identifier',"",'exception_report',"",'data_role',identity.data_role);
report.reused_test_and_first_run_directory=string(resumeDirectory);
cases=cell(2,1); failure=[];
try
    static=table('Size',[0,4],'VariableTypes',{'string','double','string','string'}, ...
        'VariableNames',{'file','line','id','message'});
    staticIndices=1:numel(files);
    if strlength(resumeDirectory)>0, staticIndices=numel(files); end
    for k=staticIndices
        issues=checkcode(char(files(k)),'-id');
        for j=1:numel(issues)
            static(end+1,:)={relative(k),issues(j).line,string(issues(j).id),string(issues(j).message)}; %#ok<AGROW>
        end
    end
    writetable(static,checked('static_analysis.csv'),'Encoding','UTF-8');
    report.static_issues=height(static);
    assert(isempty(static),'PFCS:Fusion:Static','Resolve static issues before simulation.');
    sourceText=strjoin(arrayfun(@fileread,files(1:15),'UniformOutput',false),newline);
    assert(isempty(regexp(sourceText,'\banmpc_\w+\s*\(','once')), ...
        'PFCS:Fusion:Independence','Fusion runtime calls the original MPC stack.');
    assert(isempty(regexp(sourceText,'\bfixed_mpc_\w+\s*\(','once')));
    if strlength(resumeDirectory)>0
        testResults=resume.tests.testResults;
    else
        testResults=run(testsuite(fullfile(root,'tests','fusionClosedLoopTest.m')));
    end
    testTable=table(string({testResults.Name}).',[testResults.Passed].',[testResults.Failed].', ...
        [testResults.Incomplete].','VariableNames',{'test','passed','failed','incomplete'});
    writetable(testTable,checked('test_results.csv'),'Encoding','UTF-8');
    save(checked('test_results.mat'),'testResults','testTable');
    report.test_count=numel(testResults); report.tests_passed=sum([testResults.Passed]);
    assert(all([testResults.Passed]),'PFCS:Fusion:Tests','Preflight failed; no simulations started.');
    % Frozen weight metadata is recorded, and only the declared three weights
    % differ from legacy defaults; no tuning is performed here.
    save(checked('configuration.mat'),'c','v','identity');
    outputs=[0,.5];
    for k=1:2
        fprintf('FUSION_CASE_START=%d OUTPUT=%.1f\n',k,outputs(k));
        if k==1 && strlength(resumeDirectory)>0
            runRecord=resume.first.runRecord;
        else
            report.simulations_started=report.simulations_started+1;
            runRecord=fusion_scenario_runner("simulate",c,v,outputs(k));
        end
        save(checked(sprintf('raw_%02d.mat',k)),'runRecord','-v7.3');
        assert(runRecord.completed,'PFCS:Fusion:ShortRun','Short run failed or hit wall limit; raw evidence retained.');
        analysis=analyze(runRecord);
        save(checked(sprintf('analysis_%02d.mat',k)),'analysis');
        writetable(analysis.samples,checked(sprintf('signals_%02d.csv',k)),'Encoding','UTF-8');
        writetable(runRecord.wiring,checked(sprintf('wiring_%02d.csv',k)),'Encoding','UTF-8');
        assert(analysis.passed,'PFCS:Fusion:TraceValidation','Closed-loop command or physical audit failed.');
        cases{k}=struct('run',runRecord,'analysis',analysis);
        report.simulations_completed=k;
        fprintf('FUSION_CASE_COMPLETE=%d SIM_TIME=%.3f MAX_COMMAND=%.6f MAX_RATE=%.6f\n', ...
            k,runRecord.logs.truth.t(end),analysis.max_command_deg,analysis.max_actual_rate_deg_s);
    end
    metrics=struct2table([cases{1}.analysis.metrics;cases{2}.analysis.metrics]);
    writetable(metrics,checked('metrics.csv'),'Encoding','UTF-8');
    f=trackingFigure(cases); figureGuard=onCleanup(@() close(f));
    exportgraphics(f,checked('tracking.png'),'Resolution',170);
    exportgraphics(f,checked('tracking.pdf'),'ContentType','vector');
    clear figureGuard;
    report.passed=true;
catch exception
    failure=exception;
    report.exception_identifier=string(exception.identifier);
    report.exception_report=string(getReport(exception,'extended','hyperlinks','off'));
    fprintf(2,'%s\n',report.exception_report);
end
after=fingerprints([files;protected]); sourceAfter=fingerprints(sourceFiles);
report.source_unchanged=isequal(before,after) && isequal(sourceBefore,sourceAfter);
report.passed=report.passed && report.source_unchanged;
writetable([before;sourceBefore],checked('source_fingerprints.csv'),'Encoding','UTF-8');
for k=1:numel(files)
    target=checked(fullfile('source_snapshot',char(relative(k))));
    parent=fileparts(target); if ~isfolder(parent), mkdir(parent); end
    copyfile(char(files(k)),target);
end
save(checked('report.mat'),'report','identity');
description=sprintf(['# 独立融合运行栈最小闭环验收\n\n' ...
    '状态：通过=%d。定向测试 %d/%d；静态提示 %d；短仿真完成 %d，启动 %d。\n\n' ...
    '两条8秒直线：1.25 m/s、空载、初始s=2 m、ey=+0.4 m、航向0、' ...
    '理想同步测量、5Hz、实际Plant侧偏刚度倍率1.10。共同冻结MHE配置来自明确批准的第三类失配记录，' ...
    '只提取配置与路径，不复用旧轨迹；本次没有时变载荷或外扰。\n\n' ...
    '残差分别为零与归一化常数+0.5，属于接线测试回调，不是已训练RL。' ...
    '残差上限1°，最大信任0.8，MPC基准命令预留为31.2°，总命令仍为32°，每拍增量3.2°。' ...
    '完整测试参数见configuration.mat和源码快照；没有从验证数据选择参数。\n\n' ...
    '同配置的直线与弯道数值测试比较独立MPC的命令、计划与QP矩阵；不声称预留裕量后的闭环' ...
    '与原MHE-MPC完全等价。MHE直接提供状态/参数；RL支路单独归一化/低通。' ...
    '上一实际下发命令用于QP和热启动/回退，实际转角历史单独保存。' ...
    'Truth仅到Sensor、Analysis日志与终止监视器，不进入MHE/Fusion控制端口。\n\n' ...
    'tracking.png/PDF为实际轨迹、横向/航向误差、命令、实际转角和速率；' ...
    'metrics.csv只统计这8秒，未完成60m整条路径，不能用于控制性能排名。' ...
    '单场墙钟上限120秒，不自动延长；控制周期定义不代表已满足实时预算。\n\n' ...
    '源码与配置来源前后指纹保持=%d；Actor/Critic更新均0，conclusion_allowed=false。' ...
    '旧结果、原三控制器、Plant、MHE、论文和约束不改。完整论文方法还缺残差策略训练和性能验证。\n\n' ...
    '复用来源（如有）：%s。只修正Analysis总线映射时，核对运行源码和测试指纹后复用通过的测试与' ...
    '已完成的零残差轨迹；不按控制效果重跑。Truth总线前六项是车身状态，7/8是转角/速率，' ...
    '9:16为轮速与侧偏状态，不等于18维内部状态原序。转角与Sensor逐点交叉核对。\n\n' ...
    '失败标识：%s\n\n%s\n'],report.passed,report.tests_passed,report.test_count, ...
    report.static_issues,report.simulations_completed,report.simulations_started, ...
    report.source_unchanged,report.reused_test_and_first_run_directory,report.exception_identifier,report.exception_report);
fid=fopen(checked('README.md'),'w','n','UTF-8'); assert(fid>=0);
fileGuard=onCleanup(@() fclose(fid)); fprintf(fid,'%s',description); clear fileGuard;
info=pfcs_result_lifecycle("seal",resultRoot,outDir,lease);
assert(info.state=="SEALED" && info.integrity_status=="MATCH"); clear release;
fprintf('FUSION_RESULT_DIRECTORY=%s\nFUSION_PASSED=%d\n',outDir,report.passed);
if ~isempty(failure), rethrow(failure); end
assert(report.passed,'PFCS:Fusion:Validation','Validation did not pass.');
clear pathGuard;
    function target=checked(name)
        target=fullfile(outDir,name);
        pfcs_result_lifecycle("assert_writable",resultRoot,outDir,lease,target);
    end
end

function a=analyze(r)
% Analysis-only: Truth never returns to the controller or its configuration.
[t,it]=unique(r.logs.truth.t,'last'); truth=r.logs.truth.values(it,:);
[tc,ic]=unique(r.logs.trace.t,'last'); trace=r.logs.trace.values(ic,:);
[ts,is]=unique(r.logs.sensor.t,'last'); sensor=r.logs.sensor.values(is,:);
c=r.configuration; v=r.scenario; tol=1e-10;
assert(max(abs(truth(1,[1:6,9:16,7:8]).'-v.plant.x0(1:16)))<tol, ...
    'PFCS:Fusion:TruthLayout','Unexpected Truth state mapping.');
assert(all(isfinite(truth(:))) && all(isfinite(trace(:))));
actual=interp1(t,truth,tc,'linear');
x=actual(:,1)+v.controlPointLever*cos(actual(:,3));
y=actual(:,2)+v.controlPointLever*sin(actual(:,3));
heading=atan2(sin(actual(:,3)),cos(actual(:,3)));
command=trace(:,11); prior=[0;command(1:end-1)];
actualDelta=interp1(ts,sensor(:,8),tc,'previous');
assert(max(abs(actual(:,7)-actualDelta))<tol,'PFCS:Fusion:TruthAngle','Truth angle disagrees with ideal Sensor.');
measuredPrior=[actualDelta(1);actualDelta(1:end-1)];
a.command_writeback_error=max(abs(trace(:,13)-command));
a.command_history_error=max(abs(trace(:,12)-prior));
a.measured_history_error=max(abs(trace(:,14)-measuredPrior));
a.sum_error=max(abs(command-trace(:,4)-trace(:,10)));
a.command_limit_violations=sum(abs(command)>c.fusion.command_max_rad+tol);
a.increment_violations=sum(abs(command-prior)>c.fusion.command_increment_max_rad+tol);
a.baseline_limit_violations=sum(abs(trace(:,4))>c.fusion.base_command_max_rad+tol);
a.baseline_increment_violations=sum(abs(trace(:,4)-prior)>c.fusion.command_increment_max_rad+tol);
a.actual_angle_violations=sum(abs(truth(:,7))>c.fusion.physical_angle_max_rad+tol);
a.actual_rate_violations=sum(abs(truth(:,8))>c.fusion.physical_rate_max_rad_s+tol);
a.max_command_deg=rad2deg(max(abs(command)));
a.max_actual_rate_deg_s=rad2deg(max(abs(truth(:,8))));
a.max_actual_angle_deg=rad2deg(max(abs(truth(:,7))));
a.max_weighted_residual_deg=rad2deg(max(abs(trace(:,10))));
a.active_residual_samples=sum(abs(trace(:,10))>tol);
a.max_alpha=max(trace(:,8));
a.sample_count=numel(tc); a.sample_period_error=max(abs(diff(tc)-.2));
a.passed=all([a.command_writeback_error,a.command_history_error,a.measured_history_error,a.sum_error]<=tol) && ...
    all([a.command_limit_violations,a.increment_violations,a.baseline_limit_violations, ...
    a.baseline_increment_violations,a.actual_angle_violations,a.actual_rate_violations]==0) && ...
    numel(tc)==41 && a.sample_period_error<1e-9;
if r.actor_normalized_output==0
    a.passed=a.passed && a.active_residual_samples==0;
else
    a.passed=a.passed && a.active_residual_samples>0;
end
a.samples=table(tc,x,y,y,rad2deg(heading),rad2deg(command), ...
    rad2deg(actual(:,7)),rad2deg(actual(:,8)),rad2deg(trace(:,4)), ...
    rad2deg(trace(:,10)),trace(:,8),trace(:,16), ...
    'VariableNames',{'time_s','X_m','Y_m','ey_m','epsi_deg','command_deg', ...
    'actual_angle_deg','actual_rate_deg_s','base_command_deg','weighted_residual_deg','alpha','mhe_state_used'});
a.metrics=struct('actor_test_output',r.actor_normalized_output,'duration_s',t(end), ...
    'control_samples',numel(tc),'short_window_ey_rmse_m',sqrt(mean(y.^2)), ...
    'final_ey_m',y(end),'final_epsi_deg',rad2deg(heading(end)), ...
    'max_command_deg',a.max_command_deg,'max_actual_angle_deg',a.max_actual_angle_deg, ...
    'max_actual_rate_deg_s',a.max_actual_rate_deg_s, ...
    'max_weighted_residual_deg',a.max_weighted_residual_deg,'max_alpha',a.max_alpha, ...
    'active_residual_samples',a.active_residual_samples,'passed',a.passed,'conclusion_allowed',false);
end

function f=trackingFigure(cases)
f=figure('Visible','off','Color','w','Position',[50 50 1420 1120]);
layout=tiledlayout(f,3,2,'TileSpacing','compact','Padding','compact');
labels={'实际路径','横向误差','航向误差','转角命令','实际转角','实际转角速率'};
units={'Y / m','横向误差 / m','航向误差 / °','转角命令 / °','实际转角 / °','实际速率 / (°/s)'};
cols={'Y_m','ey_m','epsi_deg','command_deg','actual_angle_deg','actual_rate_deg_s'};
styles={'-','--'}; colors=[0 .35 .75;.88 .25 .10];
for p=1:6
    ax=nexttile(layout); hold(ax,'on');
    for k=1:2
        d=cases{k}.analysis.samples;
        xx=d.time_s; if p==1, xx=d.X_m; end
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
    if p==1, legend(ax,{'零残差','固定测试输出 +0.5'},'Location','northeast'); end
end
title(layout,{'独立融合运行栈：8 秒闭环接线验收', ...
    '直线，1.25 m/s，初始横向 +0.4 m；测试回调，未经残差策略训练'}, ...
    'FontName','Microsoft YaHei','FontSize',16);
end

function records=fingerprints(files)
hash=strings(numel(files),1);
for k=1:numel(files)
    fid=fopen(char(files(k)),'rb'); assert(fid>=0); cleanup=onCleanup(@() fclose(fid));
    bytes=fread(fid,inf,'*uint8'); clear cleanup;
    digest=java.security.MessageDigest.getInstance('SHA-256'); digest.update(bytes);
    hash(k)=string(lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[])));
end
records=table(files(:),hash,'VariableNames',{'file','sha256'});
end
