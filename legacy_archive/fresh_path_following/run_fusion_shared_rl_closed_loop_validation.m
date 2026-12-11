function report=run_fusion_shared_rl_closed_loop_validation()
%RUN_FUSION_SHARED_RL_CLOSED_LOOP_VALIDATION Approved real-Actor 10 s wiring run.
root=fileparts(mfilename('fullpath')); oldPath=path;
pathGuard=onCleanup(@()path(oldPath)); %#ok<NASGU>
addpath(root,fullfile(root,'src'),fullfile(root,'tests'));
resultRoot=fullfile(root,'results','fusion_shared_rl_closed_loop_validation');
if ~isfolder(resultRoot), mkdir(resultRoot); end
outDir=fullfile(resultRoot,['checks_20261003_' char(datetime('now','Format','HHmmss_SSS'))]);
identity=struct('schema_version',"PFCS_SHARED_RL_SHORT_LOOP_V1", ...
    'project_date',"2026-10-03",'duration_s',10,'conclusion_allowed',false,'training_updates',0);
[~,lease]=pfcs_result_lifecycle("create",resultRoot,outDir,identity);
releaseLifecycle=@pfcs_result_lifecycle;
release=onCleanup(@()releaseLifecycle("release",resultRoot,outDir,lease)); %#ok<NASGU>
report=struct('directory',string(outDir),'passed',false,'conclusion_allowed',false, ...
    'actor_updates',0,'critic_updates',0,'simulations_started',0,'simulations_completed',0, ...
    'test_count',0,'tests_passed',0,'exception_identifier',"",'exception_report',"");
newNames=["src/fusion_shared_rl_runtime.m";"src/fusion_shared_rl_controller_sfun.m"; ...
    "src/fusion_shared_rl_output_schema.m";"src/fusion_shared_rl_scenario_runner.m"; ...
    "tests/fusionSharedRlClosedLoopTest.m";"run_fusion_shared_rl_closed_loop_validation.m"];
protectedNames=["fusion_controller_sfun";"fusion_output_schema";"fusion_scenario_runner"; ...
    "fusion_mpc_config";"fusion_mpc_core_step";"fusion_mpc_qp";"fusion_mpc_warm_start"; ...
    "fusion_mhe_feedback";"fusion_mpc_preprocess";"pfcs_result_lifecycle"];
protectedFiles=[fullfile(root,"src",protectedNames+".m");fullfile(root,"run_fusion_closed_loop_validation.m")];
before=arrayfun(@fileHash,protectedFiles);
try
    [c,v,source]=fusion_shared_rl_scenario_runner("configuration");
    weightsBefore=c.policy.actor.Learnables; cfgBefore=c.policy.cfg;
    static=cell(numel(newNames),1);
    for k=1:numel(newNames)
        file=fullfile(root,newNames(k)); static{k}=checkcode(file,'-id');
        [~,name,ext]=fileparts(file); copyfile(file,checked(string(name)+"_source"+string(ext)));
    end
    save(checked('static_analysis.mat'),'static','newNames');
    suite=matlab.unittest.TestSuite.fromClass(?fusionSharedRlClosedLoopTest);
    assert(numel(suite)<=10,'PFCS:SharedRL:Budget','New test budget exceeded.');
    testResults=run(suite);
    testTable=table(string({testResults.Name}).',[testResults.Passed].',[testResults.Failed].', ...
        [testResults.Incomplete].','VariableNames',{'test','passed','failed','incomplete'});
    writetable(testTable,checked('test_results.csv'),'Encoding','UTF-8');
    save(checked('test_results.mat'),'testResults','testTable');
    report.test_count=numel(testResults); report.tests_passed=sum([testResults.Passed]);
    assert(all([testResults.Passed]),'PFCS:SharedRL:Tests','Preflight failed; no simulation started.');
    frozenConfiguration=rmfield(c,'policy');
    save(checked('configuration.mat'),'frozenConfiguration','v','source','identity');
    oldFileGen=Simulink.fileGenControl('getConfig');
    fileGenGuard=onCleanup(@()Simulink.fileGenControl('setConfig','config',oldFileGen));
    Simulink.fileGenControl('set','CacheFolder',checked('simulink_cache'), ...
        'CodeGenFolder',checked('simulink_codegen'),'createDir',true);
    fprintf('SHARED_RL_REAL_LOOP_START DURATION=10 SPEED=1.25 EY=0.4\n');
    report.simulations_started=1;
    runRecord=fusion_shared_rl_scenario_runner("simulate",c,v,checked('shared_rl_short_loop.slx'));
    save(checked('raw.mat'),'runRecord','-v7.3');
    clear fileGenGuard;
    analysis=analyze(runRecord,c.policy);
    save(checked('analysis.mat'),'analysis');
    writetable(analysis.samples,checked('signals.csv'),'Encoding','UTF-8');
    writetable(analysis.trace_table,checked('controller_trace.csv'),'Encoding','UTF-8');
    writetable(struct2table(analysis.metrics),checked('metrics.csv'),'Encoding','UTF-8');
    writetable(runRecord.wiring,checked('wiring.csv'),'Encoding','UTF-8');
    f=trackingFigure(analysis); fg=onCleanup(@()close(f));
    exportgraphics(f,checked('tracking.png'),'Resolution',180);
    exportgraphics(f,checked('tracking.pdf'),'ContentType','vector'); clear fg;
    f=mixingFigure(analysis); fg=onCleanup(@()close(f));
    exportgraphics(f,checked('command_mix.png'),'Resolution',180); clear fg;
    report.completed_short_run=runRecord.completed;
    report.simulations_completed=double(runRecord.completed);
    report.audit_passed=analysis.passed; report.metrics=analysis.metrics;
    report.actor_weights_unchanged=isequaln(weightsBefore,c.policy.actor.Learnables);
    report.policy_cfg_unchanged=isequaln(cfgBefore,c.policy.cfg);
    report.frozen_sources_unchanged=isequal(source.sha256,arrayfun(@fileHash,source.files));
    assert(runRecord.completed,'PFCS:SharedRL:ShortRun','Short run incomplete; retain all evidence.');
    assert(analysis.passed,'PFCS:SharedRL:Audit','Closed-loop interface or physical audit failed.');
    assert(report.actor_weights_unchanged && report.policy_cfg_unchanged && report.frozen_sources_unchanged, ...
        'PFCS:SharedRL:Mutation','Frozen policy or source changed.');
    report.passed=true;
catch exception
    report.exception_identifier=string(exception.identifier);
    report.exception_report=string(getReport(exception,'extended','hyperlinks','off'));
    fprintf(2,'%s\n',report.exception_report);
end
report.protected_sources_unchanged=isequal(before,arrayfun(@fileHash,protectedFiles));
report.passed=report.passed && report.protected_sources_unchanged;
fingerprints=table(protectedFiles,before,'VariableNames',{'file','sha256'});
writetable(fingerprints,checked('protected_source_fingerprints.csv'),'Encoding','UTF-8');
save(checked('report.mat'),'report','identity');
fid=fopen(checked('README.md'),'w','n','UTF-8'); assert(fid>=0);
fileGuard=onCleanup(@()fclose(fid));
fprintf(fid,'# 同一冻结RL的真实融合闭环接线验收\n\n日期：2026-10-03。通过=%d；定向测试%d/%d；完成短仿真%d。\n\n', ...
    report.passed,report.tests_passed,report.test_count,report.simulations_completed);
fprintf(fid,'场景：60 m直线路径中的10秒窗口，1.25 m/s，初始s=2 m、ey=+0.4 m、航向误差0；空载，无外扰，理想同步Sensor，控制周期0.2秒。\n');
fprintf(fid,'Plant、MHE、独立预测模型和权重沿用指定封存配置；新分支仅取消残差专用0.8°预留，MPC候选上限由31.2°恢复32°，命令增量仍3.2°/拍。\n\n');
fprintf(fid,'RL采用small_joint_20260914_212745_527原冻结Actor及原12维测量/预瞄输入，历史actor_step=30，关闭探索。MHE状态与参数只进入融合MPC；Actor/Critic更新0。\n');
fprintf(fid,'新日志为5201/45维；两个候选共用上一实际命令。实际命令同时回写真实MPC及RL历史。\n');
fprintf(fid,'Truth不进入控制器/MHE控制端口，仅用于测量生成、Analysis日志和终止监视。控制器不读取Plant真实参数。\n\n');
fprintf(fid,'tracking.png/PDF展示实际轨迹、横向/航向误差、命令、实际转角与速率；command_mix.png展示候选命令及权重。\n');
fprintf(fid,'本窗口未完成60 m全程，没有独立控制器配对对照，不能据此作性能排名或稳定性结论；conclusion_allowed=false。\n');
fprintf(fid,'既有场景已经用于诊断，不称最终盲测；不用于梯度或检查点选择。\n\n');
if isfield(report,'metrics'), fprintf(fid,'短窗口指标详见metrics.csv；全部接口与物理核验详见analysis.mat。\n'); end
fprintf(fid,'失败标识：%s\n\n%s\n',report.exception_identifier,report.exception_report);
clear fileGuard;
sealed=pfcs_result_lifecycle("seal",resultRoot,outDir,lease);
assert(sealed.state=="SEALED" && sealed.integrity_status=="MATCH");
clear release;
fprintf('SHARED_RL_CLOSED_LOOP_DIRECTORY=%s\nPASSED=%d TESTS=%d/%d\n', ...
    outDir,report.passed,report.tests_passed,report.test_count);
if isfield(report,'metrics'), disp(report.metrics); end
    function target=checked(name)
        target=fullfile(outDir,name);
        pfcs_result_lifecycle("assert_writable",resultRoot,outDir,lease,target);
    end
end

function a=analyze(r,policy)
% Truth is used only here, after simulation. Straight-path geometry is explicit.
[t,it]=unique(r.logs.truth.t,'last'); truth=r.logs.truth.values(it,:);
[tc,ic]=unique(r.logs.trace.t,'last'); trace=r.logs.trace.values(ic,:);
[ts,is]=unique(r.logs.sensor.t,'last'); sensor=r.logs.sensor.values(is,:);
[td,id]=unique(r.logs.controller.t,'last'); diagnostic=r.logs.controller.values(id,:);
c=r.configuration; v=r.scenario; s=fusion_shared_rl_output_schema(); tol=1e-10;
assert(max(abs(truth(1,[1:6,9:16,7:8]).'-v.plant.x0(1:16)))<tol, ...
    'PFCS:SharedRL:TruthLayout','Unexpected Truth bus state mapping.');
assert(all(isfinite(truth(:))),'PFCS:SharedRL:TruthFinite','Nonfinite Plant output.');
actual=interp1(t,truth,tc,'linear'); measured=interp1(ts,sensor,tc,'previous');
x=actual(:,1)+v.controlPointLever*cos(actual(:,3));
y=actual(:,2)+v.controlPointLever*sin(actual(:,3));
heading=atan2(sin(actual(:,3)),cos(actual(:,3)));
command=trace(:,11); previous=[c.fusion.initial_history_rad(1);command(1:end-1)];
alpha=trace(:,8); mpc=trace(:,4); rl=trace(:,6); normal=trace(:,20)==0;
a.actual_angle_sensor_error=max(abs(actual(:,7)-measured(:,8)));
a.command_history_error=max(abs(trace(:,12)-previous));
a.mpc_writeback_error=max(abs(trace(:,13)-command));
a.rl_writeback_error=max(abs(trace(:,24)-command));
a.mix_error=max(abs(command(normal)-((1-alpha(normal)).*mpc(normal)+alpha(normal).*rl(normal))));
a.candidate_increment_violations=sum(abs(mpc(normal)-previous(normal))>c.fusion.command_increment_max_rad+tol) + ...
    sum(abs(rl(normal)-previous(normal))>c.fusion.command_increment_max_rad+tol);
a.command_violations=sum(abs(command)>c.fusion.command_max_rad+tol);
a.increment_violations=sum(abs(command(normal)-previous(normal))>c.fusion.command_increment_max_rad+tol);
a.candidate_angle_violations=sum(abs(mpc(normal))>c.fusion.command_max_rad+tol) + ...
    sum(abs(rl(normal))>c.fusion.command_max_rad+tol);
a.actual_angle_violations=sum(abs(truth(:,7))>c.fusion.physical_angle_max_rad+tol);
a.actual_rate_violations=sum(abs(truth(:,8))>c.fusion.physical_rate_max_rad_s+tol);
a.alpha_violations=sum(alpha<0 | alpha>c.fusion.alpha_max);
a.disabled_samples=sum(~normal); a.gate_violations=sum(trace(:,17)<.5 & alpha~=0);
a.unexpected_disabled_samples=sum(~normal & tc>1e-9);
a.alpha_timing_error=max(abs(trace(normal & trace(:,17)>.5,23)-alpha(normal & trace(:,17)>.5)));
% Replay the original observation construction and Actor, never update either.
rs=[]; priorDelta=0; historyValid=false; obsError=zeros(numel(tc),1);
actionError=obsError; commandError=obsError;
for k=1:numel(tc)
    [obs,ref,rs,enabled]=rl_td3_preview_observation(measured(k,:).',c.path,rs,c.reference, ...
        policy.cfg,previous(k),priorDelta,historyValid);
    request=0;
    if enabled && ref.refValid>.5
        request=double(extractdata(predict(policy.actor,dlarray(single(obs),'CB'))));
    end
    [candidate,normalized]=rl_td3_preview_action(request,previous(k),policy.cfg);
    obsError(k)=max(abs(obs-trace(k,s.observation).'));
    actionError(k)=abs(normalized-trace(k,5)); commandError(k)=abs(candidate-rl(k));
    priorDelta=measured(k,8); historyValid=enabled;
end
a.max_observation_error=max(obsError); a.max_action_error=max(actionError);
a.max_reinferred_command_error_rad=max(commandError);
finite=all(isfinite(trace(:,[1:21,23:s.width])),'all');
a.passed=finite && all([a.actual_angle_sensor_error,a.command_history_error,a.mpc_writeback_error, ...
    a.rl_writeback_error,a.mix_error,a.alpha_timing_error]<=tol) && ...
    all([a.candidate_increment_violations,a.command_violations,a.increment_violations, ...
    a.candidate_angle_violations,a.actual_angle_violations,a.actual_rate_violations, ...
    a.alpha_violations,a.gate_violations,a.unexpected_disabled_samples]==0) && ...
    a.max_observation_error<=1e-10 && a.max_action_error<=1e-6 && ...
    a.max_reinferred_command_error_rad<=1e-12+policy.cfg.action_step_rad*1e-6 && ...
    numel(tc)==51 && max(abs(diff(tc)-.2))<1e-9 && any(alpha>0);
a.samples=table(tc,x,y,y,rad2deg(heading),rad2deg(command),rad2deg(actual(:,7)), ...
    rad2deg(actual(:,8)),rad2deg(mpc),rad2deg(rl),alpha,trace(:,9),trace(:,16), ...
    'VariableNames',{'time_s','X_m','Y_m','ey_m','epsi_deg','command_deg','actual_angle_deg', ...
    'actual_rate_deg_s','mpc_candidate_deg','rl_candidate_deg','alpha','alpha_next','mhe_state_used'});
a.trace_table=array2table(trace,'VariableNames',s.names);
a.dense=struct('t',t,'X',truth(:,1)+v.controlPointLever*cos(truth(:,3)), ...
    'Y',truth(:,2)+v.controlPointLever*sin(truth(:,3)), ...
    'heading_deg',rad2deg(atan2(sin(truth(:,3)),cos(truth(:,3)))), ...
    'angle_deg',rad2deg(truth(:,7)),'rate_deg_s',rad2deg(truth(:,8)));
d=a.dense;
a.metrics=struct('duration_s',t(end)-t(1),'control_samples',numel(tc), ...
    'initial_s_m',v.initial_s,'final_progress_m',diagnostic(end,3), ...
    'short_window_ey_rmse_m',sqrt(trapz(t,d.Y.^2)/(t(end)-t(1))), ...
    'final_ey_m',d.Y(end),'final_epsi_deg',d.heading_deg(end), ...
    'max_command_deg',rad2deg(max(abs(command))),'max_actual_angle_deg',max(abs(d.angle_deg)), ...
    'max_actual_rate_deg_s',max(abs(d.rate_deg_s)),'max_alpha',max(alpha), ...
    'rl_active_samples',sum(alpha>0),'mhe_state_samples',sum(trace(:,16)>.5), ...
    'fallback_samples',sum(interp1(td,diagnostic(:,30),tc,'previous')>0), ...
    'max_observation_error',a.max_observation_error,'max_action_error',a.max_action_error, ...
    'passed',a.passed,'conclusion_allowed',false);
end

function f=trackingFigure(a)
f=figure('Visible','off','Color','w','Position',[50 50 1280 1060]);
layout=tiledlayout(f,3,2,'TileSpacing','compact','Padding','compact'); d=a.dense;
labels={'实际轨迹（纵向放大）','横向误差','航向误差','转角命令（5 Hz保持）','实际转角','实际转角速率'};
units={'Y / m','横向误差 / m','航向误差 / °','命令 / °','转角 / °','速率 / (°/s)'};
ys={d.Y,d.Y,d.heading_deg,a.samples.command_deg,d.angle_deg,d.rate_deg_s};
for k=1:6
    ax=nexttile(layout); hold(ax,'on'); xx=d.t; if k==1, xx=d.X; end
    if k==4
        stairs(ax,a.samples.time_s,ys{k},'Color',[.82 .25 .08],'LineWidth',1.6);
    else
        plot(ax,xx,ys{k},'Color',[.05 .38 .75],'LineWidth',1.6);
    end
    yline(ax,0,':','Color',[.4 .4 .4]); grid(ax,'on'); title(ax,labels{k}); ylabel(ax,units{k});
    if k==1, xlabel(ax,'X / m'); legend(ax,{'融合控制实际轨迹','参考直线'},'Location','northeast');
    else, xlabel(ax,'时间 / s'); xlim(ax,[0 10]); end
    set(ax,'FontName','Microsoft YaHei','FontSize',11);
end
title(layout,{'同一冻结RL + 融合MPC：10秒真实闭环', ...
    '直线，1.25 m/s，初始横向 +0.4 m；空载无外扰；短窗口接线验证，非全程性能比较'}, ...
    'FontName','Microsoft YaHei','FontSize',15);
end

function f=mixingFigure(a)
f=figure('Visible','off','Color','w','Position',[60 60 1250 620]);
l=tiledlayout(f,2,1,'TileSpacing','compact'); d=a.samples;
ax=nexttile(l); hold(ax,'on');
stairs(ax,d.time_s,d.mpc_candidate_deg,'LineWidth',1.3);
stairs(ax,d.time_s,d.rl_candidate_deg,'--','LineWidth',1.3);
stairs(ax,d.time_s,d.command_deg,'k','LineWidth',1.5);
legend(ax,{'融合MPC候选','原冻结RL候选','实际下发命令'},'Location','northeast');
ylabel(ax,'命令 / °'); grid(ax,'on'); xlim(ax,[0 10]);
ax2=nexttile(l); stairs(ax2,d.time_s,d.alpha,'LineWidth',1.5); grid(ax2,'on');
ylabel(ax2,'本拍RL权重'); xlabel(ax2,'时间 / s'); xlim(ax2,[0 10]); ylim(ax2,[0 .8]);
set([ax,ax2],'FontName','Microsoft YaHei','FontSize',11);
title(l,'候选命令与实际融合权重（冻结信任参数，无训练）','FontName','Microsoft YaHei');
end

function hash=fileHash(file)
fid=fopen(file,'rb'); assert(fid>=0); cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
digest=java.security.MessageDigest.getInstance('SHA-256');
while ~feof(fid)
    bytes=fread(fid,1024*1024,'*uint8');
    if ~isempty(bytes), digest.update(typecast(bytes,'int8')); end
end
hash=string(lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[])));
end
