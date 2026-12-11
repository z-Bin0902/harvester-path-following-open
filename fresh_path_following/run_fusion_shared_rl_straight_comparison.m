function report=run_fusion_shared_rl_straight_comparison()
%RUN_FUSION_SHARED_RL_STRAIGHT_COMPARISON Frozen full-straight paired ablation.
root=fileparts(mfilename('fullpath')); oldPath=path;
pathGuard=onCleanup(@()path(oldPath));
addpath(root,fullfile(root,'src'),fullfile(root,'tests'));
resultRoot=fullfile(root,'results','fusion_shared_rl_straight_comparison');
if ~isfolder(resultRoot), mkdir(resultRoot); end
outDir=fullfile(resultRoot,['compare_20261003_' char(datetime('now','Format','HHmmss_SSS'))]);
identity=struct('schema_version',"PFCS_SHARED_RL_STRAIGHT_PAIR_V1", ...
    'project_date',"2026-10-03",'steady_segment_start_m',15, ...
    'simulation_limit_s',75,'wall_limit_s',600,'conclusion_allowed',false,'training_updates',0);
[~,lease]=pfcs_result_lifecycle("create",resultRoot,outDir,identity);
lifecycle=@pfcs_result_lifecycle;
release=onCleanup(@()lifecycle("release",resultRoot,outDir,lease));
report=struct('directory',string(outDir),'passed',false,'conclusion_allowed',false, ...
    'actor_updates',0,'critic_updates',0,'simulations_started',0,'simulations_completed',0, ...
    'test_count',0,'tests_passed',0,'exception_identifier',"",'exception_report',"");
changedNames=["src/fusion_shared_rl_step.m";"src/fusion_shared_rl_runtime.m"; ...
    "src/fusion_shared_rl_output_schema.m";"src/fusion_shared_rl_scenario_runner.m"; ...
    "tests/fusionSharedRlStraightComparisonTest.m";"run_fusion_shared_rl_straight_comparison.m"];
readOnlyNames=["src/fusion_shared_rl_policy.m";"src/fusion_command_mix.m"; ...
    "src/fusion_shared_rl_controller_sfun.m";"run_fusion_shared_rl_closed_loop_validation.m"; ...
    "src/pfcs_result_lifecycle.m"];
files=fullfile(root,[changedNames;readOnlyNames]); before=arrayfun(@fileHash,files);
cases=cell(2,1);
try
    [bundle,scene,source]=fusion_shared_rl_scenario_runner("full_configuration","FUSION");
    weightsBefore=bundle.policy.actor.Learnables; policyCfgBefore=bundle.policy.cfg;
    pair={bundle,bundle}; pair{2}.control_variant="MPC_ONLY_ABLATION";
    assert(isequaln(rmfield(pair{1},'control_variant'),rmfield(pair{2},'control_variant')), ...
        'PFCS:SharedRL:Pair','Variants differ in more than the declared ablation selector.');
    frozenConfiguration=rmfield(bundle,'policy'); variants=["FUSION","MPC_ONLY_ABLATION"];
    save(checked('configuration.mat'),'frozenConfiguration','scene','source','identity','variants');
    static=cell(numel(changedNames),1);
    for k=1:numel(changedNames)
        file=fullfile(root,changedNames(k)); static{k}=checkcode(file,'-id');
        [~,name,ext]=fileparts(file); copyfile(file,checked(string(name)+"_source"+string(ext)));
    end
    save(checked('static_analysis.mat'),'static','changedNames');
    suite=matlab.unittest.TestSuite.fromClass(?fusionSharedRlStraightComparisonTest);
    assert(numel(suite)<=8,'PFCS:SharedRL:Budget','Targeted test budget exceeded.');
    results=run(suite);
    testTable=table(string({results.Name}).',[results.Passed].',[results.Failed].', ...
        [results.Incomplete].','VariableNames',{'test','passed','failed','incomplete'});
    save(checked('test_results.mat'),'results','testTable');
    writetable(testTable,checked('test_results.csv'),'Encoding','UTF-8');
    report.test_count=numel(results); report.tests_passed=sum([results.Passed]);
    assert(all([results.Passed]),'PFCS:SharedRL:Tests','Preflight failed; no simulation started.');
    oldFileGen=Simulink.fileGenControl('getConfig');
    fileGenGuard=onCleanup(@()Simulink.fileGenControl('setConfig','config',oldFileGen));
    Simulink.fileGenControl('set','CacheFolder',checked('simulink_cache'), ...
        'CodeGenFolder',checked('simulink_codegen'),'createDir',true);
    for k=1:2
        cfg=pair{k}; tag=lower(cfg.control_variant);
        fprintf('STRAIGHT_PAIR_START=%s LIMIT_S=75 WALL_LIMIT_S=600\n',cfg.control_variant);
        report.simulations_started=report.simulations_started+1;
        runRecord=fusion_shared_rl_scenario_runner("simulate_full",cfg,scene, ...
            checked("straight_"+tag+".slx"));
        save(checked("raw_"+tag+".mat"),'runRecord','-v7.3');
        report.simulations_completed=report.simulations_completed+double(runRecord.completed);
        fprintf('STRAIGHT_PAIR_SIM_COMPLETE=%s COMPLETED=%d END=%s TIME=%.3f PROGRESS=%.6f\n', ...
            cfg.control_variant,runRecord.completed,runRecord.end_reason, ...
            runRecord.logs.truth.t(end),runRecord.logs.controller.values(end,3));
        analysis=analyzeFull(runRecord,cfg.policy); cases{k}=analysis;
        save(checked("analysis_"+tag+".mat"),'analysis');
        writetable(analysis.samples,checked("signals_"+tag+".csv"),'Encoding','UTF-8');
        writetable(analysis.trace_table,checked("trace_"+tag+".csv"),'Encoding','UTF-8');
        writetable(struct2table(analysis.metrics),checked("metrics_"+tag+".csv"),'Encoding','UTF-8');
        writetable(runRecord.wiring,checked("wiring_"+tag+".csv"),'Encoding','UTF-8');
        f=comparisonFigure(cases(1:k),false); fg=onCleanup(@()close(f));
        exportgraphics(f,checked("tracking_through_case_"+string(k)+".png"),'Resolution',180); clear fg;
        assert(runRecord.completed,'PFCS:SharedRL:Incomplete','Full path incomplete; do not extend limits.');
        assert(analysis.passed,'PFCS:SharedRL:Audit','Command, history, original-policy or physical audit failed.');
        fprintf('STRAIGHT_PAIR_AUDIT=%s FULL_RMSE=%.10f STEADY_RMSE=%.10f\n', ...
            cfg.control_variant,analysis.metrics.full_ey_rmse_m,analysis.metrics.steady_ey_rmse_m);
    end
    clear fileGenGuard;
    metrics=struct2table([cases{1}.metrics;cases{2}.metrics]);
    writetable(metrics,checked('metrics.csv'),'Encoding','UTF-8');
    report.metrics=metrics;
    for steady=[false,true]
        name="tracking_full"; if steady, name="tracking_after_15m"; end
        f=comparisonFigure(cases,steady); fg=onCleanup(@()close(f));
        exportgraphics(f,checked(name+".png"),'Resolution',180);
        exportgraphics(f,checked(name+".pdf"),'ContentType','vector'); clear fg;
    end
    f=weightFigure(cases); fg=onCleanup(@()close(f));
    exportgraphics(f,checked('mixing_weight.png'),'Resolution',180); clear fg;
    report.actor_weights_unchanged=isequaln(weightsBefore,bundle.policy.actor.Learnables);
    report.policy_cfg_unchanged=isequaln(policyCfgBefore,bundle.policy.cfg);
    report.frozen_sources_unchanged=isequal(source.sha256,arrayfun(@fileHash,source.files));
    assert(report.actor_weights_unchanged && report.policy_cfg_unchanged && report.frozen_sources_unchanged, ...
        'PFCS:SharedRL:Mutation','Frozen policy or source changed.');
    report.passed=true;
catch exception
    report.exception_identifier=string(exception.identifier);
    report.exception_report=string(getReport(exception,'extended','hyperlinks','off'));
    fprintf(2,'%s\n',report.exception_report);
end
report.source_files_unchanged_during_run=isequal(before,arrayfun(@fileHash,files));
report.passed=report.passed && report.source_files_unchanged_during_run;
fingerprints=table(files,before,'VariableNames',{'file','sha256'});
writetable(fingerprints,checked('source_fingerprints.csv'),'Encoding','UTF-8');
save(checked('report.mat'),'report','identity');
fid=fopen(checked('README.md'),'w','n','UTF-8'); assert(fid>=0);
fileGuard=onCleanup(@()fclose(fid));
fprintf(fid,'# 完整直线：同一冻结RL融合与MPC单独作用的配对消融\n\n日期：2026-10-03。通过=%d；定向测试%d/%d；完整轨迹%d/2。\n\n', ...
    report.passed,report.tests_passed,report.test_count,report.simulations_completed);
fprintf(fid,'两组仅control_variant不同：FUSION沿用冻结信任更新；MPC_ONLY_ABLATION只强制实际组合权重为0，MHE仍正常运行，Actor仍推理并留档。后者明确是融合MPC消融，不能冒充原独立MHE-MPC结果。\n\n');
fprintf(fid,'共同条件：60 m直线路径，初始s=2 m、ey=+0.4 m、航向误差0、参考速度1.25 m/s、空载无外扰、理想同步测量、相同seed和Plant初态、5Hz。\n');
fprintf(fid,'到参考进度60 m即停；每条上限75秒仿真/600秒墙钟，不自动延长。原10秒入口保留。\n');
fprintf(fid,'MHE、MPC模型/权重/约束、冻结Actor、观测/动作映射均相同。不训练、不修改Plant或原三控制器。Truth不进入控制输入。\n\n');
fprintf(fid,'全程及预声明s>=15 m段分别统计；RMSE采用时间积分，分段从参考进度插值得到的15m时刻开始。命令变化率为段内命令总变差除以时长。\n');
fprintf(fid,'消融组alpha_current/alpha_next仅记录未执行的信任状态，实际参与程度以alpha_used=0为准。\n');
fprintf(fid,'tracking_full、tracking_after_15m的PNG/PDF含实际轨迹、横向/航向误差、命令、实际转角与速率；mixing_weight.png展示实际权重与修正。\n\n');
fprintf(fid,'本次是单一直线、单一速度、单一种子、无外扰的探索性配对。既有场景已经用于诊断，不恢复盲测资格；不用于梯度或选模，conclusion_allowed=false。\n');
fprintf(fid,'来源/源码保护及逐拍复算见report.mat、analysis_*.mat；指标见metrics.csv。旧封存结果不变。\n\n');
fprintf(fid,'失败标识：%s\n\n%s\n',report.exception_identifier,report.exception_report);
clear fileGuard;
info=pfcs_result_lifecycle("seal",resultRoot,outDir,lease);
assert(info.state=="SEALED" && info.integrity_status=="MATCH"); clear release;
fprintf('STRAIGHT_PAIR_DIRECTORY=%s\nPASSED=%d TESTS=%d/%d COMPLETE=%d/2\n', ...
    outDir,report.passed,report.tests_passed,report.test_count,report.simulations_completed);
if isfield(report,'metrics')
    disp(report.metrics(:,{'variant','duration_s','full_ey_rmse_m','steady_ey_rmse_m','steady_epsi_rmse_deg','max_alpha'}));
end
clear pathGuard;
    function target=checked(name)
        target=fullfile(outDir,name);
        pfcs_result_lifecycle("assert_writable",resultRoot,outDir,lease,target);
    end
end

function a=analyzeFull(r,policy)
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
active=normal & trace(:,17)>.5;
isAblation=r.control_variant=="MPC_ONLY_ABLATION";
if isAblation
    a.alpha_timing_error=max(abs(alpha));
    a.ablation_command_error=max(abs(command(normal)-mpc(normal)));
    a.reason_violations=sum(trace(active,25)~=s.reason_codes.MPC_ONLY_ABLATION);
    participation=all(alpha==0) && any(trace(:,16)>.5);
else
    a.alpha_timing_error=max(abs(trace(active,23)-alpha(active)));
    a.ablation_command_error=0; a.reason_violations=sum(trace(active,25)~=s.reason_codes.OK);
    participation=any(alpha>0);
end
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
    a.rl_writeback_error,a.mix_error,a.alpha_timing_error,a.ablation_command_error]<=tol) && ...
    all([a.candidate_increment_violations,a.command_violations,a.increment_violations, ...
    a.candidate_angle_violations,a.actual_angle_violations,a.actual_rate_violations, ...
    a.alpha_violations,a.gate_violations,a.unexpected_disabled_samples,a.reason_violations]==0) && ...
    a.max_observation_error<=1e-10 && a.max_action_error<=1e-6 && ...
    a.max_reinferred_command_error_rad<=1e-12+policy.cfg.action_step_rad*1e-6 && ...
    numel(tc)>=2 && max(abs(diff(tc)-.2))<1e-9 && participation && r.completed;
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
fullMetric=windowMetrics(d,0,t(end),tc,command);
assert(all(diff(diagnostic(:,3))>=-1e-8),'PFCS:SharedRL:Progress','Nonmonotonic reference progress.');
[progress,ip]=unique(diagnostic(:,3),'first');
assert(progress(1)<=15 && progress(end)>=15,'PFCS:SharedRL:Segment','Did not reach the declared s>=15 m segment.');
t15=interp1(progress,td(ip),15,'linear');
steadyMetric=windowMetrics(d,t15,t(end),tc,command);
a.steady_start_time_s=t15;
a.metrics=struct('variant',r.control_variant,'completed',r.completed, ...
    'end_reason',r.end_reason,'duration_s',t(end)-t(1),'control_samples',numel(tc), ...
    'initial_s_m',v.initial_s,'final_progress_m',diagnostic(end,3), ...
    'full_ey_rmse_m',fullMetric.ey_rmse_m,'full_epsi_rmse_deg',fullMetric.epsi_rmse_deg, ...
    'steady_start_s_m',15,'steady_start_time_s',t15, ...
    'steady_ey_rmse_m',steadyMetric.ey_rmse_m,'steady_ey_peak_m',steadyMetric.ey_peak_m, ...
    'steady_ey_peak_to_peak_m',steadyMetric.ey_peak_to_peak_m, ...
    'steady_epsi_rmse_deg',steadyMetric.epsi_rmse_deg, ...
    'steady_actual_rate_rms_deg_s',steadyMetric.actual_rate_rms_deg_s, ...
    'steady_command_variation_deg_s',steadyMetric.command_variation_deg_s, ...
    'final_ey_m',d.Y(end),'final_epsi_deg',d.heading_deg(end), ...
    'max_command_deg',rad2deg(max(abs(command))),'max_actual_angle_deg',max(abs(d.angle_deg)), ...
    'max_actual_rate_deg_s',max(abs(d.rate_deg_s)),'max_alpha',max(alpha), ...
    'max_weighted_correction_deg',rad2deg(max(abs(trace(:,10)))), ...
    'rl_active_samples',sum(alpha>0),'mhe_state_samples',sum(trace(:,16)>.5), ...
    'fallback_samples',sum(interp1(td,diagnostic(:,30),tc,'previous')>0), ...
    'max_observation_error',a.max_observation_error,'max_action_error',a.max_action_error, ...
    'passed',a.passed,'conclusion_allowed',false);
end

function metrics=windowMetrics(d,startTime,endTime,tc,command)
tt=[startTime;d.t(d.t>startTime & d.t<endTime);endTime];
ey=interp1(d.t,d.Y,tt,'linear'); heading=interp1(d.t,d.heading_deg,tt,'linear');
rate=interp1(d.t,d.rate_deg_s,tt,'linear');
duration=endTime-startTime;
cc=[interp1(tc,command,startTime,'previous');command(tc>startTime & tc<=endTime)];
metrics=struct('ey_rmse_m',sqrt(trapz(tt,ey.^2)/duration), ...
    'ey_peak_m',max(abs(ey)),'ey_peak_to_peak_m',max(ey)-min(ey), ...
    'epsi_rmse_deg',sqrt(trapz(tt,heading.^2)/duration), ...
    'actual_rate_rms_deg_s',sqrt(trapz(tt,rate.^2)/duration), ...
    'command_variation_deg_s',rad2deg(sum(abs(diff(cc))))/duration);
end

function f=comparisonFigure(cases,steady)
f=figure('Visible','off','Color','w','Position',[40 40 1380 1100]);
layout=tiledlayout(f,3,2,'TileSpacing','compact','Padding','compact');
labels={'实际轨迹（纵向放大）','横向误差','航向误差','转角命令（5 Hz保持）','实际转角','实际转角速率'};
units={'Y / m','横向误差 / m','航向误差 / °','命令 / °','转角 / °','速率 / (°/s)'};
names=cell(numel(cases),1); handles=gobjects(numel(cases),1);
for p=1:6
    ax=nexttile(layout); hold(ax,'on');
    for k=1:numel(cases)
        a=cases{k}; d=a.dense; selected=true(size(d.t)); commandSelected=true(size(a.samples.time_s));
        if steady
            selected=d.t>=a.steady_start_time_s;
            commandSelected=a.samples.time_s>=a.steady_start_time_s;
        end
        color=[.85 .24 .08]; style='-'; names{k}='冻结RL融合';
        if a.metrics.variant=="MPC_ONLY_ABLATION"
            color=[.05 .38 .75]; style='--'; names{k}='融合MPC单独作用（消融）';
        end
        values={d.Y,d.Y,d.heading_deg,a.samples.command_deg,d.angle_deg,d.rate_deg_s};
        if p==4
            h=stairs(ax,a.samples.time_s(commandSelected),values{p}(commandSelected), ...
                style,'Color',color,'LineWidth',1.35);
        else
            xx=d.t; if p==1, xx=d.X; end
            h=plot(ax,xx(selected),values{p}(selected),style,'Color',color,'LineWidth',1.35);
        end
        if p==1, handles(k)=h; end
    end
    yline(ax,0,':','Color',[.45 .45 .45],'HandleVisibility','off'); grid(ax,'on');
    title(ax,labels{p}); ylabel(ax,units{p}); set(ax,'FontName','Microsoft YaHei','FontSize',11);
    if p==1
        xlabel(ax,'X / m'); legend(ax,handles,names,'Location','northeast');
    else
        xlabel(ax,'时间 / s');
    end
end
span='全程 s=2→60 m'; if steady, span='预声明后段：参考进度 s≥15 m'; end
title(layout,{['完整直线配对消融 | ' span], ...
    '参考速度1.25 m/s，初始横向+0.4 m；空载无外扰；同一MHE、MPC与冻结Actor，仅组合开关不同'}, ...
    'FontName','Microsoft YaHei','FontSize',15);
end

function f=weightFigure(cases)
f=figure('Visible','off','Color','w','Position',[50 50 1250 660]);
l=tiledlayout(f,2,1,'TileSpacing','compact');
for p=1:2
    ax=nexttile(l); hold(ax,'on'); names=cell(numel(cases),1);
    for k=1:numel(cases)
        a=cases{k}; color=[.85 .24 .08]; style='-'; names{k}='冻结RL融合';
        if a.metrics.variant=="MPC_ONLY_ABLATION", color=[.05 .38 .75]; style='--'; names{k}='MPC消融'; end
        y=a.samples.alpha;
        if p==2, y=a.samples.command_deg-a.samples.mpc_candidate_deg; end
        stairs(ax,a.samples.time_s,y,style,'Color',color,'LineWidth',1.4);
    end
    grid(ax,'on'); xlabel(ax,'时间 / s'); set(ax,'FontName','Microsoft YaHei','FontSize',11);
    if p==1, ylabel(ax,'实际RL组合权重'); ylim(ax,[0 .85]); legend(ax,names,'Location','northwest');
    else, ylabel(ax,'相对当拍MPC候选修正 / °'); end
end
title(l,'实际RL参与程度；消融组权重恒为0，MHE照常工作','FontName','Microsoft YaHei');
end

function hash=fileHash(file)
fid=fopen(file,'rb'); assert(fid>=0); cleanup=onCleanup(@()fclose(fid));
digest=java.security.MessageDigest.getInstance('SHA-256');
while ~feof(fid)
    bytes=fread(fid,1024*1024,'*uint8');
    if ~isempty(bytes), digest.update(typecast(bytes,'int8')); end
end
hash=string(lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[])));
end

