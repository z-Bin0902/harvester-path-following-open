function [report,session] = run_shared_rl_closed_loop_verification(session)
%RUN_SHARED_RL_CLOSED_LOOP_VERIFICATION Approved diagnostic-only short loops.
% Continuation is in-memory in the same MATLAB process, never a new budget.
root=fileparts(mfilename('fullpath')); previousPath=path;
pathCleanup=onCleanup(@()path(previousPath)); %#ok<NASGU>
addpath(root,fullfile(root,'src'),fullfile(root,'tests','shared_rl_redesign'));
if nargin==0
    state=shared_rl.learner("init",shared_rl.config());
    session=struct('watch',tic,'pid',feature('getpid'),'state',state, ...
        'policy',shared_rl.policy("create",state),'pending',["STANDALONE","FUSION"], ...
        'runs',{{}},'contexts',{{}},'evidence',strings(0,1),'audits',{{}}, ...
        'attempts',0,'entry_calls',0,'passed_tests',strings(0,1),'retry_tests',strings(0,1));
    old=jsondecode(fileread(fullfile(root,'results','shared_rl_redesign_validation', ...
        'offline_20261013_055610_006','report.json')));
    session.protected=old.protected_before;
    extra=["src/plant_known_18state_sfun.m","src/sensor_sfun.m","src/mhe_joint_sfun.m", ...
        "src/mhe_joint_runtime.m","src/fusion_mhe_feedback.m", ...
        "src/fusion_mpc_nominal_model.m","src/pfcs_result_lifecycle.m"];
    for k=1:numel(extra)
        file=string(fullfile(root,extra(k))); hash=shared_rl.save_run("hash",file);
        session.protected(end+1)=struct('path',file,'expected',hash,'actual',hash,'matches_expected',true);
    end
end
assert(session.pid==feature('getpid') && session.entry_calls<2 && toc(session.watch)<1800, ...
    'SharedRL:Budget','Only one session and one targeted retry are approved.');
session.entry_calls=session.entry_calls+1;
identity=struct('schema',"SHARED_RL_CLOSED_LOOP_DIAGNOSTIC_V1", ...
    'data_role',"INTEGRATION_DIAGNOSTIC",'max_rollouts',3,'max_simulation_seconds',30, ...
    'max_wall_seconds',1800,'network_updates',0,'conclusion_allowed',false);
artifact=shared_rl.save_run("create",fullfile(root,'results','shared_rl_closed_loop_validation'),identity);
release=@shared_rl.save_run; leaseCleanup=onCleanup(@()release("release",artifact)); %#ok<NASGU>
report=identity; report.passed=false; report.exception="";
report.directory=string(artifact.directory); report.actor_checkpoint_loaded=false;
report.policy_id=session.policy.identity; report.policy_status=session.policy.status;
report.test_count=0; report.tests_passed_total=numel(session.passed_tests);
report.actor_updates=0; report.critic_updates=0; report.arbiter_updates=0;
report.control_performance_verified=false; report.nonzero_fusion_weight_verified=false;
filegen=Simulink.fileGenControl('getConfig');
cacheCleanup=onCleanup(@()Simulink.fileGenControl('setConfig','config',filegen)); %#ok<NASGU>
try
    report.protected_before=checkProtected(session.protected);
    [report.source_manifest,report.static_message_count]=snapshot(root,artifact);
    Simulink.fileGenControl('set','CacheFolder',shared_rl.save_run("path",artifact,'cache'), ...
        'CodeGenFolder',shared_rl.save_run("path",artifact,'codegen'),'createDir',true);
    suite=matlab.unittest.TestSuite.fromClass(?sharedRlCollectorTest);
    names=string({suite.Name}); selected=~ismember(names,session.passed_tests) | ismember(names,session.retry_tests);
    suite=suite(selected); session.retry_tests=strings(0,1);
    if ~isempty(suite)
        results=run(suite); passed=string({results([results.Passed]).Name});
        session.passed_tests=unique([session.passed_tests;passed(:)]);
        report.test_count=numel(results); report.tests_passed_total=numel(session.passed_tests);
        report.tests_failed=sum([results.Failed]); report.tests_incomplete=sum([results.Incomplete]);
        testTable=table(string({results.Name}).',[results.Passed].',[results.Failed].', ...
            [results.Incomplete].',[results.Duration].', ...
            'VariableNames',{'Test','Passed','Failed','Incomplete','Seconds'});
        writetable(testTable,shared_rl.save_run("path",artifact,'tests.csv'));
        shared_rl.save_run("mat",artifact,'tests.mat',struct('results',results,'tableResults',testTable));
        assert(all([results.Passed]) && ~any([results.Incomplete]),'SharedRL:Preflight','Targeted tests did not pass.');
    end
    while ~isempty(session.pending)
        assert(session.attempts<3 && toc(session.watch)<1650,'SharedRL:Budget','No remaining trajectory/session budget.');
        mode=session.pending(1); [ctx,scene,source]=shared_rl.scenario(mode,session.policy);
        stem=lower(char(mode));
        shared_rl.save_run("mat",artifact,[stem '_configuration.mat'], ...
            struct('context',ctx,'scenario',scene,'source',source));
        session.attempts=session.attempts+1;
        modelFile=shared_rl.save_run("path",artifact,sprintf('shared_diag_%s_%d.slx',stem,session.attempts));
        fprintf('SHARED_RL_CASE_START mode=%s attempt=%d\n',mode,session.attempts);
        record=shared_rl.collect(ctx,scene,modelFile);
        raw=shared_rl.save_run("path",artifact,[stem '_raw.mat']); save(raw,'record');
        audit=auditRun(record,ctx,session.state);
        shared_rl.save_run("mat",artifact,[stem '_audit.mat'],struct('audit',audit));
        shared_rl.save_run("text",artifact,[stem '_audit.json'],jsonencode(audit,'PrettyPrint',true));
        assert(record.completed && audit.passed,'SharedRL:RunAcceptance','Short-loop diagnostic did not pass.');
        session.runs{end+1}=record; session.contexts{end+1}=ctx; session.audits{end+1}=audit;
        session.evidence(end+1)=string(raw); session.pending(1)=[];
        fprintf('SHARED_RL_CASE_PASS mode=%s samples=%d transitions=%d wall=%.3f\n', ...
            mode,numel(record.logs.trace.t),numel(record.transitions),record.wall_seconds);
    end
    report.protected_after=checkProtected(session.protected);
    report.source_unchanged=all(arrayfun(@(a)shared_rl.save_run("hash",a.path)==a.sha256,report.source_manifest));
    assert(report.source_unchanged,'SharedRL:SourceMutation','Sources changed during verification.');
    assert(shared_rl.fingerprint(struct('actor',session.policy.actor,'cfg',session.policy.cfg))== ...
        session.policy.identity && session.state.actor_updates==0 && session.state.critic_updates==0, ...
        'SharedRL:Mutation','Initialized Actor changed.');
    metrics=metricTable(session.runs,session.audits);
    writetable(metrics,shared_rl.save_run("path",artifact,'metrics.csv'));
    makePlots(session.runs,session.contexts,artifact);
    report.passed=numel(session.runs)==2 && toc(session.watch)<1800;
catch exception
    report.exception=string(getReport(exception,'extended','hyperlinks','off'));
    fprintf(2,'%s\n',report.exception);
end
report.completed_modes=cellfun(@(r)r.mode,session.runs); report.pending_modes=session.pending;
report.rollout_attempts=session.attempts; report.completed_rollouts=numel(session.runs);
report.raw_evidence=session.evidence; report.session_wall_seconds=toc(session.watch);
report.actual_duration_seconds=sum(cellfun(@(r)r.logs.truth.t(end),session.runs));
report.successful_control_samples=sum(cellfun(@(r)numel(r.logs.trace.t),session.runs));
report.successful_transitions=sum(cellfun(@(r)numel(r.transitions),session.runs));
shared_rl.save_run("mat",artifact,'report.mat',struct('report',report));
shared_rl.save_run("text",artifact,'report.json',jsonencode(report,'PrettyPrint',true));
shared_rl.save_run("text",artifact,'README.md',sprintf([ ...
    '# 共享Actor真实采集器与短闭环接口诊断\n\n' ...
    '本次通过：%d；累计完成 %d/2 条10秒轨迹；累计定向测试通过 %d 项。\n\n' ...
    '单独执行与融合框架使用同一个未训练、冻结的初始化Actor。融合评价器未训练，实际RL权重为0。\n' ...
    '所有数据为INTEGRATION_DIAGNOSTIC／PLANT_DIAGNOSTIC，不得用于梯度、选模或性能结论。\n' ...
    'Actor、Critic、贡献评价器更新均为0，未加载原Actor检查点。conclusion_allowed=false。\n\n' ...
    '实际响应见tracking.png及tracking.pdf；融合权重与候选见mixing_weight.png。\n' ...
    '若本次失败，图可能尚未生成；具体异常、先前成功轨迹路径和累计预算见report.json。\n' ...
    '本包没有验证训练后控制收益，也未验证非零RL权重的真实融合闭环。\n'], ...
    report.passed,numel(session.runs),numel(session.passed_tests)));
shared_rl.save_run("seal",artifact);
fprintf('SHARED_RL_CLOSED_LOOP passed=%d cases=%d/2 tests=%d SEALED_MATCH path=%s\n', ...
    report.passed,numel(session.runs),numel(session.passed_tests),artifact.directory);
end

function a=checkProtected(a)
for k=1:numel(a)
    a(k).actual=shared_rl.save_run("hash",a(k).path);
    a(k).matches_expected=string(a(k).actual)==string(a(k).expected);
end
assert(all([a.matches_expected]),'SharedRL:Protected','A protected source/result changed.');
end
function [manifest,count]=snapshot(root,artifact)
files=[dir(fullfile(root,'src','+shared_rl','*.m')); ...
    dir(fullfile(root,'src','shared_rl_controller_sfun.m')); ...
    dir(fullfile(root,'src','shared_rl_fusion_controller_sfun.m')); ...
    dir(fullfile(root,'tests','shared_rl_redesign','sharedRlCollectorTest.m')); ...
    dir(fullfile(root,'tests','shared_rl_redesign','runApprovedClosedLoopSession.m')); ...
    dir(fullfile(root,'run_shared_rl_closed_loop_verification.m'))];
folder=shared_rl.save_run("path",artifact,'source_snapshot'); mkdir(folder);
manifest=struct('path',{},'sha256',{}); analysis=struct('file',{},'messages',{}); count=0;
for k=1:numel(files)
    file=string(fullfile(files(k).folder,files(k).name));
    manifest(k)=struct('path',file,'sha256',shared_rl.save_run("hash",file)); %#ok<AGROW>
    messages=checkcode(file,'-id'); count=count+numel(messages);
    analysis(k)=struct('file',file,'messages',messages); %#ok<AGROW>
    copyfile(file,shared_rl.save_run("path",artifact,fullfile('source_snapshot',sprintf('%02d_%s',k,files(k).name))));
end
shared_rl.save_run("mat",artifact,'static_analysis.mat',struct('analysis',analysis));
end

function a=auditRun(r,c,state)
cfg=c.cfg; schema=shared_rl.schema(cfg); t=r.logs.trace.t; trace=r.logs.trace.values;
grid=(0:50)'*cfg.Ts;
assert(numel(t)==51 && max(abs(t-grid))<1e-9,'SharedRL:Grid','Incomplete diagnostic control grid.');
names={'sensor','controller','applied'};
for k=1:numel(names)
    times=r.logs.(names{k}).t;
    assert(numel(times)==numel(t) && max(abs(times-t))<1e-9,'SharedRL:Grid','Unaligned control channel.');
end
physical=r.logs.truth.values; truthTime=r.logs.truth.t;
initial=physical(1,[1:6,9:16,7:8,34:35]).';
cmd=trace(:,10); previous=[0;cmd(1:end-1)];
a=struct('mode',c.mode,'passed',false,'samples',numel(t),'transitions',numel(r.transitions), ...
    'initial_state_error',max(abs(initial-r.scenario.plant.x0)), ...
    'command_mapping_error',max(abs(cmd-((1-trace(:,9)).*trace(:,8)+trace(:,9).*trace(:,7)))), ...
    'history_error',max(abs(trace(:,11)-previous)), ...
    'applied_log_error',max(abs(cmd-r.logs.applied.values)), ...
    'actor_request_error',0,'actor_candidate_error',0,'observation_error',0,'replayed_command_error',0, ...
    'command_peak_rad',max(abs(cmd)),'command_step_peak_rad',max(abs(cmd-previous)), ...
    'actual_angle_peak_rad',max(abs(physical(:,7))), ...
    'actual_rate_peak_rad_s',max(abs(physical(:,8))), ...
    'plant_valid',all(physical(:,31)>.5),'fallback_count',sum(r.logs.controller.values(:,7)~=1), ...
    'mpc_fault_count',sum(r.logs.controller.values(:,10)>.5), ...
    'diagnostic_rejected_by_learner',false,'all_data_diagnostic',false, ...
    'mhe_valid_samples',0,'policy_id',c.policy.identity,'network_updates',0,'conclusion_allowed',false);
m=shared_rl.runtime("init",c);
for k=1:numel(t)
    input=struct('tick',k-1,'sensor',r.logs.sensor.values(k,:).','mode',c.mode);
    if c.mode=="FUSION"
        input.mpc_command=trace(k,8); input.mpc_previous=trace(k,11);
        input.healthy=true; input.force_mpc_only=false;
    end
    [m,o]=shared_rl.runtime("outputs",c,m,input); m=shared_rl.runtime("commit",c,m,k-1);
    a.actor_request_error=max(a.actor_request_error,abs(o.request-trace(k,6)));
    a.actor_candidate_error=max(a.actor_candidate_error,abs(o.rl_command-trace(k,7)));
    a.replayed_command_error=max(a.replayed_command_error,abs(o.command-cmd(k)));
    observed=[o.observation.history(:);o.observation.mask(:);o.observation.preview(:)];
    recorded=trace(k,[schema.observation,schema.mask,schema.preview]).';
    a.observation_error=max(a.observation_error,max(abs(double(observed)-recorded)));
end
assert(~isempty(r.transitions),'SharedRL:Collection','No diagnostic transitions produced.');
try
    shared_rl.learner("update",state,r.transitions(1));
catch exception
    a.diagnostic_rejected_by_learner=strcmp(exception.identifier,'SharedRL:Split');
end
a.all_data_diagnostic=all(cellfun(@(x)x.role=="INTEGRATION_DIAGNOSTIC" && ...
    x.origin=="PLANT_DIAGNOSTIC" && x.policy_id==c.policy.identity,r.transitions));
if c.mode=="FUSION"
    assert(all(trace(:,9)==0),'SharedRL:Arbiter','Untrained arbiter must keep RL weight zero.');
    assert(isequal(r.logs.mhe_estimate.t,t),'SharedRL:Grid','MHE grid mismatch.');
    a.mhe_valid_samples=sum(r.logs.mhe_estimate.values(:,2)>.5);
end
errors=[a.initial_state_error,a.command_mapping_error,a.history_error,a.applied_log_error, ...
    a.actor_request_error,a.actor_candidate_error,a.observation_error,a.replayed_command_error];
a.passed=max(errors)<1e-10 && a.command_peak_rad<=cfg.command_max+1e-9 && ...
    a.command_step_peak_rad<=cfg.step+1e-9 && a.actual_angle_peak_rad<=r.scenario.plant.deltaMax+1e-6 && ...
    a.actual_rate_peak_rad_s<=r.scenario.plant.deltaRateMax+1e-6 && a.plant_valid && ...
    a.mpc_fault_count==0 && a.fallback_count==0 && a.diagnostic_rejected_by_learner && ...
    a.all_data_diagnostic && numel(r.transitions)==50 && r.transitions{end}.truncated && ...
    ~r.transitions{end}.terminated && (c.mode~="FUSION" || a.mhe_valid_samples>0);
deltaRate=interp1(truthTime,physical(:,8),t,'linear');
a.metrics=struct('ey_rmse_m',sqrt(mean(r.logs.controller.values(:,1).^2)), ...
    'ey_peak_m',max(abs(r.logs.controller.values(:,1))), ...
    'heading_rmse_deg',rad2deg(sqrt(mean(r.logs.controller.values(:,2).^2))), ...
    'actual_rate_rms_deg_s',rad2deg(sqrt(mean(deltaRate.^2))), ...
    'command_tv_per_second_deg_s',rad2deg(sum(abs(diff(cmd)))/(t(end)-t(1))), ...
    'duration_seconds',truthTime(end),'end_progress_m',r.logs.controller.values(end,3), ...
    'is_performance_comparison',false);
end
function result=metricTable(runs,audits)
result=table;
for k=1:numel(runs)
    r=runs{k}; row=struct2table(audits{k}.metrics); row.mode=r.mode;
    row.role=r.role; row.actor_status=r.policy_status; row.completed=r.completed;
    row.samples=numel(r.logs.trace.t); row.transitions=numel(r.transitions);
    row.wall_seconds=r.wall_seconds; result=[result;row]; %#ok<AGROW>
end
end
function makePlots(runs,contexts,artifact)
f=figure('Visible','off','Position',[50,50,1500,1100],'Color','w');
cleanup=onCleanup(@()close(f)); %#ok<NASGU>
layout=tiledlayout(f,3,2,'TileSpacing','compact','Padding','compact'); axesList=gobjects(6,1);
titles={'控制点实际轨迹（仅10秒）','横向误差','航向误差','实际下发控制命令','实际转角','实际转角速率'};
units={'横向位置 Y / m','横向误差 / m','航向误差 / °','命令 / °','转角 / °','速率 / (°/s)'};
for j=1:6
    axesList(j)=nexttile(layout); hold(axesList(j),'on'); grid(axesList(j),'on');
    title(axesList(j),titles{j}); ylabel(axesList(j),units{j}); xlabel(axesList(j),'时间 / s');
end
xlabel(axesList(1),'纵向位置 X / m');
plot(axesList(1),[0,16],[0,0],'k--','LineWidth',1.2,'DisplayName','参考直线');
colors=[.10,.35,.75;.88,.38,.10];
labels={'初始化共享Actor单独执行（接口诊断）','融合框架（RL权重为0，接口诊断）'};
for k=1:numel(runs)
    r=runs{k}; c=contexts{k}; t=r.logs.trace.t; d=r.logs.controller.values;
    actual=r.logs.truth.values; tt=r.logs.truth.t;
    lever=c.reference.controlPointX-r.scenario.plant.lr;
    x=actual(:,1)+lever*cos(actual(:,3)); y=actual(:,2)+lever*sin(actual(:,3));
    xs={x,t,t,t,tt,tt}; ys={y,d(:,1),rad2deg(d(:,2)),rad2deg(r.logs.trace.values(:,10)), ...
        rad2deg(actual(:,7)),rad2deg(actual(:,8))};
    for j=1:6
        plot(axesList(j),xs{j},ys{j},'Color',colors(k,:),'LineWidth',1.5,'DisplayName',labels{k});
    end
end
for j=1:6, legend(axesList(j),'Location','best','FontSize',9); end
set(findall(f,'-property','FontName'),'FontName','Microsoft YaHei');
title(layout,{'共享Actor真实接线验收：相同初态、1.25 m/s、理想同步测量、5 Hz', ...
    'Actor未训练且冻结；融合评价器未训练；本图不用于控制性能结论'});
exportgraphics(f,shared_rl.save_run("path",artifact,'tracking.png'),'Resolution',140);
exportgraphics(f,shared_rl.save_run("path",artifact,'tracking.pdf'),'ContentType','vector');
g=figure('Visible','off','Position',[80,80,1300,700],'Color','w');
cleanup2=onCleanup(@()close(g)); %#ok<NASGU>
tiles=tiledlayout(g,2,1,'TileSpacing','compact'); r=runs{end}; t=r.logs.trace.t; trace=r.logs.trace.values;
ax=nexttile(tiles); plot(ax,t,trace(:,9),'LineWidth',1.6); ylim(ax,[-.05,1]); grid(ax,'on');
ylabel(ax,'实际RL权重'); title(ax,'贡献评价器未训练：实际RL权重保持0');
ax=nexttile(tiles); plot(ax,t,rad2deg(trace(:,[7,8,10])),'LineWidth',1.3); grid(ax,'on');
legend(ax,{'初始化Actor候选','融合MPC候选','实际执行命令'},'Location','best');
xlabel(ax,'时间 / s'); ylabel(ax,'命令 / °');
title(tiles,'融合框架接口诊断：Actor推理不等于Actor参与执行');
set(findall(g,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(g,shared_rl.save_run("path",artifact,'mixing_weight.png'),'Resolution',140);
end
