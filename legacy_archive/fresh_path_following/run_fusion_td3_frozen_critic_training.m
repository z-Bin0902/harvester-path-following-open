function report=run_fusion_td3_frozen_critic_training()
%RUN_FUSION_TD3_FROZEN_CRITIC_TRAINING Ten TRAIN runs, fixed 2000 Critic steps.
root=fileparts(mfilename('fullpath')); oldPath=path;
restore=onCleanup(@() path(oldPath)); addpath(fullfile(root,'src'));
relative=["src/fusion_td3_"+["config";"networks";"losses";"update";"transition";"collect";"replay"]+".m"; ...
    "src/fusion_scenario_runner.m";"tests/fusionTd3FrozenCriticTest.m";string(mfilename)+".m"];
protected=["src/fusion_td3_context.m";"src/fusion_td3_projection.m";"src/fusion_runtime.m"; ...
    "src/fusion_output_schema.m";"src/pfcs_result_lifecycle.m"; ...
    "run_fusion_td3_collection_validation.m";"tests/fusionTd3TrainingTest.m";"tests/fusionTd3CollectionTest.m"];
source=fullfile(root,'results','fusion_td3_collection_validation','checks_20260922_031844_003');
sourceFiles=[string(fullfile(source,'configuration.mat'));string(fullfile(source,'run_lifecycle.mat'))];
files=fullfile(root,[relative;protected]); before=fingerprints([files;sourceFiles]);
sealed=load(sourceFiles(2),'run_lifecycle'); manifest=sealed.run_lifecycle.manifest;
entry=string({manifest.relative_path})=="configuration.mat";
assert(sealed.run_lifecycle.state=="SEALED" && nnz(entry)==1 && ...
    before.sha256(end-1)==string(manifest(entry).sha256),'PFCS:FusionTrain:Source','Frozen source hash mismatch.');
loaded=load(sourceFiles(1),'c','v'); c=loaded.c; frozenScenario=loaded.v;
cfg=fusion_td3_config(c.fusion,"frozen_critic"); state=fusion_td3_networks(cfg,1729);
actorBefore=parameters(state.actor); actorSha=hashBytes(typecast(actorBefore,'uint8'));
specs=caseSpecifications();
declaration=struct('schema',"PFCS_FUSION_FROZEN_CRITIC_TRAIN_V1",'data_role',cfg.data_role, ...
    'configuration_sha256',before.sha256(end-1),'actor_sha256',actorSha, ...
    'cases',specs,'environment_step_cap',5000,'simulations_cap',10,'critic_update_cap',2000, ...
    'synthetic_call_cap',8,'actor_updates',0,'target_noise_std',0, ...
    'sampling_seed',2026092803,'network_seed',1729,'return_resolution',1e-4, ...
    'prefix_relative_tolerance',1e-8,'context_absolute_tolerance',1e-8, ...
    'command_absolute_tolerance',1e-10,'conclusion_allowed',false);
resultRoot=fullfile(root,'results','fusion_td3_frozen_critic_training');
if ~isfolder(resultRoot), mkdir(resultRoot); end
outDir=fullfile(resultRoot,['train_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
[~,lease]=pfcs_result_lifecycle("create",resultRoot,outDir,declaration);
release=onCleanup(@() pfcs_result_lifecycle("release",resultRoot,outDir,lease));
report=struct('directory',string(outDir),'passed',false,'conclusion_allowed',false, ...
    'simulations_started',0,'simulations_completed',0,'environment_steps',0,'transitions',0, ...
    'critic_updates_per_network',0,'actor_updates',0,'target_actor_updates',0, ...
    'actor_parameter_change',0,'test_count',0,'tests_passed',0,'static_issues',0, ...
    'source_unchanged',false,'data_admitted',false,'ready_for_actor_updates',false, ...
    'exception_identifier',"",'exception_report',"");
cases=cell(10,1); pool=fusion_td3_replay("init_frozen",cfg); failure=[];
updates=struct([]); verification=struct([]);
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
    report.static_issues=height(static);
    assert(isempty(static),'PFCS:FusionTrain:Static','Resolve static issues before sampling.');
    testResults=run(testsuite(fullfile(root,'tests','fusionTd3FrozenCriticTest.m')));
    testTable=table(string({testResults.Name}).',[testResults.Passed].',[testResults.Failed].', ...
        [testResults.Incomplete].','VariableNames',{'test','passed','failed','incomplete'});
    save(checked('test_results.mat'),'testResults','testTable');
    writetable(testTable,checked('test_results.csv'),'Encoding','UTF-8');
    report.test_count=numel(testResults); report.tests_passed=sum([testResults.Passed]);
    audit=fusion_td3_update("frozen_audit");
    assert(all([testResults.Passed]) && audit.synthetic.attempted_calls<=8 && ...
        audit.synthetic.actor_updates==0 && audit.train.attempted_calls==0, ...
        'PFCS:FusionTrain:Tests','Preflight failed; real training is not admitted.');
    assert(c.path.name=="straight" && c.path.totalLength==60 && c.fusion.Ts==.2 && ...
        frozenScenario.initial_s==2 && frozenScenario.initial_epsi==0 && ...
        frozenScenario.plant.x0(3)==0 && c.mpc.Np==13);
    save(checked('configuration.mat'),'c','frozenScenario','cfg','declaration');
    reference=struct('path',c.path,'config',c.reference,'horizon',c.mpc.Np);
    for k=1:10
        assert(report.simulations_started<10 && report.environment_steps+500<=5000);
        spec=specs(k); scenario=frozenScenario;
        scenario.initial_ey=spec.initial_ey; scenario.plant.x0(2)=spec.initial_ey;
        scenario.seed=spec.seed; scenario.tEnd=100; scenario.wallLimit=180;
        scenario.probe=struct('time_s',spec.probe_time_s,'value',spec.probe_value);
        scenario.policy_role="FROZEN_ZERO_ACTOR_WITH_DECLARED_SINGLE_TICK_PROBE";
        report.simulations_started=report.simulations_started+1;
        fprintf('FROZEN_TRAIN_START=%d EY=%.2f PROBE_TIME=%.1f PROBE=%.2f\n', ...
            k,spec.initial_ey,spec.probe_time_s,spec.probe_value);
        runRecord=fusion_scenario_runner("simulate_frozen_train",c,scenario,state.actor);
        save(checked(sprintf('raw_%02d.mat',k)),'runRecord','-v7.3');
        report.environment_steps=report.environment_steps+numel(unique(runRecord.logs.trace.t))-1;
        assert(runRecord.completed && runRecord.end_reason=="PATH_END", ...
            'PFCS:FusionTrain:Incomplete','Incomplete/faulted path retained; no replacement run.');
        measured=struct('sensor',runRecord.logs.sensor,'controller',runRecord.logs.controller, ...
            'trace',runRecord.logs.trace,'applied',runRecord.logs.applied);
        meta=struct('source_id',string(outDir),'episode_id',"case_"+string(k), ...
            'policy_version',"ZERO_ACTOR_SHA256_"+actorSha,'end_reason',runRecord.end_reason);
        collection=fusion_td3_collect(measured,reference,cfg,meta,scenario.probe);
        analysis=analyze(runRecord); assert(analysis.passed,'PFCS:FusionTrain:Physical','Physical audit failed.');
        prefix=struct('checked',false,'relative_error',0,'context_error',0,'command_error',0);
        if spec.probe_value~=0
            prefix=comparePrefix(cases{spec.baseline_id}.run,runRecord, ...
                cases{spec.baseline_id}.collection,collection,spec.probe_time_s,declaration);
        end
        save(checked(sprintf('collection_%02d.mat',k)),'collection','prefix');
        save(checked(sprintf('analysis_%02d.mat',k)),'analysis');
        writetable(analysis.samples,checked(sprintf('signals_%02d.csv',k)),'Encoding','UTF-8');
        writetable(runRecord.wiring,checked(sprintf('wiring_%02d.csv',k)),'Encoding','UTF-8');
        pool=fusion_td3_replay("append",pool,collection.records,cfg);
        cases{k}=struct('run',runRecord,'collection',collection,'analysis',analysis,'prefix',prefix);
        report.simulations_completed=k; report.transitions=pool.count;
        fprintf('FROZEN_TRAIN_COMPLETE=%d DURATION=%.3f STEPS=%d FINAL_EY=%.9g\n', ...
            k,collection.time_s(end),collection.transition_count,analysis.metrics.final_ey_m);
    end
    fullBatch=fusion_td3_replay("read",pool,1:pool.count,cfg);
    assert(pool.count==report.environment_steps && pool.count<=5000 && ...
        nnz(fullBatch.terminal)==10 && ~any(fullBatch.truncated) && ...
        numel(unique(fullBatch.transition_keys))==pool.count);
    report.data_admitted=true; state.environment_steps=pool.count;
    save(checked('training_data.mat'),'pool','fullBatch','declaration','-v7.3');
    caseMetrics=cellfun(@(x) x.analysis.metrics,cases,'UniformOutput',false);
    metrics=struct2table([caseMetrics{:}]);
    writetable(metrics,checked('tracking_metrics.csv'),'Encoding','UTF-8');
    for signId=1:2
        selected=[signId,find([specs.baseline_id]==signId & [specs.probe_value]~=0)];
        f=trackingFigure(cases,selected,specs); fg=onCleanup(@() close(f));
        exportgraphics(f,checked(sprintf('tracking_%d.png',signId)),'Resolution',170);
        exportgraphics(f,checked(sprintf('tracking_%d.pdf',signId)),'ContentType','vector'); clear fg;
    end
    [initialValues,initialPairs,initialDirections]=diagnostics(state,cases,specs,cfg);
    save(checked('initial.mat'),'state','cfg','declaration','-v7.3');
    stream=RandStream('mt19937ar','Seed',declaration.sampling_seed);
    samplePlan=zeros(cfg.batch_size,2000,'uint32');
    for step=1:2000, samplePlan(:,step)=uint32(randperm(stream,pool.count,cfg.batch_size)).'; end
    save(checked('sampling_plan.mat'),'samplePlan');
    for step=1:2000
        b=subset(fullBatch,double(samplePlan(:,step)));
        check=ismember(step,[1,2,2000]);
        if check, expected=independentLoss(state,b,cfg); targetsBefore=targetParameters(state); end
        [state,info]=fusion_td3_update("frozen_step",state,b,cfg,false);
        if step==1, updates=repmat(info,2000,1); end
        updates(step)=info; report.critic_updates_per_network=step;
        if check
            checkResult=verifyUpdate(expected,info,targetsBefore,state,cfg);
            if isempty(verification), verification=checkResult; else, verification(end+1)=checkResult; end %#ok<AGROW>
        end
        if mod(step,100)==0
            fprintf('FROZEN_CRITIC_STEP=%d LOSS1=%.8g LOSS2=%.8g ACTOR_UPDATES=0\n', ...
                step,info.critic1_loss,info.critic2_loss);
        end
    end
    report.actor_parameter_change=max(abs(parameters(state.actor)-actorBefore));
    assert(report.actor_parameter_change==0 && isequaln(state.actor.Learnables,state.target_actor.Learnables) && ...
        state.actor_updates==0 && state.target_actor_updates==0 && state.critic_updates==2000);
    save(checked('final.mat'),'state','cfg','declaration','-v7.3');
    [finalValues,finalPairs,finalDirections]=diagnostics(state,cases,specs,cfg);
    valueSummary=summarizeValues(initialValues,finalValues);
    pairComparison=initialPairs(:,1:7);
    pairComparison.critic1_initial=initialPairs.critic1_difference;
    pairComparison.critic2_initial=initialPairs.critic2_difference;
    pairComparison.critic1_final=finalPairs.critic1_difference;
    pairComparison.critic2_final=finalPairs.critic2_difference;
    pairComparison.resolved=abs(pairComparison.return_difference)>declaration.return_resolution;
    pairComparison.critic1_correct=pairComparison.resolved & ...
        sign(pairComparison.critic1_final)==sign(pairComparison.return_difference);
    pairComparison.critic2_correct=pairComparison.resolved & ...
        sign(pairComparison.critic2_final)==sign(pairComparison.return_difference);
    report.resolved_pairs=nnz(pairComparison.resolved);
    report.critic1_correct_pairs=nnz(pairComparison.critic1_correct);
    report.critic2_correct_pairs=nnz(pairComparison.critic2_correct);
    writetable(initialValues,checked('value_initial.csv'),'Encoding','UTF-8');
    writetable(finalValues,checked('value_final.csv'),'Encoding','UTF-8');
    writetable(valueSummary,checked('value_summary.csv'),'Encoding','UTF-8');
    writetable(pairComparison,checked('action_pairs.csv'),'Encoding','UTF-8');
    writetable(initialDirections,checked('directions_initial.csv'),'Encoding','UTF-8');
    writetable(finalDirections,checked('directions_final.csv'),'Encoding','UTF-8');
    writetable(struct2table(updates),checked('critic_updates.csv'),'Encoding','UTF-8');
    writetable(struct2table(verification),checked('independent_update_checks.csv'),'Encoding','UTF-8');
    f=lossFigure(updates); fg=onCleanup(@() close(f));
    exportgraphics(f,checked('critic_losses.png'),'Resolution',170);
    exportgraphics(f,checked('critic_losses.pdf'),'ContentType','vector'); clear fg;
    report.passed=true;
catch exception
    failure=exception; report.exception_identifier=string(exception.identifier);
    report.exception_report=string(getReport(exception,'extended','hyperlinks','off'));
    save(checked('failure_state.mat'),'state','updates','verification','-v7.3');
    fprintf(2,'%s\n',report.exception_report);
end
audit=fusion_td3_update("frozen_audit"); report.audit=audit;
after=fingerprints([files;sourceFiles]); report.source_unchanged=isequal(before,after);
report.passed=report.passed && report.source_unchanged;
writetable(before,checked('source_fingerprints.csv'),'Encoding','UTF-8');
for k=1:numel(relative)
    target=checked(fullfile('source_snapshot',relative(k))); parent=fileparts(target);
    if ~isfolder(parent), mkdir(parent); end
    copyfile(fullfile(root,relative(k)),target);
end
save(checked('report.mat'),'report','declaration','audit');
description=sprintf(['# 冻结Actor首轮Critic训练\n\n' ...
    '工程验收通过=%d；测试%d/%d；静态提示%d。启动/完成仿真%d/%d，环境区间%d，' ...
    '入池转移%d，数据准入=%d。每个Critic正常返回更新%d；实际更新与拒绝计数见report.audit。\n\n' ...
    '十条预声明TRAIN：60m直线、1.25m/s、初始s=2m、横向±0.35m、航向0、空载、理想同步测量、无外扰。' ...
    '两条零残差基线；各基线在4/16s的单拍归一化±0.25请求共八条对照，' ...
    '干预前同条件核对，通过原信任/投影后按实际动作记录。Actor及目标Actor全程冻结，' ...
    '目标动作噪声0，目标Critic每两步以0.005软更新。奖励、网络、学习率、折扣与物理约束保持。\n\n' ...
    '只使用新TRAIN；上一包80条、旧BC/验证日志未进入经验池。所有实际转移均可用于TD，' ...
    '均匀无放回批次计划提前保存；重复前缀来自独立实际运行且有不同轨迹身份。' ...
    '零策略完整回报只评价两条基线；动作差只从干预拍算到终点。含未来干预的前缀回报' ...
    '不当作零策略价值，完整回报及动作差均不加入损失。\n\n' ...
    'Critic损失仅双TD均方误差；保存初始化和固定预算末步，无验证选模。' ...
    '八个单侧动作差的分辨阈值固定1e-4，未确定不算正确；四组中央差与局部投影梯度另表报告，' ...
    '有限差与无穷小梯度不等价。工程运行通过不代表估值/方向或闭环收益通过，' ...
    'ready_for_actor_updates=false、conclusion_allowed=false。\n\n' ...
    '跟踪图是冻结零Actor及单拍探测的真实仿真，无训练后Actor控制效果。' ...
    '初态、Plant、MHE、原三控制器和论文未修改；Truth只供Analysis，' ...
    '采集与奖励使用Sensor/Reference/MHE/控制记录。来源配置仅单文件哈希核对。' ...
    '源指纹一致=%d。Actor参数变化=%.12g。\n\n失败标识：%s\n\n%s\n'], ...
    report.passed,report.tests_passed,report.test_count,report.static_issues,report.simulations_started, ...
    report.simulations_completed,report.environment_steps,report.transitions,report.data_admitted, ...
    report.critic_updates_per_network,report.source_unchanged,report.actor_parameter_change, ...
    report.exception_identifier,report.exception_report);
fid=fopen(checked('README.md'),'w','n','UTF-8'); assert(fid>=0);
fg=onCleanup(@() fclose(fid)); fprintf(fid,'%s',description); clear fg;
info=pfcs_result_lifecycle("seal",resultRoot,outDir,lease);
assert(info.state=="SEALED" && info.integrity_status=="MATCH"); clear release;
fprintf('FROZEN_TRAIN_RESULT_DIRECTORY=%s\nFROZEN_TRAIN_PASSED=%d\n',outDir,report.passed);
if ~isempty(failure), rethrow(failure); end
assert(report.passed,'PFCS:FusionTrain:Validation','Validation failed.'); clear restore;
    function target=checked(name)
        target=fullfile(outDir,name); pfcs_result_lifecycle("assert_writable",resultRoot,outDir,lease,target);
    end
end

function specs=caseSpecifications()
template=struct('initial_ey',.35,'seed',2026092801,'baseline_id',1,'probe_time_s',-1,'probe_value',0);
specs=repmat(template,10,1); specs(2).initial_ey=-.35; specs(2).seed=2026092802; specs(2).baseline_id=2;
k=2;
for base=1:2
    for time=[4,16]
        for value=[.25,-.25]
            k=k+1; specs(k)=specs(base); specs(k).probe_time_s=time; specs(k).probe_value=value;
        end
    end
end
end

function b=subset(all,index)
b=all; names=fieldnames(all);
for k=1:numel(names)
    key=names{k}; if ~strcmp(key,'schema'), b.(key)=all.(key)(:,index); end
end
end

function result=comparePrefix(base,probe,baseData,probeData,time,d)
index=find(abs(baseData.time_s-time)<1e-10); j=find(abs(probeData.time_s-time)<1e-10);
assert(isscalar(index) && isequal(index,j),'PFCS:FusionTrain:Prefix','Probe clock differs.');
names={'sensor','mhe_estimate'}; relative=0;
for k=1:numel(names)
    [tb,a]=canonical(base.logs.(names{k})); [tp,b]=canonical(probe.logs.(names{k}));
    ab=a(tb<=time,:); ap=b(tp<=time,:);
    assert(isequal(tb(tb<=time),tp(tp<=time)));
    relative=max(relative,max(abs(ap-ab)./(1+abs(ab)),[],'all'));
end
% Analysis-only cross-check of physical prefix, never an input to learning.
[tb,a]=canonical(base.logs.truth); [tp,b]=canonical(probe.logs.truth);
ticks=baseData.time_s(1:index); ab=interp1(tb,a(:,1:16),ticks); ap=interp1(tp,b(:,1:16),ticks);
relative=max(relative,max(abs(ap-ab)./(1+abs(ab)),[],'all'));
context=max(abs(baseData.contexts(:,1:index)-probeData.contexts(:,1:index)),[],'all');
u0=arrayfun(@(x) x.action.command_rad,baseData.records(1:index-1));
u1=arrayfun(@(x) x.action.command_rad,probeData.records(1:index-1));
command=max(abs(u1-u0));
assert(relative<=d.prefix_relative_tolerance && context<=d.context_absolute_tolerance && ...
    command<=d.command_absolute_tolerance,'PFCS:FusionTrain:Prefix','Pre-intervention conditions differ.');
result=struct('checked',true,'relative_error',relative,'context_error',context,'command_error',command);
end

function [time,a]=canonical(channel)
[time,index]=unique(channel.t,'last'); a=channel.values(index,:);
end

function a=analyze(r)
[time,truth]=canonical(r.logs.truth); [tc,trace]=canonical(r.logs.trace);
[ts,sensor]=canonical(r.logs.sensor); [td,diag]=canonical(r.logs.controller);
c=r.configuration; v=r.scenario; tol=1e-10;
assert(max(abs(truth(1,[1:6,9:16,7:8]).'-v.plant.x0(1:16)))<tol && isequal(ts,tc) && isequal(td,tc));
actual=interp1(time,truth,tc,'linear');
x=actual(:,1)+v.controlPointLever*cos(actual(:,3)); y=actual(:,2)+v.controlPointLever*sin(actual(:,3));
heading=atan2(sin(actual(:,3)),cos(actual(:,3))); u=trace(:,11); prior=[0;u(1:end-1)];
a.measurement_error=max(abs([actual(:,7)-sensor(:,8);y-diag(:,1);heading-diag(:,2)]));
a.command_error=max(abs([trace(:,12)-prior;trace(:,13)-u;u-trace(:,4)-trace(:,10)]));
a.violations=sum(abs(u)>c.fusion.command_max_rad+tol)+sum(abs(u-prior)>c.fusion.command_increment_max_rad+tol)+ ...
    sum(abs(trace(:,4))>c.fusion.base_command_max_rad+tol)+ ...
    sum(abs(trace(:,4)-prior)>c.fusion.command_increment_max_rad+tol)+ ...
    sum(abs(truth(:,7))>c.fusion.physical_angle_max_rad+tol)+ ...
    sum(abs(truth(:,8))>c.fusion.physical_rate_max_rad_s+tol);
a.passed=a.measurement_error<=tol && a.command_error<=tol && a.violations==0 && all(isfinite(truth),'all');
a.samples=table(tc,x,y,y,rad2deg(heading),rad2deg(u),rad2deg(actual(:,7)),rad2deg(actual(:,8)), ...
    trace(:,8),rad2deg(trace(:,7)),rad2deg(trace(:,10)), ...
    'VariableNames',{'time_s','X_m','Y_m','ey_m','epsi_deg','command_deg','actual_angle_deg', ...
    'actual_rate_deg_s','alpha','residual_deg','weighted_residual_deg'});
a.metrics=struct('initial_ey_m',v.initial_ey,'probe_time_s',v.probe.time_s,'probe_value',v.probe.value, ...
    'duration_s',time(end),'environment_steps',numel(tc)-1,'ey_rmse_m',sqrt(mean(y.^2)), ...
    'final_ey_m',y(end),'max_command_deg',rad2deg(max(abs(u))), ...
    'max_actual_angle_deg',rad2deg(max(abs(truth(:,7)))),'max_actual_rate_deg_s',rad2deg(max(abs(truth(:,8)))), ...
    'constraint_violations',a.violations,'passed',a.passed,'conclusion_allowed',false);
end

function returns=discounted(c,gamma)
assert(c.batch.terminal(end) && ~any(c.batch.truncated));
returns=zeros(1,c.transition_count); next=0;
for k=c.transition_count:-1:1, next=c.batch.reward(k)+gamma*next; returns(k)=next; end
end

function [values,pairs,directions]=diagnostics(state,cases,specs,cfg)
values=table();
for k=1:2
    c=cases{k}.collection; g=discounted(c,cfg.gamma); b=c.batch;
    input=dlarray([b.context;b.action],'CB');
    q1=double(extractdata(predict(state.critic1,input))); q2=double(extractdata(predict(state.critic2,input)));
    t=table(repmat(k,numel(g),1),b.time_s.',b.context(20,:).'*60,g.',q1.',q2.', ...
        'VariableNames',{'baseline_id','time_s','remaining_m','actual_return','critic1','critic2'});
    values=[values;t]; %#ok<AGROW>
end
rows=cell(8,1);
for k=3:10
    spec=specs(k); base=cases{spec.baseline_id}.collection; branch=cases{k}.collection;
    index=round(spec.probe_time_s/.2)+1;
    g0=discounted(base,cfg.gamma); g=discounted(branch,cfg.gamma);
    context=base.batch.context(:,index); a0=base.batch.action(index); a=branch.batch.action(index);
    input=dlarray([context,context;a0,a],'CB');
    q1=double(extractdata(predict(state.critic1,input))); q2=double(extractdata(predict(state.critic2,input)));
    rows{k-2}=struct('case_id',k,'baseline_id',spec.baseline_id,'probe_time_s',spec.probe_time_s, ...
        'requested_normalized',spec.probe_value,'executed_normalized',a, ...
        'weighted_correction_deg',rad2deg(branch.records(index).action.weighted_residual_rad), ...
        'return_difference',g(index)-g0(index),'critic1_difference',q1(2)-q1(1),'critic2_difference',q2(2)-q2(1));
end
pairs=struct2table([rows{:}]); rows=cell(4,1);
for j=1:4
    plus=2*j-1; minus=2*j; base=cases{pairs.baseline_id(plus)}.collection;
    index=round(pairs.probe_time_s(plus)/.2)+1; context=base.batch.context(:,index);
    actual=pairs.return_difference(plus)-pairs.return_difference(minus);
    g1=dlfeval(@actionGradient,dlarray(0,'CB'),context,state.critic1,cfg);
    g2=dlfeval(@actionGradient,dlarray(0,'CB'),context,state.critic2,cfg);
    resolved=abs(actual)>1e-4;
    rows{j}=struct('baseline_id',pairs.baseline_id(plus),'time_s',pairs.probe_time_s(plus), ...
        'actual_central_difference',actual,'resolved',resolved,'critic1_local_gradient',g1, ...
        'critic2_local_gradient',g2,'critic1_same_sign',resolved && sign(g1)==sign(actual), ...
        'critic2_same_sign',resolved && sign(g2)==sign(actual));
end
directions=struct2table([rows{:}]);
end

function g=actionGradient(z,context,critic,cfg)
action=fusion_td3_projection(z,context,cfg);
q=forward(critic,[dlarray(context,'CB');action]); g=double(extractdata(dlgradient(q,z)));
end

function summary=summarizeValues(initial,final)
names=["全路径";"末10m"]; before=zeros(2,2); after=before;
for k=1:2
    mask=true(height(initial),1); if k==2, mask=initial.remaining_m<=10; end
    before(k,:)=[sqrt(mean((initial.critic1(mask)-initial.actual_return(mask)).^2)), ...
        sqrt(mean((initial.critic2(mask)-initial.actual_return(mask)).^2))];
    after(k,:)=[sqrt(mean((final.critic1(mask)-final.actual_return(mask)).^2)), ...
        sqrt(mean((final.critic2(mask)-final.actual_return(mask)).^2))];
end
summary=table(names,before(:,1),after(:,1),before(:,2),after(:,2), ...
    'VariableNames',{'scope','critic1_initial_rmse','critic1_final_rmse','critic2_initial_rmse','critic2_final_rmse'});
end

function e=independentLoss(s,b,cfg)
next=dlarray([b.next_context;zeros(1,numel(b.reward))],'CB');
t1=double(extractdata(predict(s.target_critic1,next))); t2=double(extractdata(predict(s.target_critic2,next)));
y=b.reward+cfg.gamma*double(~b.terminal).*min(t1,t2);
current=dlarray([b.context;b.action],'CB');
q1=double(extractdata(predict(s.critic1,current))); q2=double(extractdata(predict(s.critic2,current)));
e=[mean((q1-y).^2),mean((q2-y).^2),mean(y)];
end

function v=targetParameters(s)
v=[parameters(s.target_critic1);parameters(s.target_critic2)];
end

function r=verifyUpdate(expected,info,oldTargets,state,cfg)
error=max(abs(expected-[info.critic1_loss,info.critic2_loss,info.target_mean]));
expectedTargets=oldTargets;
if info.target_critics_updated
    current=[parameters(state.critic1);parameters(state.critic2)];
    expectedTargets=(1-cfg.target_tau)*oldTargets+cfg.target_tau*current;
end
mix=max(abs(targetParameters(state)-expectedTargets));
sumError=abs(info.critic_total-info.critic1_loss-info.critic2_loss);
assert(error<1e-10 && mix<1e-12 && sumError<1e-12,'PFCS:FusionTrain:Independent','Loss/target reconstruction failed.');
r=struct('step',info.critic_step,'loss_target_error',error,'target_mix_error',mix,'component_sum_error',sumError);
end

function f=trackingFigure(cases,selected,specs)
f=figure('Visible','off','Color','w','Position',[40 40 1450 1160]);
layout=tiledlayout(f,3,2,'TileSpacing','compact','Padding','compact');
columns={'Y_m','ey_m','epsi_deg','command_deg','actual_angle_deg','actual_rate_deg_s'};
titles={'实际路径（纵向放大）','横向误差','航向误差','转角命令','实际转角','实际转角速率'};
units={'Y / m','误差 / m','误差 / °','命令 / °','转角 / °','速率 / (°/s)'};
labels=strings(1,numel(selected)); labels(1)="零残差基线";
for k=2:numel(selected)
    s=specs(selected(k)); labels(k)=sprintf('%.0f s单拍请求 %+.2f°',s.probe_time_s,s.probe_value);
end
for p=1:6
    ax=nexttile(layout); hold(ax,'on');
    for k=1:numel(selected)
        d=cases{selected(k)}.analysis.samples; x=d.time_s;
        if p==1, x=d.X_m; end
        if p==4, stairs(ax,x,d.(columns{p}),'LineWidth',1.2);
        else, plot(ax,x,d.(columns{p}),'LineWidth',1.2); end
    end
    yline(ax,0,':','Color',[.3 .3 .3],'HandleVisibility','off'); grid(ax,'on');
    title(ax,titles{p}); ylabel(ax,units{p}); set(ax,'FontName','Microsoft YaHei','FontSize',11);
    if p==1, xlabel(ax,'X / m'); legend(ax,labels,'Location','northeast');
    else, xlabel(ax,'时间 / s'); end
end
title(layout,{sprintf('完整TRAIN路径：初始横向 %+.2f m，直线 1.25 m/s',specs(selected(1)).initial_ey), ...
    'Actor冻结；基线与四条单拍残差探测，曲线接近不代表训练收益'},'FontName','Microsoft YaHei','FontSize',15);
end

function f=lossFigure(updates)
f=figure('Visible','off','Color','w','Position',[80 80 1100 600]);
plot([updates.critic_step],[updates.critic1_loss],'LineWidth',1); hold on;
plot([updates.critic_step],[updates.critic2_loss],'LineWidth',1); grid on;
xlabel('Critic更新次数'); ylabel('批次TD均方误差'); legend('Critic 1','Critic 2');
title('冻结Actor首轮Critic训练：真实逐步损失，非控制效果图');
set(gca,'FontName','Microsoft YaHei','FontSize',12);
end

function p=parameters(net)
values=cellfun(@(x) double(extractdata(x(:))),net.Learnables.Value,'UniformOutput',false); p=vertcat(values{:});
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
