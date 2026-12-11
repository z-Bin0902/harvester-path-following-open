function report=run_fusion_td3_interface_validation(priorDirectory)
%RUN_FUSION_TD3_INTERFACE_VALIDATION Synthetic-only bounded TD3 checks.
root=fileparts(mfilename('fullpath')); previousPath=path;
if nargin==0, priorDirectory=""; end
priorCalls=0; priorCritic1=0; priorCritic2=0; priorActor=0;
if strlength(priorDirectory)>0
    priorDirectory=string(priorDirectory);
    prefix=string(fullfile(root,'results','fusion_td3_interface_validation'))+filesep;
    assert(startsWith(priorDirectory,prefix) && ~contains(priorDirectory,'..'));
    prior=load(fullfile(priorDirectory,'report.mat'),'report','audit');
    assert(~prior.report.passed && prior.report.exception_identifier=="PFCS:FusionTD3:Tests");
    priorCalls=prior.audit.attempted_calls;
    priorCritic1=prior.audit.critic1_updates; priorCritic2=prior.audit.critic2_updates;
    priorActor=prior.audit.actor_updates;
end
% This fixed test suite makes six successful and three expected-rejection
% calls. A corrective run must fit the original package-wide 20-call cap.
assert(priorCalls+9<=20,'PFCS:FusionTD3:PackageBudget','Insufficient authorized synthetic-call budget.');
pathGuard=onCleanup(@() path(previousPath)); addpath(fullfile(root,'src'));
names=["config";"networks";"context";"projection";"transition";"losses";"update"];
relative=["src/fusion_td3_"+names+".m";"tests/fusionTd3TrainingTest.m";string(mfilename)+".m"];
files=fullfile(root,relative);
protected=fullfile(root,"src/"+["fusion_config.m";"fusion_observation.m"; ...
    "fusion_trust_step.m";"fusion_residual_action.m";"fusion_reward.m"; ...
    "fusion_step.m";"fusion_runtime.m";"fusion_output_schema.m"; ...
    "fusion_scenario_runner.m";"fusion_mpc_config.m";"pfcs_result_lifecycle.m"]);
source=fullfile(root,'results','fusion_closed_loop_validation','checks_20260921_213419_658');
sourceFiles=[string(fullfile(source,'configuration.mat'));string(fullfile(source,'run_lifecycle.mat'))];
before=fingerprints([files;protected;sourceFiles]);
declaration=load(char(sourceFiles(2)),'run_lifecycle');
life=declaration.run_lifecycle;
assert(life.state=="SEALED",'PFCS:FusionTD3:Source','Source configuration is not sealed.');
idx=string({life.manifest.relative_path})=="configuration.mat";
assert(sum(idx)==1 && before.sha256(end-1)==string(life.manifest(idx).sha256), ...
    'PFCS:FusionTD3:Source','Frozen configuration hash mismatch.');
loaded=load(char(sourceFiles(1)),'c'); cfg=fusion_td3_config(loaded.c.fusion);
resultRoot=fullfile(root,'results','fusion_td3_interface_validation');
if ~isfolder(resultRoot), mkdir(resultRoot); end
outDir=fullfile(resultRoot,['checks_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
identity=struct('schema',"PFCS_FUSION_TD3_INTERFACE_VALIDATION_V1", ...
    'data_role',cfg.data_role,'source_configuration_sha256',before.sha256(end-1), ...
    'synthetic_call_cap',20,'real_environment_steps',0,'conclusion_allowed',false);
[~,lease]=pfcs_result_lifecycle("create",resultRoot,outDir,identity);
release=onCleanup(@() pfcs_result_lifecycle("release",resultRoot,outDir,lease));
report=struct('directory',string(outDir),'passed',false,'test_count',0,'tests_passed',0, ...
    'static_issue_count',0,'source_unchanged',false,'real_environment_steps',0, ...
    'real_actor_updates',0,'real_critic_updates',0,'conclusion_allowed',false, ...
    'exception_identifier',"",'exception_report',"");
report.prior_directory=string(priorDirectory);
failure=[];
try
    static=table('Size',[0,4],'VariableTypes',{'string','double','string','string'}, ...
        'VariableNames',{'file','line','id','message'});
    for k=1:numel(files)
        issues=checkcode(char(files(k)),'-id');
        for j=1:numel(issues)
            static(end+1,:)={relative(k),issues(j).line,string(issues(j).id),string(issues(j).message)}; %#ok<AGROW>
        end
    end
    report.static_issue_count=height(static);
    writetable(static,checked('static_analysis.csv'),'Encoding','UTF-8');
    assert(isempty(static),'PFCS:FusionTD3:Static','Static checks failed before optimizer calls.');
    text=strjoin(arrayfun(@fileread,files(1:7),'UniformOutput',false),newline);
    assert(isempty(regexp(text,'\b(sim|anmpc_core_step|fixed_mpc_core_step|fusion_runtime)\s*\(','once')), ...
        'PFCS:FusionTD3:Isolation','Training interfaces must not execute a Plant/controller rollout.');
    results=run(testsuite(fullfile(root,'tests','fusionTd3TrainingTest.m')));
    testTable=table(string({results.Name}).',[results.Passed].',[results.Failed].', ...
        [results.Incomplete].','VariableNames',{'test','passed','failed','incomplete'});
    writetable(testTable,checked('test_results.csv'),'Encoding','UTF-8');
    save(checked('test_results.mat'),'results','testTable');
    report.test_count=numel(results); report.tests_passed=sum([results.Passed]);
    assert(all([results.Passed]),'PFCS:FusionTD3:Tests','Synthetic validation failed; preserve evidence.');
    report.passed=true;
catch exception
    failure=exception;
    report.exception_identifier=string(exception.identifier);
    report.exception_report=string(getReport(exception,'extended','hyperlinks','off'));
    fprintf(2,'%s\n',report.exception_report);
end
audit=fusion_td3_update("audit");
report.synthetic_attempted_calls=audit.attempted_calls;
report.synthetic_successful_calls=audit.successful_calls;
report.synthetic_critic1_updates=audit.critic1_updates;
report.synthetic_critic2_updates=audit.critic2_updates;
report.synthetic_actor_updates=audit.actor_updates;
report.synthetic_actor_skips=audit.actor_skips;
report.package_synthetic_attempted_calls=priorCalls+audit.attempted_calls;
report.package_synthetic_critic1_updates=priorCritic1+audit.critic1_updates;
report.package_synthetic_critic2_updates=priorCritic2+audit.critic2_updates;
report.package_synthetic_actor_updates=priorActor+audit.actor_updates;
report.source_unchanged=isequal(before,fingerprints([files;protected;sourceFiles]));
report.passed=report.passed && report.package_synthetic_attempted_calls<=20 && report.source_unchanged;
if ~isempty(audit.records)
    lossTable=struct2table(audit.records);
    writetable(lossTable,checked('synthetic_update_records.csv'),'Encoding','UTF-8');
end
save(checked('report.mat'),'report','audit','identity');
save(checked('configuration.mat'),'cfg','identity');
writetable(before,checked('source_fingerprints.csv'),'Encoding','UTF-8');
for k=1:numel(files)
    destination=checked(fullfile('source_snapshot',char(relative(k))));
    parent=fileparts(destination); if ~isfolder(parent), mkdir(parent); end
    copyfile(char(files(k)),destination);
end
description=sprintf(['# 残差TD3训练接口合成验收\n\n' ...
    '通过=%d；定向测试%d/%d，九份新增MATLAB文件静态提示%d。\n\n' ...
    '合成更新调用%d次，其中成功%d次；Critic1/2各更新%d/%d次，Actor更新%d次，' ...
    '无合格样本的Actor跳过%d次。拒绝调用也计入20次调用上限。\n\n' ...
    '真实环境步、真实Actor/Critic更新均0。没有Plant仿真、真实回放池、旧策略加载或训练检查点，' ...
    '没有新路径跟踪图或控制性能结论。synthetic_update_records.csv仅为独立测试夹具中的损失与更新记录，' ...
    '不是一条连续训练曲线。所有网络为新建CPU双精度合成网络，测试结束后不交付为控制策略。\n\n' ...
    'Actor为10维，Critic为34维上下文加1维约束后未加权残差；上下文只接受声明的' ...
    'Sensor/Reference/MHE/控制器字段。此schema防止意外混入Truth，但不能独自证明未来采集器的实际接线隔离。' ...
    '本包严格只接受SYNTHETIC_INTERFACE_TEST，真实TRAIN、DEV和验证数据均拒绝。\n\n' ...
    '按0.2s核对转移时刻、实际命令历史和奖励分项；残差投影与现有运行接口比较，' ...
    '可行域内部/外部/近边界梯度与有限差分比较，精确折点分别验证左右导数。' ...
    '目标使用下一上下文投影及双目标Critic最小值，真终止不自举、截断保留自举。' ...
    'Critic和Actor损失不含旧BC回报；Actor链式梯度另做参数扰动核验。\n\n' ...
    '目标更新语义澄清：每两个Critic步软更新目标Critic，冻结Actor时仍如此；' ...
    '目标Actor仅在实际Actor优化后软更新。零信任/禁用样本不参与Actor梯度，缺少合格样本明确跳过。' ...
    '这不证明当前34维已满足马尔可夫性，也不证明估值方向或闭环性能改善。\n\n' ...
    '声明配置取自已批准的短闭环configuration.mat，单独核对其封存SHA-256，' ...
    '没有重读旧轨迹或重做整目录审计。新源码与所列来源前后指纹相同=%d。' ...
    '候选数值见configuration.mat，尚非获准真实训练配置；conclusion_allowed=false。\n\n' ...
    '此前失败记录：%s。计入此前已执行工作后，本包累计合成调用%d次，Critic1/2更新%d/%d次，' ...
    'Actor更新%d次，未突破原20次调用预算。此前日志空结构错误发生在3次Critic更新之后，' ...
    '那些调用未正常返回，旧successful_calls计数不能解释为3次完整成功调用；本报告按实际执行更新计入总量。\n\n' ...
    '失败标识：%s\n\n%s\n'],report.passed,report.tests_passed,report.test_count, ...
    report.static_issue_count,audit.attempted_calls,audit.successful_calls, ...
    audit.critic1_updates,audit.critic2_updates,audit.actor_updates,audit.actor_skips, ...
    report.source_unchanged,report.prior_directory,report.package_synthetic_attempted_calls, ...
    report.package_synthetic_critic1_updates,report.package_synthetic_critic2_updates, ...
    report.package_synthetic_actor_updates,report.exception_identifier,report.exception_report);
fid=fopen(checked('README.md'),'w','n','UTF-8'); assert(fid>=0);
fileGuard=onCleanup(@() fclose(fid)); fprintf(fid,'%s',description); clear fileGuard;
info=pfcs_result_lifecycle("seal",resultRoot,outDir,lease);
assert(info.state=="SEALED" && info.integrity_status=="MATCH"); clear release;
fprintf('FUSION_TD3_RESULT_DIRECTORY=%s\nFUSION_TD3_PASSED=%d\n',outDir,report.passed);
if ~isempty(failure), rethrow(failure); end
assert(report.passed,'PFCS:FusionTD3:Validation','Synthetic interface acceptance failed.');
clear pathGuard;
    function target=checked(name)
        target=fullfile(outDir,name);
        pfcs_result_lifecycle("assert_writable",resultRoot,outDir,lease,target);
    end
end

function records=fingerprints(files)
hash=strings(numel(files),1);
for k=1:numel(files)
    fid=fopen(char(files(k)),'rb'); assert(fid>=0); guard=onCleanup(@() fclose(fid));
    bytes=fread(fid,inf,'*uint8'); clear guard;
    digest=java.security.MessageDigest.getInstance('SHA-256'); digest.update(bytes);
    hash(k)=string(lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[])));
end
records=table(files(:),hash,'VariableNames',{'file','sha256'});
end
