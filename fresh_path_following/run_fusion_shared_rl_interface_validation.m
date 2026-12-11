function report = run_fusion_shared_rl_interface_validation()
%RUN_FUSION_SHARED_RL_INTERFACE_VALIDATION Approved synthetic interface checks.
% No Plant, MPC solve, Simulink, replay sampling, optimizer or network update.
root=fileparts(mfilename('fullpath')); oldPath=path;
pathCleanup=onCleanup(@()path(oldPath)); %#ok<NASGU>
addpath(root,fullfile(root,'src'),fullfile(root,'tests'));
allowedRoot=fullfile(root,'results','fusion_shared_rl_interface_validation');
% The lifecycle utility owns run directories, but requires an existing root.
if ~isfolder(allowedRoot), mkdir(allowedRoot); end
runDirectory=fullfile(allowedRoot,['checks_20261003_' char(datetime('now','Format','HHmmss_SSS'))]);
identity=struct('work_package',"统一RL策略适配与命令融合内核验收", ...
    'project_date',"2026-10-03",'conclusion_allowed',false,'kind',"SYNTHETIC_INTERFACE_ONLY");
[~,lease]=pfcs_result_lifecycle("create",allowedRoot,runDirectory,identity);
% Capture the resolved function before path restoration can remove src.
releaseLifecycle=@pfcs_result_lifecycle;
cleanup=onCleanup(@()releaseLifecycle("release",allowedRoot,runDirectory,lease)); %#ok<NASGU>
report=struct('schema_version',"PFCS_SHARED_RL_INTERFACE_VALIDATION_V1", ...
    'project_date',"2026-10-03",'status',"FAILED",'result_directory',string(runDirectory), ...
    'conclusion_allowed',false,'actor_updates',0,'critic_updates',0, ...
    'plant_simulations',0,'mpc_solves',0,'test_limit',20, ...
    'action_tolerance',1e-6,'same_action_command_tolerance_rad',1e-12);
try
    actorDir=fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527');
    configDir=fullfile(root,'results','fusion_td3_frozen_critic_training','train_20260928_084108_227');
    files=[string(fullfile(actorDir,'final_state.mat'));string(fullfile(actorDir,'run_lifecycle.mat')); ...
        string(fullfile(configDir,'configuration.mat'));string(fullfile(configDir,'run_lifecycle.mat'))];
    before=arrayfun(@sha256,files);
    expected="d9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6";
    assert(before(1)==expected,'PFCS:SharedRL:Identity','Unexpected frozen Actor file.');
    actorManifest=verifySingleFile(files(1),files(2));
    configManifest=verifySingleFile(files(3),files(4));
    loaded=load(files(1),'state'); state=loaded.state;
    assert(state.actor_step==30,'PFCS:SharedRL:Identity','Expected 30 prior Actor updates.');
    policy=struct('schema_version',"PFCS_RL_TD3_PREVIEW_POLICY_V1", ...
        'actor',state.actor,'cfg',state.cfg,'UseExplorationPolicy',false);
    weightsBefore=policy.actor.Learnables; configBefore=policy.cfg;
    loaded=load(files(3),'c'); c=loaded.c; clear loaded state
    assert(c.fusion.alpha_max==.8 && c.fusion.alpha_initial==.2 && ...
        c.fusion.trust_window==3,'PFCS:SharedRL:Identity','Trust configuration changed.');
    report.policy_file_sha256=before(1); report.policy_actor_step=30;
    report.policy_cfg=policy.cfg; report.trust_configuration=c.fusion;
    report.source_manifest_entries=struct('actor',actorManifest,'configuration',configManifest);
    targets={fullfile(root,'src','fusion_shared_rl_policy.m'), ...
        fullfile(root,'src','fusion_command_mix.m'),fullfile(root,'src','fusion_shared_rl_step.m'), ...
        fullfile(root,'tests','fusionSharedRlInterfaceTest.m'),mfilename('fullpath')+".m"};
    report.code_analysis=cell(size(targets));
    for k=1:numel(targets)
        report.code_analysis{k}=checkcode(targets{k},'-id');
        [~,name,ext]=fileparts(targets{k}); target=fullfile(runDirectory,string(name)+"_source"+string(ext));
        writable(target); copyfile(targets{k},target);
    end
    suite=matlab.unittest.TestSuite.fromClass(?fusionSharedRlInterfaceTest);
    assert(numel(suite)<=20,'PFCS:SharedRL:Budget','Targeted test budget exceeded.');
    results=run(suite);
    testTable=table(string({results.Name}).',[results.Passed].',[results.Failed].', ...
        [results.Incomplete].','VariableNames',{'Test','Passed','Failed','Incomplete'});
    report.test_count=numel(results); report.passed=sum([results.Passed]);
    report.failed=sum([results.Failed]); report.incomplete=sum([results.Incomplete]);
    target=fullfile(runDirectory,'test_results.csv'); writable(target); writetable(testTable,target);
    target=fullfile(runDirectory,'test_results.mat'); writable(target); save(target,'results','testTable');
    % Independent compact numeric record with the real frozen Actor.
    h=zeros(7,1); sensor=[1;0;.4;0;1.25;0;0;0;1.25;0;0;0];
    p=fusion_shared_rl_policy("evaluate",policy,sensor,c.path,c.reference,h);
    [obs,~]=rl_td3_preview_observation(sensor,c.path,[],c.reference,policy.cfg,0,0,false);
    originalA=double(extractdata(predict(policy.actor,dlarray(single(obs),'CB'))));
    originalU=rl_td3_preview_action(originalA,0,policy.cfg);
    report.reproduction=struct('max_observation_error',max(abs(obs-p.observation)), ...
        'normalized_action_error',abs(originalA-p.normalized_action), ...
        'reinferred_command_error_rad',abs(originalU-p.command_rad), ...
        'reinferred_command_tolerance_rad',1e-12+1e-6*policy.cfg.action_step_rad, ...
        'observation',p.observation,'normalized_action',p.normalized_action, ...
        'rl_candidate_rad',p.command_rad);
    % Five synthetic ticks record actual command history and causal alpha.
    m=fusion_shared_rl_step("init",c.fusion); records=zeros(5,12);
    for tick=0:4
        sample=sensor; sample(2)=tick*.25;
        previous=m.history(5);
        mpc=previous+(-1)^tick*.5*c.fusion.command_increment_max_rad;
        input=struct('tick',double(tick),'sensor',sample,'mpc_command_rad',mpc, ...
            'mpc_previous_rad',previous,'mhe_available',true,'mpc_healthy',true,'reference_valid',true);
        [m,o]=fusion_shared_rl_step("outputs",m,input,policy,c.path,c.reference,c.fusion);
        m=fusion_shared_rl_step("commit",m,double(tick));
        records(tick+1,:)=[tick,o.time_s,previous,o.mpc_command_rad,o.rl_command_rad, ...
            o.command_rad,o.alpha_current,o.alpha_used,o.alpha_next, ...
            o.observation(8),m.history(5),m.mpc_previous_rad];
    end
    sequence=array2table(records,'VariableNames',{'Tick','Time_s','PreviousActual_rad', ...
        'SyntheticMPC_rad','RealActorCandidate_rad','Applied_rad','AlphaCurrent','AlphaUsed', ...
        'AlphaNext','ObservedNormalizedPrevious','CommittedRLPrevious_rad','MPCWriteback_rad'});
    target=fullfile(runDirectory,'synthetic_sequence.csv'); writable(target); writetable(sequence,target);
    report.actor_weights_unchanged=isequaln(weightsBefore,policy.actor.Learnables);
    report.policy_config_unchanged=isequaln(configBefore,policy.cfg);
    after=arrayfun(@sha256,files); report.sources_unchanged=isequal(before,after);
    report.source_files=files; report.source_sha256_before=before; report.source_sha256_after=after;
    assert(report.actor_weights_unchanged && report.policy_config_unchanged && report.sources_unchanged, ...
        'PFCS:SharedRL:Mutation','Frozen source or in-memory policy changed.');
    if all([results.Passed]) && ~any([results.Incomplete]), report.status="PASSED"; end
catch exception
    report.error_identifier=string(exception.identifier);
    report.error_message=string(getReport(exception,'extended','hyperlinks','off'));
    fprintf(2,'%s\n',report.error_message);
end
target=fullfile(runDirectory,'report.mat'); writable(target); save(target,'report');
target=fullfile(runDirectory,'README.md'); writable(target);
fid=fopen(target,'w','n','UTF-8'); assert(fid>=0,'PFCS:SharedRL:Write','Cannot create README.');
fprintf(fid,'# 统一RL策略适配与命令融合接口验收\n\n日期：2026-10-03。状态：%s。\n\n',report.status);
fprintf(fid,'仅使用指定冻结Actor及其原配置、冻结信任配置；MPC输入和Sensor序列为合成样本。\n');
fprintf(fid,'未运行Plant、MPC求解、Simulink或训练；没有新增控制性能或稳定性结论。conclusion_allowed=false。\n\n');
if isfield(report,'test_count')
    fprintf(fid,'定向测试：%d项，通过%d项，失败%d项，不完整%d项。\n', ...
        report.test_count,report.passed,report.failed,report.incomplete);
end
fprintf(fid,'\n同动作命令/历史容差1e-12 rad；重新推理动作容差1e-6，命令容差含3.2°增量尺度传播。\n');
fprintf(fid,'源结果仅核对两个指定文件的封存清单条目及四个源文件前后哈希，未递归复核旧目录。\n');
fprintf(fid,'\n新内核保留禁用归零例外；正常凸组合界不证明真实转角/速率或闭环稳定性。\n');
fprintf(fid,'MPCWriteback_rad只是调用方应提交的接口值；尚未连接真实MPC或Simulink。\n');
fprintf(fid,'旧31.2° MPC预留尚未修改，论文未改；后续接线及实际跟踪需单独工作包。\n');
if isfield(report,'error_message'), fprintf(fid,'\n错误记录：\n```text\n%s\n```\n',report.error_message); end
fclose(fid);
pfcs_result_lifecycle("seal",allowedRoot,runDirectory,lease);
inspection=pfcs_result_lifecycle("inspect",allowedRoot,runDirectory);
assert(inspection.state=="SEALED" && inspection.manifest_verified, ...
    'PFCS:SharedRL:Seal','New result sealing verification failed.');
fprintf('SHARED_RL_STATUS=%s\nRESULT_DIRECTORY=%s\n',report.status,runDirectory);
if isfield(report,'test_count')
    fprintf('TESTS=%d PASSED=%d FAILED=%d INCOMPLETE=%d\n',report.test_count,report.passed,report.failed,report.incomplete);
end
if isfield(report,'reproduction'), disp(report.reproduction); end
    function writable(target)
        pfcs_result_lifecycle("assert_writable",allowedRoot,runDirectory,lease,target);
    end
end

function entry=verifySingleFile(source,lifecyclePath)
loaded=load(lifecyclePath,'run_lifecycle'); lifecycle=loaded.run_lifecycle;
assert(string(lifecycle.state)=="SEALED",'PFCS:SharedRL:Seal','Source result must be sealed.');
[~,name,ext]=fileparts(source); relative=string(name)+string(ext);
index=find(string({lifecycle.manifest.relative_path})==relative);
assert(isscalar(index),'PFCS:SharedRL:Manifest','Expected exactly one approved source entry.');
entry=lifecycle.manifest(index); metadata=dir(source);
assert(metadata.bytes==entry.bytes && sha256(source)==string(entry.sha256), ...
    'PFCS:SharedRL:Manifest','Approved source file does not match its sealed entry.');
end

function digest=sha256(file)
fid=fopen(file,'r'); assert(fid>=0,'PFCS:SharedRL:Read','Cannot read approved source.');
cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
md=java.security.MessageDigest.getInstance('SHA-256');
while ~feof(fid)
    data=fread(fid,1024*1024,'*uint8');
    if ~isempty(data), md.update(typecast(data,'int8')); end
end
bytes=typecast(md.digest(),'uint8'); digest=string(lower(reshape(dec2hex(bytes,2).',1,[])));
end
