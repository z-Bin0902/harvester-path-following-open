function report = run_shared_rl_training_pilot(declaration,priorDirectory)
%RUN_SHARED_RL_TRAINING_PILOT Fixed, approved TRAIN then evaluation schedule.
root=fileparts(mfilename('fullpath')); previousPath=path;
cleanupPath=onCleanup(@()path(previousPath)); %#ok<NASGU>
addpath(root,fullfile(root,'src'),fullfile(root,'tests','shared_rl_redesign'));
if nargin==0, report=shared_rl.protocol("pilot_draft"); return; end
shared_rl.protocol("pilot_validate",declaration); p=declaration; watch=tic;
if nargin==2
    report=finishEvaluation(root,p,priorDirectory); return;
end
sessionLimit=p.max_wall_seconds;
deadline=str2double(getenv('SHARED_RL_PILOT_DEADLINE_UNIX'));
if isfinite(deadline)
    sessionLimit=min(sessionLimit,deadline-posixtime(datetime('now','TimeZone','UTC')));
end
assert(sessionLimit>90,'SharedRL:Budget','No time remains from the original approved session budget.');
artifact=shared_rl.save_run("create",fullfile(root,'results','shared_rl_training_pilot'),p);
release=@shared_rl.save_run; leaseCleanup=onCleanup(@()release("release",artifact)); %#ok<NASGU>
report=struct('status',"IN_PROGRESS",'passed',false,'directory',string(artifact.directory), ...
    'declaration',p,'attempts',0,'reserved_simulation_seconds',0,'actual_simulation_seconds',0, ...
    'train_environment_steps',0,'evaluation_environment_steps',0,'warmstart_updates',0, ...
    'critic_preheat_updates',0,'td_critic_updates',0,'td_actor_updates',0, ...
    'actor_optimizer_steps',0,'arbiter_updates',0,'exception',"", ...
    'remaining_session_limit_seconds',sessionLimit,'conclusion_allowed',false);
runs={}; contexts={}; audits={}; state=[]; pool=[]; bcPolicy=[]; finalPolicy=[];
updateLog=struct('phase',{},'iteration',{},'critic_loss_1',{},'critic_loss_2',{},'actor_loss',{});
oldRng=rng; rngCleanup=onCleanup(@()rng(oldRng)); %#ok<NASGU>
rng(p.sampling_seed,'twister');
filegen=Simulink.fileGenControl('getConfig');
cacheCleanup=onCleanup(@()Simulink.fileGenControl('setConfig','config',filegen)); %#ok<NASGU>
try
    old=jsondecode(fileread(fullfile(root,'results','shared_rl_closed_loop_validation', ...
        'check_20261013_064017_885','report.json')));
    report.protected_before=protected(old.protected_after);
    report.source_manifest=snapshot(root,artifact);
    shared_rl.save_run("text",artifact,'declaration.json',jsonencode(p,'PrettyPrint',true));
    Simulink.fileGenControl('set','CacheFolder',shared_rl.save_run("path",artifact,'cache'), ...
        'CodeGenFolder',shared_rl.save_run("path",artifact,'codegen'),'createDir',true);
    tests=[matlab.unittest.TestSuite.fromClass(?sharedRlTrainingTest), ...
        matlab.unittest.TestSuite.fromClass(?sharedRlCollectorTest)];
    oldTests=matlab.unittest.TestSuite.fromClass(?sharedRlRedesignTest);
    selected=["terminalTargetHasNoBootstrap","validTruncationStillBootstraps", ...
        "delayedActorUpdateAndTargetInterpolation","actorGradientMatchesFiniteDifference", ...
        "rejectsValidationData","rejectsUnknownTruncationSuccessor","rejectsCrossEpisodeHistory", ...
        "fusionExperienceUsesActualAction","sameActorSameHistorySameCandidate", ...
        "trainingEntryIsInactiveByDefault","unapprovedTrainingCannotCallCollector"];
    tests=[tests,oldTests(contains(string({oldTests.Name}),selected))];
    results=run(tests); report.tests_passed=sum([results.Passed]); report.test_count=numel(results);
    report.tests_failed=sum([results.Failed]); report.tests_incomplete=sum([results.Incomplete]);
    testTable=table(string({results.Name}).',[results.Passed].',[results.Failed].', ...
        [results.Incomplete].',[results.Duration].', ...
        'VariableNames',{'Test','Passed','Failed','Incomplete','Seconds'});
    writetable(testTable,shared_rl.save_run("path",artifact,'tests.csv'));
    shared_rl.save_run("mat",artifact,'tests.mat',struct('results',results));
    assert(all([results.Passed]) && ~any([results.Incomplete]),'SharedRL:Preflight','Targeted checks failed; no Plant run.');
    originalFile=fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527','final_state.mat');
    originalHash=shared_rl.save_run("hash",originalFile);
    assert(originalHash=="d9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6", ...
        'SharedRL:Source','Original Actor identity mismatch.');
    loaded=load(originalFile,'state'); assert(loaded.state.actor_step==30,'SharedRL:Source','Original Actor update count differs.');
    original=struct('actor',loaded.state.actor,'cfg',loaded.state.cfg,'UseExplorationPolicy',false, ...
        'source_sha256',originalHash);
    originalWeights=original.actor.Learnables; clear loaded;
    cfg=shared_rl.config(); state=shared_rl.learner("init",cfg); pool=shared_rl.replay("init",cfg);
    initialPolicy=shared_rl.policy("create",state); report.initial_policy_id=initialPolicy.identity;
    for k=1:4
        collectCase(p.cases(k),shared_rl.policy("create",state));
        appendRun(runs{end});
    end
    assert(pool.count>=cfg.learn.batch_size,'SharedRL:TrainingData','Insufficient teacher data.');
    for k=1:p.warmstart_updates
        guard(); [state,loss]=shared_rl.learner("warmstart",state,sample());
        logUpdate("WARMSTART",k,[NaN,NaN],loss);
    end
    bcPolicy=shared_rl.policy("create",state); report.pretrained_policy_id=bcPolicy.identity;
    checkpoint('pretrained_state.mat');
    for k=1:p.critic_preheat_updates
        guard(); [state,d]=shared_rl.learner("critic_preheat",state,sample());
        logUpdate("CRITIC_PREHEAT",k,d.critic_loss,d.actor_loss);
    end
    checkpoint('critic_preheat_state.mat');
    for k=5:12
        collectCase(p.cases(k),shared_rl.policy("create",state)); appendRun(runs{end});
        count=min(runs{end}.environment_steps,p.td_critic_updates-(state.critic_updates-state.critic_preheat_updates));
        for j=1:count
            guard(); [state,d]=shared_rl.learner("update",state,sample());
            logUpdate("TD3",state.critic_updates-state.critic_preheat_updates,d.critic_loss,d.actor_loss);
        end
        checkpoint(sprintf('td_after_episode_%02d.mat',k-4));
    end
    finalPolicy=shared_rl.policy("create",state); report.final_policy_id=finalPolicy.identity;
    checkpoint('final_state.mat');
    % Freeze both declared checkpoints before any evaluation is collected.
    shared_rl.policy("validate",finalPolicy,"EVALUATION"); frozenState=state;
    for k=13:20
        candidate=finalPolicy;
        if p.cases(k).policy_stage=="PRETRAINED", candidate=bcPolicy; end
        collectCase(p.cases(k),candidate);
        assert(isequaln(state,frozenState),'SharedRL:EvaluationMutation','Evaluation changed learner state.');
    end
    assert(isequaln(original.actor.Learnables,originalWeights), ...
        'SharedRL:EvaluationMutation','Original Actor changed.');
    assert(contexts{16}.policy.identity==finalPolicy.identity && contexts{20}.policy.identity==finalPolicy.identity, ...
        'SharedRL:PolicyIdentity','Fusion ablation must infer with the same final Actor.');
    report.protected_after=protected(report.protected_before);
    report.source_unchanged=all(arrayfun(@(a)shared_rl.save_run("hash",a.path)==a.sha256,report.source_manifest));
    assert(report.source_unchanged,'SharedRL:SourceMutation','Source changed while running.');
    guard(); plotEvaluation(runs(13:20),contexts(13:20),artifact);
    report.status="FIXED_SCHEDULE_COMPLETED"; report.passed=true;
catch exception
    report.exception=string(getReport(exception,'extended','hyperlinks','off'));
    report.status="STOPPED_WITH_EVIDENCE"; fprintf(2,'%s\n',report.exception);
end
report.completed_rollouts=numel(runs); report.session_wall_seconds=toc(watch);
if ~isempty(state)
    report.warmstart_updates=state.warmstart_updates;
    report.critic_preheat_updates=state.critic_preheat_updates;
    report.td_critic_updates=state.critic_updates-state.critic_preheat_updates;
    report.td_actor_updates=state.actor_updates; report.actor_optimizer_steps=state.actor_optimizer_steps;
    checkpoint('session_end_state.mat');
end
if ~isempty(updateLog), writetable(struct2table(updateLog),shared_rl.save_run("path",artifact,'updates.csv')); end
if ~isempty(audits)
    rows=cellfun(@(a)a.metrics,audits,'UniformOutput',false); metrics=struct2table([rows{:}]);
    writetable(metrics,shared_rl.save_run("path",artifact,'all_rollout_metrics.csv'));
    evalRows=metrics.role=="EVALUATION";
    if any(evalRows), writetable(metrics(evalRows,:),shared_rl.save_run("path",artifact,'metrics.csv')); end
end
shared_rl.save_run("mat",artifact,'report.mat',struct('report',report));
shared_rl.save_run("text",artifact,'report.json',jsonencode(report,'PrettyPrint',true));
shared_rl.save_run("text",artifact,'README.md',sprintf([ ...
    '# 共享Actor教师预训练、有限TD3与固定评估\n\n' ...
    '状态：%s；执行流程验收通过：%d（不代表性能提升）。\n\n' ...
    '完成轨迹 %d/20；累计Plant时间 %.6f s；墙钟 %.3f s。\n' ...
    '教师预训练 %d 次；Critic预热 %d 次；TD3 Critic %d 次、Actor %d 次。\n\n' ...
    '新采集TRAIN专用于梯度；EVALUATION与旧诊断均不参与梯度、调参或检查点选择。\n' ...
    '教师预训练与最终TD3检查点是事先指定的保存点。原Actor不变。\n' ...
    '融合对照是融合MPC独立实现、MHE工作、最终共享Actor推理但RL实际权重为0。\n' ...
    '本包未训练贡献评价器，不能宣称训练后的非零权重融合已经改善。\n' ...
    '实际完成情况、失败原因、逐场指标和源码身份见report.json及CSV。未完成路径不得按完整路径比较。\n' ...
    '若执行提前停止，后续图/指标可能不存在；不补跑、不增加预算。\n' ...
    'conclusion_allowed=false；探索性结果；正式Gate不推进。\n'], ...
    report.status,report.passed,numel(runs),report.actual_simulation_seconds,report.session_wall_seconds, ...
    report.warmstart_updates,report.critic_preheat_updates,report.td_critic_updates,report.td_actor_updates));
shared_rl.save_run("seal",artifact);
fprintf('SHARED_RL_PILOT_END passed=%d attempts=%d SEALED_MATCH directory=%s\n',report.passed,report.attempts,artifact.directory);

    function guard()
        assert(toc(watch)<sessionLimit-90,'SharedRL:Budget','Session budget reached; reserve final evidence time.');
        if ~isempty(state)
            assert(state.warmstart_updates<=400 && state.critic_preheat_updates<=200 && ...
                state.critic_updates-state.critic_preheat_updates<=1200 && state.actor_updates<=600, ...
                'SharedRL:Budget','Optimizer budget exceeded.');
        end
    end
    function collectCase(spec,policy)
        guard(); assert(report.attempts<p.max_trajectories && ...
            report.reserved_simulation_seconds+spec.duration<=p.max_simulation_seconds, ...
            'SharedRL:Budget','No trajectory budget remains.');
        [ctx,scene,source]=shared_rl.scenario(spec.mode,policy,spec);
        if spec.policy_stage=="ORIGINAL", ctx.legacy_policy=original; end
        scene.wallLimit=min(scene.wallLimit,sessionLimit-toc(watch)-90);
        shared_rl.save_run("mat",artifact,char(spec.id+"_configuration.mat"), ...
            struct('context',ctx,'scenario',scene,'source',source));
        report.attempts=report.attempts+1;
        report.reserved_simulation_seconds=report.reserved_simulation_seconds+spec.duration;
        fprintf('PILOT_CASE_START id=%s attempt=%d role=%s\n',spec.id,report.attempts,spec.role);
        model=shared_rl.save_run("path",artifact,char("pilot_"+spec.id+".slx"));
        record=shared_rl.collect(ctx,scene,model);
        shared_rl.save_run("mat",artifact,char(spec.id+"_raw.mat"),struct('record',record));
        runs{end+1}=record; contexts{end+1}=ctx;
        report.actual_simulation_seconds=report.actual_simulation_seconds+record.logs.truth.t(end);
        if spec.role=="TRAIN", report.train_environment_steps=report.train_environment_steps+record.environment_steps;
        else, report.evaluation_environment_steps=report.evaluation_environment_steps+record.environment_steps; end
        audit=auditRun(record,ctx); audits{end+1}=audit;
        shared_rl.save_run("text",artifact,char(spec.id+"_audit.json"),jsonencode(audit,'PrettyPrint',true));
        assert(audit.passed,'SharedRL:Audit','Physical/interface audit failed; no additional rollout.');
        assert(~record.wall_timeout && record.end_reason~="WALL_LIMIT",'SharedRL:Budget','Trajectory wall limit reached.');
        if spec.phase=="TEACHER"
            assert(record.completed && audit.fault_samples==0 && audit.fallback_samples==0, ...
                'SharedRL:Teacher','Teacher trajectory must complete without solver fallback or fault.');
        end
        fprintf('PILOT_CASE_END id=%s reason=%s samples=%d transitions=%d ey_rmse=%.7f wall=%.3f\n', ...
            spec.id,record.end_reason,numel(record.logs.applied.t),numel(record.transitions),audit.metrics.full_ey_rmse_m,record.wall_seconds);
    end
    function appendRun(record)
        assert(record.role=="TRAIN" && record.origin=="TRAIN_ROLLOUT",'SharedRL:Split','Only newly collected training data.');
        for n=1:numel(record.transitions), pool=shared_rl.replay("append",pool,record.transitions{n},state.cfg); end
    end
    function batch=sample()
        ids=randperm(pool.count,state.cfg.learn.batch_size); batch=pool.items(ids);
    end
    function checkpoint(name)
        data=struct('state',state,'policy',shared_rl.policy("create",state),'pool',pool, ...
            'sampling_rng',rng,'declaration',p,'ledger',report,'update_log',updateLog);
        shared_rl.save_run("mat",artifact,name,data);
    end
    function logUpdate(phase,iteration,criticLoss,actorLoss)
        updateLog(end+1)=struct('phase',phase,'iteration',iteration, ...
            'critic_loss_1',criticLoss(1),'critic_loss_2',criticLoss(2),'actor_loss',actorLoss);
        if mod(iteration,50)==0
            fprintf('PILOT_UPDATE phase=%s count=%d actor_steps=%d wall=%.1f\n',phase,iteration,state.actor_optimizer_steps,toc(watch));
        end
    end
end

function report=finishEvaluation(root,p,priorDirectory)
expected=fullfile(root,'results','shared_rl_training_pilot','check_20261013_100553_269');
assert(strcmp(char(priorDirectory),expected),'SharedRL:Scope','Only the five remaining approved evaluations may continue.');
parent=pfcs_result_lifecycle("inspect",fullfile(root,'results','shared_rl_training_pilot'),priorDirectory);
assert(parent.state=="SEALED" && parent.manifest_verified && ~parent.writer_lock_present, ...
    'SharedRL:Source','Prior training evidence must be sealed.');
saved=load(fullfile(priorDirectory,'report.mat'),'report'); previous=saved.report;
assert(previous.attempts==15 && previous.warmstart_updates==400 && previous.td_actor_updates==221 && ...
    previous.td_critic_updates==442 && previous.tests_passed==44 && ~previous.passed, ...
    'SharedRL:Scope','Unexpected prior execution ledger.');
watch=tic; deadline=str2double(getenv('SHARED_RL_PILOT_DEADLINE_UNIX'));
assert(isfinite(deadline),'SharedRL:Budget','Continuation requires the original absolute deadline.');
limit=deadline-posixtime(datetime('now','TimeZone','UTC'));
assert(limit>90 && limit<=5400,'SharedRL:Budget','Original budget exhausted.');
identity=struct('schema',"SHARED_RL_PILOT_EVALUATION_CONTINUATION_V1",'parent',string(priorDirectory), ...
    'new_training_updates',0,'new_trajectory_limit',5,'conclusion_allowed',false);
artifact=shared_rl.save_run("create",fullfile(root,'results','shared_rl_training_pilot'),identity);
release=@shared_rl.save_run; cleanupLease=onCleanup(@()release("release",artifact)); %#ok<NASGU>
report=previous; report.parent_directory=string(priorDirectory); report.directory=string(artifact.directory);
report.exception=""; report.status="CONTINUING_FIXED_EVALUATION"; report.new_training_updates=0;
report.new_attempts=0; report.new_tests_passed=0; report.remaining_session_limit_seconds=limit;
runs={}; contexts={}; audits={};
filegen=Simulink.fileGenControl('getConfig');
cleanupCache=onCleanup(@()Simulink.fileGenControl('setConfig','config',filegen)); %#ok<NASGU>
try
    report.protected_before=protected(previous.protected_before);
    report.source_manifest=snapshot(root,artifact);
    suite=matlab.unittest.TestSuite.fromClass(?sharedRlTrainingTest);
    suite=suite(contains(string({suite.Name}),"equalSampleAndChannelCountPreservesTimeRows"));
    test=run(suite); assert(numel(test)==1 && test.Passed,'SharedRL:Preflight','Square log regression failed.');
    report.new_tests_passed=1; report.tests_passed=previous.tests_passed+1; report.test_count=45;
    shared_rl.save_run("mat",artifact,'regression_test.mat',struct('result',test));
    frozen=load(fullfile(priorDirectory,'final_state.mat'),'policy','state');
    shared_rl.policy("validate",frozen.policy,"EVALUATION");
    assert(frozen.policy.identity==previous.final_policy_id && frozen.state.actor_updates==221, ...
        'SharedRL:PolicyIdentity','Must use the predetermined final Actor.');
    pretrained=load(fullfile(priorDirectory,'pretrained_state.mat'),'policy');
    shared_rl.policy("validate",pretrained.policy,"EVALUATION");
    assert(pretrained.policy.identity==previous.pretrained_policy_id,'SharedRL:PolicyIdentity','Pretrained Actor changed.');
    originalFile=fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527','final_state.mat');
    originalHash=shared_rl.save_run("hash",originalFile);
    assert(originalHash=="d9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6",'SharedRL:Source','Original Actor changed.');
    loaded=load(originalFile,'state'); original=struct('actor',loaded.state.actor,'cfg',loaded.state.cfg, ...
        'UseExplorationPolicy',false,'source_sha256',originalHash); originalWeights=original.actor.Learnables;
    clear loaded;
    for k=13:15
        spec=p.cases(k); a=load(fullfile(priorDirectory,char(spec.id+"_raw.mat")),'record');
        b=load(fullfile(priorDirectory,char(spec.id+"_configuration.mat")),'context'); r=a.record; c=b.context;
        if k==15
            d=r.logs.controller.values; u=r.logs.applied.values;
            assert(isequal(size(d),[30,30]) && max(abs(d(:,13)-u))>1 && ...
                max(abs(d(13,:).'-u))<1e-12,'SharedRL:Correction','Square transposition evidence differs.');
            r.logs.controller.values=d.';
            assert(all(r.logs.controller.values(:,10)==0) && all(r.logs.controller.values(:,7)==1) && ...
                r.logs.controller.values(end,5)==0 && r.logs.trace.values(end,4)==0, ...
                'SharedRL:Correction','Corrected logs must show reference failure, not control fault.');
            r.end_reason="REFERENCE_FAILURE";
            correction=struct('source',string(fullfile(priorDirectory,char(spec.id+"_raw.mat"))), ...
                'source_sha256',shared_rl.save_run("hash",fullfile(priorDirectory,char(spec.id+"_raw.mat"))), ...
                'changed_fields',["logs.controller.values (transpose)","end_reason"], ...
                'physical_trajectory_unchanged',true,'training_or_checkpoint_selection',false);
            shared_rl.save_run("text",artifact,'square_log_correction.json',jsonencode(correction,'PrettyPrint',true));
            shared_rl.save_run("mat",artifact,'eval_1_final_corrected_raw.mat',struct('record',r,'correction',correction));
        end
        audit=auditRun(r,c); assert(audit.passed,'SharedRL:Audit','Existing evaluation does not pass corrected audit.');
        runs{end+1}=r; contexts{end+1}=c; audits{end+1}=audit; %#ok<AGROW>
        shared_rl.save_run("text",artifact,char(spec.id+"_audit.json"),jsonencode(audit,'PrettyPrint',true));
    end
    Simulink.fileGenControl('set','CacheFolder',shared_rl.save_run("path",artifact,'cache'), ...
        'CodeGenFolder',shared_rl.save_run("path",artifact,'codegen'),'createDir',true);
    for k=16:20
        assert(toc(watch)<limit-90 && report.attempts<20,'SharedRL:Budget','No original execution budget remains.');
        spec=p.cases(k); policy=frozen.policy;
        if spec.policy_stage=="PRETRAINED", policy=pretrained.policy; end
        [ctx,scene,source]=shared_rl.scenario(spec.mode,policy,spec);
        if spec.policy_stage=="ORIGINAL", ctx.legacy_policy=original; end
        scene.wallLimit=min(180,limit-toc(watch)-90);
        shared_rl.save_run("mat",artifact,char(spec.id+"_configuration.mat"),struct('context',ctx,'scenario',scene,'source',source));
        report.attempts=report.attempts+1; report.new_attempts=report.new_attempts+1;
        report.reserved_simulation_seconds=report.reserved_simulation_seconds+spec.duration;
        assert(report.reserved_simulation_seconds<=840,'SharedRL:Budget','Plant reservation exceeded.');
        fprintf('PILOT_REMAINING_START id=%s total_attempt=%d\n',spec.id,report.attempts);
        model=shared_rl.save_run("path",artifact,char("pilot_"+spec.id+".slx"));
        r=shared_rl.collect(ctx,scene,model);
        shared_rl.save_run("mat",artifact,char(spec.id+"_raw.mat"),struct('record',r));
        runs{end+1}=r; contexts{end+1}=ctx; %#ok<AGROW>
        report.actual_simulation_seconds=report.actual_simulation_seconds+r.logs.truth.t(end);
        report.evaluation_environment_steps=report.evaluation_environment_steps+r.environment_steps;
        audit=auditRun(r,ctx); audits{end+1}=audit; %#ok<AGROW>
        shared_rl.save_run("text",artifact,char(spec.id+"_audit.json"),jsonencode(audit,'PrettyPrint',true));
        assert(audit.passed && ~r.wall_timeout && r.end_reason~="WALL_LIMIT", ...
            'SharedRL:Audit','Remaining evaluation failed a required interface/budget check.');
        fprintf('PILOT_REMAINING_END id=%s reason=%s samples=%d ey_rmse=%.7f\n', ...
            spec.id,r.end_reason,numel(r.logs.applied.t),audit.metrics.full_ey_rmse_m);
    end
    assert(contexts{4}.policy.identity==frozen.policy.identity && contexts{8}.policy.identity==frozen.policy.identity, ...
        'SharedRL:PolicyIdentity','Fusion must infer with the same frozen final Actor.');
    assert(isequaln(original.actor.Learnables,originalWeights) && frozen.state.actor_updates==221, ...
        'SharedRL:EvaluationMutation','Frozen policy changed.');
    report.protected_after=protected(report.protected_before);
    report.source_unchanged=all(arrayfun(@(a)shared_rl.save_run("hash",a.path)==a.sha256,report.source_manifest));
    assert(report.source_unchanged,'SharedRL:SourceMutation','Source changed while running.');
    plotEvaluation(runs,contexts,artifact);
    report.passed=true; report.status="FIXED_SCHEDULE_COMPLETED_WITH_DOCUMENTED_LOG_CORRECTION";
catch exception
    report.passed=false; report.status="CONTINUATION_STOPPED_WITH_EVIDENCE";
    report.exception=string(getReport(exception,'extended','hyperlinks','off')); fprintf(2,'%s\n',report.exception);
end
report.evaluations_available=numel(runs); report.continuation_wall_seconds=toc(watch);
report.session_wall_seconds=previous.session_wall_seconds+toc(watch);
report.completed_rollouts=12+numel(runs);
report.original_deadline_unix=deadline;
if ~isempty(audits)
    rows=cellfun(@(a)a.metrics,audits,'UniformOutput',false); metrics=struct2table([rows{:}]);
    writetable(metrics,shared_rl.save_run("path",artifact,'metrics.csv'));
    report.evaluation_paths_completed=sum(metrics.path_completed);
end
shared_rl.save_run("mat",artifact,'report.mat',struct('report',report));
shared_rl.save_run("text",artifact,'report.json',jsonencode(report,'PrettyPrint',true));
shared_rl.save_run("text",artifact,'README.md',sprintf([ ...
    '# 固定评估接续与方阵日志读取更正\n\n流程完成：%d；可用评估 %d/8；累计轨迹尝试 %d/20。\n\n' ...
    '来源训练目录：%s。教师更新400、Critic预热200、TD3 Critic442/Actor221；本次新增训练更新0。\n' ...
    '原第三条评估恰好30个样本，旧读取器误转置30维诊断方阵，产生假的CONTROL_FAULT。\n' ...
    '已核对实际命令列与零故障/回退，更正为REFERENCE_FAILURE；原物理轨迹、检查点及封存目录均不改。\n' ...
    '更正信息见square_log_correction.json，旧记录保留。首三条评估不重跑，只执行原定剩余五条。\n' ...
    '融合对照实际RL权重为0、MHE正常运行，并推理同一个最终共享Actor；不是独立MHE-MPC。\n' ...
    '预训练与TD3最终检查点均预先固定，没有以评估结果选模。\n' ...
    '流程完成不表示性能提升；失败轨迹和完成情况必须一并报告。conclusion_allowed=false。\n'], ...
    report.passed,numel(runs),report.attempts,priorDirectory));
shared_rl.save_run("seal",artifact);
fprintf('PILOT_CONTINUATION_END passed=%d total_attempts=%d SEALED_MATCH directory=%s\n',report.passed,report.attempts,artifact.directory);
end

function a=protected(a)
for k=1:numel(a)
    a(k).actual=shared_rl.save_run("hash",a(k).path);
    a(k).matches_expected=string(a(k).actual)==string(a(k).expected);
end
assert(all([a.matches_expected]),'SharedRL:Protected','Protected object changed.');
end
function manifest=snapshot(root,artifact)
files=dir(fullfile(root,'src','+shared_rl','*.m'));
extra=["run_shared_rl_training.m","run_shared_rl_training_pilot.m", ...
    "src/shared_rl_controller_sfun.m","src/shared_rl_fusion_controller_sfun.m", ...
    "tests/shared_rl_redesign/sharedRlTrainingTest.m","tests/shared_rl_redesign/runApprovedTrainingSession.m"];
for k=1:numel(extra), files=[files;dir(fullfile(root,extra(k)))]; end %#ok<AGROW>
folder=shared_rl.save_run("path",artifact,'source_snapshot'); mkdir(folder);
manifest=struct('path',{},'sha256',{}); analysis=struct('file',{},'messages',{});
for k=1:numel(files)
    file=string(fullfile(files(k).folder,files(k).name));
    manifest(k)=struct('path',file,'sha256',shared_rl.save_run("hash",file)); %#ok<AGROW>
    analysis(k)=struct('file',file,'messages',checkcode(file,'-id')); %#ok<AGROW>
    copyfile(file,shared_rl.save_run("path",artifact,fullfile('source_snapshot',sprintf('%02d_%s',k,files(k).name))));
end
shared_rl.save_run("mat",artifact,'static_analysis.mat',struct('analysis',analysis));
end

function a=auditRun(r,c)
t=r.logs.applied.t; cmd=r.logs.applied.values; previous=[0;cmd(1:end-1)];
truth=r.logs.truth.values; tt=r.logs.truth.t; d=r.logs.controller.values;
initial=truth(1,[1:6,9:16,7:8,34:35]).';
cfg=c.cfg; trace=r.logs.trace.values;
a=struct('passed',false,'initial_error',max(abs(initial-r.scenario.plant.x0)), ...
    'command_peak_rad',max(abs(cmd)),'command_step_peak_rad',max(abs(cmd-previous)), ...
    'actual_angle_peak_rad',max(abs(truth(:,7))),'actual_rate_peak_rad_s',max(abs(truth(:,8))), ...
    'replay_error',0,'formula_error',0,'history_error',0,'plant_valid',all(truth(:,31)>.5), ...
    'fault_samples',sum(d(:,10)>.5),'fallback_samples',sum(d(:,7)~=1),'policy_id',r.policy_id, ...
    'role',r.role,'origin',r.origin,'conclusion_allowed',false);
assert(isequal(t,r.logs.sensor.t) && isequal(t,r.logs.trace.t) && isequal(t,r.logs.controller.t) && ...
    max(abs(diff(t)-.2))<1e-9,'SharedRL:Alignment','Control logs are not synchronized.');
if isfield(c,'legacy_policy')
    h=zeros(7,1); bound=c.legacy_policy.cfg.action_step_rad;
    for k=1:numel(t)
        v=fusion_shared_rl_policy("evaluate",c.legacy_policy,r.logs.sensor.values(k,:).',c.path,c.reference,h);
        expected=[v.observation;v.normalized_action;v.command_rad];
        a.replay_error=max(a.replay_error,max(abs(trace(k,:).'-expected)));
        h=v.provisional_history; h(5)=cmd(k);
    end
else
    bound=cfg.step; m=shared_rl.runtime("init",c);
    active=trace(:,4)>.5;
    a.formula_error=max([0;abs(cmd(active)-((1-trace(active,9)).*trace(active,8)+trace(active,9).*trace(active,7)))]);
    a.history_error=max(abs(trace(:,11)-previous));
    for k=1:numel(t)
        input=struct('tick',k-1,'sensor',r.logs.sensor.values(k,:).','mode',c.mode);
        if c.mode=="FUSION"
            input.mpc_command=trace(k,8); input.mpc_previous=trace(k,11);
            input.healthy=true; input.force_mpc_only=true;
        end
        [m,o]=shared_rl.runtime("outputs",c,m,input); m=shared_rl.runtime("commit",c,m,k-1);
        [~,expected]=shared_rl.trace(o,cfg);
        a.replay_error=max(a.replay_error,max(abs(trace(k,:).'-expected)));
    end
    assert(all(cellfun(@(x)x.role==r.role && x.origin==r.origin && x.policy_id==r.policy_id,r.transitions)), ...
        'SharedRL:Split','Transition provenance mismatch.');
    if c.mode=="FUSION", assert(all(trace(:,9)==0),'SharedRL:Arbiter','This package keeps alpha zero.'); end
end
a.passed=max([a.initial_error,a.replay_error,a.formula_error,a.history_error])<1e-9 && ...
    a.command_peak_rad<=cfg.command_max+1e-9 && a.command_step_peak_rad<=bound+1e-9 && ...
    a.actual_angle_peak_rad<=r.scenario.plant.deltaMax+1e-6 && ...
    a.actual_rate_peak_rad_s<=r.scenario.plant.deltaRateMax+1e-6 && a.fault_samples==0;
physical=interp1(tt,truth,t,'linear'); lever=c.reference.controlPointX-r.scenario.plant.lr;
y=physical(:,2)+lever*sin(physical(:,3)); heading=atan2(sin(physical(:,3)),cos(physical(:,3)));
rate=physical(:,8); after=d(:,3)>=15;
row=struct('case_id',r.scenario.episode_id,'role',r.role,'policy_stage',c.pilot_case.policy_stage, ...
    'policy_id',r.policy_id,'end_reason',r.end_reason,'path_completed',r.end_reason=="PATH_END", ...
    'duration_s',tt(end),'end_progress_m',d(end,3),'samples',numel(t),'transitions',numel(r.transitions), ...
    'initial_ey_m',r.scenario.initial_ey,'initial_heading_deg',rad2deg(r.scenario.initial_epsi), ...
    'full_ey_rmse_m',sqrt(mean(y.^2)),'full_ey_peak_m',max(abs(y)), ...
    'full_heading_rmse_deg',rad2deg(sqrt(mean(heading.^2))), ...
    'full_actual_rate_rms_deg_s',rad2deg(sqrt(mean(rate.^2))), ...
    'full_command_tv_per_s_deg_s',rad2deg(sum(abs(diff(cmd)))/max(t(end)-t(1),eps)), ...
    'after15_samples',sum(after),'after15_ey_rmse_m',NaN,'after15_ey_peak_m',NaN, ...
    'after15_heading_rmse_deg',NaN,'after15_actual_rate_rms_deg_s',NaN,'after15_command_tv_per_s_deg_s',NaN, ...
    'command_peak_deg',rad2deg(a.command_peak_rad),'actual_angle_peak_deg',rad2deg(a.actual_angle_peak_rad), ...
    'fallback_samples',a.fallback_samples,'fault_samples',a.fault_samples,'wall_seconds',r.wall_seconds);
if sum(after)>=2
    ta=t(after); ua=cmd(after); row.after15_ey_rmse_m=sqrt(mean(y(after).^2));
    row.after15_ey_peak_m=max(abs(y(after))); row.after15_heading_rmse_deg=rad2deg(sqrt(mean(heading(after).^2)));
    row.after15_actual_rate_rms_deg_s=rad2deg(sqrt(mean(rate(after).^2)));
    row.after15_command_tv_per_s_deg_s=rad2deg(sum(abs(diff(ua)))/(ta(end)-ta(1)));
end
a.metrics=row;
end

function plotEvaluation(runs,contexts,artifact)
labels={'原冻结独立RL','共享Actor：教师预训练','共享Actor：TD3最终','融合对照（RL权重为0）'};
colors=[.45,.45,.45;.1,.6,.25;.1,.35,.8;.9,.4,.1];
names={'控制点实际轨迹','横向误差','航向误差','实际下发控制命令','实际转角','实际转角速率'};
units={'Y / m','横向误差 / m','航向误差 / °','命令 / °','转角 / °','速率 / (°/s)'};
for pair=1:2
    for tail=[false,true]
        f=figure('Visible','off','Position',[40,40,1550,1150],'Color','w');
        cleanup=onCleanup(@()close(f)); %#ok<NASGU>
        tiles=tiledlayout(f,3,2,'TileSpacing','compact','Padding','compact'); axesList=gobjects(6,1);
        for j=1:6
            axesList(j)=nexttile(tiles); hold(axesList(j),'on'); grid(axesList(j),'on');
            title(axesList(j),names{j}); ylabel(axesList(j),units{j}); xlabel(axesList(j),'时间 / s');
        end
        xlabel(axesList(1),'X / m'); start=0; if tail, start=15; end
        plot(axesList(1),[start,60],[0,0],'k--','DisplayName','参考直线');
        for k=1:4
            index=(pair-1)*4+k; r=runs{index}; c=contexts{index};
            t=r.logs.applied.t; physical=interp1(r.logs.truth.t,r.logs.truth.values,t,'linear');
            lever=c.reference.controlPointX-r.scenario.plant.lr;
            x=physical(:,1)+lever*cos(physical(:,3)); y=physical(:,2)+lever*sin(physical(:,3));
            mask=true(size(t)); if tail, mask=r.logs.controller.values(:,3)>=15; end
            heading=rad2deg(atan2(sin(physical(:,3)),cos(physical(:,3))));
            xs={x,t,t,t,t,t}; ys={y,y,heading,rad2deg(r.logs.applied.values),rad2deg(physical(:,7)),rad2deg(physical(:,8))};
            label=labels{k}; if r.end_reason~="PATH_END", label=[label '（未完成）']; end
            for j=1:6
                plot(axesList(j),xs{j}(mask),ys{j}(mask),'Color',colors(k,:),'LineWidth',1.25,'DisplayName',label);
            end
        end
        for j=1:6, legend(axesList(j),'Location','best','FontSize',8); end
        scene=runs{(pair-1)*4+1}.scenario; segment='全程'; suffix='full';
        if tail, segment='参考进度 ≥ 15 m'; suffix='after_15m'; end
        title(tiles,{sprintf('共享Actor固定评估：ey=%+.2f m，航向=%+.1f°，1.25 m/s；%s', ...
            scene.initial_ey,rad2deg(scene.initial_epsi),segment), ...
            '探索性结果；预训练与最终检查点均预先固定；融合对照的实际RL权重为0'});
        set(findall(f,'-property','FontName'),'FontName','Microsoft YaHei');
        stem=sprintf('tracking_case_%d_%s',pair,suffix);
        exportgraphics(f,shared_rl.save_run("path",artifact,[stem '.png']),'Resolution',140);
        exportgraphics(f,shared_rl.save_run("path",artifact,[stem '.pdf']),'ContentType','vector');
        clear cleanup;
    end
end
end
