function report = run_shared_rl_startup_repair(declaration)
%RUN_SHARED_RL_STARTUP_REPAIR Fixed BC sampling comparison. No Critic training.
root=fileparts(mfilename('fullpath')); previousPath=path;
cleanupPath=onCleanup(@()path(previousPath)); %#ok<NASGU>
addpath(root,fullfile(root,'src'),fullfile(root,'tests','shared_rl_redesign'));
if nargin==0, report=shared_rl.protocol("startup_repair_draft"); return; end
shared_rl.protocol("startup_repair_validate",declaration); p=declaration; watch=tic;
deadline=str2double(getenv('SHARED_RL_STARTUP_DEADLINE_UNIX'));
assert(isfinite(deadline),'SharedRL:Budget','The launcher must establish the absolute session deadline.');
limit=min(p.max_wall_seconds,deadline-posixtime(datetime('now','TimeZone','UTC')));
assert(limit>90,'SharedRL:Budget','No session budget remains.');
resultRoot=char(java.io.File(fullfile(root,'results','shared_rl_startup_repair')).getCanonicalPath());
artifact=shared_rl.save_run("create",resultRoot,p);
release=@shared_rl.save_run; leaseCleanup=onCleanup(@()release("release",artifact)); %#ok<NASGU>
diary(shared_rl.save_run("path",artifact,'session.log'));
diaryCleanup=onCleanup(@()diary('off')); %#ok<NASGU>
report=struct('status',"IN_PROGRESS",'passed',false,'accepted',false, ...
    'directory',string(artifact.directory),'runtime_root',string(root), ...
    'declaration',p,'matlab_version',string(version), ...
    'computer',string(computer),'deadline_unix',deadline,'remaining_session_limit_seconds',limit, ...
    'attempts',0,'reserved_simulation_seconds',0,'actual_simulation_seconds',0, ...
    'additional_updates',[0,0],'critic_updates',0,'td_actor_updates',0,'exception',"", ...
    'conclusion_allowed',false);
runs={}; contexts={}; audits={}; policies=cell(1,2); states=cell(1,2);
fitRows=struct([]); fitDetails={}; sampledIds=cell(1,2); losses=nan(400,2);
oldRng=rng; rngCleanup=onCleanup(@()rng(oldRng)); %#ok<NASGU>
try
    filegen=Simulink.fileGenControl('getConfig');
    cacheCleanup=onCleanup(@()Simulink.fileGenControl('setConfig','config',filegen)); %#ok<NASGU>
    prior=fullfile(root,'results','shared_rl_training_pilot','check_20261013_100553_269');
    previous=jsondecode(fileread(fullfile(prior,'report.json')));
    report.protected_before=protected(previous.protected_before,root);
    report.source_manifest=snapshot(root,artifact);
    shared_rl.save_run("text",artifact,'declaration.json',jsonencode(p,'PrettyPrint',true));
    checkpoint=fullfile(root,p.source_checkpoint);
    assert(shared_rl.save_run("hash",checkpoint)==p.source_sha256,'SharedRL:Source','Teacher checkpoint changed.');
    seal=load(fullfile(prior,'run_lifecycle.mat'),'run_lifecycle');
    entries=seal.run_lifecycle.manifest;
    entry=find(string({entries.relative_path})=="pretrained_state.mat");
    assert(seal.run_lifecycle.state=="SEALED" && isscalar(entry) && ...
        string(entries(entry).sha256)==p.source_sha256,'SharedRL:Source','Teacher checkpoint is not sealed.');
    saved=load(checkpoint,'state','policy','pool','sampling_rng'); base=saved.state;
    assert(base.warmstart_updates==400 && base.actor_optimizer_steps==400 && ...
        base.actor_updates==0 && base.critic_updates==0 && base.critic_preheat_updates==0 && ...
        base.origin=="TRAIN_ROLLOUT" && ~isempty(base.am) && ~isempty(base.av) && ...
        isequaln(base.cfg,shared_rl.config()) && saved.pool.count==600, ...
        'SharedRL:Source','Unexpected teacher state, optimizer, configuration or pool.');
    baselinePolicy=shared_rl.policy("create",base);
    assert(baselinePolicy.identity==saved.policy.identity,'SharedRL:Source','Source policy identity mismatch.');
    report.source_policy_id=baselinePolicy.identity;
    items=saved.pool.items(1:saved.pool.count); index=shared_rl.startup_sampling("prepare",items,base.cfg);
    shared_rl.save_run("mat",artifact,'source_identity.mat',struct('checkpoint_sha256',p.source_sha256, ...
        'baseline_policy',baselinePolicy,'sampling_index',index,'original_sampling_rng',saved.sampling_rng));
    Simulink.fileGenControl('set','CacheFolder',shared_rl.save_run("path",artifact,'cache'), ...
        'CodeGenFolder',shared_rl.save_run("path",artifact,'codegen'),'createDir',true);
    tests=[matlab.unittest.TestSuite.fromClass(?sharedRlStartupRepairTest), ...
        matlab.unittest.TestSuite.fromClass(?sharedRlTrainingTest), ...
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
        [results.Incomplete].',[results.Duration].','VariableNames',{'Test','Passed','Failed','Incomplete','Seconds'});
    writetable(testTable,shared_rl.save_run("path",artifact,'tests.csv'));
    shared_rl.save_run("mat",artifact,'tests.mat',struct('results',results));
    assert(all([results.Passed]) && ~any([results.Incomplete]),'SharedRL:Preflight','Targeted checks failed.');
    % Both arms clone the complete same state, including Adam moments and step.
    for arm=1:2
        guard(); state=base; stream=RandStream('mt19937ar','Seed',p.sampling_seed);
        idsLog=zeros(p.additional_updates_per_arm,p.batch_size); initialRng=stream.State;
        for step=1:p.additional_updates_per_arm
            guard(); ids=shared_rl.startup_sampling("sample",index,p.arms(arm),stream);
            [state,losses(step,arm)]=shared_rl.learner("warmstart",state,items(ids));
            idsLog(step,:)=ids; report.additional_updates(arm)=step;
            if mod(step,50)==0
                fprintf('STARTUP_BC arm=%s additional=%d total=%d loss=%.8g wall=%.1f\n', ...
                    p.arms(arm),step,state.warmstart_updates,losses(step,arm),toc(watch));
            end
        end
        unchanged={'q1','q2','target_q1','target_q2','q1m','q1v','q2m','q2v', ...
            'critic_updates','critic_preheat_updates','actor_updates','cfg','rng'};
        for k=1:numel(unchanged)
            f=unchanged{k}; assert(isequaln(base.(f),state.(f)),'SharedRL:CriticMutation','Frozen state changed: %s',f);
        end
        assert(state.warmstart_updates==800 && state.actor_optimizer_steps==800, ...
            'SharedRL:Budget','Unexpected optimizer counts.');
        policies{arm}=shared_rl.policy("create",state); states{arm}=state; sampledIds{arm}=idsLog;
        shared_rl.save_run("mat",artifact,char(lower(p.arms(arm))+"_state.mat"), ...
            struct('state',state,'policy',policies{arm},'declaration',p,'source_sha256',p.source_sha256, ...
            'sampling_initial_rng',initialRng,'sampling_final_rng',stream.State,'sample_indices',idsLog, ...
            'loss',losses(:,arm),'ledger',report));
    end
    report.policy_ids=cellfun(@(q)q.identity,policies);
    % Freeze both predetermined final policies before any new trajectory.
    for e=1:4
        sourceItems=items(index.episode==e);
        for arm=0:2
            q=baselinePolicy; label="SOURCE_400";
            if arm>0, q=policies{arm}; label=p.arms(arm); end
            [row,detail]=fitActions(sourceItems,q,"SEALED_TRAIN",e,label,p.acceptance);
            addFit(row,detail);
        end
    end
    for k=1:numel(p.cases)
        guard(); spec=p.cases(k); candidate=policies{2};
        if spec.policy_stage=="UNIFORM", candidate=policies{1}; end
        assert(report.attempts<p.max_trajectories && ...
            report.reserved_simulation_seconds+spec.duration<=p.max_simulation_seconds, ...
            'SharedRL:Budget','Trajectory budget exhausted.');
        [ctx,scene,source]=shared_rl.scenario(spec.mode,candidate,spec);
        scene.wallLimit=min(p.episode_wall_seconds,limit-toc(watch)-90);
        shared_rl.save_run("mat",artifact,char(spec.id+"_configuration.mat"), ...
            struct('context',ctx,'scenario',scene,'source',source));
        report.attempts=report.attempts+1;
        report.reserved_simulation_seconds=report.reserved_simulation_seconds+spec.duration;
        fprintf('STARTUP_CASE_START id=%s attempt=%d role=%s\n',spec.id,report.attempts,spec.role);
        model=shared_rl.save_run("path",artifact,char(spec.id+".slx"));
        record=shared_rl.collect(ctx,scene,model);
        shared_rl.save_run("mat",artifact,char(spec.id+"_raw.mat"),struct('record',record));
        runs{end+1}=record; contexts{end+1}=ctx; %#ok<AGROW>
        report.actual_simulation_seconds=report.actual_simulation_seconds+record.logs.truth.t(end);
        audit=auditRun(record,ctx); audits{end+1}=audit; %#ok<AGROW>
        shared_rl.save_run("text",artifact,char(spec.id+"_audit.json"),jsonencode(audit,'PrettyPrint',true));
        assert(audit.passed,'SharedRL:Audit','Physical/interface audit failed.');
        assert(~record.wall_timeout && record.end_reason~="WALL_LIMIT",'SharedRL:Budget','Trajectory wall limit reached.');
        if spec.policy_stage=="MPC_ONLY"
            assert(record.end_reason=="PATH_END" && audit.fallback_samples==0 && audit.fault_samples==0, ...
                'SharedRL:Teacher','Teacher must complete without fallback or fault.');
            sourceLabel="NEW_TRAIN_ANALYSIS_ONLY";
            if spec.role=="EVALUATION", sourceLabel="DEVELOPMENT_EVALUATION"; end
            for arm=0:2
                q=baselinePolicy; label="SOURCE_400";
                if arm>0, q=policies{arm}; label=p.arms(arm); end
                [row,detail]=fitActions(record.transitions,q,sourceLabel,spec.initial_index,label,p.acceptance);
                addFit(row,detail);
            end
        end
        fprintf('STARTUP_CASE_END id=%s reason=%s first10_rmse=%.7f after15_rmse=%.7f wall=%.3f\n', ...
            spec.id,record.end_reason,audit.metrics.first10_ey_rmse_m,audit.metrics.after15_ey_rmse_m,record.wall_seconds);
    end
    rows=cellfun(@(a)a.metrics,audits,'UniformOutput',false); metrics=struct2table([rows{:}]);
    comparison=compareArms(metrics,p.acceptance);
    report.closed_loop_acceptance=comparison;
    for arm=1:2
        f=fitRows(string({fitRows.arm})==p.arms(arm));
        report.action_fit_passed(arm)=all([f.passed]);
        selectedRows=comparison(string({comparison.arm})==p.arms(arm));
        report.closed_loop_passed(arm)=all([selectedRows.passed]);
    end
    report.accepted=report.action_fit_passed(2) && report.closed_loop_passed(2);
    writetable(struct2table(comparison),shared_rl.save_run("path",artifact,'comparison.csv'));
    report.protected_after=protected(report.protected_before,root);
    report.source_unchanged=all(arrayfun(@(a)shared_rl.save_run("hash",a.path)==a.sha256,report.source_manifest));
    assert(report.source_unchanged,'SharedRL:SourceMutation','Source changed during the fixed run.');
    guard(); plotComparison(runs,contexts,artifact);
    report.status="FIXED_COMPARISON_COMPLETED"; report.passed=true;
catch exception
    report.exception=string(getReport(exception,'extended','hyperlinks','off'));
    report.status="STOPPED_WITH_EVIDENCE"; fprintf(2,'%s\n',report.exception);
end
report.completed_rollouts=numel(runs); report.session_wall_seconds=toc(watch);
report.total_additional_updates=sum(report.additional_updates);
if ~isempty(audits)
    rows=cellfun(@(a)a.metrics,audits,'UniformOutput',false);
    writetable(struct2table([rows{:}]),shared_rl.save_run("path",artifact,'metrics.csv'));
end
if ~isempty(fitRows), writetable(struct2table(fitRows),shared_rl.save_run("path",artifact,'action_fit.csv')); end
shared_rl.save_run("mat",artifact,'analysis.mat',struct('fit_details',{fitDetails},'sample_indices',{sampledIds}, ...
    'losses',losses,'states',{states},'report',report));
shared_rl.save_run("mat",artifact,'report.mat',struct('report',report));
shared_rl.save_run("text",artifact,'report.json',jsonencode(report,'PrettyPrint',true));
shared_rl.save_run("text",artifact,'README.md',sprintf([ ...
    '# 教师预训练起步修复：固定均匀采样对照\n\n' ...
    '状态：%s；执行完整：%d；均衡方案验收：%d。conclusion_allowed=false。\n\n' ...
    '同一400步检查点及Adam状态，各追加400步；Critic与TD Actor更新均为0。\n' ...
    '新轨迹只用于固定分析；不进入梯度，不选择检查点，不覆盖默认Actor。\n' ...
    '已尝试轨迹%d/24；实际Plant %.3f秒；新增BC更新%d/800。\n' ...
    '完整阈值见declaration.json，分工况对照见comparison.csv，教师动作拟合见action_fit.csv。\n'], ...
    report.status,report.passed,report.accepted,report.attempts,report.actual_simulation_seconds,report.total_additional_updates));
fprintf('STARTUP_REPAIR_RESULT directory=%s completed=%d accepted=%d updates=%d trajectories=%d\n', ...
    artifact.directory,report.passed,report.accepted,report.total_additional_updates,report.attempts);
diary('off');
shared_rl.save_run("seal",artifact);
    function guard()
        assert(toc(watch)<limit-90,'SharedRL:Budget','Session deadline reached; preserve evidence.');
    end
    function addFit(row,detail)
        if isempty(fitRows), fitRows=row; else, fitRows(end+1)=row; end
        fitDetails{end+1}=detail;
    end
end

function a=protected(a,root)
for k=1:numel(a)
    raw=replace(string(a(k).path),"\","/"); pieces=split(raw,"/fresh_path_following/");
    assert(numel(pieces)==2,'SharedRL:Source','Unexpected protected path.');
    a(k).path=char(fullfile(root,pieces(2)));
    a(k).actual=shared_rl.save_run("hash",a(k).path);
    a(k).matches_expected=string(a(k).actual)==string(a(k).expected);
end
assert(all([a.matches_expected]),'SharedRL:Protected','Protected object changed.');
end

function manifest=snapshot(root,artifact)
files=dir(fullfile(root,'src','+shared_rl','*.m'));
extra=["run_shared_rl_startup_repair.m","tests/shared_rl_redesign/sharedRlStartupRepairTest.m", ...
    "tests/shared_rl_redesign/runApprovedStartupRepairSession.m", ...
    "src/shared_rl_controller_sfun.m","src/shared_rl_fusion_controller_sfun.m"];
for k=1:numel(extra), files=[files;dir(fullfile(root,extra(k)))]; end %#ok<AGROW>
folder=shared_rl.save_run("path",artifact,'source_snapshot'); mkdir(folder);
manifest=struct('path',{},'sha256',{}); analysis=struct('file',{},'messages',{});
for k=1:numel(files)
    file=string(java.io.File(fullfile(files(k).folder,files(k).name)).getCanonicalPath());
    manifest(k)=struct('path',file,'sha256',shared_rl.save_run("hash",file)); %#ok<AGROW>
    analysis(k)=struct('file',file,'messages',checkcode(file,'-id')); %#ok<AGROW>
    copyfile(file,shared_rl.save_run("path",artifact,fullfile('source_snapshot',sprintf('%02d_%s',k,files(k).name))));
end
shared_rl.save_run("mat",artifact,'static_analysis.mat',struct('analysis',analysis));
end

function [row,detail]=fitActions(items,policy,source,initial,arm,threshold)
% Teacher-history conditional inference only; no replay relabelling or learning.
obs=cellfun(@(x)x.obs,items,'UniformOutput',false);
h=cellfun(@(o)o.history,obs,'UniformOutput',false);
m=cellfun(@(o)o.mask(:),obs,'UniformOutput',false);
p=cellfun(@(o)o.preview,obs,'UniformOutput',false);
previous=cellfun(@(o)double(o.previous),obs);
o=struct('history',cat(3,h{:}),'mask',cat(2,m{:}),'preview',cat(2,p{:}),'previous',single(previous));
output=shared_rl.policy("evaluate",policy,o);
teacher=cellfun(@(x)x.applied_command,items)-previous;
predicted=double(output.effective)*policy.cfg.step;
tick=cellfun(@(x)x.tick,items); errorDeg=rad2deg(predicted-teacher);
first=tick==0; early=tick<10; late=tick>=60;
assert(sum(first)==1 && sum(early)==10 && any(late),'SharedRL:Analysis','Incomplete teacher observation segments.');
row=struct('source',source,'initial_index',initial,'arm',arm,'policy_id',policy.identity, ...
    'samples',numel(items),'first_teacher_deg',rad2deg(teacher(first)), ...
    'first_actor_deg',rad2deg(predicted(first)),'first_sign_correct',predicted(first)*teacher(first)>0, ...
    'first_error_deg',abs(errorDeg(first)),'early_rmse_deg',sqrt(mean(errorDeg(early).^2)), ...
    'late_rmse_deg',sqrt(mean(errorDeg(late).^2)),'all_rmse_deg',sqrt(mean(errorDeg.^2)),'passed',false);
row.passed=row.first_sign_correct && row.first_error_deg<=threshold.first_action_error_deg && ...
    row.early_rmse_deg<=threshold.early_action_rmse_deg && row.late_rmse_deg<=threshold.late_action_rmse_deg;
detail=struct('row',row,'tick',tick,'teacher_delta_deg',rad2deg(teacher), ...
    'actor_delta_deg',rad2deg(predicted),'error_deg',errorDeg);
end

function rows=compareArms(metrics,threshold)
rows=struct([]);
for k=1:8
    pair=metrics(metrics.initial_index==k,:); teacher=pair(pair.policy_stage=="MPC_ONLY",:);
    for arm=["UNIFORM","BALANCED"]
        a=pair(pair.policy_stage==arm,:);
        row=struct('initial_index',k,'role',a.role,'arm',arm,'path_completed',a.path_completed, ...
            'duration_s',a.duration_s,'first10_ey_rmse_m',a.first10_ey_rmse_m, ...
            'teacher_first10_ey_rmse_m',teacher.first10_ey_rmse_m, ...
            'first10_limit_m',threshold.first10_teacher_factor*teacher.first10_ey_rmse_m+threshold.first10_teacher_margin_m, ...
            'after15_ey_rmse_m',a.after15_ey_rmse_m,'fault_samples',a.fault_samples, ...
            'first10_passed',false,'after15_passed',false,'passed',false);
        row.first10_passed=isfinite(row.first10_ey_rmse_m) && row.first10_ey_rmse_m<=row.first10_limit_m;
        row.after15_passed=isfinite(row.after15_ey_rmse_m) && row.after15_ey_rmse_m<=threshold.after15_ey_rmse_m;
        row.passed=row.path_completed && row.fault_samples==0 && row.first10_passed && row.after15_passed;
        if isempty(rows), rows=row; else, rows(end+1)=row; end %#ok<AGROW>
    end
end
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
    a.plant_valid && a.command_peak_rad<=cfg.command_max+1e-9 && a.command_step_peak_rad<=bound+1e-9 && ...
    a.actual_angle_peak_rad<=r.scenario.plant.deltaMax+1e-6 && ...
    a.actual_rate_peak_rad_s<=r.scenario.plant.deltaRateMax+1e-6 && a.fault_samples==0;
physical=interp1(tt,truth,t,'linear'); lever=c.reference.controlPointX-r.scenario.plant.lr;
y=physical(:,2)+lever*sin(physical(:,3)); heading=atan2(sin(physical(:,3)),cos(physical(:,3)));
rate=physical(:,8); after=d(:,3)>=15;
row=struct('initial_index',c.pilot_case.initial_index,'first10_ey_rmse_m',NaN, ...
    'case_id',r.scenario.episode_id,'role',r.role,'policy_stage',c.pilot_case.policy_stage, ...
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
if t(end)>=10-1e-9
    early=t<=10+1e-9; row.first10_ey_rmse_m=sqrt(mean(y(early).^2));
end
a.metrics=row;
end


function plotComparison(runs,contexts,artifact)
labels={'Teacher MPC','Uniform BC','Startup-balanced BC'};
colors=[.25,.25,.25;.12,.42,.78;.9,.38,.08];
for early=[false,true]
    f=figure('Visible','off','Position',[40,40,1400,1350],'Color','w');
    cleanup=onCleanup(@()close(f)); %#ok<NASGU>
    tiles=tiledlayout(f,4,2,'TileSpacing','compact','Padding','compact');
    for pair=1:8
        ax=nexttile(tiles); hold(ax,'on'); grid(ax,'on');
        for j=1:3
            idx=(pair-1)*3+j; r=runs{idx}; c=contexts{idx}; t=r.logs.applied.t;
            physical=interp1(r.logs.truth.t,r.logs.truth.values,t,'linear');
            lever=c.reference.controlPointX-r.scenario.plant.lr;
            y=physical(:,2)+lever*sin(physical(:,3)); mask=true(size(t));
            if early, mask=t<=10+1e-9; end
            label=labels{j}; if r.end_reason~="PATH_END", label=[label ' (incomplete)']; end
            plot(ax,t(mask),y(mask),'Color',colors(j,:),'LineWidth',1.4,'DisplayName',label);
        end
        yline(ax,0,'k:','HandleVisibility','off'); xlabel(ax,'Time / s'); ylabel(ax,'Lateral error / m');
        s=runs{(pair-1)*3+1}.scenario;
        title(ax,sprintf('e_y=%+.2f m, heading=%+.1f deg (%s)',s.initial_ey,rad2deg(s.initial_epsi),s.role));
        legend(ax,'Location','best','FontSize',8);
    end
    suffix='full'; window='Full recorded trajectories';
    if early, suffix='first10'; window='First 10 seconds'; end
    title(tiles,{['Fixed BC sampling comparison: ' window], ...
        'Same 400-step source + 400 updates per arm; zero Critic updates; exploratory only'});
    exportgraphics(f,shared_rl.save_run("path",artifact,['lateral_comparison_' suffix '.png']),'Resolution',130);
    exportgraphics(f,shared_rl.save_run("path",artifact,['lateral_comparison_' suffix '.pdf']),'ContentType','vector');
    clear cleanup;
end
end
