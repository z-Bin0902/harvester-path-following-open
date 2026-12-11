function report=run_restored_shared_rl_baseline(declaration,recoveryDirectory)
% Approved frozen original-Actor regression. No training or extra rollouts.
if nargin==0,report=restored_shared_rl_baseline_protocol();return;end
p=restored_shared_rl_baseline_protocol(declaration);
if nargin<2,recoveryDirectory="";end
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
resultRoot=fullfile(root,'results','restored_shared_rl_baseline');
window=jsondecode(fileread(fullfile(resultRoot,'execution_window.json')));
assert(window.max_wall_seconds==p.max_wall_seconds && nowUnix()<window.deadline_unix);
assert(isfolder(window.preparation_directory));
before=jsondecode(fileread(fullfile(window.preparation_directory,'before_hashes.json')));
allowed=["src/rl_td3_scenario_runner.m","src/fusion_shared_rl_scenario_runner.m"];
for j=1:numel(before)
    if ~ismember(string(before(j).path),allowed)
        assert(hash(fullfile(root,before(j).path))==string(before(j).sha256), ...
            'PFCS:RestoredRL:ProtectedSource','Protected source changed before execution: %s',before(j).path);
    end
end
assert(hash(fullfile(root,p.policy_source))==p.policy_sha256);
assert(hash(fullfile(root,p.matrix_source))==p.matrix_sha256);
assert(hash(fullfile(root,p.fusion_source))==p.fusion_sha256);
policyDirectory=fileparts(fullfile(root,p.policy_source));
policySeal=pfcs_result_lifecycle('inspect',fileparts(policyDirectory),policyDirectory);
assert(policySeal.state=="SEALED" && policySeal.manifest_verified && ~policySeal.writer_lock_present);
z=load(fullfile(root,p.policy_source),'state'); frozen=z.state;
assert(frozen.actor_step==30);
policy=struct('schema_version',"PFCS_RL_TD3_PREVIEW_POLICY_V1",'actor',frozen.actor, ...
    'cfg',frozen.cfg,'UseExplorationPolicy',false);
z=load(fullfile(root,p.matrix_source),'report');scenes=z.report.declaration.scenarios;
assert(numel(scenes)==12);
durations=cellfun(@(d)d.row.requested_duration_s,scenes);
assert(all(durations<=p.max_single_plant_seconds) && 4*sum(durations)<=p.max_requested_plant_seconds);
for j=1:12
    a=scenes{j}.row;
    assert(a.scenario_order==j && a.speed_mps==p.speeds(mod(j-1,3)+1) && ...
        a.load_id=="empty" && a.sensor_profile_id=="SENS-IDEAL-SYNC" && ...
        a.random_seed==p.seed && a.rho_calpha==p.rho_calpha && ...
        a.initial_ey_m==p.initial.ey && a.initial_epsi_rad==p.initial.ePsi);
end
files=[string({before.path}).'; ...
    "run_restored_shared_rl_baseline.m";"src/restored_shared_rl_baseline_protocol.m"; ...
    "src/restored_shared_rl_controller_sfun.m";"src/restored_shared_rl_baseline_analysis.m"; ...
    "tests/shared_rl_redesign/restoredSharedRlBaselineTest.m"; ...
    "tests/shared_rl_redesign/runApprovedRestoredBaselineSession.m"];
protected=hashes(root,files);
% A preflight-only failed launch may be corrected within the same window.
% Any previously consumed trajectory requires an explicit new user decision.
prior=dir(fullfile(resultRoot,'check_*','attempt_*.mat'));
priorAttempts=0;priorRequested=0;
if strlength(string(recoveryDirectory))>0
    assert(endsWith(string(recoveryDirectory),"check_20261020_063150_486"));
    info=pfcs_result_lifecycle('inspect',fileparts(recoveryDirectory),recoveryDirectory);
    assert(info.state=="SEALED" && info.manifest_verified && ~info.writer_lock_present);
    priorReport=load(fullfile(recoveryDirectory,'report.mat'),'report');
    assert(numel(prior)==1 && priorReport.report.trajectories==1 && ...
        priorReport.report.recorded_trajectories==0 && ...
        isempty(dir(fullfile(recoveryDirectory,'raw_*.mat'))) && ...
        contains(priorReport.report.failure,"struct2array"), ...
        'PFCS:RestoredRL:Recovery','Only the recorded pre-Plant dependency failure can be resumed.');
    priorAttempts=1;priorRequested=priorReport.report.requested_plant_seconds;
else
    assert(isempty(prior),'PFCS:RestoredRL:NoRetry','This package has already consumed trajectories.');
end
g=shared_rl.save_run('create',resultRoot,p); cleanup=onCleanup(@()shared_rl.save_run('release',g));
fprintf('RESTORED_BASELINE_DIRECTORY=%s\n',g.directory);
put(g,'declaration.mat',struct('protocol',p,'window',window,'scenarios',{scenes}, ...
    'protected',protected,'before',before,'frozen_actor_step',frozen.actor_step));
if priorAttempts>0
    put(g,'startup_recovery.mat',struct('source',string(recoveryDirectory), ...
        'charged_attempts',priorAttempts,'charged_requested_seconds',priorRequested, ...
        'actual_plant_seconds',0,'reason',"Unused default configuration failed before Plant. Preserve failed attempt in the same caps; no physical trajectory is repeated."));
end
for j=1:2
    [~,name,ext]=fileparts(allowed(j));
    copyfile(fullfile(window.preparation_directory,name+ext), ...
        shared_rl.save_run('path',g,"before_"+name+ext));
end
for j=1:numel(files)
    if endsWith(files(j),'.m')
        name="source_"+replace(files(j),["/","+"],"_");
        copyfile(fullfile(root,files(j)),shared_rl.save_run('path',g,name));
    end
end
rows=table(); pairs=table(); curves=cell(12,4); proofs=cell(12,4); originals=cell(12,1);
attempts=priorAttempts; requested=priorRequested; actual=0; baselinePassed=false; failure="";
testSummary=table(); budgetStop=false;
try
    suite=[matlab.unittest.TestSuite.fromFile(fullfile(root,'tests','shared_rl_redesign','restoredSharedRlBaselineTest.m')), ...
        matlab.unittest.TestSuite.fromFile(fullfile(root,'tests','fusionSharedRlInterfaceTest.m'))];
    results=run(suite);
    testSummary=table(string({results.Name}).',[results.Passed].',[results.Failed].', ...
        'VariableNames',{'name','passed','failed'});
    put(g,'preflight.mat',struct('results',results,'summary',testSummary));
    assert(all([results.Passed]),'PFCS:RestoredRL:Preflight','No trajectory starts after a failed preflight.');
    for stage=1:2
        if stage==1,arms=1:2;else,arms=3:4;end
        if stage==2 && ~baselinePassed
            fprintf('FUSION_SKIPPED: first 24 did not pass baseline preservation.\n');break;
        end
        for n=1:12
            d=scenes{n}; a=d.row; pairRuns=cell(1,2);
            for arm=arms
                remaining=window.deadline_unix-nowUnix()-p.audit_reserve_s;
                if remaining<=30 || attempts>=p.max_trajectories || ...
                        requested+a.requested_duration_s>p.max_requested_plant_seconds
                    budgetStop=true;break;
                end
                wallLimit=floor(min(p.max_single_wall_seconds,remaining)*1000)/1000;
                attempts=attempts+1; requested=requested+a.requested_duration_s;
                put(g,sprintf('attempt_%02d_%d.mat',n,arm), ...
                    struct('attempt',attempts,'scenario',a,'controller',p.controllers(arm), ...
                    'start_unix',nowUnix(),'wall_limit_s',wallLimit,'requested_total_s',requested));
                fprintf('START %d/48 case=%d path=%s speed=%.2f controller=%s\n', ...
                    attempts,n,a.path_id,a.speed_mps,p.controllers(arm));
                watch=tic;
                model=shared_rl.save_run('path',g,sprintf('restored_case_%02d_arm_%d.slx',n,arm));
                outer=timer('ExecutionMode','singleShot','StartDelay',wallLimit,'TimerFcn',@stopOwned);
                start(outer); outerCleanup=onCleanup(@()closeTimer(outer));
                if arm<=2
                    ctx=struct('plant_solver',"ode15s",'wall_clock_limit_s',wallLimit, ...
                        'controller_interface',"ORIGINAL",'model_file',string(model), ...
                        'study_purpose',"ORIGINAL_ACTOR_SHARED_BASELINE_RESTORATION", ...
                        'policy_artifact',struct('role',"FROZEN_ORIGINAL_ACTOR_30_STEPS", ...
                        'run_id',"small_joint_20260914_212745_527",'directory',string(policyDirectory), ...
                        'lifecycle_state',policySeal.state,'integrity_status',policySeal.integrity_status, ...
                        'content_tree_sha256',policySeal.content_tree_sha256));
                    if arm==2,ctx.controller_interface="RESTORED_SHARED";end
                    r=rl_td3_scenario_runner(d.path,a.speed_mps,a.load_id,a.sensor_profile_id, ...
                        a.random_seed,p.initial,a.requested_duration_s,policy,struct('rhoCalpha',a.rho_calpha),ctx);
                    if arm==1,originals{n}=r;end
                    pairRuns{arm}=r;
                    raw=r;
                else
                    variant="FUSION";if arm==4,variant="MPC_ONLY_ABLATION";end
                    [c,v,source]=fusion_shared_rl_scenario_runner('matrix_configuration',d,variant,wallLimit);
                    put(g,sprintf('configuration_%02d_%d.mat',n,arm),struct('c',c,'v',v,'source',source));
                    raw=fusion_shared_rl_scenario_runner('simulate_matrix',c,v,model);
                    r=restored_shared_rl_baseline_analysis('bridge',raw,originals{n});
                end
                elapsed=toc(watch); clear outerCleanup;
                actual=actual+r.termination.simulation_final_time_s;
                put(g,sprintf('raw_%02d_%d.mat',n,arm),struct('raw',raw,'run',r,'wall_seconds',elapsed,'scenario',a));
                assert(elapsed<=wallLimit && actual<=p.max_actual_plant_seconds, ...
                    'PFCS:RestoredRL:Budget','A hard runtime budget was reached.');
                assert(r.meta.truth_isolation_wiring_verified && ~r.meta.training_exploration);
                if arm<=2
                    assert(max(abs(r.logs.truth.values(1,:)-originals{n}.logs.truth.values(1,:)))<=1e-10);
                    assert(isequaln(r.path,d.path) && r.meta.plant_solver=="ode15s");
                end
                proof=restored_shared_rl_baseline_analysis('replay',r,policy,p); proofs{n,arm}=proof;
                [row,m,s]=restored_shared_rl_baseline_analysis('metrics',r,d,p.controllers(arm),elapsed);
                rows=[rows;row];curves{n,arm}=s; %#ok<AGROW>
                put(g,sprintf('analysis_%02d_%d.mat',n,arm),struct('row',row,'metrics',m,'series',s,'proof',proof));
                fprintf('DONE %d/48 operational=%d outcome=%s rmse=%.9f first10=%.9f alpha=%.4f wall=%.2f\n', ...
                    attempts,row.operational_pass,row.outcome,row.full_rmse_m,row.first10_rmse_m,row.alpha_mean,elapsed);
            end
            if budgetStop,break;end
            if stage==1
                q=restored_shared_rl_baseline_analysis('pair',rows(rows.scenario_order==n,:),pairRuns{1},pairRuns{2},p);
                pairs=[pairs;q]; %#ok<AGROW>
                put(g,sprintf('pair_%02d.mat',n),struct('comparison',q));
                fprintf('PAIR %d preservation=%d command_difference_deg=%.12g\n',n,q.preservation_pass,q.command_difference_deg);
            end
        end
        if budgetStop,break;end
        if stage==1
            baselinePassed=height(pairs)==12 && all(pairs.preservation_pass);
            put(g,'baseline_gate.mat',struct('pairs',pairs,'passed',baselinePassed,'attempts',attempts));
            fprintf('BASELINE_GATE passed=%d trajectories=%d\n',baselinePassed,attempts);
        end
    end
catch err
    failure=string(getReport(err,'extended','hyperlinks','off'));
    put(g,'failure.mat',struct('exception',failure,'attempts',attempts,'requested_seconds',requested,'actual_seconds',actual));
    fprintf(2,'RESTORED_BASELINE_STOPPED: %s\n',failure);
end
% Finish using the existing records only. This section never starts a trial.
after=hashes(root,files); sourceUnchanged=isequaln(protected,after);
policyUnchanged=isequaln(policy.actor.Learnables,frozen.actor.Learnables) && ...
    isequaln(policy.actor.State,frozen.actor.State) && isequaln(policy.cfg,frozen.cfg) && ...
    hash(fullfile(root,p.policy_source))==p.policy_sha256;
put(g,'integrity.mat',struct('before',protected,'after',after,'source_unchanged',sourceUnchanged, ...
    'policy_unchanged',policyUnchanged,'actor_step',frozen.actor_step));
if ~isempty(rows),writetable(rows,shared_rl.save_run('path',g,'tracking_metrics.csv'));end
if ~isempty(pairs),writetable(pairs,shared_rl.save_run('path',g,'baseline_comparison.csv'));end
if ~isempty(testSummary),writetable(testSummary,shared_rl.save_run('path',g,'preflight.csv'));end
put(g,'comparison_data.mat',struct('rows',rows,'pairs',pairs,'curves',{curves},'proofs',{proofs}));
figures=strings(0,1);
if height(pairs)==12 && nowUnix()<window.deadline_unix-60
    figures=restored_shared_rl_baseline_analysis('plots',g,curves,p.controllers,scenes);
end
fusionCount=0; zeroCount=0; participation=0;
if ~isempty(rows)
    fusionCount=sum(rows.controller=="SHARED_FUSION" & rows.operational_pass);
    zeroCount=sum(rows.controller=="FUSION_ALPHA_ZERO" & rows.operational_pass);
    participation=sum(rows.controller=="SHARED_FUSION" & rows.rl_participation_verified);
end
report=struct('protocol',p,'directory',string(g.directory),'window',window,'tests',testSummary, ...
    'trajectories',attempts,'recorded_trajectories',height(rows),'requested_plant_seconds',requested, ...
    'prior_preplant_failed_attempts',priorAttempts, ...
    'actual_plant_seconds',actual,'training_updates',0,'actor_updates',0,'critic_updates',0,'arbiter_updates',0, ...
    'baseline_passed',baselinePassed,'baseline_comparison',pairs,'metrics',rows, ...
    'fusion_operational_cases',fusionCount,'alpha_zero_operational_cases',zeroCount, ...
    'fusion_effective_participation_cases',participation, ...
    'source_unchanged',sourceUnchanged,'policy_unchanged',policyUnchanged,'figures',figures, ...
    'budget_stop',budgetStop,'failure',failure,'conclusion_allowed',false, ...
    'passed',strlength(failure)==0 && sourceUnchanged && policyUnchanged && ~budgetStop && ...
        ((attempts==24 && ~baselinePassed) || attempts==48), ...
    'accepted',baselinePassed && fusionCount==12 && zeroCount==12 && sourceUnchanged && policyUnchanged && ...
        strlength(failure)==0 && ~budgetStop, ...
    'elapsed_since_first_launch_s',nowUnix()-window.start_unix);
put(g,'report.mat',struct('report',report));
shared_rl.save_run('text',g,'report.json',jsonencode(report,'PrettyPrint',true));
shared_rl.save_run('text',g,'README.md',sprintf(['# 原 Actor 共享基线恢复回归\n\n' ...
    '探索性同环境回归，不是正式实验，conclusion_allowed=false。原 Actor 权重、观测、动作映射与 Critic 保持；所有学习更新为零。\n\n' ...
    '轨迹 %d/48；原入口与共享单独入口保持验收=%d；融合无故障完整工况=%d/12；融合零权重对照=%d/12；真实 RL 修正参与=%d/12。\n\n' ...
    '流程验收=%d；整体恢复验收=%d。未通过前24条不得运行融合；不追加训练、重试或调参。\n\n' ...
    '融合零权重对照属于融合控制器自身的 MPC 消融，不是独立 MHE-MPC。通过恢复验收不证明融合性能优于 MPC。\n\n' ...
    'requested Plant=%.9f s; actual Plant=%.9f s; first-launch elapsed=%.3f s。逐工况/接口回放及来源见 CSV/MAT/JSON。\n'], ...
    attempts,baselinePassed,fusionCount,zeroCount,participation,report.passed,report.accepted,requested,actual,report.elapsed_since_first_launch_s));
seal=shared_rl.save_run('seal',g);
fprintf('RESTORED_BASELINE_COMPLETE passed=%d accepted=%d trajectories=%d elapsed=%.3f sealed=%s\n', ...
    report.passed,report.accepted,attempts,nowUnix()-window.start_unix,seal.state);
end

function put(g,name,data)
target=shared_rl.save_run('path',g,name);save(target,'-struct','data','-v7.3');
end
function value=hash(path)
value=shared_rl.save_run('hash',path);
end
function t=hashes(root,files)
digest=strings(size(files));
for k=1:numel(files),digest(k)=hash(fullfile(root,files(k)));end
t=table(files,digest,'VariableNames',{'path','sha256'});
end
function t=nowUnix()
t=posixtime(datetime('now','TimeZone','UTC'));
end
function stopOwned(~,~)
models=find_system('SearchDepth',0,'Type','block_diagram');
for j=1:numel(models)
    if startsWith(string(models{j}),"restored_case_")
        try,set_param(models{j},'SimulationCommand','stop');catch,end
    end
end
end
function closeTimer(t)
if isvalid(t),stop(t);delete(t);end
end
