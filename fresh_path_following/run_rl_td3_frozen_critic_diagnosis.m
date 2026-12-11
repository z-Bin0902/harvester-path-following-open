function varargout=run_rl_td3_frozen_critic_diagnosis(action,varargin)
%RUN_RL_TD3_FROZEN_CRITIC_DIAGNOSIS Offline BC value evaluation; no rollout.
% Default is a static source guard. Only explicit "run" performs fitting.
if nargin==0,action="code_guard";end
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
switch string(action)
    case "context"
        [varargout{1:nargout}]=causalContext(varargin{:});
    case "code_guard"
        varargout={codeGuard(root)};
    case "run"
        varargout={runExperiment(root)};
    otherwise
        error('PFCS:FrozenCritic:Operation','Unknown diagnostic operation.');
end
end

function report=runExperiment(root)
codeProof=codeGuard(root);
source=fullfile(root,'results','rl_td3_preview_training','pair_calibration_20260914_170227_415');
sourceFiles=["declaration.mat","calibrated_state.mat","training_data.mat",compose("raw_%03d.mat",1:12)];
sourceHashes=fingerprints(source,sourceFiles);
z=load(fullfile(source,'calibrated_state.mat'),'state'); sourceState=z.state;
z=load(fullfile(source,'declaration.mat'),'plan','cfg'); plan=z.plan;
assert(isequaln(z.cfg,sourceState.cfg) && sourceState.actor_step==0 && ...
    sourceState.cfg.learn.batch_size==128 && sourceState.cfg.learn.critic_rate==3e-4 && ...
    sourceState.cfg.learn.gamma==.99 && sourceState.cfg.learn.hidden_units==64);
trainPlan=plan(plan.role=="TRAIN",:);
assert(isequal(trainPlan.trajectory_id,(1:12).') && height(plan)==18);
z=load(fullfile(source,'training_data.mat'),'data','scales');
assert(isequaln(z.data,sourceState.pair_calibration_optimizer.training_data));
[training,admission]=assembleData(source,trainPlan,z.data,sourceState);
scales=rl_td3_preview_learner('pair_calibration_scales',training);
assert(isequaln(scales,z.scales));
identity=struct('source_directory',string(source),'source_hashes',sourceHashes, ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'actor_policy',"FROZEN_SOURCE_BC",'actor_updates',0,'new_simulations',0, ...
    'critic_steps_each_arm',3000,'critic_rate',3e-4,'batch_size',128, ...
    'target_noise',0,'target_delay',2,'distance_scale_m',50, ...
    'loss_weights',[1,1,1],'seed',2026092601,'audit_steps',[1,2,300,1500,3000], ...
    'max_global_rmse_ratio',.95,'max_trajectory_rmse_ratio',1.05, ...
    'max_near_end_rmse_ratio',1.05,'near_end_distance_m',10,'ranking_tolerance',1e-4, ...
    'initial_output_tolerance',1e-6,'numerical_tolerance',1e-4, ...
    'validation_usage',"DIAGNOSTIC_ONLY_ALREADY_USED_FOR_DESIGN_NO_SELECTION", ...
    'checkpoint_rule',"BOTH_FINAL_3000_SAVED_BEFORE_VALIDATION_READ", ...
    'stop_rule',"NO_BUDGET_EXTENSION_NO_THRESHOLD_CHANGE_NO_AUTOMATIC_RETRY");
resultRoot=fullfile(root,'results','rl_td3_preview_training');
directory=fullfile(resultRoot,char("frozen_critic_context_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
originalRng=rng; restoreRng=onCleanup(@()rng(originalRng)); %#ok<NASGU>
files=["src/rl_td3_preview_learner.m","src/rl_td3_preview_transitions.m", ...
    "src/rl_td3_preview_observation.m","src/rl_td3_observation.m", ...
    "src/rl_td3_preview_reward.m","src/rl_td3_preview_config.m", ...
    "run_rl_td3_local_action_diagnosis.m","run_rl_td3_frozen_critic_diagnosis.m", ...
    "audit_rl_td3_frozen_critic.m","tests/rlTd3FrozenCriticTest.m"];
runtimeHashes=fingerprints(root,files);
put(g,'declaration.mat',struct('identity',identity,'plan',plan,'code_proof',codeProof, ...
    'runtime_hashes',runtimeHashes,'root',string(root),'cfg',sourceState.cfg));
put(g,'source_state.mat',struct('state',sourceState));
put(g,'training_data.mat',struct('data',training,'admission',admission));
fprintf('FROZEN_CRITIC_DIRECTORY=%s\n',directory);
fprintf('TRAIN_ADMISSION_PASS: trajectories=%d samples=%d progress_error=%.3g\n', ...
    height(admission),size(training.obs,2),max(admission.progress_error_m));
try
    rng(identity.seed,'twister'); n=size(training.obs,2);
    indices=randi(n,3000,128,'uint32'); anchors=randi(n,3000,128,'uint32');
    put(g,'sampling_plan.mat',struct('indices',indices,'anchors',anchors));
    for arm=1:2
        p=rl_td3_preview_learner('frozen_critic_init',sourceState,training,logical(arm==2));
        initial=p; snapshots=cell(1,numel(identity.audit_steps)); records=[];
        put(g,sprintf('arm_%d_initial.mat',arm),struct('probe',p));
        for k=1:3000
            slot=find(identity.audit_steps==k,1);
            if ~isempty(slot),before=p;end
            [p,record]=rl_td3_preview_learner('frozen_critic_step',p,indices(k,:),anchors(k,:));
            if k==1,records=repmat(record,3000,1);end
            records(k)=record;
            if ~isempty(slot)
                check=audit_rl_td3_frozen_critic('step',before,p,record);
                assert(check.pass,'PFCS:FrozenCritic:IndependentStep','Independent step verification failed.');
                snapshots{slot}=struct('before',before,'after',p,'record',record,'check',check);
            end
            if mod(k,300)==0,fprintf('Frozen Critic arm %d: %d/3000, Actor updates=0\n',arm,k);end
        end
        allowed={'critic1','critic2','target_critic1','target_critic2','optimizer','step'};
        assert(isequaln(rmfield(p,allowed),rmfield(initial,allowed)) && p.step==3000);
        put(g,sprintf('arm_%d_final.mat',arm),struct('probe',p,'records',records, ...
            'snapshots',{snapshots},'validation_not_read',true));
    end
    % No validation data or raw validation trajectory has been read above.
    validNames=["validation_data.mat",compose("raw_%03d.mat",13:18)];
    validationHashes=fingerprints(source,validNames);
    z=load(fullfile(source,'validation_data.mat'),'data');
    validationPlan=plan(plan.role=="VALIDATION",:);
    assert(isequal(validationPlan.trajectory_id,(13:18).'));
    [validation,validationAdmission]=assembleData(source,validationPlan,z.data,sourceState);
    put(g,'validation_data.mat',struct('data',validation,'admission',validationAdmission, ...
        'source_hashes',validationHashes,'both_final_checkpoints_saved',true));
    assert(isequaln(sourceHashes,fingerprints(source,sourceFiles)) && ...
        isequaln(validationHashes,fingerprints(source,validNames)) && ...
        isequaln(runtimeHashes,fingerprints(root,files)));
    report=audit_rl_td3_frozen_critic('evaluate',directory);
    report.directory=string(directory); report.policy_replaced=false;
    report.source_and_runtime_unchanged=true; report.conclusion_allowed=false;
    put(g,'report.mat',struct('report',report));
    target=fullfile(directory,'value_metrics.csv');
    pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
    writetable(report.metrics,target);
    pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);
    fprintf('FROZEN_CRITIC_FINISHED acceptance=%d audit=%d Actor=0 simulations=0\n', ...
        report.acceptance_pass,report.independent_audit_completed);
    disp(report.metrics);
catch err
    stopped=struct('status',"STOPPED_WITH_EVIDENCE",'exception',string(getReport(err,'extended','hyperlinks','off')), ...
        'conclusion_allowed',false,'actor_updates',0,'new_simulations',0);
    put(g,'stopped.mat',struct('report',stopped));
    pfcs_result_lifecycle('seal',g.root,g.directory,g.lease);
    rethrow(err);
end
end

function [d,rows]=assembleData(source,plan,d,state)
role=string(plan.role(1)); assert(all(plan.role==role) && string(d.role)==role);
d.next=zeros(12,0,'single'); d.reward=zeros(1,0,'single'); d.done=false(1,0);
d.remaining=zeros(1,0); d.next_remaining=zeros(1,0); rows=table();
for k=1:height(plan)
    item=plan(k,:); z=load(fullfile(source,sprintf('raw_%03d.mat',item.trajectory_id)),'run','declaration');
    assert(isequaln(z.declaration,item) && ~z.run.meta.training_exploration);
    run=z.run;
    clean=struct('path',run.path,'refCfg',run.refCfg, ...
        'termination',struct('logical_reason',run.termination.logical_reason,'logical_time_s',run.termination.logical_time_s), ...
        'logs',struct('controller',run.logs.controller,'sensor',run.logs.sensor, ...
        'applied',run.logs.applied,'policy_trace',run.logs.policy_trace));
    [b,context,proof]=causalContext(clean,state.cfg);
    ix=find(d.trajectory_id==item.trajectory_id);
    assert(numel(ix)==size(b.obs,2) && isequal(d.obs(:,ix),b.obs) && isequal(d.action(ix),b.action));
    returns=rl_td3_preview_learner('complete_returns',b,state.cfg.learn.gamma);
    returnError=max(abs(double(d.returns(ix))-returns));
    assert(returnError<1e-8 && max(abs(d.time(ix)-context.time))<1e-8);
    a=double(extractdata(predict(state.actor,dlarray(b.obs,'CB'))));
    expected=a; expected(1)=min(max(a(1)+item.action_offset,-1),1);
    policyError=max(abs(expected-double(b.action)));
    assert(policyError<5e-6 && sum(d.intervened(ix))==double(item.action_offset~=0));
    d.next=[d.next,b.next]; d.reward=[d.reward,b.reward]; d.done=[d.done,b.done]; %#ok<AGROW>
    d.remaining=[d.remaining,context.remaining]; d.next_remaining=[d.next_remaining,context.next_remaining]; %#ok<AGROW>
    row=table(item.trajectory_id,role,numel(ix),proof.progress_error_m,proof.observation_error,returnError,policyError, ...
        'VariableNames',{'trajectory_id','role','samples','progress_error_m','observation_error','return_error','policy_error'});
    rows=[rows;row]; %#ok<AGROW>
end
assert(size(d.next,2)==size(d.obs,2));
end

function [batch,context,proof]=causalContext(run,cfg)
assert(isequal(sort(fieldnames(run)),sort({'path';'refCfg';'termination';'logs'})) && ...
    isequal(sort(fieldnames(run.logs)),sort({'sensor';'controller';'applied';'policy_trace'})), ...
    'PFCS:FrozenCritic:Whitelist','Context builder accepts only declared causal fields.');
assert(string(run.termination.logical_reason)=="PATH_END_REACHED", ...
    'PFCS:FrozenCritic:Terminal','Only controller-confirmed completed paths are admitted.');
[t,j]=unique(double(run.logs.controller.t(:)),'last'); c=double(run.logs.controller.values(j,:));
valid=c(:,11)>.5 & c(:,5)>.5 & c(:,10)<.5;
ix=find(valid(1:end-1) & t(2:end)<=run.termination.logical_time_s+1e-8 & abs(diff(t)-cfg.Ts)<1e-8).';
next=ix+1; boundary=run.path.totalLength-run.refCfg.tolEdge;
assert(~isempty(ix) && all(valid([ix,next])) && c(next(end),3)>=boundary && ...
    abs(t(next(end))-run.termination.logical_time_s)<1e-8, ...
    'PFCS:FrozenCritic:Terminal','Completion cannot be reconstructed from controller history.');
sensor=alignLog(run.logs.sensor,t); u=alignLog(run.logs.applied,t);
trace=alignLog(run.logs.policy_trace,t); state=[]; previousU=0; previousDelta=0; history=false;
progressError=0; observationError=0;
for k=1:next(end)
    [obs,ref,state,enabled]=rl_td3_preview_observation(sensor(k,:).',run.path,state,run.refCfg,cfg, ...
        previousU,previousDelta,history);
    progressError=max(progressError,abs(ref.sStar-c(k,3)));
    observationError=max(observationError,max(abs(obs(:)-trace(k,1:12).')));
    previousU=u(k); previousDelta=sensor(k,8); history=enabled;
end
assert(progressError<1e-8 && observationError<5e-6, ...
    'PFCS:FrozenCritic:Causality','Logged progress/observation differs from causal Sensor replay.');
batch=rl_td3_preview_transitions(run,cfg,false);
assert(size(batch.obs,2)==numel(ix) && sum(batch.done)==1 && batch.done(end));
context=struct('remaining',max(boundary-c(ix,3).',0), ...
    'next_remaining',max(boundary-c(next,3).',0),'time',t(ix).');
proof=struct('progress_error_m',progressError,'observation_error',observationError, ...
    'truth_used',false,'termination_source',"CONTROLLER_PROGRESS");
end

function v=alignLog(log,t)
[s,j]=unique(double(log.t(:)),'last');
assert(s(1)<=t(1)+1e-10); v=interp1(s,double(log.values(j,:)),t,'previous','extrap');
end

function proof=codeGuard(root)
s=replace(string(fileread(fullfile(root,'src','rl_td3_preview_learner.m'))),sprintf('\r\n'),newline);
s=regexprep(s,'(?m)^    % BEGIN FROZEN CRITIC DISPATCH\n[\s\S]*?^    % END FROZEN CRITIC DISPATCH\n','');
s=regexprep(s,'(?m)^% BEGIN FROZEN CRITIC IMPLEMENTATION\n[\s\S]*?^% END FROZEN CRITIC IMPLEMENTATION\n\n','');
actual=digest(unicode2native(char(s),'UTF-8'));
expected="059e058612b23b08346b905eda2e6d389e0124a98cef3ab51b813fb1aa881f23";
assert(actual==expected,'PFCS:FrozenCritic:ProtectedCode','Original learner branch text changed.');
proof=struct('original_learner_unchanged',true,'normalized_sha256',actual);
end

function out=fingerprints(directory,names)
out=struct('name',{},'sha256',{});
for k=1:numel(names)
    f=fopen(fullfile(directory,names(k)),'rb'); assert(f>=0,'Missing declared source: %s',names(k));
    closeFile=onCleanup(@()fclose(f)); bytes=fread(f,inf,'*uint8');
    out(k)=struct('name',names(k),'sha256',digest(bytes)); clear closeFile;
end
end

function value=digest(bytes)
h=java.security.MessageDigest.getInstance('SHA-256'); h.update(uint8(bytes));
value=string(lower(reshape(dec2hex(typecast(h.digest(),'uint8'),2).',1,[])));
end

function put(g,name,value)
target=fullfile(g.directory,name);
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
save(target,'-struct','value','-v7.3');
end
