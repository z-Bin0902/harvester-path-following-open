function report = audit_rl_td3_preview_results(sourceDirectory,action)
%AUDIT_RL_TD3_PREVIEW_RESULTS Read-only source audit; no training or tuning.
% Optional 'diagnose' inspects the saved joint-MHE-teacher TD3 run offline.
if nargin<2,action="audit";end
if string(action)=="small_joint"
    report=auditSmallJoint(sourceDirectory); return;
end
if string(action)=="diagnose_bounded_gradient"
    report=auditBoundedActor(sourceDirectory,true); return;
end
if string(action)=="bounded_actor_plots"
    report=exportBoundedActorTracking(sourceDirectory); return;
end
if string(action)=="bounded_actor"
    report=auditBoundedActor(sourceDirectory); return;
end
if string(action)=="paired_calibration"
    report=auditPairedCalibration(sourceDirectory); return;
end
if string(action)=="local_action"
    report=auditLocalAction(sourceDirectory); return;
end
if string(action)=="diagnose_micro"
    report=diagnoseMicroDirection(sourceDirectory); return;
end
if string(action)=="micro_tune"
    report=auditMicroTune(sourceDirectory); return;
end
if string(action)=="calibration"
    report=auditCalibration(sourceDirectory); return;
end
if string(action)=="diagnose"
    report=diagnoseUpdates(sourceDirectory); return;
end
assert(string(action)=="audit",'Unknown audit action.');
root=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'));
sourceRoot=fullfile(root,'results','rl_td3_preview_training');
before=pfcs_result_lifecycle('inspect',sourceRoot,sourceDirectory);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
selected=load(fullfile(sourceDirectory,'selected_policy.mat'));
last=load(fullfile(sourceDirectory,'resumable_state.mat'));
cfg=selected.state.cfg;
declaration=load(fullfile(sourceDirectory,'declaration.mat'));
currentReport=load(fullfile(sourceDirectory,'report.mat'),'report');
joint=isfield(declaration.identity,'teacher_profile') && ...
    string(declaration.identity.teacher_profile)=="joint_mhe";
trainingFiles=dir(fullfile(sourceDirectory,'training_*.mat'));
if joint
    assert(numel(trainingFiles)==currentReport.report.training_episodes && ...
        numel(trainingFiles)<=height(declaration.training_schedule));
    data=load(fullfile(sourceDirectory,'teacher_data.mat'));
    declaredExperts=size(data.expert.obs,2);
    assert(height(data.teacherInfo.scenario_audit)==12 && ...
        all(data.expert.expert) && all(data.validation.expert));
    phases=unique(selected.validation.phase,'stable').';
else
    declaredExperts=2958;
    phases=["validation_bc","checkpoint_10","checkpoint_20","checkpoint_30"];
end
trainingRows=table(); acceptedCount=0;
for k=1:numel(trainingFiles)
    z=load(fullfile(trainingFiles(k).folder,trainingFiles(k).name));
    reason=string(z.run.termination.logical_reason);
    skipped=any(reason==["WALL_CLOCK_TIMEOUT","SIMULATION_STOPPED_EARLY"]);
    count=numel(z.batch.action);
    if ~skipped,acceptedCount=acceptedCount+count;end
    if reason=="TIME_HORIZON_REACHED",assert(~any(z.batch.done));end
    assert(~any(z.batch.expert));
    row=table(k,reason,count,skipped,sum(z.batch.done), ...
        'VariableNames',{'episode','reason','transitions','excluded_numerical_run','terminal_count'});
    trainingRows=[trainingRows;row]; %#ok<AGROW>
end
expertCount=sum(last.state.replay.expert);
assert(expertCount==declaredExperts);
assert(size(last.state.replay.obs,2)==expertCount+acceptedCount);
assert(last.state.step==cfg.learn.critic_warmup_steps+acceptedCount);
assert(last.state.actor_step==floor(last.state.step/2)-cfg.learn.critic_warmup_steps/2);
assert(~isempty(last.state.actor_m) && ~isempty(last.state.actor_v) && ...
    ~isempty(last.state.critic1_m) && ~isempty(last.state.critic1_v) && ...
    ~isempty(last.state.critic2_m) && ~isempty(last.state.critic2_v) && ...
    isfield(last.state,'rng') && isfield(last.state,'target_actor') && ...
    isfield(last.state,'target_critic1') && isfield(last.state,'target_critic2'));
assert(all(isfinite(last.state.replay.obs),'all') && ...
    all(isfinite(last.state.replay.reward),'all'));
phaseRows=table();
for name=[phases,"regression","holdout"]
    t=readtable(fullfile(sourceDirectory,name+"_summary.csv"),'TextType','string');
    assert(height(t)==12);
    row=table(name,sum(t.completed),sum(t.reason=="WALL_CLOCK_TIMEOUT"), ...
        sum(t.reason=="REFERENCE_INVALID"), ...
        'VariableNames',{'phase','completed','numerical_timeout','reference_invalid'});
    phaseRows=[phaseRows;row]; %#ok<AGROW>
end
policyRows=table();
for phase=["regression","holdout"]
    t=readtable(fullfile(sourceDirectory,phase+"_summary.csv"),'TextType','string');
    for k=1:height(t)
        name=phase+"_"+t.path(k)+"_v"+replace(string(t.speed(k)),'.','p');
        z=load(fullfile(sourceDirectory,name+".mat"),'run','metrics');
        trace=z.run.logs.policy_trace.values;
        c=z.run.logs.controller.values;
        valid=c(:,11)>0.5 & c(:,5)>0.5;
        a=double(extractdata(predict(selected.state.actor, ...
            dlarray(single(trace(valid,1:12).'),'CB'))));
        err=max(abs(a(:)-trace(valid,13)));
        assert(err<5e-6);
        u=trace(:,14);
        assert(max(abs(u))<=cfg.action_upper_rad+1e-9);
        assert(max(abs(diff([0;u])))<=cfg.action_step_rad+1e-9);
        assert(~z.run.meta.training_exploration && ...
            z.run.meta.truth_isolation_wiring_verified && ...
            ~z.run.meta.controller_summary.runtime_truth_reads_allowed && ...
            ~z.run.meta.controller_summary.runtime_plant_parameter_reads_allowed);
        if joint
            assert(z.run.meta.plant_solver=="ode15s" && ...
                z.run.meta.policy_schema=="PFCS_RL_TD3_PREVIEW_POLICY_V1");
            recomputed=pfcs_metrics(z.run);
            metricError=max(abs([recomputed.tracking_true_ey_rmse_m-z.metrics.tracking_true_ey_rmse_m, ...
                recomputed.tracking_true_epsi_rmse_rad-z.metrics.tracking_true_epsi_rmse_rad, ...
                recomputed.tracking_true_ey_peak_abs_m-z.metrics.tracking_true_ey_peak_abs_m]));
            assert(metricError<1e-12,'Saved metrics differ from raw evidence.');
            native=pfcs_performance_series(z.run,recomputed);
            plottedError=abs(sqrt(mean(native.controller.ey_truth_m.^2))-recomputed.tracking_true_ey_rmse_m);
            assert(plottedError<1e-10,'Native plot samples differ from reported RMSE.');
            physicalViolations=recomputed.constraint_physical_angle_sample_count+ ...
                recomputed.constraint_physical_rate_sample_count;
            assert(physicalViolations==0,'Physical steering limits were violated.');
        end
        row=table(phase,t.path(k),t.speed(k),err,max(abs(u)), ...
            'VariableNames',{'phase','path','speed_mps','frozen_action_max_error','peak_command_rad'});
        if joint
            row.metric_recompute_error=metricError;
            row.native_plot_rmse_error=plottedError;
            row.physical_steering_violation_count=physicalViolations;
        end
        policyRows=[policyRows;row]; %#ok<AGROW>
    end
end
after=pfcs_result_lifecycle('inspect',sourceRoot,sourceDirectory);
assert(string(after.integrity_status)=="MATCH" && ...
    string(after.content_tree_sha256)==string(before.content_tree_sha256));
report=struct('source_directory',string(sourceDirectory), ...
    'source_content_tree_sha256',before.content_tree_sha256, ...
    'source_integrity',"SEALED_MATCH",'conclusion_allowed',false, ...
    'selected_checkpoint',selected.selected_label, ...
    'training_episodes',numel(trainingFiles),'expert_transitions',expertCount, ...
    'accepted_online_transitions',acceptedCount, ...
    'saved_replay_transitions',size(last.state.replay.obs,2), ...
    'critic_updates',last.state.step,'actor_updates',last.state.actor_step, ...
    'optimizer_targets_rng_present',true,'phase_summary',phaseRows, ...
    'training_audit',trainingRows,'frozen_policy_audit',policyRows);
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
if ~isfolder(resultRoot),mkdir(resultRoot);end
directory=fullfile(resultRoot,char("run_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('schema_version',"PFCS_RL_PREVIEW_RESULT_AUDIT_V1", ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'source_content_tree_sha256',before.content_tree_sha256);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease));
report.directory=string(directory);
for name=["phase_summary","training_audit","frozen_policy_audit"]
    target=fullfile(directory,name+".csv");
    pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
    writetable(report.(name),target);
end
target=fullfile(directory,'report.mat');
pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
save(target,'report');
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
disp(report);
end

function report=diagnoseUpdates(sourceDirectory)
% No rollout, optimizer update, learner update, or checkpoint write is used.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
sourceRoot=fullfile(root,'results','rl_td3_preview_training');
bcDirectory=fullfile(sourceRoot,'run_20260912_195509_264');
before=pfcs_result_lifecycle('inspect',sourceRoot,sourceDirectory);
bcBefore=pfcs_result_lifecycle('inspect',sourceRoot,bcDirectory);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
assert(string(bcBefore.state)=="SEALED" && string(bcBefore.integrity_status)=="MATCH");
selected=load(fullfile(sourceDirectory,'selected_policy.mat'));
last=load(fullfile(sourceDirectory,'checkpoint_10.mat'));
bc=load(fullfile(bcDirectory,'bc_checkpoint.mat'),'state','pretraining');
data=load(fullfile(sourceDirectory,'teacher_data.mat'));
decl=load(fullfile(sourceDirectory,'declaration.mat'));
assert(string(decl.identity.teacher_profile)=="joint_mhe");
assert(string(selected.selected_label)=="BC" && last.state.actor_step==762);
cfg=selected.state.cfg;
assert(isequaln(vector(selected.state.actor.Learnables),vector(bc.state.actor.Learnables)));
assert(last.state.step==1825 && selected.state.step==300);
% Reconstruct using exactly the training version of the relevant routines.
names=["rl_td3_preview_learner.m","rl_td3_preview_transitions.m", ...
    "rl_td3_preview_observation.m","rl_td3_preview_reward.m", ...
    "rl_td3_preview_config.m","rl_td3_preview_action.m"];
sourceText=strings(size(names));
for k=1:numel(names)
    sourceText(k)=string(fileread(fullfile(root,'src',names(k))));
    saved=decl.source_files(string({decl.source_files.name})==names(k));
    assert(isscalar(saved) && sourceText(k)==string(saved.text));
end
networkBefore=[networkVector(selected.state);networkVector(last.state)];
oldRng=rng; restoreRng=onCleanup(@()rng(oldRng)); %#ok<NASGU>
trainingRows=table(); rewardRows=table(); lossRows=table();
files=dir(fullfile(sourceDirectory,'training_*.mat'));
assert(numel(files)==10);
for k=1:numel(files)
    z=load(fullfile(files(k).folder,files(k).name));
    [rebuilt,details]=offlineTransitions(z.run,cfg);
    keys=fieldnames(z.batch); difference=0;
    for j=1:numel(keys)
        assert(isequal(size(z.batch.(keys{j})),size(rebuilt.(keys{j}))));
        difference=max(difference,max(abs(double(z.batch.(keys{j})(:))- ...
            double(rebuilt.(keys{j})(:)))));
    end
    assert(difference==0,'Saved replay differs from source logs.');
    reason=string(z.run.termination.logical_reason);
    truncated=reason=="TIME_HORIZON_REACHED";
    if truncated,assert(~any(rebuilt.done));end
    if reason=="REFERENCE_INVALID",assert(rebuilt.done(end));end
    row=table(k,reason,numel(rebuilt.action),difference,details.reward_error, ...
        details.feedback_error,sum(rebuilt.done),truncated, ...
        'VariableNames',{'episode','reason','samples','saved_batch_max_error', ...
        'independent_reward_max_error','observation_feedback_error','terminals','time_truncated'});
    trainingRows=[trainingRows;row]; %#ok<AGROW>
    c=mean(details.components,2); n=numel(rebuilt.action);
    rewardRows=[rewardRows;table(k,n,mean(double(rebuilt.reward)),min(double(rebuilt.reward)), ...
        c(1),c(2),c(3),c(4),c(5),c(6),c(7),double(rebuilt.reward(end)), ...
        'VariableNames',{'episode','samples','reward_mean','reward_min', ...
        'progress_mean','lateral_cost_mean','course_cost_mean','command_cost_mean', ...
        'increment_cost_mean','goal_bonus_mean','failure_cost_mean','last_reward'})]; %#ok<AGROW>
    lossRows=[lossRows;table(k,size(z.losses,1),mean(z.losses(:,1)), ...
        mean(z.losses(:,2)),mean(z.losses(:,3),'omitnan'),max(z.losses(:,1)), ...
        'VariableNames',{'episode','critic_updates','critic1_mse_mean','critic2_mse_mean', ...
        'actor_objective_mean','critic1_mse_peak'})]; %#ok<AGROW>
end
% Full terminal deterministic validation only. Truncated training returns
% are deliberately NOT assigned a zero tail and called Q ground truth.
calibration=table(); returnSamples=table(); pairing=table();
for phase=["validation_bc","checkpoint_10"]
    rows=readtable(fullfile(sourceDirectory,phase+"_summary.csv"),'TextType','string');
    if phase=="validation_bc",s=selected.state;else,s=last.state;end
    for k=1:height(rows)
        file=phase+"_"+rows.path(k)+"_v"+replace(string(rows.speed(k)),'.','p')+".mat";
        z=load(fullfile(sourceDirectory,file),'run');
        [batch,d]=offlineTransitions(z.run,cfg);
        n=numel(batch.action); complete=sum(batch.done)==1 && batch.done(end);
        assert(complete,'Validation lacks a complete terminal return; do not invent a tail.');
        actual=policyValues(s.actor,batch.obs);
        policyError=max(abs(actual-double(batch.action)));
        assert(policyError<5e-6 && ~z.run.meta.training_exploration);
        returns=zeros(1,n); carry=0;
        for j=n:-1:1
            carry=double(batch.reward(j))+cfg.learn.gamma*(~batch.done(j))*carry;
            returns(j)=carry;
        end
        q1=policyValues(s.critic1,[batch.obs;batch.action]);
        q2=policyValues(s.critic2,[batch.obs;batch.action]);
        qmin=min(q1,q2);
        calibration=[calibration;table(phase,rows.path(k),rows.speed(k),n, ...
            rows.completed(k),rows.ey_rmse_m(k),returns(1),q1(1),q2(1), ...
            mean(returns),mean(q1),sqrt(mean((q1-returns).^2)),mean(q1-returns), ...
            sqrt(mean((qmin-returns).^2)),mean(abs(q1-q2)),policyError, ...
            'VariableNames',{'phase','path','speed_mps','samples','path_complete','ey_rmse_m', ...
            'observed_return_start','q1_start','q2_start','observed_return_mean','q1_mean', ...
            'q1_return_rmse','q1_return_bias','qmin_return_rmse','critic_disagreement_mean', ...
            'policy_trace_max_error'})]; %#ok<AGROW>
        returnSamples=[returnSamples;table(repmat(phase,n,1),repmat(rows.path(k),n,1), ...
            repmat(rows.speed(k),n,1),d.time(:),double(batch.reward(:)),returns(:),q1(:),q2(:), ...
            batch.done(:),'VariableNames',{'phase','path','speed_mps','time_s', ...
            'reward','observed_discounted_return','q1','q2','done'})]; %#ok<AGROW>
        % All four initial-value estimates use the same measured observation.
        x=batch.obs(:,1); ab=policyValues(selected.state.actor,x); af=policyValues(last.state.actor,x);
        pairing=[pairing;table(phase,rows.path(k),rows.speed(k),ab,af, ...
            policyValues(last.state.critic1,[x;single(ab)]), ...
            policyValues(last.state.critic1,[x;single(af)]), ...
            'VariableNames',{'phase','path','speed_mps','bc_initial_action','final_initial_action', ...
            'final_q1_bc_action','final_q1_final_action'})]; %#ok<AGROW>
        fprintf('Offline return audit: %s %s %.2f\n',phase,rows.path(k),rows.speed(k));
    end
end
% Whole fixed datasets: actor drift and critic preference on identical inputs.
actionRows=table();
sets={data.expert,data.validation,last.state.replay};
setNames=["teacher_train","teacher_validation","final_replay"];
for k=1:numel(sets)
    b=sets{k}; ab=policyValues(selected.state.actor,b.obs); af=policyValues(last.state.actor,b.obs);
    qb=policyValues(last.state.critic1,[b.obs;single(ab)]);
    qf=policyValues(last.state.critic1,[b.obs;single(af)]);
    actionRows=[actionRows;table(setNames(k),numel(ab), ...
        sqrt(mean((ab-double(b.action)).^2)),sqrt(mean((af-double(b.action)).^2)), ...
        mean(ab),mean(af),sqrt(mean((af-ab).^2)),mean(abs(af)>=.95), ...
        mean(qf-qb),mean(qf>qb), ...
        'VariableNames',{'dataset','samples','bc_label_rmse','final_label_rmse', ...
        'bc_action_mean','final_action_mean','action_drift_rmse','final_near_saturation_fraction', ...
        'final_critic_advantage_over_bc','final_critic_prefers_final_fraction'})]; %#ok<AGROW>
end
% Eight deterministic 128-sample minibatches per saved network pairing.
% Uniform replay for Q, the unchanged balanced expert sampler for BC.
gradientRows=table(); finiteDifferenceRows=table();
for version=1:3
    if version==1
        actor=selected.state.actor; critic=selected.state.critic1; replay=selected.state.replay;
        label="bc_actor_warm_critic";
    elseif version==2
        actor=last.state.actor; critic=last.state.critic1; replay=last.state.replay;
        label="final_actor_final_critic";
    else
        actor=selected.state.actor; critic=last.state.critic1; replay=last.state.replay;
        label="bc_actor_final_critic_counterfactual";
    end
    for k=1:8
        rng(2026091400+k,'twister');
        id=randi(size(replay.obs,2),1,cfg.learn.batch_size);
        tid=rl_td3_preview_learner('sample_expert',data.expert,cfg.learn.batch_size);
        x=dlarray(replay.obs(:,id),'CB'); tx=dlarray(data.expert.obs(:,tid),'CB');
        ta=dlarray(data.expert.action(:,tid),'CB');
        [lq,lb,gq,gb,gt,qabs]=dlfeval(@separateGradients,actor,critic,x,tx,ta,cfg.learn.expert_bc_weight);
        vq=vector(gq); vb=cfg.learn.expert_bc_weight*vector(gb); vt=vector(gt);
        sumError=norm(vt-vq-vb)/max(norm(vt),1e-12);
        assert(sumError<1e-5,'Actor gradient decomposition failed.');
        ratio=norm(vq)/max(norm(vb),1e-12);
        cosine=dot(vq,vb)/max(norm(vq)*norm(vb),1e-12);
        gradientRows=[gradientRows;table(label,k,double(extractdata(lq)),double(extractdata(lb)), ...
            double(extractdata(qabs)),norm(vq),norm(vb),ratio,cosine,norm(vt),sumError, ...
            'VariableNames',{'network_pair','batch','negative_q_loss','unweighted_bc_loss', ...
            'mean_abs_q','q_gradient_norm','weighted_bc_gradient_norm','q_to_bc_gradient_ratio', ...
            'gradient_cosine','total_gradient_norm','gradient_sum_relative_error'})]; %#ok<AGROW>
        if k==1
            a=forward(actor,x);
            slope=dlfeval(@actionSlope,critic,x,a);
            h=single(1e-3);
            plus=policyValues(critic,[extractdata(x);extractdata(a)+h]);
            minus=policyValues(critic,[extractdata(x);extractdata(a)-h]);
            fd=(plus-minus)/(2*double(h)); ad=double(extractdata(slope));
            relative=norm(fd-ad)/max(norm(ad),1e-12);
            % A finite step can cross ReLU corners; independently evaluate
            % the unchanged weights in double precision and identify them.
            input=double([extractdata(x);extractdata(a)]);
            [manualQ,manualSlope,gates]=manualCritic(critic,input);
            inputPlus=input; inputMinus=input; smallStep=1e-5;
            inputPlus(end,:)=inputPlus(end,:)+smallStep;
            inputMinus(end,:)=inputMinus(end,:)-smallStep;
            [qp,~,gp]=manualCritic(critic,inputPlus);
            [qm,~,gm]=manualCritic(critic,inputMinus);
            smooth=all(gp==gates & gm==gates,1);
            doubleFD=(qp-qm)/(2*smallStep);
            manualError=norm(manualSlope-ad)/max(norm(manualSlope),1e-12);
            smoothError=norm(doubleFD(smooth)-manualSlope(smooth))/ ...
                max(norm(manualSlope(smooth)),1e-12);
            forwardError=max(abs(manualQ-policyValues(critic,input)));
            assert(any(smooth) && manualError<1e-5 && smoothError<1e-6 && forwardError<1e-4, ...
                'Independent fixed-weight forward/derivative check failed.');
            finiteDifferenceRows=[finiteDifferenceRows;table(label,relative, ...
                mean(ad),mean(ad>0),manualError,smoothError,forwardError,sum(~smooth), ...
                'VariableNames',{'network_pair','single_precision_fd_relative_error', ...
                'mean_dq_da','positive_slope_fraction','manual_derivative_relative_error', ...
                'smooth_double_fd_relative_error','manual_forward_max_error','relu_crossing_samples'})]; %#ok<AGROW>
        end
    end
end
assert(isequaln(networkBefore,[networkVector(selected.state);networkVector(last.state)]));
for k=1:numel(names),assert(sourceText(k)==string(fileread(fullfile(root,'src',names(k)))));end
after=pfcs_result_lifecycle('inspect',sourceRoot,sourceDirectory);
bcAfter=pfcs_result_lifecycle('inspect',sourceRoot,bcDirectory);
assert(string(after.integrity_status)=="MATCH" && ...
    string(after.content_tree_sha256)==string(before.content_tree_sha256));
assert(string(bcAfter.integrity_status)=="MATCH" && ...
    string(bcAfter.content_tree_sha256)==string(bcBefore.content_tree_sha256));
report=struct('source_directory',string(sourceDirectory),'bc_directory',string(bcDirectory), ...
    'source_content_tree_sha256',before.content_tree_sha256,'sources_unchanged',true, ...
    'networks_unchanged',true,'optimizer_updates_executed',0,'new_simulations',0, ...
    'conclusion_allowed',false,'bc_selected_epoch',bc.pretraining.selected_epoch, ...
    'training_audit',trainingRows,'reward_components',rewardRows,'saved_losses',lossRows, ...
    'return_calibration',calibration,'return_samples',returnSamples,'initial_action_comparison',pairing, ...
    'actor_drift',actionRows,'gradient_balance',gradientRows,'gradient_finite_difference',finiteDifferenceRows);
report.limitations=["Deterministic terminal returns are empirical diagnostics, not exact smoothed-target Q truth."; ...
    "Time-truncated training trajectories are excluded from return calibration."; ...
    "Raw Euclidean gradients are not Adam update magnitudes or a replay of historical minibatches."; ...
    "Intermediate episode network snapshots were not saved; earliest bad update is not identifiable here."; ...
    "Observation Markov sufficiency, unseen environments and a corrective method are not validated."];
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(resultRoot,char("diagnosis_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('schema_version',"PFCS_RL_TD3_OFFLINE_DIAGNOSIS_V1", ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'source_content_tree_sha256',before.content_tree_sha256);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
report.directory=string(directory);
keys=fieldnames(report);
for k=1:numel(keys)
    if istable(report.(keys{k}))
        target=fullfile(directory,keys{k}+".csv");
        pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
        writetable(report.(keys{k}),target);
    end
end
target=fullfile(directory,'report.mat');
pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target); save(target,'report');
target=fullfile(directory,'README.md');
pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
writeDiagnosticReadme(target,report);
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
disp(report); disp(actionRows); disp(gradientRows); disp(calibration);
end

function [batch,d]=offlineTransitions(run,cfg)
% Explicit information whitelist for replay and independent reward algebra.
clean=struct('path',run.path,'refCfg',run.refCfg,'termination',run.termination, ...
    'logs',struct('sensor',run.logs.sensor,'controller',run.logs.controller, ...
    'applied',run.logs.applied,'policy_trace',run.logs.policy_trace));
[batch,audit]=rl_td3_preview_transitions(clean,cfg,false);
[t,ix]=unique(double(clean.logs.controller.t(:)),'last');
c=double(clean.logs.controller.values(ix,:));
[tt,it]=unique(double(clean.logs.policy_trace.t(:)),'last');
trace=interp1(tt,double(clean.logs.policy_trace.values(it,:)),t,'previous','extrap');
valid=c(:,11)>.5 & c(:,5)>.5 & c(:,10)<.5;
i=find(valid(1:end-1) & t(2:end)<=run.termination.logical_time_s+1e-8 & ...
    abs(diff(t)-cfg.Ts)<1e-8).'; j=i+1;
next=trace(j,1:12).';
goal=c(j,3).'>=run.path.totalLength-run.refCfg.tolEdge;
failure=~valid(j).';
if any(string(run.termination.logical_reason)==["PLANT_INVALID","CONTROLLER_FAULT","REFERENCE_INVALID"])
    failure(end)=true;
end
vx=next(3,:)*cfg.scale.vx_m_s;
course=next(2,:)*cfg.scale.epsi_rad+atan2(next(4,:)*cfg.scale.vy_m_s+ ...
    cfg.velocity_to_control_point_m*next(5,:)*cfg.scale.yaw_rate_rad_s,max(vx,.1));
course=atan2(sin(course),cos(course));
% Elementwise progress division (row arrays), matching the declared units.
components=cfg.reward.progress*min(max((c(j,3)-c(i,3)).'./max(vx*cfg.Ts,.05),-1),1.5);
components=[components; ...
    cfg.reward.ey*(next(1,:)*cfg.scale.ey_m/cfg.reward.ey_scale_m).^2; ...
    cfg.reward.course*(course/cfg.reward.course_scale_rad).^2; ...
    cfg.reward.command*(trace(i,14).'/cfg.action_upper_rad).^2; ...
    cfg.reward.increment*trace(i,13).'.^2; ...
    cfg.reward.completion_bonus*goal;cfg.reward.failure_penalty*failure];
recomputed=components(1,:)-sum(components(2:5,:),1)+components(6,:)-components(7,:);
err=max(abs(double(single(recomputed))-double(batch.reward)));
assert(err<1e-5,'Independent reward arithmetic differs from saved semantics.');
assert(isequal(batch.done,logical(goal|failure)));
d=struct('time',t(i),'components',components,'reward_error',err, ...
    'feedback_error',audit.observation_feedback_error);
end

function y=policyValues(net,x)
y=double(extractdata(predict(net,dlarray(single(x),'CB'))));
end

function v=vector(values)
v=[];
for k=1:height(values),v=[v;double(extractdata(values.Value{k}(:)))];end %#ok<AGROW>
end

function v=networkVector(state)
v=[];
for name=["actor","critic1","critic2","target_actor","target_critic1","target_critic2"]
    v=[v;vector(state.(name).Learnables)]; %#ok<AGROW>
end
end

function [lq,lb,gq,gb,gt,qabs]=separateGradients(actor,critic,x,tx,ta,w)
q=forward(critic,[x;forward(actor,x)]);
lq=-mean(q,'all'); lb=mean((forward(actor,tx)-ta).^2,'all');
total=lq+w*lb; qabs=mean(abs(q),'all');
gq=dlgradient(lq,actor.Learnables,'RetainData',true);
gb=dlgradient(lb,actor.Learnables,'RetainData',true);
gt=dlgradient(total,actor.Learnables);
end

function g=actionSlope(critic,x,a)
q=forward(critic,[x;a]); g=dlgradient(sum(q,'all'),a);
end

function [q,slope,gates]=manualCritic(net,input)
% Independent algebra for the declared two-ReLU-layer scalar critic.
t=net.Learnables;
w1=double(extractdata(t.Value{t.Layer=="hidden1" & t.Parameter=="Weights"}));
b1=double(extractdata(t.Value{t.Layer=="hidden1" & t.Parameter=="Bias"}));
w2=double(extractdata(t.Value{t.Layer=="hidden2" & t.Parameter=="Weights"}));
b2=double(extractdata(t.Value{t.Layer=="hidden2" & t.Parameter=="Bias"}));
w3=double(extractdata(t.Value{t.Layer=="output" & t.Parameter=="Weights"}));
b3=double(extractdata(t.Value{t.Layer=="output" & t.Parameter=="Bias"}));
z1=w1*input+b1; z2=w2*max(z1,0)+b2;
q=w3*max(z2,0)+b3;
slope=w3*((w2*(w1(:,end).*(z1>0))).*(z2>0));
gates=[z1>0;z2>0];
end

function writeDiagnosticReadme(path,r)
fid=fopen(path,'w','n','UTF-8'); assert(fid>=0);
cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'# TD3 更新退化离线诊断\n\n');
fprintf(fid,'来源：`%s`。预训练来源：`%s`。\n\n',r.source_directory,r.bc_directory);
fprintf(fid,'本包只读取保存记录、前向计算和求梯度；零新仿真、零优化更新，原网络和封存数据不变。`conclusion_allowed=false`。\n\n');
fprintf(fid,'## 关键证据\n\n');
fprintf(fid,'十回合保存回放与原始日志重建最大差：%.9g。独立奖励重算最大差：%.9g。\n\n', ...
    max(r.training_audit.saved_batch_max_error),max(r.training_audit.independent_reward_max_error));
for phase=["validation_bc","checkpoint_10"]
    t=r.return_calibration(r.return_calibration.phase==phase,:);
    fprintf(fid,'%s：完整路径 %d/12；起点实测折扣回报范围 [%.6g, %.6g]；同策略 Critic1 起点评价值范围 [%.6g, %.6g]。\n\n', ...
        phase,sum(t.path_complete),min(t.observed_return_start),max(t.observed_return_start),min(t.q1_start),max(t.q1_start));
end

for k=1:height(r.actor_drift)
    t=r.actor_drift(k,:);
    fprintf(fid,'%s：BC/更新后动作标签 RMSE %.6g / %.6g；动作漂移 RMSE %.6g；末期 Critic 偏好新动作比例 %.2f%%。\n\n', ...
        t.dataset,t.bc_label_rmse,t.final_label_rmse,t.action_drift_rmse,100*t.final_critic_prefers_final_fraction);
end
for name=unique(r.gradient_balance.network_pair,'stable').'
    t=r.gradient_balance(r.gradient_balance.network_pair==name,:);
    fprintf(fid,'%s：原始 Q 梯度 / 加权 BC 梯度范数比 [%.6g, %.6g]；方向余弦 [%.6g, %.6g]。\n\n', ...
        name,min(t.q_to_bc_gradient_ratio),max(t.q_to_bc_gradient_ratio),min(t.gradient_cosine),max(t.gradient_cosine));
end
fprintf(fid,'## 文献与实现区别\n\n');
fprintf(fid,'[TD3 原文](https://proceedings.mlr.press/v80/fujimoto18a.html)：当前具备双 Critic 最小目标、延迟 Actor、裁剪目标平滑、软目标更新。\n\n');
fprintf(fid,'[TD3+BC 原文](https://arxiv.org/abs/2106.06860) 第五节和式 (3)–(5) 使用 Q 尺度归一化来平衡价值优化和克隆。当前为 `-mean(Q1)+2.5*MSE_expert`，并非其完整复现；原文为离线方法，当前是专家约束的在线混合回放。\n\n');
fprintf(fid,'[作者代码](https://github.com/sfujim/TD3_BC/blob/main/TD3_BC.py) 使用 `lambda=alpha/mean(abs(Q(s,pi(s))))` 并停止该尺度的梯度；本文式 (5) 写数据动作 Q(s,a)，应区分两者。没有在本轮改动算法。\n\n');
fprintf(fid,'## 解释边界\n\n');
fprintf(fid,'独立固定权重前向计算最大差 %.9g；解析动作导数相对差 %.9g；不跨 ReLU 折点的双精度有限差分相对差 %.9g。单精度较大步长的原始差分误差亦保留，不作为通过证据。\n\n', ...
    max(r.gradient_finite_difference.manual_forward_max_error), ...
    max(r.gradient_finite_difference.manual_derivative_relative_error), ...
    max(r.gradient_finite_difference.smooth_double_fd_relative_error));
for k=1:numel(r.limitations),fprintf(fid,'- %s\n',r.limitations(k));end
fprintf(fid,'\n回报校准只使用完整终止的确定性验证轨迹。TD3 目标含平滑噪声、目标网络滞后，实测单轨迹回报不是其严格真值；同时报告双 Critic 分歧。训练时间截断段不作零尾项校准。梯度是保存网络上的离线快照，不是历史 Adam 更新复演。\n');
end

% BEGIN SMALL JOINT AUDIT
function report=auditSmallJoint(sourceDirectory)
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
before=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
z=load(fullfile(sourceDirectory,'report.mat'),'report'); r=z.report;
d=load(fullfile(sourceDirectory,'declaration.mat')); cfg=d.cfg;
assert(r.exception=="" && r.runtime_and_source_unchanged && ~r.policy_replaced);
assert(d.identity.max_trajectories==28 && d.identity.max_rounds==3 && ...
    d.identity.max_critic_updates==60 && d.identity.max_actor_attempts==30 && ...
    d.identity.max_mean_ey_rmse_ratio==1.01 && d.identity.max_individual_ey_rmse_ratio==1.05 && ...
    d.identity.max_individual_peak_ey_ratio==1.05 && d.identity.actor_learning_rate==2e-5 && ...
    d.identity.max_command_drift_deg==.08 && isequal(d.identity.critic_loss_weights,[1,1,1]));
assert(height(d.plan)==28 && sum(d.plan.role=="TRAIN")==12 && sum(d.plan.role=="VALIDATION")==16);
assert(isequal(d.plan.initial_ey_m(d.plan.role=="TRAIN"),repmat([-.4;.4;-.9;.9],3,1)));
assert(isequal(d.plan.initial_ey_m(d.plan.role=="VALIDATION"),repmat([-.6;.6;-.75;.75],4,1)));
assert(all(abs(d.plan.initial_epsi_rad(d.plan.role=="VALIDATION")+ ...
    sign(d.plan.initial_ey_m(d.plan.role=="VALIDATION"))*deg2rad(4.5))<1e-12));
calibration=char(d.identity.source_directory);
origin=pfcs_result_lifecycle('inspect',fileparts(calibration),calibration);
assert(string(origin.integrity_status)=="MATCH" && origin.content_tree_sha256==d.identity.source_sha256);
z=load(fullfile(calibration,'calibrated_state.mat'),'state'); baseline=z.state;
z=load(fullfile(sourceDirectory,'initial_state.mat'),'state'); assert(isequaln(z.state,baseline));
z=load(fullfile(sourceDirectory,'initialized_state.mat'),'state'); initialized=z.state;
assert(isequaln(initialized.cfg,baseline.cfg) && isequaln(initialized.actor,baseline.actor) && ...
    isequaln(initialized.critic1,baseline.critic1) && isequaln(initialized.critic2,baseline.critic2));
assert(isequaln(initialized.target_actor,initialized.actor) && ...
    isequaln(initialized.target_critic1,initialized.critic1) && isequaln(initialized.target_critic2,initialized.critic2));
assert(initialized.step==0 && initialized.actor_step==0 && isempty(initialized.replay.action));
for name=["actor_m","actor_v","critic1_m","critic1_v","critic2_m","critic2_v"]
    assert(isempty(initialized.(name)));
end
for k=1:numel(d.runtime),assert(d.runtime(k).text==string(fileread(fullfile(root,d.runtime(k).path))));end
assert(d.source_text==string(fileread(fullfile(root,'run_rl_td3_local_action_diagnosis.m'))));
% New opt-in code may not change any pre-existing learner operation.
priorAudit=fullfile(root,'results','rl_td3_preview_result_audit','bounded_actor_20260914_201820_310');
prior=load(fullfile(priorAudit,'declaration.mat'));
priorTraining=char(prior.identity.source_directory);
old=load(fullfile(priorTraining,'declaration.mat'),'runtime');
oldText=old.runtime(string({old.runtime.path})=="src/rl_td3_preview_learner.m").text;
newText=string(fileread(fullfile(root,'src','rl_td3_preview_learner.m')));
newText=regexprep(newText,'(?s)    % BEGIN SMALL JOINT DISPATCH.*?    % END SMALL JOINT DISPATCH\r?\n','');
newText=regexprep(newText,'(?s)% BEGIN SMALL JOINT TRAINING.*?% END SMALL JOINT TRAINING\r?\n\r?\n','');
assert(replace(newText,sprintf('\r\n'),newline)==replace(oldText,sprintf('\r\n'),newline));
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(resultRoot,char("small_joint_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('source_directory',string(sourceDirectory),'source_sha256',before.content_tree_sha256, ...
    'status',"EXPLORATORY_OFFLINE_AUDIT",'new_simulations',0,'network_updates',0,'conclusion_allowed',false);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
directionSave(g,'declaration.mat',struct('identity',identity, ...
    'source_text',string(fileread(mfilename('fullpath')+".m"))));
training=initialized.joint_training.calibration_data; scale=initialized.joint_training.scales;
assert(abs(scale.return_scale-sqrt(mean(double(training.returns).^2)))<1e-10);
pool=initialized.replay; rows=table(); series=cell(1,28); baselines=cell(1,4);
maxPolicy=0; maxInitial=0; maxReward=0; maxReturn=0; maxMetric=0;
for k=1:height(r.rows)
    item=r.rows(k,:); id=item.trajectory_id;
    raw=load(fullfile(sourceDirectory,sprintf('raw_%03d.mat',id)));
    saved=load(fullfile(sourceDirectory,sprintf('trajectory_%03d.mat',id)));
    run=raw.run; plan=d.plan(d.plan.trajectory_id==id,:);
    assert(isequaln(raw.declaration,plan) && isequaln(saved.declaration,plan));
    assert(run.meta.truth_isolation_wiring_verified && run.meta.training_exploration==(item.role=="TRAIN"));
    assert(run.config.vx_ref_mps==.8 && run.config.initial_s_m==2 && run.config.random_seed==item.seed && ...
        abs(run.config.initial_ey_m-item.initial_ey_m)<1e-10 && ...
        abs(run.config.initial_epsi_rad-item.initial_epsi_rad)<1e-10);
    assert(string(run.meta.plant_solver)=="ode15s");
    [batch,a]=offlineTransitions(run,cfg); assert(isequaln(batch,saved.batch));
    maxReward=max(maxReward,a.reward_error);
    if ~isempty(saved.returns)
        gg=zeros(size(batch.reward));
        for j=1:numel(gg),gg(j)=sum(double(batch.reward(j:end)).*cfg.learn.gamma.^(0:numel(gg)-j));end
        maxReturn=max(maxReturn,max(abs(gg-saved.returns)));
    end
    m=pfcs_metrics(run,struct('controllerTsS',cfg.Ts)); s=pfcs_performance_series(run,m,"METRICS_POLICY");
    series{id}=s; rmse=sqrt(mean(s.controller.ey_truth_m.^2)); peak=max(abs(s.controller.ey_truth_m));
    maxMetric=max(maxMetric,abs(rmse-m.tracking_true_ey_rmse_m));
    row=plan; row.reason=string(run.termination.logical_reason); row.completed=string(m.outcome_status)=="SUCCESS";
    row.completion_percent=m.tracking_path_completion_percent; row.ey_rmse_m=m.tracking_true_ey_rmse_m;
    row.peak_ey_m=peak; row.actual_return=NaN;
    if ~isempty(saved.returns),row.actual_return=saved.returns(1);end
    row.constraint_violations=m.constraint_command_angle_sample_count+m.constraint_command_rate_sample_count+ ...
        m.constraint_physical_angle_sample_count+m.constraint_physical_rate_sample_count;
    rows=[rows;row]; %#ok<AGROW>
    if item.role=="TRAIN"
        if row.completed && row.constraint_violations==0 && ~isempty(batch.action) && batch.done(end)
            for name=string(fieldnames(pool)).',pool.(name)=[pool.(name),batch.(name)];end
        end
    else
        state=baseline;
        if item.round==0
            baselines{item.group_id}=run;
        else
            checkpoint=fullfile(sourceDirectory,sprintf('round_%d.mat',item.round));
            z=load(checkpoint); state=z.state; assert(z.validation_not_yet_collected);
            cf=dir(checkpoint); af=dir(fullfile(sourceDirectory,'attempt_013.mat'));
            assert(cf.datenum<=af.datenum);
        end
        b=baselines{item.group_id}; assert(isequaln(run.config,b.config) && isequaln(run.path,b.path));
        for name=["plant_summary","sensor_summary","plant_solver_settings"]
            assert(isequaln(run.meta.(name),b.meta.(name)));
        end
        tr=run.logs.policy_trace.values; c=run.logs.controller.values;
        initial=max([max(abs(run.logs.truth.values(1,:)-b.logs.truth.values(1,:))), ...
            max(abs(run.logs.sensor.values(1,:)-b.logs.sensor.values(1,:))), ...
            max(abs(tr(1,1:12)-b.logs.policy_trace.values(1,1:12)))]);
        maxInitial=max(maxInitial,initial);
        active=c(:,11)>.5 & c(:,5)>.5; predicted=zeros(size(tr,1),1);
        predicted(active)=directionActor(state.actor,double(tr(active,1:12).')).';
        maxPolicy=max(maxPolicy,max(abs(predicted-tr(:,13))));
    end
end
z=load(fullfile(sourceDirectory,'final_state.mat')); finalState=z.state;
assert(z.validation_not_yet_collected && isequaln(pool,finalState.replay) && ~any(pool.expert));
assert(isequaln(rows,r.rows) && maxPolicy<5e-6 && maxInitial<1e-10 && maxReturn<1e-8 && maxMetric<1e-10);
previous=initialized; maxDrift=0; maxLoss=0; maxTarget=0; maxTargetRelative=0; gradientError=NaN; ranks=table();
assert(numel(dir(fullfile(sourceDirectory,'update_*.mat')))==r.critic_updates_each);
for k=1:r.critic_updates_each
    z=load(fullfile(sourceDirectory,sprintf('update_%03d.mat',k))); next=z.state; rec=z.record;
    if mod(k-1,20)==0
        start=load(fullfile(sourceDirectory,sprintf('round_%d_before_updates.mat',z.round)),'state');
        previous=start.state;
    end
    assert(rec.critic_step==k && next.step==k && isequaln(next.cfg,cfg));
    assert(isequaln(next.joint_training.calibration_data,training) && isequaln(next.replay,previous.replay));
    for name=["pretrain_optimizer","calibration_optimizer","micro_tune","pair_calibration_optimizer"]
        assert(isequaln(next.(name),baseline.(name)));
    end
    assert(~isequaln(next.critic1.Learnables.Value,previous.critic1.Learnables.Value) && ...
        ~isequaln(next.critic2.Learnables.Value,previous.critic2.Learnables.Value));
    id=rec.replay_indices; aid=rec.calibration_indices; xn=double(previous.replay.next(:,id));
    ta=directionActor(previous.target_actor,xn)+double(rec.target_noise); ta=min(max(ta,-1),1);
    q1=manualCritic(previous.target_critic1,[xn;ta]); q2=manualCritic(previous.target_critic2,[xn;ta]);
    target=double(previous.replay.reward(id))+cfg.learn.gamma*double(~previous.replay.done(id)).*min(q1,q2);
    maxTarget=max(maxTarget,max(abs(target-double(rec.td_targets))));
    maxTargetRelative=max(maxTargetRelative,max(abs(target-double(rec.td_targets)))/max(1,max(abs(target))));
    for critic=1:2
        net=previous.("critic"+critic); x=double([previous.replay.obs(:,id);previous.replay.action(id)]);
        q=manualCritic(net,x); qa=manualCritic(net,double([training.obs(:,aid);training.action(aid)]));
        i=training.pairs.base_index; j=training.pairs.alt_index;
        qb=manualCritic(net,double([training.obs(:,i);training.action(i)]));
        qe=manualCritic(net,double([training.obs(:,j);training.action(j)]));
        parts=[mean(((q-double(rec.td_targets))/scale.return_scale).^2), ...
            mean(((qa-double(training.returns(aid)))/scale.return_scale).^2), ...
            mean(((qe-qb-double(training.returns(j)-training.returns(i)))/scale.difference_scale).^2)];
        maxLoss=max(maxLoss,max(abs(parts-rec.critic_parts(critic,:))));
        assert(abs(sum(rec.critic_parts(critic,:))-rec.critic_loss(critic))<1e-4);
    end
    if rec.actor_attempted
        assert(mod(k,2)==0);
        xp=[training.obs,next.replay.obs]; anchor=policyValues(baseline.actor,xp);
        action=policyValues(rec.candidate_actor,xp);
        drift=rad2deg(max(abs(action-anchor))*cfg.action_step_rad);
        assert(abs(drift-rec.command_drift_deg)<1e-9 && rec.actor_accepted==(drift<=.08));
        if rec.actor_accepted
            assert(isequaln(next.actor,rec.candidate_actor)); maxDrift=max(maxDrift,drift);
        else
            assert(isequaln(next.actor,previous.actor) && next.joint_training.stopped);
        end
        if k==2
            x=double(previous.replay.obs(:,id)); aa=policyValues(previous.actor,x);
            [~,slope]=manualCritic(next.critic1,[x;aa]);
            expected=directionActorGradient(previous.actor,x,-slope/numel(id)/scale.return_scale);
            actual=vector(rec.actor_gradient); gradientError=norm(expected-actual)/max(norm(expected),eps);
            assert(gradientError<1e-4 && abs(rec.actor_parts(2))<1e-10);
        end
    else
        assert(isequaln(next.actor,previous.actor) && isequaln(next.target_actor,previous.target_actor));
    end
    for name=["actor","critic1","critic2"]
        targetName="target_"+name; oldV=vector(previous.(targetName).Learnables);
        expected=oldV;
        if mod(k,2)==0 && (name~="actor" || rec.actor_accepted)
            expected=(1-cfg.learn.tau)*oldV+cfg.learn.tau*vector(next.(name).Learnables);
        end
        assert(max(abs(expected-vector(next.(targetName).Learnables)))<1e-6);
    end
    previous=next;
end
if r.stop_reason=="TRAINING_TRAJECTORY_FAILURE"
    % A partially collected next round may extend replay without any network update.
    assert(isequaln(networkVector(previous),networkVector(finalState)) && previous.step==finalState.step && ...
        previous.actor_step==finalState.actor_step);
else
    assert(isequaln(previous,finalState));
end
assert(maxDrift<=.08 && maxLoss<1e-4 && maxTargetRelative<1e-4);
assert(finalState.step==r.critic_updates_each && finalState.actor_step==r.actor_updates && ...
    finalState.step<=60 && finalState.joint_training.actor_attempts<=30 && r.attempted_trajectories<=28);
for round=[0,r.endpoints]
    state=baseline;
    if round>0,z=load(fullfile(sourceDirectory,sprintf('round_%d.mat',round)),'state');state=z.state;end
    for critic=1:2
        i=training.pairs.base_index; j=training.pairs.alt_index;
        q=manualCritic(state.("critic"+critic),double([training.obs;training.action]));
        dg=double(training.returns(j)-training.returns(i)); dq=q(j)-q(i);
        ranks=[ranks;table(round,critic,sum(sign(dq)==sign(dg)),numel(dg),sqrt(mean((dq-dg).^2)), ...
            'VariableNames',{'round','critic','correct_pairs','total_pairs','delta_return_rmse'})]; %#ok<AGROW>
    end
end
pairs=table(); comparisons=table(); b=rows(rows.role=="VALIDATION" & rows.round==0,:);
for round=r.endpoints
    a=rows(rows.role=="VALIDATION" & rows.round==round,:);
    pass=all(a.completed & b.completed) && all([a.constraint_violations;b.constraint_violations]==0) && ...
        mean(a.ey_rmse_m)<=1.01*mean(b.ey_rmse_m) && all(a.ey_rmse_m<=1.05*b.ey_rmse_m) && all(a.peak_ey_m<=1.05*b.peak_ey_m);
    comparisons=[comparisons;table(round,mean(b.ey_rmse_m),mean(a.ey_rmse_m), ...
        100*(1-mean(a.ey_rmse_m)/mean(b.ey_rmse_m)),pass,'VariableNames', ...
        {'round','baseline_mean_rmse_m','candidate_mean_rmse_m','improvement_percent','no_material_degradation'})]; %#ok<AGROW>
    pairs=[pairs;table(repmat(round,4,1),b.initial_ey_m,b.ey_rmse_m,a.ey_rmse_m, ...
        100*(1-a.ey_rmse_m./b.ey_rmse_m),b.peak_ey_m,a.peak_ey_m, ...
        'VariableNames',{'round','initial_ey_m','baseline_rmse_m','candidate_rmse_m','improvement_percent','baseline_peak_m','candidate_peak_m'})]; %#ok<AGROW>
end
assert(isequaln(comparisons,r.comparisons));
report=struct('directory',string(directory),'identity',identity,'independent_audit_completed',true, ...
    'rows',rows,'paired',pairs,'comparisons',comparisons,'calibration_pair_rankings',ranks, ...
    'critic_updates_each',r.critic_updates_each,'actor_updates',r.actor_updates,'stop_reason',r.stop_reason, ...
    'max_command_drift_deg',maxDrift,'critic_loss_error',maxLoss,'td_target_error',maxTarget, ...
    'td_target_relative_error',maxTargetRelative,'td_target_relative_tolerance',1e-4, ...
    'first_actor_gradient_relative_error',gradientError,'initial_state_error',maxInitial, ...
    'policy_error',maxPolicy,'reward_error',maxReward,'return_error',maxReturn,'metric_error',maxMetric, ...
    'training_replay_reconstructed',true,'policy_replaced',false,'conclusion_allowed',false);
directionSave(g,'report.mat',struct('report',report));
for entry={"tracking_summary.csv",rows;"paired_tracking.csv",pairs;"round_comparison.csv",comparisons;"pair_rankings.csv",ranks}.'
    target=fullfile(directory,entry{1}); pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
    writetable(entry{2},target);
end
tags=["negative_060","positive_060","negative_075","positive_075"];
for group=1:4
    ids=rows.trajectory_id(rows.role=="VALIDATION" & rows.group_id==group);
    smallJointTrackingPlot(g,series,ids,tags(group));
end
target=fullfile(directory,'README.md'); pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
smallJointReadme(target,report);
after=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(after.integrity_status)=="MATCH" && after.content_tree_sha256==before.content_tree_sha256);
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
fprintf('SMALL_JOINT_AUDIT_DIRECTORY=%s\n',directory); disp(comparisons); disp(ranks); disp(report);
end

function smallJointTrackingPlot(g,series,ids,tag)
f=figure('Visible','off','Color','w','Units','centimeters','Position',[1,1,19,17]);
cleanup=onCleanup(@()close(f)); %#ok<NASGU>
tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
colors=[0,.35,.7;.3,.65,.4;.55,.4,.7;.85,.33,.1]; styles={'-',':','-.','--'};
for panel=1:6
    nexttile; hold on;
    for j=1:numel(ids)
        s=series{ids(j)}; t=s.controller.time_from_score_start_s;
        switch panel
            case 1,x=s.truth.control_point_x_m;y=s.truth.control_point_y_m;xl='X (m)';yl='Y (m)';
            case 2,x=t;y=s.controller.ey_truth_m;xl='Time (s)';yl='Lateral error (m)';
            case 3,x=t;y=rad2deg(s.controller.epsi_truth_rad);xl='Time (s)';yl='Heading error (deg)';
            case 4,x=t;y=rad2deg(s.controller.delta_cmd_rad);xl='Time (s)';yl='Steering command (deg)';
            case 5,x=s.truth.time_from_score_start_s;y=rad2deg(s.truth.delta_rad);xl='Time (s)';yl='Actual steering (deg)';
            case 6,x=s.truth.time_from_score_start_s;y=rad2deg(s.truth.delta_dot_rad_s);xl='Time (s)';yl='Actual steering rate (deg/s)';
        end
        label="Joint round "+(j-1); if j==1,label="Pretrained BC";end
        plot(x,y,styles{j},'Color',colors(j,:),'LineWidth',1.2,'DisplayName',label);
        if string(s.summary.outcome_status)~="SUCCESS"
            plot(x(end),y(end),'x','Color',colors(j,:),'MarkerSize',8,'LineWidth',1.4,'HandleVisibility','off');
        end
    end
    label="Zero"; if panel==1,label="Reference";end
    yline(0,'k:','DisplayName',label); grid on; xlabel(xl); ylabel(yl);
    if panel==1,legend('Location','best','FontSize',7);end
end
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',9,'LineWidth',.6);
sgtitle(sprintf('Tracking after joint retraining | 0.8 m/s | e_y(0)=%+.2f m', ...
    series{ids(1)}.controller.ey_truth_m(1)),'FontSize',11);
target=fullfile(g.directory,tag+".png"); pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
exportgraphics(f,target,'Resolution',600);
end

function smallJointReadme(path,r)
fid=fopen(path,'w','n','UTF-8'); assert(fid>=0); cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'# 小规模联合再训练与跟踪验证\n\n');
fprintf(fid,'独立核验完成。两个 Critic 各更新 %d 次，Actor 接受 %d 次；运行终止原因 %s。所有轮次检查点在验证前保存，没有利用验证选择策略。原策略未替换，旧结果未覆盖。\n\n', ...
    r.critic_updates_each,r.actor_updates,r.stop_reason);
fprintf(fid,'从原预训练 Actor 和已校准 Critic 开始，同步三个目标网络、重置联合训练优化器和回放。最多三轮，每轮四条训练轨迹、两个 Critic 各二十次更新、十次 Actor 尝试。每两次 Critic 更新尝试一次 Actor（本可选分支，不使用源配置的旧延迟四次）。\n\n');
fprintf(fid,'Critic 目标为归一化 TD 误差、固定原策略完整回报误差、同状态动作价值差误差三项等权相加。后两项仅使用原训练数据，代表原行为策略，不能解释为更新后策略的精确价值；策略接近原策略时作为保留校准信息的约束。Actor 使用回放状态的负 Q1 与相对冻结原策略的归一化偏移平方，偏移项及硬检查覆盖原校准观测和已收集新训练观测，不使用验证数据。\n\n');
fprintf(fid,'Actor 学习率 2e-5，训练观测请求命令偏移上限 0.08°，实际最大接受偏移 %.9f°。这是同一观测/上一命令的动作差上限，非整个闭环累计命令差或全状态空间保证。其他配置保持源状态，包括探索噪声 0.05、目标噪声 0.05、裁剪 0.10、Critic 学习率 3e-4、采样 0.2 s、gamma 0.99、tau 0.005。\n\n',r.max_command_drift_deg);
fprintf(fid,'| 训练轮次 | 基线平均 RMSE m | 本轮平均 RMSE m | 改善 %% | 未明显退化 |\n|---:|---:|---:|---:|---:|\n');
for k=1:height(r.comparisons)
    a=r.comparisons(k,:);fprintf(fid,'| %d | %.9f | %.9f | %.6f | %d |\n',a.round, ...
        a.baseline_mean_rmse_m,a.candidate_mean_rmse_m,a.improvement_percent,a.no_material_degradation);
end
fprintf(fid,'\n预声明判据：验证完整走完、零约束违规、平均横向 RMSE 不超过原策略 101%%，每场 RMSE 和峰值不超过原策略 105%%。该探索判据不修改上次有界 Actor 实验的 1%% 改善门槛。不能由短训练未退化推断长期训练问题已根治。\n\n');
fprintf(fid,'真实训练为 0.8 m/s 直线、横向初值 ±0.4/±0.9 m 与同号 3°；验证为 ±0.60/±0.75 m 与反号 4.5°。奖励、观测、网络结构、Plant、物理约束及 MPC 未改。Truth 不进入学习数据，完整重构的回放仅含训练轨迹。\n\n');
fprintf(fid,'独立复算误差：Critic 分项损失 %.3g、TD 目标 %.3g、首步 Actor 梯度相对误差 %.3g、配对初始状态 %.3g、验证策略输出 %.3g、奖励 %.3g、回报 %.3g、横向 RMSE %.3g。原成对动作排名仅检查校准信息是否保留，不证明新状态或新策略动作价值全局正确。\n\n', ...
    r.critic_loss_error,r.td_target_error,r.first_actor_gradient_relative_error,r.initial_state_error, ...
    r.policy_error,r.reward_error,r.return_error,r.metric_error);
fprintf(fid,'四张 600 dpi 图展示实际路径、横向/航向误差、命令/实际转角和转角速率；路径图横纵坐标非等比例。所有曲线来自本次真实完整轨迹。非十二场景、非正式论文结论，conclusion_allowed=false。\n');
end
% END SMALL JOINT AUDIT

% BEGIN BOUNDED ACTOR AUDIT
function report=auditBoundedActor(sourceDirectory,diagnoseGradient)
if nargin<2,diagnoseGradient=false;end
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
before=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
z=load(fullfile(sourceDirectory,'report.mat'),'report'); r=z.report;
decl=load(fullfile(sourceDirectory,'declaration.mat')); identity=decl.identity; plan=decl.plan;
assert(r.stop_reason~="STOPPED_WITH_EVIDENCE" && ~r.policy_replaced && r.protected_state_unchanged);
assert(height(plan)==8 && isequal(plan.initial_ey_m,repelem([-.55;.55;-.8;.8],2)));
assert(all(abs(plan.initial_epsi_rad+sign(plan.initial_ey_m)*deg2rad(5))<1e-12));
assert(identity.max_actor_attempts==30 && identity.actor_learning_rate==2e-5 && ...
    identity.max_command_drift_deg==.08 && identity.max_mean_ey_rmse_ratio==.99 && ...
    identity.max_individual_ey_rmse_ratio==1.05 && identity.max_individual_peak_ey_ratio==1.05);
calibration=char(identity.source_directory); admissionDirectory=char(identity.admission_directory);
origin=pfcs_result_lifecycle('inspect',fileparts(calibration),calibration);
admission=pfcs_result_lifecycle('inspect',fileparts(admissionDirectory),admissionDirectory);
assert(string(origin.integrity_status)=="MATCH" && origin.content_tree_sha256==identity.source_sha256);
assert(string(admission.integrity_status)=="MATCH" && admission.content_tree_sha256==identity.admission_sha256);
z=load(fullfile(calibration,'calibrated_state.mat'),'state'); baseline=z.state;
z=load(fullfile(sourceDirectory,'initial_state.mat'),'state'); assert(isequaln(z.state,baseline));
z=load(fullfile(sourceDirectory,'candidate_state.mat')); candidate=z.state;
assert(z.validation_not_yet_collected);
cfg=baseline.cfg; o=candidate.bounded_actor_optimizer;
assert(isequaln(o.base_actor,baseline.actor));
assert(isequaln(rmfield(candidate,{'actor','bounded_actor_optimizer'}),rmfield(baseline,'actor')));
assert(o.attempts<=30 && o.accepted<=o.attempts && numel(o.start_indices)==4);
assert(o.learning_rate==2e-5 && abs(o.normalized_limit*cfg.action_step_rad-deg2rad(.08))<1e-12);
for k=1:numel(decl.runtime)
    assert(decl.runtime(k).text==string(fileread(fullfile(root,decl.runtime(k).path))));
end
assert(decl.source_text==string(fileread(fullfile(root,'run_rl_td3_local_action_diagnosis.m'))));
calDecl=load(fullfile(calibration,'declaration.mat'),'runtime','source_text','plan');
oldLearner=calDecl.runtime(string({calDecl.runtime.path})=="src/rl_td3_preview_learner.m").text;
currentLearner=string(fileread(fullfile(root,'src/rl_td3_preview_learner.m')));
currentLearner=replace(currentLearner,sprintf('\r\n'),newline);
currentLearner=regexprep(currentLearner,'(?s)% BEGIN BOUNDED ACTOR DIRECTION CHECK.*?% END BOUNDED ACTOR DIRECTION CHECK','');
currentLearner=regexprep(currentLearner,'(?s)% BEGIN BOUNDED ACTOR UPDATES.*?% END BOUNDED ACTOR UPDATES','');
cases=join(["    case ""actor_direction_check""";"        varargout = {actorDirectionCheck(varargin{:})};"; ...
    "    case ""bounded_actor_init""";"        varargout = {boundedActorInit(varargin{:})};"; ...
    "    case ""bounded_actor_step""";"        [varargout{1:nargout}] = boundedActorStep(varargin{:});";""],newline);
currentLearner=erase(currentLearner,cases);
normalize=@(s)strip(regexprep(replace(string(s),sprintf('\r\n'),newline),'\n[ \t]*\n+','\n'));
assert(normalize(currentLearner)==normalize(oldLearner),'Existing learner behavior outside opt-in additions changed.');
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(resultRoot,char("bounded_actor_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
auditIdentity=struct('source_directory',string(sourceDirectory),'source_sha256',before.content_tree_sha256, ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'new_simulations',0,'network_training_updates',0,'conclusion_allowed',false);
if diagnoseGradient,auditIdentity.status="GRADIENT_DIAGNOSIS_ONLY_NOT_FULL_AUDIT";end
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,auditIdentity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
directionSave(g,'declaration.mat',struct('identity',auditIdentity,'source_identity',identity, ...
    'source_text',string(fileread(mfilename('fullpath')+".m"))));
batches=cell(1,18); returns=cell(1,18); times=cell(1,18); maxReward=0; maxReturn=0;
for k=1:12
    raw=load(fullfile(calibration,sprintf('raw_%03d.mat',k)),'run');
    saved=load(fullfile(calibration,sprintf('trajectory_%03d.mat',k)),'batch','returns');
    [b,u]=offlineTransitions(raw.run,cfg); assert(isequaln(b,saved.batch) && b.done(end) && sum(b.done)==1);
    gg=zeros(size(b.reward));
    for j=1:numel(gg),gg(j)=sum(double(b.reward(j:end)).*cfg.learn.gamma.^(0:numel(gg)-j));end
    maxReturn=max(maxReturn,max(abs(gg-saved.returns)));
    maxReward=max(maxReward,u.reward_error);
    batches{k}=b; returns{k}=saved.returns; times{k}=u.time.';
end
assert(maxReturn<1e-8);
training=rebuildPairedData(calDecl.plan(1:12,:),batches,returns,times,"TRAIN");
assert(isequaln(training,o.training_data) && isequaln(training,baseline.pair_calibration_optimizer.training_data));
assert(abs(o.return_scale-max(1,sqrt(mean(double(training.returns).^2))))<1e-10);
anchors=policyValues(baseline.actor,training.obs);
assert(isequaln(anchors,o.anchor_actions));
ad=load(fullfile(admissionDirectory,'report.mat'),'report'); directionRows=ad.report.direction.rows;
manualSlopes=zeros(height(directionRows),1); manualQ=manualSlopes; fdError=manualSlopes;
diagnosticRows=table();
for k=1:height(directionRows)
    t=directionRows(k,:); i=t.base_index; j=t.alt_index;
    assert(abs(double(single(anchors(i)+t.probe_offset))-t.probe_action)<1e-12);
    assert(abs(training.returns(j)-training.returns(i)-t.actual_delta_return)<1e-10);
    % A single table action would downcast the concatenation and corrupt the tiny finite difference.
    input=[double(training.obs(:,i));double(t.probe_action)]; net=baseline.("critic"+t.critic);
    assert(isa(input,'double'),'Finite-difference probes must remain double precision.');
    [q,slope,gates]=manualCritic(net,input);
    plus=input; minus=input; plus(end)=plus(end)+1e-6; minus(end)=minus(end)-1e-6;
    [qp,~,gp]=manualCritic(net,plus); [qm,~,gm]=manualCritic(net,minus);
    assert(isequal(gates,gp) && isequal(gates,gm),'Finite difference crosses a ReLU boundary.');
    fd=(qp-qm)/2e-6; fdError(k)=abs(fd-slope)/max(1,abs(slope));
    manualSlopes(k)=slope; manualQ(k)=q;
    assert(sign(slope*t.delta_action)==sign(t.actual_delta_return));
    if diagnoseGradient
        doubleInput=double(input); dp=doubleInput; dm=doubleInput;
        dp(end)=dp(end)+1e-6; dm(end)=dm(end)-1e-6;
        [dq,ds,dg]=manualCritic(net,doubleInput);
        [dqp,~,dgp]=manualCritic(net,dp); [dqm,~,dgm]=manualCritic(net,dm);
        diagnosticRows=[diagnosticRows;table(k,string(class(input)),string(class(q)), ...
            double(plus(end)-input(end)),double(input(end)-minus(end)), ...
            double(q),double(slope),double(fd),dq,ds,(dqp-dqm)/2e-6, ...
            isequal(dg,dgp)&&isequal(dg,dgm),'VariableNames',{'row','original_input_class', ...
            'original_q_class','actual_positive_step','actual_negative_step','original_q', ...
            'original_slope','original_fd','double_q','double_slope','double_fd','double_gates_stable'})]; %#ok<AGROW>
    end
end
slopeError=max(abs(manualSlopes-directionRows.dq_da)./max(1,abs(manualSlopes)));
forwardError=max(abs(manualQ-directionRows.q)./max(1,abs(manualQ)));
if diagnoseGradient
    report=struct('directory',string(directory),'identity',auditIdentity,'original_slope_error',slopeError, ...
        'original_forward_error',forwardError,'original_fd_error',max(fdError), ...
        'directions_aligned',all(directionRows.direction_aligned),'rows',diagnosticRows,'source_rows',directionRows);
    report.double_slope_error=max(abs(diagnosticRows.double_slope-directionRows.dq_da)./max(1,abs(diagnosticRows.double_slope)));
    report.double_forward_error=max(abs(diagnosticRows.double_q-directionRows.q)./max(1,abs(diagnosticRows.double_q)));
    report.double_fd_error=max(abs(diagnosticRows.double_fd-diagnosticRows.double_slope)./max(1,abs(diagnosticRows.double_slope)));
    directionSave(g,'report.mat',struct('report',report));
    target=fullfile(directory,'gradient_diagnosis.csv');
    pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target); writetable(diagnosticRows,target);
    after=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
    assert(string(after.integrity_status)=="MATCH" && after.content_tree_sha256==before.content_tree_sha256);
    pfcs_result_lifecycle('seal',resultRoot,directory,lease);
    disp(rmfield(report,{'rows','source_rows'})); disp(diagnosticRows(1:8,:)); return;
end
assert(slopeError<1e-4 && forwardError<1e-4 && max(fdError)<1e-4 && all(directionRows.direction_aligned));
z=load(fullfile(sourceDirectory,'initialized_state.mat'),'state'); previous=z.state;
assert(isequaln(rmfield(previous,'bounded_actor_optimizer'),baseline));
maxDrift=0; gradientError=0; lossError=0;
for k=1:o.attempts
    z=load(fullfile(sourceDirectory,sprintf('actor_attempt_%03d.mat',k))); next=z.state; rec=z.record;
    assert(rec.attempt==k && rec.accepted_count==next.bounded_actor_optimizer.accepted);
    assert(isequaln(rmfield(next,{'actor','bounded_actor_optimizer'}),rmfield(baseline,'actor')));
    assert(isequaln(next.bounded_actor_optimizer.training_data,training));
    a=policyValues(rec.candidate_actor,training.obs);
    drift=rad2deg(max(abs(a-anchors))*cfg.action_step_rad);
    assert(abs(drift-rec.candidate_command_drift_deg)<1e-10 && isequaln(a,rec.candidate_actions));
    assert(rec.accepted==(all(isfinite(a)) && drift<=.08));
    if rec.accepted
        assert(isequaln(next.actor,rec.candidate_actor)); maxDrift=max(maxDrift,drift);
    else
        assert(isequaln(next.actor,previous.actor) && next.bounded_actor_optimizer.stopped && k==o.attempts);
        assert(isequaln(next.bounded_actor_optimizer.m,previous.bounded_actor_optimizer.m));
    end
    if k==1
        x=double(training.obs(:,o.start_indices)); a0=anchors(o.start_indices);
        [q,slope]=manualCritic(previous.critic1,[x;a0]);
        expectedGradient=directionActorGradient(previous.actor,x,-slope/numel(o.start_indices)/o.return_scale);
        actualGradient=vector(rec.gradient);
        gradientError=norm(expectedGradient-actualGradient)/max(norm(expectedGradient),eps);
        lossError=abs(rec.loss_before+mean(q)/o.return_scale);
        assert(gradientError<1e-4 && lossError<1e-4 && abs(rec.loss_parts(2))<1e-10);
    end
    previous=next;
end
assert(isequaln(previous,candidate) && height(r.updates)==o.attempts);
assert(sum(r.updates.accepted)==o.accepted);
assert(maxDrift<=.08);
rows=table(); allSeries=cell(1,8); maxPolicy=0; maxInitial=0; maxMetric=0; baselineRun=[];
candidateFile=dir(fullfile(sourceDirectory,'candidate_state.mat'));
assert(numel(dir(fullfile(sourceDirectory,'attempt_*.mat')))==r.attempted_trajectories);
for k=1:r.attempted_trajectories
    item=plan(k,:); attemptFile=dir(fullfile(sourceDirectory,sprintf('attempt_%03d.mat',k)));
    assert(candidateFile.datenum<=attemptFile.datenum);
    raw=load(fullfile(sourceDirectory,sprintf('raw_%03d.mat',k)));
    saved=load(fullfile(sourceDirectory,sprintf('trajectory_%03d.mat',k)));
    run=raw.run; assert(isequaln(raw.declaration,item) && isequaln(saved.declaration,item));
    assert(~run.meta.wall_clock_timeout_observed && ~run.meta.training_exploration);
    assert(run.meta.truth_isolation_wiring_verified && run.config.vx_ref_mps==.8 && run.config.initial_s_m==2);
    assert(abs(run.config.initial_ey_m-item.initial_ey_m)<1e-10 && ...
        abs(run.config.initial_epsi_rad-item.initial_epsi_rad)<1e-10 && run.config.random_seed==item.seed);
    assert(string(run.meta.plant_solver)=="ode15s");
    state=candidate;
    if item.policy=="BC",state=baseline;baselineRun=run;end
    assert(isequaln(run.config,baselineRun.config) && isequaln(run.path,baselineRun.path));
    for key=["plant_summary","sensor_summary","plant_solver_settings"]
        assert(isequaln(run.meta.(key),baselineRun.meta.(key)));
    end
    tr=run.logs.policy_trace.values; c=run.logs.controller.values;
    initial=max([max(abs(run.logs.truth.values(1,:)-baselineRun.logs.truth.values(1,:))), ...
        max(abs(run.logs.sensor.values(1,:)-baselineRun.logs.sensor.values(1,:))), ...
        max(abs(tr(1,1:12)-baselineRun.logs.policy_trace.values(1,1:12)))]);
    maxInitial=max(maxInitial,initial);
    active=c(:,11)>.5 & c(:,5)>.5; predicted=zeros(size(tr,1),1);
    predicted(active)=directionActor(state.actor,double(tr(active,1:12).')).';
    maxPolicy=max(maxPolicy,max(abs(predicted-tr(:,13))));
    [b,u]=offlineTransitions(run,cfg); assert(isequaln(b,saved.batch) && b.done(end) && sum(b.done)==1);
    gg=zeros(size(b.reward));
    for j=1:numel(gg),gg(j)=sum(double(b.reward(j:end)).*cfg.learn.gamma.^(0:numel(gg)-j));end
    maxReturn=max(maxReturn,max(abs(gg-saved.returns))); maxReward=max(maxReward,u.reward_error);
    m=pfcs_metrics(run,struct('controllerTsS',cfg.Ts));
    series=pfcs_performance_series(run,m,"METRICS_POLICY"); allSeries{k}=series;
    rmse=sqrt(mean(series.controller.ey_truth_m.^2)); peak=max(abs(series.controller.ey_truth_m));
    maxMetric=max(maxMetric,abs(rmse-m.tracking_true_ey_rmse_m));
    row=item; row.reason=string(run.termination.logical_reason); row.completed=string(m.outcome_status)=="SUCCESS";
    row.completion_percent=m.tracking_path_completion_percent; row.ey_rmse_m=m.tracking_true_ey_rmse_m;
    row.peak_ey_m=peak; row.actual_return=saved.returns(1);
    row.constraint_violations=m.constraint_command_angle_sample_count+m.constraint_command_rate_sample_count+ ...
        m.constraint_physical_angle_sample_count+m.constraint_physical_rate_sample_count;
    rows=[rows;row]; %#ok<AGROW>
end
assert(isequaln(rows,r.rows) && maxInitial<1e-10 && maxPolicy<5e-6 && maxMetric<1e-10 && maxReturn<1e-8);
pairs=table(); acceptance=false;
if height(rows)==8
    b=rows(rows.policy=="BC",:); a=rows(rows.policy=="BOUNDED_ACTOR",:);
    pairs=table(b.initial_ey_m,b.ey_rmse_m,a.ey_rmse_m,100*(1-a.ey_rmse_m./b.ey_rmse_m), ...
        b.peak_ey_m,a.peak_ey_m,'VariableNames',{'initial_ey_m','bc_ey_rmse_m','candidate_ey_rmse_m', ...
        'rmse_improvement_percent','bc_peak_ey_m','candidate_peak_ey_m'});
    acceptance=all(rows.completed) && all(rows.constraint_violations==0) && ...
        mean(a.ey_rmse_m)<=.99*mean(b.ey_rmse_m) && ...
        all(a.ey_rmse_m<=1.05*b.ey_rmse_m) && all(a.peak_ey_m<=1.05*b.peak_ey_m);
end
assert(acceptance==r.acceptance_pass);
report=struct('directory',string(directory),'identity',auditIdentity,'acceptance_pass',acceptance, ...
    'independent_audit_completed',true, ...
    'rows',rows,'paired',pairs,'actor_attempts',o.attempts,'actor_updates',o.accepted, ...
    'max_accepted_training_command_drift_deg',maxDrift,'direction_checks',height(directionRows), ...
    'direction_slope_relative_error',slopeError,'direction_forward_relative_error',forwardError, ...
    'direction_finite_difference_relative_error',max(fdError),'first_actor_gradient_relative_error',gradientError, ...
    'first_loss_error',lossError,'initial_state_error',maxInitial,'frozen_policy_error',maxPolicy, ...
    'reward_error',maxReward,'complete_return_error',maxReturn,'metric_error',maxMetric, ...
    'critic_and_protected_state_unchanged',true,'candidate_fixed_before_validation',true,'policy_replaced',false, ...
    'conclusion_allowed',false);
directionSave(g,'report.mat',struct('report',report));
for item={"trajectories.csv",rows;"paired_tracking.csv",pairs;"gradient_directions.csv",directionRows}.'
    target=fullfile(directory,item{1}); pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
    writetable(item{2},target);
end
if height(rows)==8
    tags=["negative_055","positive_055","negative_080","positive_080"];
    for group=1:4,boundedTrackingPlot(g,allSeries,[2*group-1,2*group],tags(group));end
end
target=fullfile(directory,'README.md'); pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
boundedTrackingReadme(target,report);
after=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(after.integrity_status)=="MATCH" && after.content_tree_sha256==before.content_tree_sha256);
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
fprintf('BOUNDED_ACTOR_AUDIT_DIRECTORY=%s\nBOUNDED_ACTOR_AUDIT_ACCEPTANCE=%d\n',directory,acceptance);
disp(pairs); disp(report);
end

function report=exportBoundedActorTracking(sourceDirectory)
% Export already completed, sealed trajectories without bypassing the audit.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
before=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
z=load(fullfile(sourceDirectory,'report.mat'),'report'); source=z.report;
assert(source.attempted_trajectories==8 && height(source.rows)==8 && source.exception=="");
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(resultRoot,char("bounded_actor_tracking_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('source_directory',string(sourceDirectory),'source_sha256',before.content_tree_sha256, ...
    'status',"TRACKING_EXPORT_WITH_INDEPENDENT_GRADIENT_AUDIT_PENDING", ...
    'new_simulations',0,'network_updates',0,'conclusion_allowed',false);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
series=cell(1,8);
for k=1:8
    z=load(fullfile(sourceDirectory,sprintf('trajectory_%03d.mat',k)),'series');
    series{k}=z.series;
end
tags=["negative_055","positive_055","negative_080","positive_080"];
for group=1:4,boundedTrackingPlot(g,series,[2*group-1,2*group],tags(group));end
b=source.rows(source.rows.policy=="BC",:); a=source.rows(source.rows.policy=="BOUNDED_ACTOR",:);
paired=table(b.initial_ey_m,b.ey_rmse_m,a.ey_rmse_m,100*(1-a.ey_rmse_m./b.ey_rmse_m), ...
    b.peak_ey_m,a.peak_ey_m,'VariableNames',{'initial_ey_m','bc_ey_rmse_m','candidate_ey_rmse_m', ...
    'rmse_improvement_percent','bc_peak_ey_m','candidate_peak_ey_m'});
report=struct('directory',string(directory),'identity',identity,'rows',source.rows,'paired',paired, ...
    'source_acceptance_pass',source.acceptance_pass,'independent_audit_completed',false, ...
    'mean_bc_rmse_m',mean(b.ey_rmse_m),'mean_candidate_rmse_m',mean(a.ey_rmse_m), ...
    'mean_rmse_improvement_percent',100*(1-mean(a.ey_rmse_m)/mean(b.ey_rmse_m)), ...
    'policy_replaced',false,'conclusion_allowed',false);
directionSave(g,'report.mat',struct('report',report));
target=fullfile(directory,'paired_tracking.csv');
pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target); writetable(paired,target);
target=fullfile(directory,'README.md');
pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
fid=fopen(target,'w','n','UTF-8'); fileCleanup=onCleanup(@()fclose(fid));
fprintf(fid,'# 有界 Actor 跟踪对照图（独立梯度审计待完成）\n\n');
fprintf(fid,'这是已封存八条真实跟踪轨迹的图表导出，不是独立审计通过报告。自动梯度与独立计算的一致性核验尚未通过，原因待查；没有修改容差或绕过审计。\n\n');
fprintf(fid,'训练按批准上限执行 30 次 Actor 更新，两个 Critic 及目标网络冻结。四个独立初值，原策略与候选共八条轨迹，全部到达终点且零约束违反；不重新仿真、不重新选择候选。\n\n');
fprintf(fid,'| 初始横向偏差 m | BC 横向 RMSE m | 候选横向 RMSE m | 改善 %% |\n|---:|---:|---:|---:|\n');
for k=1:height(paired)
    p=paired(k,:);fprintf(fid,'| %.2f | %.9f | %.9f | %.6f |\n',p.initial_ey_m, ...
        p.bc_ey_rmse_m,p.candidate_ey_rmse_m,p.rmse_improvement_percent);
end
fprintf(fid,'\n四场平均横向 RMSE：%.12f → %.12f m，改善 %.8f%%；严格低于预声明 1%%，未达到策略替换标准，原策略保留。该差距很小，不把阈值附近的差别解释为显著的性能差异。\n\n', ...
    report.mean_bc_rmse_m,report.mean_candidate_rmse_m,report.mean_rmse_improvement_percent);
fprintf(fid,'四张 600 dpi 图含实际路径、横向/航向误差、命令转角、实际转角与转角速率。横纵坐标未等比例；曲线来源为本轮保存的完整轨迹，非前次首拍替换试验。只覆盖 0.8 m/s 直线四个初值，不是十二场景或正式论文结论。\n');
clear fileCleanup;
after=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(after.integrity_status)=="MATCH" && after.content_tree_sha256==before.content_tree_sha256);
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
fprintf('BOUNDED_TRACKING_DIRECTORY=%s\n',directory); disp(paired);
end

function boundedTrackingPlot(g,series,ids,tag)
f=figure('Visible','off','Color','w','Units','centimeters','Position',[1,1,19,17]);
cleanup=onCleanup(@()close(f)); %#ok<NASGU>
tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
colors=[0,.35,.7;.85,.33,.1]; styles={'-','--'}; names={'Pretrained BC','Bounded Actor'};
for panel=1:6
    nexttile; hold on;
    for j=1:2
        s=series{ids(j)}; t=s.controller.time_from_score_start_s;
        switch panel
            case 1,x=s.truth.control_point_x_m;y=s.truth.control_point_y_m;xl='X (m)';yl='Y (m)';
            case 2,x=t;y=s.controller.ey_truth_m;xl='Time (s)';yl='Lateral error (m)';
            case 3,x=t;y=rad2deg(s.controller.epsi_truth_rad);xl='Time (s)';yl='Heading error (deg)';
            case 4,x=t;y=rad2deg(s.controller.delta_cmd_rad);xl='Time (s)';yl='Steering command (deg)';
            case 5,x=s.truth.time_from_score_start_s;y=rad2deg(s.truth.delta_rad);xl='Time (s)';yl='Actual steering (deg)';
            case 6,x=s.truth.time_from_score_start_s;y=rad2deg(s.truth.delta_dot_rad_s);xl='Time (s)';yl='Actual steering rate (deg/s)';
        end
        plot(x,y,styles{j},'Color',colors(j,:),'LineWidth',1.2,'DisplayName',names{j});
        if string(s.summary.outcome_status)~="SUCCESS"
            plot(x(end),y(end),'x','Color',colors(j,:),'MarkerSize',8,'LineWidth',1.4,'HandleVisibility','off');
        end
    end
    yline(0,'k:','HandleVisibility','off'); grid on; xlabel(xl); ylabel(yl);
    if panel==1,legend('Location','best','FontSize',8);end
end
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',9,'LineWidth',.6);
sgtitle(sprintf('Independent tracking validation | 0.8 m/s | e_y(0)=%+.2f m', ...
    series{ids(1)}.controller.ey_truth_m(1)),'FontSize',11);
target=fullfile(g.directory,tag+".png"); pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
exportgraphics(f,target,'Resolution',600);
end

function boundedTrackingReadme(path,r)
fid=fopen(path,'w','n','UTF-8'); cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'# 有界 Actor 更新与独立跟踪验证\n\n');
fprintf(fid,'独立数值审计已完成；这与下文的控制性能接受判定是两个不同结论。此次仅修正离线核验输入的精度类型，未修改网络、训练方法、容差或已有轨迹。\n\n');
fprintf(fid,'Actor 尝试 %d 次，接受 %d 次；训练观测最大请求命令偏移 %.8f°。两个在线 Critic、目标网络、原 TD3 优化器、回放、计数、配置、奖励、Plant 与 MPC 冻结。仅保存候选，不替换原策略，也不是直接恢复联合 TD3 训练。\n\n', ...
    r.actor_attempts,r.actor_updates,r.max_accepted_training_command_drift_deg);
fprintf(fid,'目标：四个已有成对监督训练起点的负平均 Q1 / 训练回报 RMS，加十二条训练轨迹全部观测相对冻结 BC 的动作偏移平方均值 / 归一化偏移上限平方。学习率 2e-5、全批量、专用 Adam、最多 30 次，超出 0.08° 拒绝该步并停止；候选在验证采集前固定，不用验证选检查点。\n\n');
fprintf(fid,'| 初始横向偏差 m | BC 横向 RMSE m | 候选横向 RMSE m | 改善 %% | BC 最大误差 m | 候选最大误差 m |\n|---:|---:|---:|---:|---:|---:|\n');
for k=1:height(r.paired)
    p=r.paired(k,:);fprintf(fid,'| %.2f | %.9f | %.9f | %.4f | %.9f | %.9f |\n', ...
        p.initial_ey_m,p.bc_ey_rmse_m,p.candidate_ey_rmse_m,p.rmse_improvement_percent,p.bc_peak_ey_m,p.candidate_peak_ey_m);
end
fprintf(fid,'\n预声明验收通过：%d。条件为八条对照全部完成且零约束违反、四场平均横向 RMSE 至少下降 1%%、任何单场横向 RMSE 和最大误差不恶化超过 5%%。失败如有按实际终止保存，不删除。\n\n',r.acceptance_pass);
fprintf(fid,'独立核验：48 项局部方向一致；自动梯度与独立代数相对误差 %.3g、双精度有限差分相对误差 %.3g、首步 Actor 梯度独立链式求导相对误差 %.3g。初始状态最大差 %.3g、冻结策略动作复现差 %.3g、奖励重算差 %.3g、完整回报重算差 %.3g、跟踪 RMSE 重算差 %.3g。\n\n', ...
    r.direction_slope_relative_error,r.direction_finite_difference_relative_error,r.first_actor_gradient_relative_error, ...
    r.initial_state_error,r.frozen_policy_error,r.reward_error,r.complete_return_error,r.metric_error);
fprintf(fid,'边界：仅 0.8 m/s 直线的四个新初值；不是十二场景或正式论文结论。训练观测上的 0.08° 是相同观测和相同上一命令下的请求命令差，不是闭环累计命令差上界，也不是全状态空间保证。Truth 只用于 Analysis；四张图为本次实际 BC 与候选完整轨迹，横纵坐标未等比例，旧结果全部保留。\n');
end
% END BOUNDED ACTOR AUDIT

function report=auditPairedCalibration(sourceDirectory)
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
before=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
z=load(fullfile(sourceDirectory,'report.mat'),'report'); r=z.report;
decl=load(fullfile(sourceDirectory,'declaration.mat'));
a=load(fullfile(sourceDirectory,'initial_state.mat'),'state'); initial=a.state;
a=load(fullfile(sourceDirectory,'calibrated_state.mat')); final=a.state;
assert(r.stop_reason=="COMPLETED" && r.attempted_trajectories==18 && ...
    r.critic_updates_each==3000 && r.actor_updates==0 && a.validation_not_yet_collected);
assert(isequaln(rmfield(final,{'critic1','critic2','pair_calibration_optimizer'}), ...
    rmfield(initial,{'critic1','critic2'})));
assert(final.pair_calibration_optimizer.step==3000);
cfg=initial.cfg; plan=decl.plan;
assert(height(plan)==18 && isequal(plan.action_offset,repmat([0;-.05;.05],6,1)) && ...
    isequal(plan.initial_ey_m,repelem([-.4;.4;-.9;.9;-.65;.65],3)));
assert(all(plan.role(1:12)=="TRAIN") && all(plan.role(13:18)=="VALIDATION"));
assert(all(abs(plan.initial_epsi_rad(1:12)-sign(plan.initial_ey_m(1:12))*deg2rad(3))<1e-12));
assert(all(abs(plan.initial_epsi_rad(13:18)+sign(plan.initial_ey_m(13:18))*deg2rad(4))<1e-12));
assert(numel(dir(fullfile(sourceDirectory,'attempt_*.mat')))==18);
for k=1:numel(decl.runtime)
    assert(decl.runtime(k).text==string(fileread(fullfile(root,decl.runtime(k).path))));
end
assert(decl.source_text==string(fileread(fullfile(root,'run_rl_td3_local_action_diagnosis.m'))));
% The approved learner change is an opt-in addition, not a TD3 rewrite.
oldDeclaration=load(fullfile(decl.identity.source_directory,'declaration.mat'),'source_files');
oldLearner=oldDeclaration.source_files(string({oldDeclaration.source_files.name})=="rl_td3_preview_learner.m").text;
currentLearner=string(fileread(fullfile(root,'src','rl_td3_preview_learner.m')));
currentLearner=replace(currentLearner,sprintf('\r\n'),newline);
originalLearner=replace(string(oldLearner),sprintf('\r\n'),newline);
extraCases=join(["    case ""pair_calibration_scales"""; ...
    "        varargout = {pairCalibrationScales(varargin{:})};"; ...
    "    case ""calibrate_action_pairs"""; ...
    "        [varargout{1:nargout}] = calibrateActionPairs(varargin{:});";""],newline);
currentLearner=erase(currentLearner,extraCases);
currentLearner=regexprep(currentLearner, ...
    '(?s)function scales=pairCalibrationScales\(data\).*?(?=function \[s,losses\]=calibrateCritics\(s,data,count\))','');
assert(strip(currentLearner)==strip(originalLearner),'Existing TD3 behavior changed outside the new branch.');
origin=pfcs_result_lifecycle('inspect',fileparts(decl.identity.source_directory),decl.identity.source_directory);
assert(string(origin.integrity_status)=="MATCH" && origin.content_tree_sha256==decl.identity.source_sha256);
diagnostic=pfcs_result_lifecycle('inspect',fileparts(decl.identity.diagnostic_directory),decl.identity.diagnostic_directory);
assert(string(diagnostic.integrity_status)=="MATCH" && diagnostic.content_tree_sha256==decl.identity.diagnostic_sha256);
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(resultRoot,char("pair_calibration_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('schema_version',"PFCS_RL_PAIRED_CALIBRATION_AUDIT_V1", ...
    'source_directory',string(sourceDirectory),'source_sha256',before.content_tree_sha256, ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false,'new_simulations',0,'optimizer_updates',0);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
directionSave(g,'declaration.mat',struct('identity',identity,'plan',plan, ...
    'source_text',string(fileread(mfilename('fullpath')+".m"))));
batches=cell(1,18); returns=cell(1,18); times=cell(1,18); series=cell(1,18);
rows=table(); maxInitial=0; maxPolicy=0; maxReward=0; maxReturn=0; maxMetric=0; baseline=[];
for k=1:18
    p=plan(k,:); raw=load(fullfile(sourceDirectory,sprintf('raw_%03d.mat',k)));
    saved=load(fullfile(sourceDirectory,sprintf('trajectory_%03d.mat',k)));
    assert(isequaln(p,raw.declaration) && isequaln(p,saved.declaration));
    run=raw.run;
    if p.action_offset==0,baseline=run;end
    assert(isequaln(run.config,baseline.config) && isequaln(run.path,baseline.path) && isequaln(run.refCfg,baseline.refCfg));
    assert(run.config.initial_ey_m==p.initial_ey_m && run.config.initial_epsi_rad==p.initial_epsi_rad && ...
        run.config.random_seed==p.seed && run.config.vx_ref_mps==.8 && run.config.initial_s_m==2);
    assert(~run.meta.training_exploration && ~run.meta.wall_clock_timeout_observed && run.meta.truth_isolation_wiring_verified);
    initialError=max(abs([run.logs.truth.values(1,:)-baseline.logs.truth.values(1,:), ...
        run.logs.sensor.values(1,:)-baseline.logs.sensor.values(1,:), ...
        run.logs.policy_trace.values(1,1:12)-baseline.logs.policy_trace.values(1,1:12)]));
    assert(initialError<1e-10); maxInitial=max(maxInitial,initialError);
    tr=run.logs.policy_trace.values; t=run.logs.policy_trace.t; c=run.logs.controller.values;
    active=c(:,11)>.5 & c(:,5)>.5; predicted=zeros(size(t));
    predicted(active)=policyValues(initial.actor,tr(active,1:12).').';
    expectedFirst=min(max(predicted(1)+p.action_offset,-1),1);
    predicted(1)=expectedFirst;
    policyError=max(abs(min(max(predicted,-1),1)-tr(:,13)));
    assert(t(1)==0 && sum(abs(t)<1e-10)==1 && policyError<5e-6);
    assert(max(abs(tr(2:end,8)*cfg.action_upper_rad-tr(1:end-1,14)))<1e-7);
    maxPolicy=max(maxPolicy,policyError);
    [batch,detail]=offlineTransitions(run,cfg);
    assert(isequaln(batch,saved.batch) && sum(batch.done)==1 && batch.done(end));
    G=rl_td3_preview_learner('complete_returns',batch,cfg.learn.gamma); n=numel(G);
    finiteSum=zeros(1,n);
    for ii=1:n,finiteSum(ii)=sum(cfg.learn.gamma.^(0:n-ii).*double(batch.reward(ii:end)));end
    maxReturn=max([maxReturn,max(abs(G-finiteSum)),max(abs(G-saved.returns))]);
    maxReward=max(maxReward,detail.reward_error);
    assert(max(abs(detail.time(:).'-((0:n-1)*cfg.Ts)))<1e-8);
    batches{k}=batch; returns{k}=G; times{k}=detail.time(:).';
    m=pfcs_metrics(run,struct('controllerTsS',cfg.Ts));
    maxMetric=max(maxMetric,abs(m.tracking_true_ey_rmse_m-saved.metrics.tracking_true_ey_rmse_m));
    series{k}=pfcs_performance_series(run,m,"METRICS_POLICY");
    row=p; row.first_action=tr(1,13); row.completed=string(m.outcome_status)=="SUCCESS";
    row.reason=string(run.termination.logical_reason); row.completion_percent=m.tracking_path_completion_percent;
    row.ey_rmse_m=m.tracking_true_ey_rmse_m; row.ey_peak_m=m.tracking_true_ey_peak_abs_m;
    row.epsi_rmse_rad=m.tracking_true_epsi_rmse_rad; row.actual_return=G(1);
    row.constraint_violations=m.constraint_command_angle_sample_count+m.constraint_command_rate_sample_count+ ...
        m.constraint_physical_angle_sample_count+m.constraint_physical_rate_sample_count;
    rows=[rows;row]; %#ok<AGROW>
end
assert(maxReturn<1e-8 && maxReward<1e-5 && maxMetric<1e-10);
training=rebuildPairedData(plan(1:12,:),batches,returns,times,"TRAIN");
validation=rebuildPairedData(plan(13:18,:),batches,returns,times,"VALIDATION");
a=load(fullfile(sourceDirectory,'training_data.mat')); b=load(fullfile(sourceDirectory,'validation_data.mat'));
assert(isequaln(training,a.data) && isequaln(validation,b.data) && a.frozen_before_updates);
assert(isempty(intersect(training.trajectory_id,validation.trajectory_id)));
i=training.pairs.base_index; j=training.pairs.alt_index;
scales=struct('return_scale',max(1,sqrt(mean(training.returns.^2))), ...
    'difference_scale',max(1,sqrt(mean((training.returns(j)-training.returns(i)).^2))), ...
    'source_role',"TRAIN",'absolute_weight',1,'difference_weight',1);
assert(isequaln(scales,a.scales) && isequaln(scales,final.pair_calibration_optimizer.scales));
assert(isequaln(final.pair_calibration_optimizer.training_data,training));
firstLossError=0;
for checkpoint=1:6
    c=load(fullfile(sourceDirectory,sprintf('checkpoint_%04d.mat',checkpoint*500)));
    assert(c.state.pair_calibration_optimizer.step==500*checkpoint && ...
        isequaln(c.state.pair_calibration_optimizer.training_data,training));
    assert(isequaln(rmfield(c.state,{'critic1','critic2','pair_calibration_optimizer'}), ...
        rmfield(initial,{'critic1','critic2'})));
    assert(isequaln(c.detail.scales,scales) && isequal(c.detail.pair_base_indices,i) && isequal(c.detail.pair_alt_indices,j));
    assert(isequal(size(c.detail.absolute_indices),[500,128]) && ...
        all(c.detail.absolute_indices>=1 & c.detail.absolute_indices<=size(training.obs,2),'all'));
    if checkpoint==1
        id=double(c.detail.absolute_indices(1,:));
        for critic=1:2
            q=policyValues(initial.("critic"+critic),[training.obs;training.action]);
            absolute=mean(((q(id)-training.returns(id))/scales.return_scale).^2);
            relative=mean(((q(j)-q(i)-(training.returns(j)-training.returns(i)))/scales.difference_scale).^2);
            expected=[absolute+relative,absolute,relative];
            actual=c.losses(1,[critic,1+2*critic,2+2*critic]);
            firstLossError=max(firstLossError,max(abs(actual-expected)./max(1,abs(expected))));
        end
    end
    if checkpoint==6,assert(isequaln(c.state,final));end
end
assert(firstLossError<1e-4);
f=dir(fullfile(sourceDirectory,'calibrated_state.mat')); v=dir(fullfile(sourceDirectory,'attempt_013.mat'));
assert(f.datenum<=v.datenum,'Final checkpoint must precede validation collection.');
evaluation=table(); pairRows=table(); acceptance=true;
for role=["TRAIN","VALIDATION"]
    data=training; if role=="VALIDATION",data=validation;end
    i=data.pairs.base_index; j=data.pairs.alt_index; actual=data.returns(j)-data.returns(i);
    resolved=abs(actual)>decl.identity.ranking_tolerance;
    metrics=zeros(2,2,3);
    for stage=1:2
        state=initial; label="before"; if stage==2,state=final;label="after";end
        for critic=1:2
            q=policyValues(state.("critic"+critic),[data.obs;data.action]); difference=q(j)-q(i);
            values=[sqrt(mean((q-data.returns).^2)),sqrt(mean((difference-actual).^2)), ...
                sum(sign(difference(resolved))==sign(actual(resolved)))];
            metrics(stage,critic,:)=values;
            evaluation=[evaluation;table(role,label,critic,size(data.obs,2),numel(i),sum(resolved), ...
                values(1),values(2),values(3),'VariableNames',{'role','stage','critic','samples','pairs', ...
                'resolved_pairs','return_rmse','difference_rmse','correct_pairs'})]; %#ok<AGROW>
            for n=1:numel(i)
                alt=data.trajectory_id(j(n)); pp=plan(plan.trajectory_id==alt,:);
                pairRows=[pairRows;table(role,label,critic,pp.group_id,pp.initial_ey_m,pp.action_offset, ...
                    actual(n),difference(n),logical(resolved(n)),sign(difference(n))==sign(actual(n)), ...
                    'VariableNames',{'role','stage','critic','group_id','initial_ey_m','action_offset', ...
                    'actual_difference','predicted_difference','resolved','sign_agrees'})]; %#ok<AGROW>
            end
        end
    end
    if role=="VALIDATION"
        acceptance=all(metrics(2,:,2)<metrics(1,:,2)) && ...
            all(metrics(2,:,1)<=decl.identity.absolute_rmse_max_ratio*metrics(1,:,1)) && ...
            sum(resolved)>0 && all(metrics(2,:,3)==sum(resolved));
        criteria=table((1:2).',squeeze(metrics(2,:,3)).'==sum(resolved), ...
            squeeze(metrics(2,:,2)).'<squeeze(metrics(1,:,2)).', ...
            squeeze(metrics(2,:,1)).'<=decl.identity.absolute_rmse_max_ratio*squeeze(metrics(1,:,1)).', ...
            'VariableNames',{'critic','all_directions_correct','difference_rmse_decreased','return_rmse_within_limit'});
    end
end
assert(acceptance==r.acceptance_pass);
after=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(after.integrity_status)=="MATCH" && after.content_tree_sha256==before.content_tree_sha256);
report=struct('directory',string(directory),'identity',identity,'evaluation',evaluation, ...
    'pair_rows',pairRows,'trajectories',rows,'criteria',criteria,'acceptance_pass',acceptance, ...
    'scales',scales,'max_initial_error',maxInitial,'max_policy_error',maxPolicy, ...
    'max_reward_error',maxReward,'max_return_error',maxReturn,'max_metric_error',maxMetric, ...
    'first_loss_relative_error',firstLossError,'actor_unchanged',true,'sources_unchanged',true, ...
    'critic_updates_each',3000,'conclusion_allowed',false);
directionSave(g,'report.mat',struct('report',report));
exports={"evaluation.csv",evaluation;"action_pairs.csv",pairRows;"trajectories.csv",rows;"criteria.csv",criteria};
for k=1:size(exports,1)
    target=fullfile(directory,exports{k,1});
    pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target); writetable(exports{k,2},target);
end
pairedValidationPlot(g,series,[13,14,15],"negative_validation");
pairedValidationPlot(g,series,[16,17,18],"positive_validation");
target=fullfile(directory,'README.md'); pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
pairedCalibrationReadme(target,report);
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
fprintf('PAIRED_CALIBRATION_AUDIT_DIRECTORY=%s\n',directory);
disp(evaluation); disp(criteria); fprintf('INDEPENDENT_ACCEPTANCE=%d\n',acceptance);
end

function data=rebuildPairedData(plan,batches,returns,times,role)
data=struct('role',string(role),'obs',zeros(12,0,'single'),'action',zeros(1,0,'single'), ...
    'returns',zeros(1,0),'time',zeros(1,0),'intervened',false(1,0),'trajectory_id',zeros(1,0), ...
    'pairs',struct('base_index',zeros(1,0),'alt_index',zeros(1,0)));
starts=zeros(1,18);
for k=1:height(plan)
    p=plan(k,:); id=p.trajectory_id; b=batches{id}; n=size(b.obs,2);
    assert(max(abs(times{id}-(0:n-1)*.2))<1e-8);
    starts(id)=size(data.obs,2)+1;
    data.obs=[data.obs,b.obs]; data.action=[data.action,b.action]; %#ok<AGROW>
    data.returns=[data.returns,returns{id}]; data.time=[data.time,(0:n-1)*.2]; %#ok<AGROW>
    data.intervened=[data.intervened,p.action_offset~=0,false(1,n-1)]; %#ok<AGROW>
    data.trajectory_id=[data.trajectory_id,repmat(id,1,n)]; %#ok<AGROW>
end
for group=unique(plan.group_id).'
    pp=plan(plan.group_id==group,:);
    data.pairs.base_index=[data.pairs.base_index,repmat(starts(pp.trajectory_id(pp.action_offset==0)),1,2)]; %#ok<AGROW>
    data.pairs.alt_index=[data.pairs.alt_index,starts(pp.trajectory_id(pp.action_offset~=0))]; %#ok<AGROW>
end
end

function pairedValidationPlot(g,series,ids,tag)
f=figure('Visible','off','Color','w','Units','centimeters','Position',[1,1,19,17]);
cleanup=onCleanup(@()close(f)); %#ok<NASGU>
tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
colors=[0,.35,.7;.85,.33,.1;.45,.2,.6]; styles={'-','--','-.'};
names={'BC first action','First action: BC - 0.05','First action: BC + 0.05'};
for panel=1:6
    nexttile; hold on;
    for j=1:3
        s=series{ids(j)}; t=s.controller.time_from_score_start_s;
        switch panel
            case 1,x=s.truth.control_point_x_m;y=s.truth.control_point_y_m;xl='X (m)';yl='Y (m)';
            case 2,x=t;y=s.controller.ey_truth_m;xl='Time (s)';yl='Lateral error (m)';
            case 3,x=t;y=rad2deg(s.controller.epsi_truth_rad);xl='Time (s)';yl='Heading error (deg)';
            case 4,x=t;y=rad2deg(s.controller.delta_cmd_rad);xl='Time (s)';yl='Steering command (deg)';
            case 5,x=s.truth.time_from_score_start_s;y=rad2deg(s.truth.delta_rad);xl='Time (s)';yl='Actual steering (deg)';
            case 6,x=s.truth.time_from_score_start_s;y=rad2deg(s.truth.delta_dot_rad_s);xl='Time (s)';yl='Actual steering rate (deg/s)';
        end
        plot(x,y,styles{j},'Color',colors(j,:),'LineWidth',1.2,'DisplayName',names{j});
        if string(s.summary.outcome_status)~="SUCCESS"
            plot(x(end),y(end),'x','Color',colors(j,:),'MarkerSize',8,'LineWidth',1.4,'HandleVisibility','off');
        end
    end
    yline(0,'k:','HandleVisibility','off');grid on;xlabel(xl);ylabel(yl);
    if panel==1,legend('Location','best','FontSize',7);end
end
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',9,'LineWidth',.6);
sgtitle(sprintf('Frozen BC validation | 0.8 m/s | e_y(0)=%+.2f m', ...
    series{ids(1)}.controller.ey_truth_m(1)),'FontSize',11);
target=fullfile(g.directory,tag+".png"); pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
exportgraphics(f,target,'Resolution',600);
end

function pairedCalibrationReadme(path,r)
fid=fopen(path,'w','n','UTF-8'); assert(fid>=0); cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'# 成对动作价值校准与冻结验证\n\n');
fprintf(fid,'本包仅校准两个在线 Critic，各固定 3000 次更新。Actor、目标网络、原 TD3 优化器、回放和计数保持不变；网络结构、奖励、Plant、两套 MPC、测量与约束未改。不是新的 Actor 训练或可直接续训的 TD3 检查点。\n\n');
fprintf(fid,'新增十八条 0.8 m/s 直线轨迹：训练四初值（±0.4 / ±0.9 m，同号航向 3°）、验证两初值（±0.65 m，反号航向 4°），每个初值为 BC 首拍、归一化首拍减 0.05、加 0.05，之后均运行同一 BC。旧诊断样本没有进入新训练。最终校准状态在验证采集之前固定。\n\n');
fprintf(fid,'校准损失为两个等权项：完整回报残差平方除以训练回报 RMS 的平方，以及成对回报差残差平方除以训练回报差 RMS 的平方；两个尺度下限均为 1。实际尺度 %.9g / %.9g，只由训练样本计算。绝对项每步均匀采样 128 个转移，成对项每步使用全部八对训练首拍。原学习率 3e-4，独立 Adam，无 Actor/目标网络更新、无验证选模或追加训练。\n\n',r.scales.return_scale,r.scales.difference_scale);
fprintf(fid,'| 数据 | Critic | 阶段 | 完整回报 RMSE | 动作价值差 RMSE | 可区分动作对排序正确数 |\n|---|---:|---|---:|---:|---:|\n');
for k=1:height(r.evaluation)
    x=r.evaluation(k,:);fprintf(fid,'| %s | %d | %s | %.9g | %.9g | %d/%d |\n', ...
        x.role,x.critic,x.stage,x.return_rmse,x.difference_rmse,x.correct_pairs,x.resolved_pairs);
end
fprintf(fid,'\n试验性验收结果：%d。两个 Critic 必须同时满足：验证可区分对全部方向正确、差值 RMSE 下降、完整回报 RMSE 不超过校准前 110%%。没有为通过而修改判别下限或阈值。1e-4 仅为数值可区分下限，不是统计显著性或积分误差置信界。\n\n',r.acceptance_pass);
fprintf(fid,'十八条中到达终点 %d 条；约束违反轨迹 %d 条。完整终止包括失败，不删除失败记录，不把时间截断伪装成完整回报。\n\n',sum(r.trajectories.completed),sum(r.trajectories.constraint_violations>0));
fprintf(fid,'初始配对状态/观测最大差 %.9g；冻结 Actor 逐拍动作重建最大差 %.9g；奖励重算差 %.9g；回报有限和最大差 %.9g；指标 RMSE 差 %.9g；首步校准损失独立重建最大相对差 %.9g。\n\n', ...
    r.max_initial_error,r.max_policy_error,r.max_reward_error,r.max_return_error,r.max_metric_error,r.first_loss_relative_error);
fprintf(fid,'本轮验证仅两个初始条件的四对首拍，不能推广到整个状态动作空间。成对回报是相同冻结 BC 后续策略下的确定性有限动作差，不等于无穷小导数或任意 TD3 目标平滑策略的价值真值。采集与控制仍只使用 Sensor 观测；Truth 仅用于 Analysis。\n\n');
fprintf(fid,'两张控制图是冻结 BC 在独立验证条件下的轨迹、横向/航向误差、命令和实际转角及转角速率，三条线只区别首拍；不是 Critic 校准前后控制性能对比。Actor 没变，不能声称校准改善了跟踪。图中轨迹横纵坐标未等比例，失败终点如有则保留叉号。\n\n');
fprintf(fid,'来源：%s。所有旧结果保留，本包无策略替换、不启动十二场景矩阵，正式结论资格保持 false。\n',r.identity.source_directory);
end


function report=auditLocalAction(sourceDirectory)
% Independent reconstruction of first-action comparisons; no simulation.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
before=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
z=load(fullfile(sourceDirectory,'report.mat'),'report'); rr=z.report;
decl=load(fullfile(sourceDirectory,'declaration.mat'));
assert(rr.attempted_trajectories==6 && rr.verified_pairs==6 && ...
    rr.networks_and_sources_unchanged && rr.stop_reason=="COMPLETED");
original=decl.identity.source_directory;
originalBefore=pfcs_result_lifecycle('inspect',fileparts(original),original);
assert(string(originalBefore.integrity_status)=="MATCH" && ...
    originalBefore.content_tree_sha256==decl.identity.source_sha256);
states=cell(1,3);
for v=1:3
    s=load(fullfile(original,decl.identity.checkpoints(v)),'state'); states{v}=s.state;
end
for k=1:numel(decl.runtime)
    assert(decl.runtime(k).text==string(fileread(fullfile(root,decl.runtime(k).path))));
end
assert(decl.source_text==string(fileread(fullfile(root,'run_rl_td3_local_action_diagnosis.m'))));
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(resultRoot,char("local_action_audit_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('schema_version',"PFCS_RL_LOCAL_ACTION_AUDIT_V1",'source_directory',string(sourceDirectory), ...
    'source_sha256',before.content_tree_sha256,'original_directory',original, ...
    'original_sha256',originalBefore.content_tree_sha256,'status',"EXPLORATORY_NOT_OFFICIAL", ...
    'new_simulations',0,'optimizer_updates',0,'conclusion_allowed',false);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
g=struct('root',resultRoot,'directory',directory,'lease',lease);
directionSave(g,'declaration.mat',struct('identity',identity,'plan',decl.plan, ...
    'source_text',string(fileread(mfilename('fullpath')+".m"))));
pairs=table(); trajectories=table(); sampleRows=table(); series=cell(6,2);
maxReward=0; maxReturn=0; maxPolicy=0; maxInitial=0; maxSaved=0;
for k=1:6
    p=decl.plan(k,:); state=states{p.checkpoint}; cfg=state.cfg;
    a=load(fullfile(original,sprintf('raw_%03d.mat',p.baseline_id)));
    b=load(fullfile(sourceDirectory,sprintf('raw_pair_%02d.mat',k)));
    saved=load(fullfile(sourceDirectory,sprintf('trajectory_pair_%02d.mat',k)));
    assert(isequaln(p,b.pair) && isequaln(p,saved.pair));
    assert(isequaln(a.run.config,b.run.config) && isequaln(a.run.path,b.run.path) && isequaln(a.run.refCfg,b.run.refCfg));
    for name=["plant_summary","sensor_summary","plant_solver_settings"]
        assert(isequaln(a.run.meta.(name),b.run.meta.(name)));
    end
    initialError=max(abs([a.run.logs.truth.values(1,:)-b.run.logs.truth.values(1,:), ...
        a.run.logs.sensor.values(1,:)-b.run.logs.sensor.values(1,:), ...
        a.run.logs.policy_trace.values(1,1:12)-b.run.logs.policy_trace.values(1,1:12)]));
    assert(initialError<1e-10); maxInitial=max(maxInitial,initialError);
    runs={a.run,b.run}; G0=zeros(1,2); metrics=cell(1,2); settle=nan(1,2);
    for j=1:2
        run=runs{j}; [batch,detail]=offlineTransitions(run,cfg);
        assert(~run.meta.training_exploration && ~run.meta.wall_clock_timeout_observed);
        assert(sum(batch.done)==1 && batch.done(end));
        G=rl_td3_preview_learner('complete_returns',batch,cfg.learn.gamma); n=numel(G);
        explicit=zeros(1,n);
        for ii=1:n,explicit(ii)=sum(cfg.learn.gamma.^(0:n-ii).*double(batch.reward(ii:end)));end
        maxReturn=max(maxReturn,max(abs(G-explicit))); maxReward=max(maxReward,detail.reward_error);
        tr=run.logs.policy_trace.values; t=run.logs.policy_trace.t; c=run.logs.controller.values;
        active=c(:,11)>.5 & c(:,5)>.5; prediction=zeros(size(t));
        prediction(active)=policyValues(state.actor,tr(active,1:12).').';
        if j==2,prediction(1)=p.substitute_action;end
        policyError=max(abs(min(max(prediction,-1),1)-tr(:,13)));
        assert(t(1)==0 && sum(abs(t)<1e-10)==1 && policyError<5e-6);
        maxPolicy=max(maxPolicy,policyError);
        assert(max(abs(tr(2:end,8)*cfg.action_upper_rad-tr(1:end-1,14)))<1e-7);
        if j==2
            assert(isequaln(batch,saved.batch)); maxSaved=max(maxSaved,max(abs(G-saved.returns)));
        end
        G0(j)=G(1); m=pfcs_metrics(run,struct('controllerTsS',cfg.Ts)); metrics{j}=m;
        series{k,j}=pfcs_performance_series(run,m,"METRICS_POLICY");
        ss=series{k,j}; inside=abs(ss.controller.ey_truth_m)<=.1;
        lastBad=find(~inside,1,'last'); complete=string(m.outcome_status)=="SUCCESS";
        if complete
            if isempty(lastBad),settle(j)=0;
            elseif lastBad<numel(inside),settle(j)=ss.controller.time_from_score_start_s(lastBad+1);end
        end
        violation=m.constraint_command_angle_sample_count+m.constraint_command_rate_sample_count+ ...
            m.constraint_physical_angle_sample_count+m.constraint_physical_rate_sample_count;
        trajectories=[trajectories;table(k,p.continuation_policy,p.initial_ey_m,j==2, ...
            string(run.termination.logical_reason),complete,m.tracking_path_completion_percent, ...
            m.tracking_true_ey_rmse_m,m.tracking_true_ey_peak_abs_m,m.tracking_true_epsi_rmse_rad, ...
            settle(j),G(1),violation,policyError, ...
            'VariableNames',{'pair_id','continuation_policy','initial_ey_m','first_action_replaced', ...
            'reason','completed','completion_percent','ey_rmse_m','ey_peak_m','epsi_rmse_rad', ...
            'settling_0p1m_s','actual_return','constraint_violations','policy_error'})]; %#ok<AGROW>
        sampleRows=[sampleRows;table(repmat(k,n,1),repmat(j==2,n,1), ...
            detail.time(:),double(batch.action(:)),double(batch.reward(:)),G(:), ...
            'VariableNames',{'pair_id','first_action_replaced','time_s','action','reward','return'})]; %#ok<AGROW>
    end
    x=a.run.logs.policy_trace.values(1,1:12).';
    qb=policyValues(state.critic1,[x,x;p.baseline_action,p.substitute_action]);
    q2=policyValues(state.critic2,[x,x;p.baseline_action,p.substitute_action]);
    assert(max(abs(qb-[p.q1_baseline,p.q1_substitute]))<1e-6 && ...
        max(abs(q2-[p.q2_baseline,p.q2_substitute]))<1e-6);
    row=p; row.baseline_return=G0(1); row.substitute_return=G0(2);
    row.actual_advantage=G0(2)-G0(1); row.q1_advantage=qb(2)-qb(1); row.q2_advantage=q2(2)-q2(1);
    row.command_change_deg=rad2deg(cfg.action_step_rad*(p.substitute_action-p.baseline_action));
    row.baseline_ey_rmse_m=metrics{1}.tracking_true_ey_rmse_m;
    row.substitute_ey_rmse_m=metrics{2}.tracking_true_ey_rmse_m;
    row.baseline_settling_s=settle(1); row.substitute_settling_s=settle(2);
    floor=decl.identity.numerical_ranking_floor;
    row.ranking_resolved=abs(row.actual_advantage)>floor && abs(row.q1_advantage)>floor && abs(row.q2_advantage)>floor;
    row.q1_sign_agrees=sign(row.actual_advantage)==sign(row.q1_advantage);
    row.q2_sign_agrees=sign(row.actual_advantage)==sign(row.q2_advantage);
    pairs=[pairs;row]; %#ok<AGROW>
end
assert(maxReturn<1e-8 && maxReward<1e-5 && maxSaved<1e-10);
after=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
originalAfter=pfcs_result_lifecycle('inspect',fileparts(original),original);
assert(string(after.integrity_status)=="MATCH" && before.content_tree_sha256==after.content_tree_sha256);
assert(string(originalAfter.integrity_status)=="MATCH" && originalBefore.content_tree_sha256==originalAfter.content_tree_sha256);
report=struct('directory',string(directory),'identity',identity,'pairs',pairs, ...
    'trajectories',trajectories,'max_reward_error',maxReward,'max_return_error',maxReturn, ...
    'max_policy_error',maxPolicy,'max_initial_error',maxInitial,'max_saved_return_error',maxSaved, ...
    'sources_unchanged',true,'conclusion_allowed',false);
directionSave(g,'report.mat',struct('report',report));
exports={"pairs.csv",pairs;"trajectories.csv",trajectories;"return_samples.csv",sampleRows};
for ii=1:size(exports,1)
    target=fullfile(directory,exports{ii,1}); pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
    writetable(exports{ii,2},target);
end
localActionPlot(g,series,pairs,[1,3,5],"negative_first_action");
localActionPlot(g,series,pairs,[2,4,6],"positive_first_action");
target=fullfile(directory,'README.md'); pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
localActionReadme(target,report);
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
fprintf('LOCAL_ACTION_AUDIT_DIRECTORY=%s\n',directory);
disp(pairs(:,{'continuation_policy','initial_ey_m','command_change_deg','actual_advantage','q1_advantage','q2_advantage','q1_sign_agrees','q2_sign_agrees'}));
end

function localActionPlot(g,series,pairs,ids,tag)
f=figure('Visible','off','Color','w','Units','centimeters','Position',[1,1,23,20]);
cleanup=onCleanup(@()close(f)); %#ok<NASGU>
tiledlayout(3,3,'TileSpacing','compact','Padding','compact');
colors=[0,.35,.7;.85,.33,.1]; styles={'-','--'}; labels={'Original first action','Replaced first action'};
for row=1:3
    k=ids(row);
    for column=1:3
        nexttile; hold on;
        for j=1:2
            s=series{k,j};
            switch column
                case 1,x=s.truth.control_point_x_m; y=s.truth.control_point_y_m; xl='X (m)';yl='Y (m)';
                case 2,x=s.controller.time_from_score_start_s; y=s.controller.ey_truth_m;xl='Time (s)';yl='Lateral error (m)';
                case 3,x=s.truth.time_from_score_start_s;y=rad2deg(s.truth.delta_rad);xl='Time (s)';yl='Actual steering (deg)';
            end
            plot(x,y,styles{j},'Color',colors(j,:),'LineWidth',1.2,'DisplayName',labels{j});
            if string(s.summary.outcome_status)~="SUCCESS"
                plot(x(end),y(end),'x','Color',colors(j,:),'MarkerSize',7,'LineWidth',1.3,'HandleVisibility','off');
            end
        end
        yline(0,'k:','HandleVisibility','off');grid on;box on;xlabel(xl);ylabel(yl);
        title(strrep(pairs.continuation_policy(k),"_"," "),'Interpreter','none');
        if row==1 && column==1,legend('Location','best','FontSize',7);end
    end
end
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',9,'LineWidth',.6);
sgtitle(sprintf('Straight, 0.8 m/s | e_y(0)=%+.2f m | Only the first action is replaced',pairs.initial_ey_m(ids(1))),'FontSize',11);
target=fullfile(g.directory,tag+".png");
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
exportgraphics(f,target,'Resolution',600);
end

function localActionReadme(path,r)
fid=fopen(path,'w','n','UTF-8');assert(fid>=0);cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'# 首拍动作价值核验与更新约束设计\n\n');
fprintf(fid,'六条新轨迹与六条已有原动作轨迹配对；仅首拍替换，之后为同一个冻结策略。低速直线，初始横向偏差 ±0.7 m、反号航向 2°。全部是诊断数据，不进入训练、选模或最终留出。无网络、奖励、Plant、MPC 或约束修改。\n\n');
fprintf(fid,'仿真证据：%s。原始来源：%s。\n\n',r.identity.source_directory,r.identity.original_directory);
fprintf(fid,'表中的差值均为“替换首拍减去原首拍”，正回报差代表该策略后续执行条件下替换更好。\n\n');
fprintf(fid,'| 后续策略 | 初始横向偏差 m | 首拍命令改变 ° | 实际回报差 | Critic1 评分差 | Critic2 评分差 |\n|---|---:|---:|---:|---:|---:|\n');
for k=1:height(r.pairs)
    p=r.pairs(k,:);fprintf(fid,'| %s | %+.2f | %+.8f | %+.9g | %+.9g | %+.9g |\n', ...
        p.continuation_policy,p.initial_ey_m,p.command_change_deg,p.actual_advantage,p.q1_advantage,p.q2_advantage);
end
resolved=r.pairs.ranking_resolved; mismatches=resolved & ~r.pairs.q1_sign_agrees;
fprintf(fid,'\n六组中 %d 组超过预声明数值判别下限，Critic1 的方向与实际相反 %d 组。这不是统计显著性检验，也没有数值容差敏感性复跑。\n\n',sum(resolved),sum(mismatches));
fprintf(fid,'初始 Truth/Sensor/观测最大差 %.9g；冻结策略逐拍复现最大差 %.9g；奖励独立重算差 %.9g；回报递推与显式有限和最大差 %.9g。源封存完整性相符。\n\n', ...
    r.max_initial_error,r.max_policy_error,r.max_reward_error,r.max_return_error);
fprintf(fid,'## 证据边界\n\n');
fprintf(fid,'该实验直接检验两个候选首拍动作的有限差值，不是无穷小梯度核验；只覆盖两个起点，不能推广到整个状态动作空间。TD3 Q 带目标平滑、滞后和异策略训练，而这里是确定性后续策略的实测回报。很小的实际回报差需谨慎解释。后续冻结策略会对变化后的观测作不同动作，这是同策略闭环反事实，而非固定动作序列重放。\n\n');
fprintf(fid,'原运行框架在诊断文件中隔离复制，除了入口路由、源码根路径及首拍替换外逐文本相同，原文件不改。原封存清单已覆盖的运行时源码逐项匹配；额外直接依赖在本包前后快照一致。初始全部 43 维 Truth 输出一致，其中已包含全部 18 个 Plant 连续状态（含转向内部状态和速度积分状态）；Sensor、观测、路径、运行配置、公开 Plant 属性和求解设置也一致。未保存完整 Simulink 运行状态及所有依赖的历史哈希，因此不宣称完整求解器/传感器内部状态逐位重放。\n\n');
fprintf(fid,'## 后续更新约束方案（仅设计，未实施）\n\n');
fprintf(fid,'保留 BC 作为冻结参考，运行时仍只部署独立 RL Actor。训练时不只缩放 Q 数值，而需监测价值项与模仿项的实际梯度影响，以及候选 Actor 相对 BC 的物理命令改变；两者必须分别检查，不能互相替代。\n\n');
fprintf(fid,'价值校准设计：先固定后续 BC 策略，在独立的训练初始条件采集同观测、不同首拍的成对回报。除了绝对回报拟合，还检验并可拟合成对价值差：L_pair = mean(([Q(o,a_alt)-Q(o,a_base)]-[G_alt-G_base])^2)。两个 Critic 分别校准和验证；本轮仅提出该目标，不执行、不确定其系数。它是拟议训练方法变更，不是原 TD3 的固有保证。\n\n');
fprintf(fid,'策略约束设计：对相同观测及上一命令，把候选 Actor 和冻结 BC 都经过原增量映射、限幅，得到物理命令 u_candidate 与 u_BC；限制训练检查集上的 max(abs(u_candidate-u_BC))，并另查相对上一个已接受 Actor 的变化。梯度比例用于诊断和有界缩放，物理动作约束用于候选步检查；边界处还须查看未限幅请求，避免限幅掩盖网络漂移。这些有限检查集约束不等于全状态空间安全证明。\n\n');
if any(mismatches)
    fprintf(fid,'本次已有局部动作排序相反证据：优先用专用训练条件采集动作分支数据校准价值差，再讨论 Actor 更新；不把本诊断开发轨迹回灌训练后继续称其独立验证。不将增大模仿系数当作估值已修复。\n\n');
else
    fprintf(fid,'本次未检出明确的 Critic1 排序反转，不足以证明其普遍可靠。此前整策略更新退化不能直接归咎于这两个起点的首拍，应检查沿程更新动作及状态分布变化；禁止由少数局部正确排序推导整策略单调改善。\n\n');
end
fprintf(fid,'未来更新采用有界候选步和独立完整轨迹验证：保留当前 BC，先验证价值排序及动作漂移，再决定是否接受候选；恢复完成性、横向误差和执行器边界均需检查。梯度比例、动作漂移上限及接受阈值需在下一实施包训练前声明，本轮不依据六组诊断结果搜索最优阈值。\n\n');
fprintf(fid,'两张 PNG 为实际控制轨迹、横向误差和实际转角，十字保留失败终点，横纵坐标未等比例；不是训练性能图。原 BC 仍为选中策略。正式结论资格保持 false。\n');
end


function report=diagnoseMicroDirection(sourceDirectory)
% Frozen-network diagnosis only: no optimizer, rollout, reward change or
% checkpoint selection. Historical replay batches are evaluated at endpoint
% networks; this is NOT a reconstruction of the historical Adam updates.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
before=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
z=load(fullfile(sourceDirectory,'report.mat'),'report'); r=z.report;
assert(r.critic_updates==1300 && r.actor_updates==250 && r.selected_label=="BC");
declaration=load(fullfile(sourceDirectory,'declaration.mat'));
teacherSource=r.identity.bc_source_directory;
teacherBefore=pfcs_result_lifecycle('inspect',fileparts(teacherSource),teacherSource);
assert(string(teacherBefore.state)=="SEALED" && string(teacherBefore.integrity_status)=="MATCH");
teacher=load(fullfile(teacherSource,'teacher_data.mat'),'expert'); expert=teacher.expert;
assert(all(expert.expert) && size(expert.obs,2)==3595);
files=["warmup.mat","round_1.mat","round_2.mat"];
labels=["BC_warm","TD3_first","TD3_second"]; checkpoints=cell(1,3); networks=cell(1,3);
for v=1:3
    checkpoints{v}=load(fullfile(sourceDirectory,files(v)),'state','detail');
    networks{v}=networkVector(checkpoints{v}.state);
end
cfg=checkpoints{1}.state.cfg;
names=["rl_td3_preview_learner.m","rl_td3_preview_transitions.m", ...
    "rl_td3_preview_observation.m","rl_td3_preview_reward.m","rl_td3_preview_config.m","rl_td3_preview_action.m"];
sourceText=strings(size(names));
for k=1:numel(names)
    sourceText(k)=string(fileread(fullfile(root,'src',names(k))));
    old=declaration.source_files(string({declaration.source_files.name})==names(k));
    assert(isscalar(old) && sourceText(k)==old.text);
end
auditRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(auditRoot,char("micro_direction_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('schema_version',"PFCS_RL_MICRO_DIRECTION_DIAGNOSIS_V1", ...
    'source_directory',string(sourceDirectory),'source_sha256',before.content_tree_sha256, ...
    'teacher_source',teacherSource,'teacher_sha256',teacherBefore.content_tree_sha256, ...
    'status',"EXPLORATORY_NOT_OFFICIAL",'conclusion_allowed',false, ...
    'frozen_checkpoints',files,'max_batches_per_checkpoint',8,'batch_size',128, ...
    'teacher_batch_seed',2026091800,'recovery_threshold_m',0.2,'late_segment_start_s',40, ...
    'analysis_only',true,'optimizer_updates',0,'new_simulations',0, ...
    'gradient_sum_relative_tolerance',1e-5,'analytic_gradient_relative_tolerance',1e-4, ...
    'smooth_fd_relative_tolerance',1e-6,'forward_absolute_tolerance',1e-3, ...
    'return_absolute_tolerance',1e-8,'component_return_absolute_tolerance',1e-4);
[~,lease]=pfcs_result_lifecycle('create',auditRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',auditRoot,directory,lease)); %#ok<NASGU>
g=struct('root',auditRoot,'directory',directory,'lease',lease);
directionSave(g,'declaration.mat',struct('identity',identity,'runtime_names',names, ...
    'runtime_text',sourceText,'analysis_source',string(fileread(mfilename('fullpath')+".m"))));
oldRng=rng; restoreRng=onCleanup(@()rng(oldRng)); %#ok<NASGU>
fprintf('MICRO_DIRECTION_DIRECTORY=%s\n',directory);
trajectory=table(); rewards=table(); samples=table(); paired=table();
batches=cell(1,30); observedReturns=cell(1,30); scoredSeries=cell(1,30);
maxReturnError=0; maxComponentError=0; maxRewardError=0;
for k=1:height(r.rows)
    row=r.rows(k,:); id=row.trajectory_id;
    raw=load(fullfile(sourceDirectory,sprintf('raw_%03d.mat',id)));
    saved=load(fullfile(sourceDirectory,sprintf('trajectory_%03d.mat',id)),'batch');
    [b,d]=offlineTransitions(raw.run,cfg); assert(isequaln(b,saved.batch));
    assert(sum(b.done)==1 && b.done(end),'No zero tail may be invented for a truncated trajectory.');
    G=rl_td3_preview_learner('complete_returns',b,cfg.learn.gamma); n=numel(G);
    independent=zeros(1,n);
    for j=1:n,independent(j)=sum(cfg.learn.gamma.^(0:n-j).*double(b.reward(j:end)));end
    maxReturnError=max(maxReturnError,max(abs(G-independent)));
    signed=d.components.*[1;-1;-1;-1;-1;1;-1];
    contribution=signed*(cfg.learn.gamma.^(0:n-1)).';
    maxComponentError=max(maxComponentError,abs(sum(contribution)-G(1)));
    maxRewardError=max(maxRewardError,d.reward_error);
    assert(maxReturnError<identity.return_absolute_tolerance && ...
        maxComponentError<identity.component_return_absolute_tolerance);
    v=1+double(row.policy_label=="round_1")+2*double(row.policy_label=="round_2");
    state=checkpoints{v}.state;
    q1=policyValues(state.critic1,[b.obs;b.action]); q2=policyValues(state.critic2,[b.obs;b.action]);
    exploratory=row.phase=="TRAIN"; policyError=NaN;
    if ~exploratory
        policyError=max(abs(policyValues(state.actor,b.obs)-double(b.action)));
        assert(policyError<5e-6 && ~raw.run.meta.training_exploration);
    end
    ey=double(b.obs(1,:))*cfg.scale.ey_m;
    groups={true(1,n),abs(ey)>0.2,abs(ey)<=0.2,d.time(:).'>=40};
    groupNames=["full","recovery","small_error","time_ge_40s"];
    for j=1:4
        mask=groups{j}; if ~any(mask),continue;end
        cm=mean(d.components(:,mask),2); discount=cfg.learn.gamma.^(0:n-1);
        dc=signed(:,mask)*discount(mask).';
        rewards=[rewards;table(id,row.phase,labels(v),groupNames(j),sum(mask), ...
            mean(double(b.reward(mask))),cm(1),cm(2),cm(3),cm(4),cm(5),cm(6),cm(7), ...
            dc(1),dc(2),dc(3),dc(4),dc(5),dc(6),dc(7), ...
            'VariableNames',{'trajectory_id','phase','policy','segment','samples','reward_mean', ...
            'progress_mean','lateral_cost_mean','course_cost_mean','command_cost_mean','increment_cost_mean', ...
            'goal_mean','failure_mean','discounted_progress','discounted_lateral','discounted_course', ...
            'discounted_command','discounted_increment','discounted_goal','discounted_failure'})]; %#ok<AGROW>
    end
    m=pfcs_metrics(raw.run,struct('controllerTsS',cfg.Ts));
    series=pfcs_performance_series(raw.run,m,"METRICS_POLICY");
    tc=series.controller.time_from_score_start_s; ec=series.controller.ey_truth_m;
    inside=abs(ec)<=0.1; bad=find(~inside,1,'last'); settling=NaN;
    if isempty(bad),settling=tc(1);elseif bad<numel(tc),settling=tc(bad+1);end
    if ~row.completed,settling=NaN;end
    late=tc>=40; lateMean=NaN;
    if any(late),lateMean=mean(ec(late));end
    trajectory=[trajectory;table(id,row.phase,labels(v),exploratory,row.reason,row.completed, ...
        row.initial_ey_m,n,row.ey_rmse_m,settling,lateMean,G(1),sum(double(b.reward)),q1(1),q2(1), ...
        sqrt(mean((q1-G).^2)),mean(q1-G),sqrt(mean((q2-G).^2)),mean(q2-G),policyError, ...
        'VariableNames',{'trajectory_id','phase','policy','exploration','reason','completed','initial_ey_m', ...
        'samples','ey_rmse_m','last_entry_abs_ey_le_0p1_s','mean_ey_after_40s_m','observed_return_start', ...
        'undiscounted_return','q1_start','q2_start','q1_return_rmse','q1_return_bias', ...
        'q2_return_rmse','q2_return_bias','policy_trace_error'})]; %#ok<AGROW>
    if ~exploratory
        samples=[samples;table(repmat(id,n,1),repmat(labels(v),n,1),d.time(:),ey(:),G(:),q1(:),q2(:), ...
            'VariableNames',{'trajectory_id','policy','time_s','ey_m','observed_return','q1','q2'})]; %#ok<AGROW>
    end
    batches{id}=b; observedReturns{id}=G; scoredSeries{id}=series;
end
% Same initial observations, but different complete continuation policies:
% compare prediction and observed outcomes without calling them single-step
% counterfactual ground truth. Development conditions only.
for condition=1:4
    ids=[condition,condition+6,condition+12]; x=batches{ids(1)}.obs(:,1);
    for v=1:3
        assert(max(abs(double(x)-double(batches{ids(v)}.obs(:,1))))<1e-8);
        s=checkpoints{v}.state;
        aBC=policyValues(checkpoints{1}.state.actor,x); a=policyValues(s.actor,x);
        paired=[paired;table(condition,labels(v),double(x(1))*cfg.scale.ey_m, ...
            aBC,a,rad2deg(cfg.action_step_rad*(a-aBC)), ...
            policyValues(s.critic1,[x;single(aBC)]),policyValues(s.critic1,[x;single(a)]), ...
            policyValues(s.critic2,[x;single(aBC)]),policyValues(s.critic2,[x;single(a)]), ...
            observedReturns{ids(1)}(1),observedReturns{ids(v)}(1), ...
            'VariableNames',{'condition','checkpoint','initial_ey_m','bc_action','checkpoint_action', ...
            'command_change_from_bc_deg','q1_bc_action','q1_checkpoint_action','q2_bc_action', ...
            'q2_checkpoint_action','observed_bc_policy_return','observed_checkpoint_policy_return'})]; %#ok<AGROW>
    end
end
gradients=table(); verification=table(); drift=table();
common=[];
for k=1:4,common=[common,batches{k}.obs];end %#ok<AGROW>
for v=1:3
    cp=checkpoints{v}; s=cp.state;
    rows=find(isfinite(cp.detail.q_coefficient));
    if isempty(rows),rows=(1:size(cp.detail.replay_indices,1)).';end
    rows=rows(round(linspace(1,numel(rows),8)));
    for k=1:8
        rng(identity.teacher_batch_seed+k,'twister');
        id=double(cp.detail.replay_indices(rows(k),:));
        tid=rl_td3_preview_learner('sample_expert',expert,128);
        x=dlarray(s.replay.obs(:,id),'CB'); tx=dlarray(expert.obs(:,tid),'CB'); ta=dlarray(expert.action(:,tid),'CB');
        [lq,lb,gq,gb,gt,coefficient]=dlfeval(@directionGradients,s.actor,s.critic1,x,tx,ta,s.micro_tune);
        vq=vector(gq); vb=vector(gb); vt=vector(gt);
        sumError=norm(vt-vq-vb)/max(norm(vt),1e-12);
        assert(sumError<identity.gradient_sum_relative_tolerance);
        nextQ=NaN; nextBC=NaN;
        if v<3
            displacement=vector(checkpoints{v+1}.state.actor.Learnables)-vector(s.actor.Learnables);
            nextQ=dot(displacement,-vq)/max(norm(displacement)*norm(vq),1e-12);
            nextBC=dot(displacement,-vb)/max(norm(displacement)*norm(vb),1e-12);
        end
        gradients=[gradients;table(labels(v),k,rows(k),coefficient,double(extractdata(lq)), ...
            double(extractdata(lb)),norm(vq),norm(vb),norm(vq)/max(norm(vb),1e-12), ...
            dot(vq,vb)/max(norm(vq)*norm(vb),1e-12),sumError,nextQ,nextBC, ...
            'VariableNames',{'checkpoint','diagnostic_batch','saved_update_row','q_coefficient', ...
            'scaled_negative_q','bc_mse','q_gradient_norm','bc_gradient_norm','q_to_bc_norm_ratio', ...
            'q_bc_cosine','gradient_sum_relative_error','next_weight_displacement_cosine_minus_q', ...
            'next_weight_displacement_cosine_minus_bc'})]; %#ok<AGROW>
        if k==1
            xx=double(extractdata(x)); txx=double(extractdata(tx)); target=double(extractdata(ta));
            a=directionActor(s.actor,xx); at=directionActor(s.actor,txx);
            [q,dqda,gates]=manualCritic(s.critic1,[xx;a]);
            manualQ=directionActorGradient(s.actor,xx,-coefficient*dqda/size(xx,2));
            manualBC=directionActorGradient(s.actor,txx,2*(at-target)/size(txx,2));
            qError=norm(manualQ-vq)/max(norm(manualQ),1e-12);
            bcError=norm(manualBC-vb)/max(norm(manualBC),1e-12);
            h=1e-5; [qp,~,gp]=manualCritic(s.critic1,[xx;a+h]); [qm,~,gm]=manualCritic(s.critic1,[xx;a-h]);
            smooth=all(gp==gates & gm==gates,1); fd=(qp-qm)/(2*h);
            fdError=norm(fd(smooth)-dqda(smooth))/max(norm(dqda(smooth)),1e-12);
            forwardError=max(abs(q-policyValues(s.critic1,[xx;policyValues(s.actor,xx)])));
            assert(qError<identity.analytic_gradient_relative_tolerance && bcError<identity.analytic_gradient_relative_tolerance && ...
                any(smooth) && fdError<identity.smooth_fd_relative_tolerance && forwardError<identity.forward_absolute_tolerance);
            verification=[verification;table(labels(v),qError,bcError,fdError,forwardError,sum(~smooth),mean(dqda),mean(dqda>0), ...
                'VariableNames',{'checkpoint','q_actor_analytic_relative_error','bc_actor_analytic_relative_error', ...
                'critic_smooth_fd_relative_error','critic_forward_max_error','relu_crossings','mean_dq_da','positive_dq_da_fraction'})]; %#ok<AGROW>
        end
    end
    for setName=["teacher_train","bc_development_states"]
        if setName=="teacher_train",x=expert.obs;else,x=common;end
        a0=policyValues(checkpoints{1}.state.actor,x); a=policyValues(s.actor,x);
        q0=policyValues(s.critic1,[x;single(a0)]); q=policyValues(s.critic1,[x;single(a)]);
        ey=double(x(1,:))*cfg.scale.ey_m;
        groups={true(size(ey)),ey< -0.2,abs(ey)<=0.2,ey>0.2}; groupNames=["all","negative_recovery","small_error","positive_recovery"];
        for j=1:4
            mask=groups{j}; if ~any(mask),continue;end
            labelRMSE=NaN;
            if setName=="teacher_train",labelRMSE=sqrt(mean((a(mask)-double(expert.action(mask))).^2));end
            drift=[drift;table(labels(v),setName,groupNames(j),sum(mask),labelRMSE, ...
                mean(a(mask)-a0(mask)),sqrt(mean((a(mask)-a0(mask)).^2)), ...
                rad2deg(cfg.action_step_rad*mean(a(mask)-a0(mask))), ...
                mean(q(mask)-q0(mask)),mean(q(mask)>q0(mask)), ...
                'VariableNames',{'checkpoint','dataset','segment','samples','teacher_label_rmse', ...
                'action_drift_mean','action_drift_rmse','unsaturated_command_drift_mean_deg', ...
                'q1_advantage_vs_bc','q1_prefers_new_fraction'})]; %#ok<AGROW>
        end
    end
end
report=struct('directory',string(directory),'identity',identity,'trajectories',trajectory, ...
    'reward_components',rewards,'return_samples',samples,'paired_initial',paired, ...
    'gradient_balance',gradients,'gradient_verification',verification,'action_drift',drift, ...
    'max_reward_error',maxRewardError,'max_return_error',maxReturnError, ...
    'max_component_return_error',maxComponentError,'new_simulations',0,'optimizer_updates',0,'conclusion_allowed',false);
report.limitations=["Endpoint gradients on saved replay batches are not historical Adam-update replay."; ...
    "Same-observation Q preferences are network predictions, not measured counterfactual values."; ...
    "Deterministic finite-trajectory returns differ from TD3 smoothed and lagged target values."; ...
    "Exploration trajectories inform reward accounting but not deterministic-policy value accuracy."; ...
    "Observed reward-component savings do not establish a causal reward-weight or network-capacity explanation."];
for v=1:3,assert(isequaln(networks{v},networkVector(checkpoints{v}.state)));end
for k=1:numel(names),assert(sourceText(k)==string(fileread(fullfile(root,'src',names(k)))));end
after=pfcs_result_lifecycle('inspect',fileparts(sourceDirectory),sourceDirectory);
teacherAfter=pfcs_result_lifecycle('inspect',fileparts(teacherSource),teacherSource);
assert(string(after.integrity_status)=="MATCH" && string(after.content_tree_sha256)==string(before.content_tree_sha256));
assert(string(teacherAfter.integrity_status)=="MATCH" && string(teacherAfter.content_tree_sha256)==string(teacherBefore.content_tree_sha256));
report.networks_and_sources_unchanged=true;
fields=fieldnames(report);
for k=1:numel(fields)
    if istable(report.(fields{k}))
        target=fullfile(directory,fields{k}+".csv");
        pfcs_result_lifecycle('assert_writable',auditRoot,directory,lease,target); writetable(report.(fields{k}),target);
    end
end
directionRecoveryPlot(g,scoredSeries,[1,7,13],"negative_recovery");
directionRecoveryPlot(g,scoredSeries,[4,10,16],"positive_recovery");
directionSave(g,'report.mat',struct('report',report));
target=fullfile(directory,'README.md');
pfcs_result_lifecycle('assert_writable',auditRoot,directory,lease,target);
directionReadme(target,report);
pfcs_result_lifecycle('seal',auditRoot,directory,lease);
disp(trajectory); disp(paired); disp(gradients); disp(drift);
end

function [lq,lb,gq,gb,gt,coefficient]=directionGradients(actor,critic,x,tx,ta,options)
q=forward(critic,[x;forward(actor,x)]);
coefficient=rl_td3_preview_learner('q_balance',q,options);
lq=-coefficient*mean(q,'all'); lb=mean((forward(actor,tx)-ta).^2,'all');
total=lq+lb;
gq=dlgradient(lq,actor.Learnables,'RetainData',true);
gb=dlgradient(lb,actor.Learnables,'RetainData',true);
gt=dlgradient(total,actor.Learnables);
end

function [a,c]=directionActor(net,x)
t=net.Learnables; c=struct();
for j=1:3
    layer=["hidden1","hidden2","output"]; name=layer(j);
    c.("w"+j)=double(extractdata(t.Value{t.Layer==name & t.Parameter=="Weights"}));
    c.("b"+j)=double(extractdata(t.Value{t.Layer==name & t.Parameter=="Bias"}));
end
c.x=x; c.z1=c.w1*x+c.b1; c.h1=max(c.z1,0);
c.z2=c.w2*c.h1+c.b2; c.h2=max(c.z2,0);
a=tanh(c.w3*c.h2+c.b3); c.a=a;
end

function v=directionActorGradient(net,x,dlda)
% Independent double-precision chain rule; all arrays are read-only copies.
[~,c]=directionActor(net,x); z3=dlda.*(1-c.a.^2);
w3=z3*c.h2.'; b3=sum(z3,2); z2=(c.w3.'*z3).*(c.z2>0);
w2=z2*c.h1.'; b2=sum(z2,2); z1=(c.w2.'*z2).*(c.z1>0);
w1=z1*x.'; b1=sum(z1,2);
parts=struct('hidden1_Weights',w1,'hidden1_Bias',b1,'hidden2_Weights',w2, ...
    'hidden2_Bias',b2,'output_Weights',w3,'output_Bias',b3);
v=[]; t=net.Learnables;
for k=1:height(t),part=parts.(string(t.Layer(k))+"_"+string(t.Parameter(k)));v=[v;part(:)];end %#ok<AGROW>
end

function directionSave(g,name,value)
target=fullfile(g.directory,name);
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
save(target,'-struct','value','-v7.3');
end

function directionRecoveryPlot(g,series,ids,tag)
f=figure('Visible','off','Color','w','Units','centimeters','Position',[1,1,19,17]);
cleanup=onCleanup(@()close(f)); %#ok<NASGU>
tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
colors=[0,.35,.7;.85,.33,.1;.45,.2,.6]; styles={'-','--','-.'};
names={'BC','TD3 first round','TD3 second round'};
for panel=1:6
    nexttile; hold on;
    for j=1:3
        s=series{ids(j)}; t=s.controller.time_from_score_start_s;
        switch panel
            case 1,xx=s.truth.control_point_x_m; yy=s.truth.control_point_y_m; xl='X (m)';yl='Y (m)';
            case 2,xx=t;yy=s.controller.ey_truth_m;xl='Time (s)';yl='Lateral error (m)';
            case 3,xx=t;yy=rad2deg(s.controller.epsi_truth_rad);xl='Time (s)';yl='Heading error (deg)';
            case 4,xx=t;yy=rad2deg(s.controller.delta_cmd_rad);xl='Time (s)';yl='Steering command (deg)';
            case 5,xx=s.truth.time_from_score_start_s;yy=rad2deg(s.truth.delta_rad);xl='Time (s)';yl='Actual steering (deg)';
            case 6,xx=s.truth.time_from_score_start_s;yy=rad2deg(s.truth.delta_dot_rad_s);xl='Time (s)';yl='Actual steering rate (deg/s)';
        end
        plot(xx,yy,styles{j},'Color',colors(j,:),'LineWidth',1.2,'DisplayName',names{j});
        if s.summary.outcome_status~="SUCCESS"
            plot(xx(end),yy(end),'x','Color',colors(j,:),'MarkerSize',8,'LineWidth',1.4,'HandleVisibility','off');
        end
    end
    yline(0,'k:','HandleVisibility','off'); grid on;xlabel(xl);ylabel(yl);
    if panel==1,legend('Location','best');title('Tracking trajectory; cross marks failure');end
end
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',9,'LineWidth',.6);
sgtitle(sprintf('Straight, 0.8 m/s | e_y(0)=%+.2f m | Identical initial conditions', ...
    series{ids(1)}.controller.ey_truth_m(1)),'FontSize',10);
target=fullfile(g.directory,tag+".png");
pfcs_result_lifecycle('assert_writable',g.root,g.directory,g.lease,target);
exportgraphics(f,target,'Resolution',600);
end

function directionReadme(path,r)
fid=fopen(path,'w','n','UTF-8'); assert(fid>=0); cleanup=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'# RL 更新方向与横向恢复退化离线诊断\n\n');
fprintf(fid,'来源：`%s`。仅计算保存轨迹及冻结网络，零仿真、零参数更新，`conclusion_allowed=false`。\n\n',r.identity.source_directory);
fprintf(fid,'奖励独立重算最大差 %.9g；完整回报有限和最大差 %.9g；奖励分项折扣和与回报最大差 %.9g。\n\n', ...
    r.max_reward_error,r.max_return_error,r.max_component_return_error);
for label=unique(r.gradient_balance.checkpoint,'stable').'
    t=r.gradient_balance(r.gradient_balance.checkpoint==label,:);
    fprintf(fid,'%s：缩放价值项/模仿项梯度范数比 %.6g–%.6g，方向余弦 %.6g–%.6g。\n\n', ...
        label,min(t.q_to_bc_norm_ratio),max(t.q_to_bc_norm_ratio),min(t.q_bc_cosine),max(t.q_bc_cosine));
end
fprintf(fid,'奖励中的 course 为车身航向误差加控制点侧向速度方向角，不应直接用车身航向 RMSE 代替它。\n\n');
fprintf(fid,'两张恢复图使用相同开发初始条件的已有轨迹，不是新增测试；参考失效处保留终止点和叉号。\n\n');
for k=1:numel(r.limitations),fprintf(fid,'- %s\n',r.limitations(k));end
end

function report=auditMicroTune(sourceDirectory)
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
sourceRoot=fullfile(root,'results','rl_td3_preview_training');
before=pfcs_result_lifecycle('inspect',sourceRoot,sourceDirectory);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
z=load(fullfile(sourceDirectory,'report.mat'),'report'); r=z.report;
d=load(fullfile(sourceDirectory,'declaration.mat')); plan=d.identity.plan;
initial=load(fullfile(sourceDirectory,'initial_state.mat'));
last=load(fullfile(sourceDirectory,'last_state.mat'));
calibrated=load(fullfile(r.identity.source_directory,'calibrated_state.mat'),'state');
cfg=initial.state.cfg; s=initial.state;
assert(isequaln(s.actor,calibrated.state.actor) && isequaln(s.critic1,calibrated.state.critic1) && ...
    isequaln(s.critic2,calibrated.state.critic2) && isequaln(s.target_critic1,s.critic1) && ...
    isequaln(s.target_critic2,s.critic2) && isequaln(s.target_actor,s.actor));
assert(s.step==0 && s.actor_step==0 && isempty(s.actor_m) && isempty(s.critic1_v));
assert(isequaln(rmfield(cfg,'learn'),rmfield(calibrated.state.cfg,'learn')));
changed={'actor_rate','policy_delay','exploration_noise','target_noise','target_noise_clip'};
assert(isequaln(rmfield(cfg.learn,changed),rmfield(calibrated.state.cfg.learn,changed)));
assert(height(plan)==30 && r.new_trajectories<=30 && r.training_episodes<=6 && ...
    r.critic_updates<=1800 && r.actor_updates<=375 && r.sources_unchanged && r.original_artifacts_unchanged);
trainConditions=plan(plan.phase=="TRAIN",{'ey_m','epsi_rad'});
devConditions=plan(plan.phase=="DEV_BC",{'ey_m','epsi_rad'});
holdConditions=plan(plan.phase=="FINAL_BC",{'ey_m','epsi_rad'});
assert(isempty(intersect(trainConditions,devConditions)) && ...
    isempty(intersect(trainConditions,holdConditions)) && isempty(intersect(devConditions,holdConditions)));
expected=s.replay; origin=initial.replay_origin;
for k=1:8
    b=load(fullfile(r.identity.source_directory,sprintf('trajectory_%03d.mat',k)),'batch','declaration');
    id=origin== -k; assert(b.declaration.role=="TRAIN");
    for name=string(fieldnames(expected)).'
        assert(isequaln(expected.(name)(:,id),b.batch.(name)));
    end
end
checks=table();
for k=1:height(r.rows)
    row=r.rows(k,:); id=row.trajectory_id;
    raw=load(fullfile(sourceDirectory,sprintf('raw_%03d.mat',id)));
    t=load(fullfile(sourceDirectory,sprintf('trajectory_%03d.mat',id)));
    assert(isequaln(raw.declaration,plan(plan.trajectory_id==id,:)) && isequaln(t.row,row));
    [batch,arithmetic]=offlineTransitions(raw.run,cfg); assert(isequaln(batch,t.batch));
    assert(~raw.run.meta.controller_summary.runtime_truth_reads_allowed && ...
        ~raw.run.meta.controller_summary.runtime_plant_parameter_reads_allowed && ...
        raw.run.meta.truth_isolation_wiring_verified && raw.run.meta.plant_solver=="ode15s");
    metrics=pfcs_metrics(raw.run,struct('controllerTsS',cfg.Ts));
    assert(raw.metrics.policy.controllerTsS==raw.run.meta.controller_summary.sample_period_s);
    native=pfcs_performance_series(raw.run,metrics);
    assert(isequaln(native,t.series));
    metricError=max(abs([metrics.tracking_true_ey_rmse_m-row.ey_rmse_m, ...
        metrics.tracking_true_epsi_rmse_rad-row.epsi_rmse_rad, ...
        metrics.tracking_true_ey_peak_abs_m-row.ey_peak_m]));
    plotError=abs(sqrt(mean(native.controller.ey_truth_m.^2))-row.ey_rmse_m);
    scored=pfcs_performance_series(raw.run,metrics,"METRICS_POLICY");
    scoredError=abs(sqrt(mean(scored.controller.ey_truth_m.^2))-row.ey_rmse_m);
    assert(metricError<1e-12 && scoredError<1e-10);
    % Only final pairs are plotted. Intermediate valid-feedback series can
    % exclude the terminal invalid-reference sample; retain and disclose it.
    usedInPlot=ismember(row.phase,["FINAL_BC","FINAL_CANDIDATE"]);
    if usedInPlot,assert(plotError<1e-10);end
    trace=double(raw.run.logs.policy_trace.values);
    active=raw.run.logs.controller.values(:,11)>.5 & raw.run.logs.controller.values(:,5)>.5;
    if row.policy_label=="BC" || row.policy_label=="round_0"
        actor=initial.bc.actor;
    else
        checkpoint=load(fullfile(sourceDirectory,row.policy_label+".mat"),'state'); actor=checkpoint.state.actor;
    end
    policyError=NaN;
    if row.phase=="TRAIN"
        assert(raw.run.meta.training_exploration);
        if ~ismember(row.reason,["WALL_CLOCK_TIMEOUT","SIMULATION_STOPPED_EARLY"])
            for name=string(fieldnames(expected)).'
                expected.(name)=[expected.(name),batch.(name)];
            end
            origin=[origin,id*ones(1,numel(batch.action))]; %#ok<AGROW>
        end
    else
        assert(~raw.run.meta.training_exploration);
        a=policyValues(actor,trace(active,1:12).');
        policyError=max(abs(a(:)-trace(active,13))); assert(policyError<5e-6);
    end
    check=table(id,metricError,plotError,scoredError,usedInPlot,arithmetic.reward_error,policyError, ...
        numel(native.controller.t_s),numel(scored.controller.t_s), ...
        'VariableNames',{'trajectory_id','metric_error','stored_valid_series_rmse_error', ...
        'full_scoring_rmse_error','used_in_final_plot','reward_error','actor_replay_error', ...
        'valid_series_samples','scoring_samples'});
    checks=[checks;check]; %#ok<AGROW>
end
assert(isequaln(last.state.replay,expected) && isequal(last.replay_origin,origin));
assert(~any(last.state.replay.expert));
files=dir(fullfile(sourceDirectory,'round_*.mat'));
updateChecks=table(strings(0,1),zeros(0,1),zeros(0,1),zeros(0,1), ...
    'VariableNames',{'checkpoint','critic_updates','actor_updates','recovery_sample_fraction'});
for k=0:numel(files)
    if k==0,name="warmup.mat";else,name=string(files(k).name);end
    if ~isfile(fullfile(sourceDirectory,name)),continue;end
    z=load(fullfile(sourceDirectory,name)); ids=double(z.detail.replay_indices);
    assert(all(ids>=1 & ids<=numel(z.state.replay.action),'all'));
    ey=double(z.state.replay.obs(1,ids))*cfg.scale.ey_m;
    ey=reshape(ey,size(ids)); fraction=mean(abs(ey)>0.2,2);
    assert(all(fraction==0.5));
    valid=z.detail.q_coefficient(isfinite(z.detail.q_coefficient));
    assert(all(valid>0 & valid<=0.1) && all(isfinite(z.losses(:,1:2)),'all'));
    assert(all(ismember(z.replay_origin,[(-8:-1),plan.trajectory_id(plan.phase=="TRAIN").'])));
    if k==0,assert(isempty(valid) && isequaln(z.state.actor,initial.state.actor));
    else,assert(numel(valid)==125);end
    updateChecks=[updateChecks;table(name,size(ids,1),numel(valid),mean(fraction), ...
        'VariableNames',{'checkpoint','critic_updates','actor_updates','recovery_sample_fraction'})]; %#ok<AGROW>
end
assert(sum(updateChecks.critic_updates)==r.critic_updates && sum(updateChecks.actor_updates)==r.actor_updates);
assert(last.state.step==r.critic_updates && last.state.actor_step==r.actor_updates);
comparison=table();
bc=r.rows(r.rows.phase=="FINAL_BC",:); candidate=r.rows(r.rows.phase=="FINAL_CANDIDATE",:);
for k=1:min(height(bc),height(candidate))
    assert(bc.condition_id(k)==candidate.condition_id(k));
    rb=load(fullfile(sourceDirectory,sprintf('raw_%03d.mat',bc.trajectory_id(k))),'run');
    rc=load(fullfile(sourceDirectory,sprintf('raw_%03d.mat',candidate.trajectory_id(k))),'run');
    assert(isequaln(rb.run.logs.truth.values(1,1:18),rc.run.logs.truth.values(1,1:18)));
    pair=table(k,bc.initial_ey_m(k),rad2deg(bc.initial_epsi_rad(k)), ...
        bc.completed(k),candidate.completed(k),bc.ey_rmse_m(k),candidate.ey_rmse_m(k), ...
        100*(bc.ey_rmse_m(k)-candidate.ey_rmse_m(k))/bc.ey_rmse_m(k), ...
        rad2deg(bc.epsi_rmse_rad(k)),rad2deg(candidate.epsi_rmse_rad(k)), ...
        bc.ey_peak_m(k),candidate.ey_peak_m(k),bc.constraint_violations(k),candidate.constraint_violations(k), ...
        'VariableNames',{'condition','initial_ey_m','initial_epsi_deg','bc_completed', ...
        'candidate_completed','bc_ey_rmse_m','candidate_ey_rmse_m','ey_rmse_reduction_percent', ...
        'bc_epsi_rmse_deg','candidate_epsi_rmse_deg','bc_ey_peak_m','candidate_ey_peak_m', ...
        'bc_constraint_violations','candidate_constraint_violations'});
    comparison=[comparison;pair]; %#ok<AGROW>
end
candidateFile=load(fullfile(sourceDirectory,'candidate_policy.mat'));
selected=load(fullfile(sourceDirectory,'selected_policy.mat'));
assert(~selected.selection_uses_holdout && candidateFile.label==r.candidate_label);
if r.candidate_label~="NONE"
    checkpoint=load(fullfile(sourceDirectory,r.candidate_label+".mat"),'state');
    assert(isequaln(candidateFile.state,checkpoint.state));
end
if r.selected_label=="BC",assert(isequaln(selected.state.actor,initial.bc.actor));end
report=struct('source_directory',string(sourceDirectory),'source_sha256',before.content_tree_sha256, ...
    'checks',checks,'updates',updateChecks,'comparison',comparison,'candidate',r.candidate_label, ...
    'selected',r.selected_label,'stop_reason',r.stop_reason,'conclusion_allowed',false, ...
    'frozen_holdout_complete',height(comparison)==4,'training_holdout_isolation_passed',true, ...
    'target_initialization_passed',true,'source_unchanged',true);
auditRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(auditRoot,char("micro_tune_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
report.directory=string(directory);
[~,lease]=pfcs_result_lifecycle('create',auditRoot,directory,report);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',auditRoot,directory,lease)); %#ok<NASGU>
for name=["checks","updates","comparison"]
    target=fullfile(directory,name+".csv");
    pfcs_result_lifecycle('assert_writable',auditRoot,directory,lease,target);
    writetable(report.(name),target);
end
target=fullfile(directory,'report.mat');
pfcs_result_lifecycle('assert_writable',auditRoot,directory,lease,target); save(target,'report','-v7.3');
after=pfcs_result_lifecycle('inspect',sourceRoot,sourceDirectory);
assert(string(after.integrity_status)=="MATCH" && string(after.content_tree_sha256)==string(before.content_tree_sha256));
pfcs_result_lifecycle('seal',auditRoot,directory,lease);
fprintf('MICRO_AUDIT_DIRECTORY=%s\n',directory); disp(comparison); disp(updateChecks);
end

function report=auditCalibration(sourceDirectory)
% Read sealed new trajectories, never insert validation into an optimizer.
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'src'));
sourceRoot=fullfile(root,'results','rl_td3_preview_training');
before=pfcs_result_lifecycle('inspect',sourceRoot,sourceDirectory);
assert(string(before.state)=="SEALED" && string(before.integrity_status)=="MATCH");
saved=load(fullfile(sourceDirectory,'report.mat'),'report'); sourceReport=saved.report;
assert(sourceReport.calibration_completed,'Collection incomplete: no calibrated network to audit.');
original=load(fullfile(sourceDirectory,'initial_state.mat'),'state');
final=load(fullfile(sourceDirectory,'calibrated_state.mat'),'state');
dataset=load(fullfile(sourceDirectory,'calibration_dataset.mat'));
plan=sourceReport.identity.plan; cfg=original.state.cfg;
assert(height(plan)==12 && sum(plan.role=="TRAIN")==8 && sum(plan.role=="VALIDATION")==4);
assert(isequaln(rmfield(final.state,{'critic1','critic2','calibration_optimizer'}), ...
    rmfield(original.state,{'critic1','critic2'})));
assert(final.state.calibration_optimizer.step==3000);
assert(isempty(intersect(unique(dataset.training.trajectory_id),unique(dataset.validation.trajectory_id))));
rows=table(); samples=table(); maxRewardError=0; maxReturnError=0; maxBatchError=0; maxPolicyError=0;
for k=1:height(plan)
    raw=load(fullfile(sourceDirectory,sprintf('raw_%03d.mat',k)));
    z=load(fullfile(sourceDirectory,sprintf('trajectory_%03d.mat',k)));
    assert(isequaln(plan(k,:),z.declaration) && isequaln(raw.declaration,z.declaration));
    [b,d]=offlineTransitions(raw.run,cfg);
    assert(isequaln(b,z.batch));
    maxRewardError=max(maxRewardError,d.reward_error);
    n=numel(b.action); assert(sum(b.done)==1 && b.done(end));
    expected=zeros(1,n);
    for j=1:n
        expected(j)=sum(cfg.learn.gamma.^(0:n-j).*double(b.reward(j:end)));
    end
    maxReturnError=max(maxReturnError,max(abs(expected-z.returns)));
    assert(maxReturnError<1e-8);
    if plan.role(k)=="TRAIN",part=dataset.training;else,part=dataset.validation;end
    id=part.trajectory_id==k;
    assert(sum(id)==n && isequaln(part.obs(:,id),b.obs) && isequaln(part.action(:,id),b.action));
    maxBatchError=max(maxBatchError,max(abs(part.returns(:,id)-expected)));
    a=policyValues(final.state.actor,b.obs);
    maxPolicyError=max(maxPolicyError,max(abs(a-double(b.action))));
    assert(maxPolicyError<5e-6 && ~raw.run.meta.training_exploration && ...
        raw.run.meta.truth_isolation_wiring_verified && ...
        ~raw.run.meta.controller_summary.runtime_truth_reads_allowed && ...
        ~raw.run.meta.controller_summary.runtime_plant_parameter_reads_allowed && ...
        raw.run.meta.plant_solver=="ode15s");
    qb1=policyValues(original.state.critic1,[b.obs;b.action]);
    qb2=policyValues(original.state.critic2,[b.obs;b.action]);
    qa1=policyValues(final.state.critic1,[b.obs;b.action]);
    qa2=policyValues(final.state.critic2,[b.obs;b.action]);
    physicalFailure=any(string(raw.run.termination.logical_reason)== ...
        ["REFERENCE_INVALID","CONTROLLER_FAULT","PLANT_INVALID"]);
    row=table(k,plan.role(k),string(raw.run.termination.logical_reason),n, ...
        raw.metrics.tracking_true_ey_rmse_m,expected(1),qb1(1),qb2(1),qa1(1),qa2(1), ...
        sqrt(mean((qb1-expected).^2)),sqrt(mean((qb2-expected).^2)), ...
        sqrt(mean((qa1-expected).^2)),sqrt(mean((qa2-expected).^2)), ...
        mean(qa1-expected),mean(qa2-expected),sqrt(mean(expected.^2)), ...
        physicalFailure,physicalFailure && min(qa1(1),qa2(1))>0, ...
        'VariableNames',{'trajectory_id','role','reason','samples','ey_rmse_m','actual_return_start', ...
        'initial_q1_start','initial_q2_start','calibrated_q1_start','calibrated_q2_start', ...
        'initial_q1_rmse','initial_q2_rmse','calibrated_q1_rmse','calibrated_q2_rmse', ...
        'calibrated_q1_bias','calibrated_q2_bias','return_rms','physical_failure','failure_start_predicted_positive'});
    rows=[rows;row]; %#ok<AGROW>
    samples=[samples;table(repmat(k,n,1),repmat(plan.role(k),n,1),d.time(:),expected(:), ...
        qb1(:),qb2(:),qa1(:),qa2(:),'VariableNames',{'trajectory_id','role','time_s', ...
        'actual_return','initial_q1','initial_q2','calibrated_q1','calibrated_q2'})]; %#ok<AGROW>
end
summary=table();
for role=["TRAIN","VALIDATION"]
    t=rows(rows.role==role,:);
    % Equal trajectory weighting prevents a long successful run dominating
    % a short failed run. Also retain every individual trajectory result.
    summary=[summary;table(role,height(t),sum(t.samples), ...
        mean(t.initial_q1_rmse),mean(t.initial_q2_rmse), ...
        mean(t.calibrated_q1_rmse),mean(t.calibrated_q2_rmse), ...
        mean(t.calibrated_q1_rmse./max(t.return_rms,1)), ...
        mean(t.calibrated_q2_rmse./max(t.return_rms,1)),sum(t.physical_failure), ...
        sum(t.failure_start_predicted_positive), ...
        'VariableNames',{'role','trajectories','samples','initial_q1_macro_rmse','initial_q2_macro_rmse', ...
        'calibrated_q1_macro_rmse','calibrated_q2_macro_rmse', ...
        'calibrated_q1_macro_nrmse','calibrated_q2_macro_nrmse','failure_trajectories','failure_positive_predictions'})]; %#ok<AGROW>
end
v=summary(summary.role=="VALIDATION",:);
improved=v.calibrated_q1_macro_rmse<v.initial_q1_macro_rmse && ...
    v.calibrated_q2_macro_rmse<v.initial_q2_macro_rmse;
report=struct('source_directory',string(sourceDirectory), ...
    'source_content_tree_sha256',before.content_tree_sha256,'actor_and_targets_unchanged',true, ...
    'critic_updates',3000,'actor_updates',0,'trajectories',rows,'summary',summary, ...
    'return_samples',samples,'reward_recompute_max_error',maxRewardError, ...
    'return_recompute_max_error',maxReturnError,'dataset_recompute_max_error',maxBatchError, ...
    'frozen_actor_trace_max_error',maxPolicyError,'split_isolation_passed',true, ...
    'both_critics_validation_error_reduced',improved, ...
    'failure_validation_present',v.failure_trajectories>0, ...
    'ready_for_actor_updates',false,'conclusion_allowed',false);
after=pfcs_result_lifecycle('inspect',sourceRoot,sourceDirectory);
assert(string(after.integrity_status)=="MATCH" && ...
    string(after.content_tree_sha256)==string(before.content_tree_sha256));
resultRoot=fullfile(root,'results','rl_td3_preview_result_audit');
directory=fullfile(resultRoot,char("calibration_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))));
identity=struct('schema_version',"PFCS_RL_CRITIC_CALIBRATION_AUDIT_V1", ...
    'source_content_tree_sha256',before.content_tree_sha256,'conclusion_allowed',false);
[~,lease]=pfcs_result_lifecycle('create',resultRoot,directory,identity);
cleanup=onCleanup(@()pfcs_result_lifecycle('release',resultRoot,directory,lease)); %#ok<NASGU>
report.directory=string(directory);
for name=["trajectories","summary","return_samples"]
    target=fullfile(directory,name+".csv");
    pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
    writetable(report.(name),target);
end
target=fullfile(directory,'report.mat');
pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target); save(target,'report');
target=fullfile(directory,'README.md');
pfcs_result_lifecycle('assert_writable',resultRoot,directory,lease,target);
fid=fopen(target,'w','n','UTF-8'); assert(fid>=0);
closeReport=onCleanup(@()fclose(fid));
fprintf(fid,'# 冻结策略的评价网络校准\n\n');
fprintf(fid,'来源：`%s`。只使用本次新采集的低速直线轨迹。八条训练、四条独立验证。\n\n',sourceDirectory);
fprintf(fid,'两个在线 Critic 各执行 3000 次小批次回报监督更新，Actor 更新为零。Actor、目标网络、原 TD3 优化器及回放池不变；原奖励、观测、约束、Plant、两套 MPC 不变。\n\n');
fprintf(fid,'独立验证的逐轨迹等权 RMSE：Critic1 %.6g → %.6g；Critic2 %.6g → %.6g。两者误差均降低：%d。\n\n', ...
    v.initial_q1_macro_rmse,v.calibrated_q1_macro_rmse,v.initial_q2_macro_rmse,v.calibrated_q2_macro_rmse,improved);
fprintf(fid,'验证集中失败轨迹数：%d；其中起点仍被双 Critic 最小值评为正值的轨迹数：%d。没有失败轨迹时，失败风险识别未验证。\n\n',v.failure_trajectories,v.failure_positive_predictions);
fprintf(fid,'回报独立重算最大差 %.9g；奖励独立重算最大差 %.9g；冻结 Actor 与保存动作最大差 %.9g。\n\n',maxReturnError,maxRewardError,maxPolicyError);
fprintf(fid,'## 解释边界\n\n');
fprintf(fid,'本轮只校准固定 BC 策略实际访问的状态—动作点；未验证其他动作的 Q 值或动作导数，也未验证 Actor 更新会改善跟踪。有限观测可能将相似反馈但不同剩余路程映射到同一输入，不能宣称完整马尔可夫性或零回报误差。\n\n');
fprintf(fid,'固定预算末尾一次评价，不按验证表现选择检查点、追加训练或改参数。目标 Critic 保持冻结，校准产物不是可直接续训的 TD3 检查点。`ready_for_actor_updates=false`，`conclusion_allowed=false`。\n');
clear closeReport;
pfcs_result_lifecycle('seal',resultRoot,directory,lease);
disp(report); disp(summary); disp(rows);
end
