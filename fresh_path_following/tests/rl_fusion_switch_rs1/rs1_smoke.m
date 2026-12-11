function rs1_smoke(root,out)
%RS1_SMOKE The one approved 10 s straight short loop of the shared-RL fusion controller through the new adopted entry
% (docs/RL_FUSION_SWITCH_RS1_PROTOCOL.md). Wiring check only: rebuilding the observation from the logged sensor and
% replaying the Actor must reproduce the logged normalized action with M-s04 and must not with the 2026-09-15 Actor.
% Truth is not used for any criterion.
root=char(root); out=char(out); addpath(root,fullfile(root,'src'));
summary=struct('conclusion_allowed',false,'passed',false,'completed',false);
try
    [c,v,source]=fusion_shared_rl_scenario_runner('adopted_configuration');
    policy=c.policy; summary.policy_sha256=string(source.adopted_policy.sha256); summary.policy_role=string(v.policy_role);
    old=load(fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527','final_state.mat'),'state');
    oldPolicy=struct('actor',old.state.actor,'cfg',old.state.cfg,'UseExplorationPolicy',false);
    oldGen=Simulink.fileGenControl('getConfig');
    genGuard=onCleanup(@()Simulink.fileGenControl('setConfig','config',oldGen));
    Simulink.fileGenControl('set','CacheFolder',fullfile(out,'simulink_cache'), ...
        'CodeGenFolder',fullfile(out,'simulink_codegen'),'createDir',true);
    clock=tic;
    run=fusion_shared_rl_scenario_runner('simulate',c,v,fullfile(out,'rs1_short_loop.slx'));
    summary.wall_seconds=toc(clock); clear genGuard;
    save(fullfile(out,'raw.mat'),'run','-v7.3');
    summary.completed=logical(run.completed); summary.wall_timeout=logical(run.wall_timeout);
    [tc,ic]=unique(run.logs.trace.t,'last'); trace=run.logs.trace.values(ic,:);
    [ts,is]=unique(run.logs.sensor.t,'last'); sensor=run.logs.sensor.values(is,:);
    measured=interp1(ts,sensor,tc,'previous'); cc=run.configuration; s=fusion_shared_rl_output_schema();
    command=trace(:,s.index.command_rad); previous=[cc.fusion.initial_history_rad(1);command(1:end-1)];
    [actM,obsM,enabled]=replay(policy,measured,previous,trace,cc,s);
    [actO,~,~]=replay(oldPolicy,measured,previous,trace,cc,s);
    alpha=trace(:,s.index.alpha_used);
    summary.control_samples=numel(tc); summary.enabled_samples=sum(enabled);
    summary.max_observation_error=max(obsM);
    summary.max_action_error_m_s04=max(actM); summary.max_action_error_old_actor=max(actO(enabled));
    summary.max_alpha=max(alpha); summary.alpha_positive_samples=sum(alpha>0);
    summary.final_progress_m=run.logs.controller.values(end,3);
    summary.passed=summary.completed && ~summary.wall_timeout && all(isfinite(trace(:))) && ...
        summary.enabled_samples>0 && summary.max_observation_error<=1e-10 && ...
        summary.max_action_error_m_s04<=5e-6 && summary.max_action_error_old_actor>1e-3;
catch ME
    summary.exception=struct('identifier',string(ME.identifier),'message',string(ME.message), ...
        'stack',string(getReport(ME,'extended','hyperlinks','off')));
end
fid=fopen(fullfile(out,'summary.json'),'w'); fprintf(fid,'%s\n',jsonencode(summary,'PrettyPrint',true)); fclose(fid);
fprintf('SMOKE_FINISH passed=%d\n',summary.passed);
end

function [actionError,obsError,enabledAll]=replay(policy,measured,previous,trace,c,s)
% Same observation/predict/decoder chain as run_fusion_shared_rl_closed_loop_validation; never updates the Actor.
n=size(trace,1); rs=[]; priorDelta=0; historyValid=false;
actionError=zeros(n,1); obsError=actionError; enabledAll=false(n,1);
for k=1:n
    [obs,ref,rs,enabled]=rl_td3_preview_observation(measured(k,:).',c.path,rs,c.reference, ...
        policy.cfg,previous(k),priorDelta,historyValid);
    request=0;
    if enabled && ref.refValid>.5
        request=double(extractdata(predict(policy.actor,dlarray(single(obs),'CB'))));
    end
    [~,normalized]=rl_td3_preview_action(request,previous(k),policy.cfg);
    obsError(k)=max(abs(obs-trace(k,s.observation).')); actionError(k)=abs(normalized-trace(k,s.index.actor_normalized));
    enabledAll(k)=enabled && ref.refValid>.5;
    priorDelta=measured(k,8); historyValid=enabled;
end
end
