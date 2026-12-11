function [data,audit] = rl_td3_preview_transitions(run, cfg, isExpert)
%RL_TD3_PREVIEW_TRANSITIONS Causal, truth-free replay in normalized actions.
% Caller provides only path/refCfg, Sensor/1, controller, applied and
% policy trace logs plus termination labels; no Plant state is consumed.
if nargin < 3
    isExpert = false;
end
[t,idx] = unique(double(run.logs.controller.t(:)), 'last');
c = double(run.logs.controller.values(idx,:));
rawCount = numel(t);
if isExpert
    % Post-path holding/reset commands are not teacher decisions. Cut at
    % the recorded logical end before checking representable increments.
    keep = t <= run.termination.logical_time_s+1e-8;
    t = t(keep); c = c(keep,:);
end
sensor = align(run.logs.sensor,t);
u = align(run.logs.applied,t).';
n = numel(t);
if isExpert
    obs = zeros(12,n);
    previousU = 0;
    previousDelta = 0;
    historyValid = false;
    state = [];
    for k = 1:n
        [obs(:,k),~,state,enabled] = rl_td3_preview_observation( ...
            sensor(k,:).',run.path,state,run.refCfg,cfg, ...
            previousU,previousDelta,historyValid);
        previousU = u(k);
        previousDelta = sensor(k,8);
        historyValid = enabled;
    end
    a = (u - [0,u(1:end-1)]) / cfg.action_step_rad;
    assert(max(abs(a)) <= 1+1e-6, 'PFCS:RLPreview:TeacherRate', ...
        'Expert commands cannot be represented by the declared increment.');
    a = min(max(a,-1),1);
else
    trace = align(run.logs.policy_trace,t).';
    obs = trace(1:12,:);
    a = trace(13,:);
    assert(max(abs(trace(14,:)-u)) < 1e-9, ...
        'PFCS:RLPreview:Publication','Trace and applied commands disagree.');
    prior = obs(8,:)*cfg.action_upper_rad;
    expected = min(max(prior + cfg.action_step_rad*a, ...
        cfg.action_lower_rad),cfg.action_upper_rad);
    assert(max(abs(expected-u)) < 1e-7, ...
        'PFCS:RLPreview:ActionIdentity','Requested and applied actions disagree.');
end
valid = c(:,11)>0.5 & c(:,5)>0.5 & c(:,10)<0.5;
indices = find(valid(1:end-1) & ...
    t(2:end)<=run.termination.logical_time_s+1e-8 & ...
    abs(diff(t)-cfg.Ts)<1e-8).';
next = indices+1;
goal = c(next,3).' >= run.path.totalLength-run.refCfg.tolEdge;
failure = ~valid(next).';
physicalFailure = any(string(run.termination.logical_reason) == ...
    ["PLANT_INVALID","CONTROLLER_FAULT","REFERENCE_INVALID"]);
if physicalFailure && ~isempty(indices)
    failure(end) = true;
end
[reward,done] = rl_td3_preview_reward(obs(:,next), ...
    (c(next,3)-c(indices,3)).', a(indices),u(indices),goal,failure,cfg);
data = struct('obs',single(obs(:,indices)), 'action',single(a(indices)), ...
    'next',single(obs(:,next)), 'reward',single(reward), 'done',logical(done), ...
    'applied',single(u(indices)), 'expert',repmat(logical(isExpert),1,numel(indices)));
audit = struct('raw_ticks',rawCount,'retained_ticks',n, ...
    'transitions',numel(indices),'last_retained_time_s',t(end), ...
    'command_publication_error',max(abs(u(:)-c(:,13))));
% Compare in physical units; controller diagnostics retain measured errors
% even when the MHE-MPC optimization uses reconstructed states internally.
audit.observation_feedback_error = max(abs( ...
    obs([1,2,7],indices).*[cfg.scale.ey_m;cfg.scale.epsi_rad;cfg.scale.kappa_m_inv]- ...
    c(indices,[1,2,4]).'),[],'all');
assert(all(isfinite([data.obs(:);data.next(:);data.reward(:)])), ...
    'PFCS:RLPreview:FiniteReplay','Replay must be finite.');
end

function v = align(log,t)
[source,idx] = unique(double(log.t(:)), 'last');
assert(source(1)<=t(1)+1e-10, 'PFCS:RLPreview:CausalLog','Missing causal sample.');
v = interp1(source,double(log.values(idx,:)),t,'previous','extrap');
end
