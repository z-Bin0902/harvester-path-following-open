function [state,info]=fusion_td3_update(mode,varargin)
%FUSION_TD3_UPDATE Bounded synthetic optimizer; never a Plant training loop.
% A session-wide counter also counts rejected STEP calls. It has no reset API.
if ismember(string(mode),["frozen_step","frozen_audit"])
    [state,info]=frozenStep(mode,varargin{:}); return
end
persistent audit
if isempty(audit)
    audit=struct('attempted_calls',0,'successful_calls',0,'critic1_updates',0, ...
        'critic2_updates',0,'actor_updates',0,'actor_skips',0, ...
        'target_critic_updates',0,'target_actor_updates',0,'records',struct([]));
end
if string(mode)=="audit", state=audit; info=[]; return; end
assert(string(mode)=="step",'PFCS:FusionTD3:UpdateMode','Unknown update mode.');
assert(audit.attempted_calls<20,'PFCS:FusionTD3:CallBudget','Synthetic call budget exhausted.');
audit.attempted_calls=audit.attempted_calls+1;
state=varargin{1}; batch=varargin{2}; cfg=varargin{3}; noise=varargin{4}; actorEnabled=varargin{5};
assert(isequaln(cfg,fusion_td3_config(cfg.fusion)) && ~cfg.real_training_authorized && ...
    state.data_role=="SYNTHETIC_INTERFACE_TEST" && state.environment_steps==0, ...
    'PFCS:FusionTD3:Authorization','Only the declared synthetic interface candidate is authorized.');
assert(islogical(actorEnabled) && isscalar(actorEnabled));
assert(state.critic_updates<cfg.synthetic_update_call_cap && state.actor_updates<10, ...
    'PFCS:FusionTD3:UpdateBudget','Synthetic optimizer budget exhausted.');
batch=fusion_td3_transition("validate_batch",batch,cfg);
[target,~,targetInfo]=fusion_td3_losses("target",state,batch,cfg,noise);
[loss,gradient]=dlfeval(@fusion_td3_losses,"critic",state,batch,cfg,target);
finiteGradient(gradient.critic1); finiteGradient(gradient.critic2);
assert(all(isfinite([number(loss.critic1),number(loss.critic2)])), ...
    'PFCS:FusionTD3:Loss','Nonfinite Critic loss.');
iteration=state.critic_updates+1;
[state.critic1,state.adam_critic1_m,state.adam_critic1_v]=adamupdate( ...
    state.critic1,gradient.critic1,state.adam_critic1_m,state.adam_critic1_v,iteration,cfg.critic_learning_rate);
[state.critic2,state.adam_critic2_m,state.adam_critic2_v]=adamupdate( ...
    state.critic2,gradient.critic2,state.adam_critic2_m,state.adam_critic2_v,iteration,cfg.critic_learning_rate);
state.critic_updates=iteration;
delayed=mod(iteration,cfg.policy_delay)==0;
actorUpdated=false; actorSkipped=false; actorLoss=NaN; eligible=0;
if delayed && actorEnabled
    [aloss,ag,adetail]=dlfeval(@fusion_td3_losses,"actor",state,batch,cfg,[]);
    eligible=adetail.eligible_samples;
    if eligible>0
        finiteGradient(ag); actorLoss=number(aloss);
        assert(isfinite(actorLoss),'PFCS:FusionTD3:Loss','Nonfinite Actor loss.');
        [state.actor,state.adam_actor_m,state.adam_actor_v]=adamupdate( ...
            state.actor,ag,state.adam_actor_m,state.adam_actor_v,state.actor_updates+1,cfg.actor_learning_rate);
        state.actor_updates=state.actor_updates+1; actorUpdated=true;
        state.target_actor=softUpdate(state.target_actor,state.actor,cfg.target_tau);
        state.target_actor_updates=state.target_actor_updates+1;
    else
        state.actor_skips=state.actor_skips+1; actorSkipped=true;
    end
end
if delayed
    % Fixed-policy evaluation still needs moving target Critics. Freezing the
    % Actor freezes its optimizer and target Actor, not Bellman propagation.
    state.target_critic1=softUpdate(state.target_critic1,state.critic1,cfg.target_tau);
    state.target_critic2=softUpdate(state.target_critic2,state.critic2,cfg.target_tau);
    state.target_updates=state.target_updates+1;
end
finiteNetwork(state.critic1); finiteNetwork(state.critic2); finiteNetwork(state.actor);
finiteNetwork(state.target_critic1); finiteNetwork(state.target_critic2); finiteNetwork(state.target_actor);
info=struct('critic_step',iteration,'actor_step',state.actor_updates, ...
    'critic1_loss',number(loss.critic1),'critic2_loss',number(loss.critic2), ...
    'critic_total',number(loss.total),'actor_loss',actorLoss, ...
    'actor_updated',actorUpdated,'actor_skipped',actorSkipped,'eligible_samples',eligible, ...
    'target_critics_updated',delayed,'target_actor_updated',actorUpdated, ...
    'target_mean',mean(target),'target_action_max',max(abs(targetInfo.target_action)), ...
    'data_role',cfg.data_role,'real_environment_steps',0,'conclusion_allowed',false);
if isempty(audit.records)
    audit.records=info;
else
    audit.records(end+1)=info;
end
audit.successful_calls=audit.successful_calls+1;
audit.critic1_updates=audit.critic1_updates+1; audit.critic2_updates=audit.critic2_updates+1;
audit.actor_updates=audit.actor_updates+double(actorUpdated);
audit.actor_skips=audit.actor_skips+double(actorSkipped);
audit.target_critic_updates=audit.target_critic_updates+double(delayed);
audit.target_actor_updates=audit.target_actor_updates+double(actorUpdated);
end

function net=softUpdate(target,current,tau)
net=dlupdate(@(a,b) (1-tau)*a+tau*b,target,current.Learnables);
end

function finiteGradient(g)
assert(all(cellfun(@(v) all(isfinite(extractdata(v)),'all'),g.Value)), ...
    'PFCS:FusionTD3:Gradient','Nonfinite gradient.');
end

function finiteNetwork(net)
finiteGradient(net.Learnables);
end

function x=number(value)
x=double(extractdata(value));
end

function [state,info]=frozenStep(mode,varargin)
% Separate audit/budgets keep synthetic checks out of real TRAIN counts.
persistent ledger
if isempty(ledger)
    empty=struct('attempted_calls',0,'successful_calls',0,'critic1_updates',0, ...
        'critic2_updates',0,'target_critic_updates',0,'actor_updates',0,'target_actor_updates',0);
    ledger=struct('train',empty,'synthetic',empty);
end
if string(mode)=="frozen_audit", state=ledger; info=[]; return; end
state=varargin{1}; batch=varargin{2}; cfg=varargin{3}; actorEnabled=varargin{4};
assert(isfield(cfg,'phase'),'PFCS:FusionTD3:Authorization','An explicit frozen phase is required.');
key='train'; cap=2000;
if cfg.phase=="frozen_critic_test", key='synthetic'; cap=8; end
assert(ledger.(key).attempted_calls<cap,'PFCS:FusionTD3:CallBudget','Frozen call budget exhausted.');
ledger.(key).attempted_calls=ledger.(key).attempted_calls+1;
assert(isequaln(cfg,fusion_td3_config(cfg.fusion,cfg.phase)) && state.data_role==cfg.data_role && ...
    isequal(actorEnabled,false) && ~cfg.actor_training_authorized, ...
    'PFCS:FusionTD3:Authorization','Actor remains frozen; only the declared Critic phase is authorized.');
assert(state.critic_updates<cfg.critic_update_cap && state.actor_updates==0 && ...
    state.target_actor_updates==0 && state.environment_steps<=cfg.environment_step_cap, ...
    'PFCS:FusionTD3:UpdateBudget','Frozen update or environment budget violated.');
if cfg.real_training_authorized
    assert(state.environment_steps>=1,'PFCS:FusionTD3:Environment','No admitted TRAIN intervals.');
else
    assert(state.environment_steps==0,'PFCS:FusionTD3:Environment','Synthetic evidence cannot count as Plant data.');
end
out=string(state.actor.Learnables.Layer)=="actor_output";
assert(nnz(out)==2 && all(cellfun(@(v) all(extractdata(v)==0,'all'),state.actor.Learnables.Value(out))) && ...
    isequaln(state.actor.Learnables,state.target_actor.Learnables), ...
    'PFCS:FusionTD3:FrozenActor','Actor and target Actor must remain the identical zero policy.');
n=size(batch.context,2);
[target,~,td]=fusion_td3_losses("target",state,batch,cfg,zeros(1,n));
assert(all(td.target_action==0) && all(td.target_noise==0), ...
    'PFCS:FusionTD3:TargetPolicy','TD target is not the deterministic zero-residual policy.');
[loss,g]=dlfeval(@fusion_td3_losses,"critic",state,batch,cfg,target);
finiteGradient(g.critic1); finiteGradient(g.critic2);
assert(all(isfinite([number(loss.critic1),number(loss.critic2)])),'PFCS:FusionTD3:Loss','Nonfinite loss.');
step=state.critic_updates+1;
[state.critic1,state.adam_critic1_m,state.adam_critic1_v]=adamupdate(state.critic1, ...
    g.critic1,state.adam_critic1_m,state.adam_critic1_v,step,cfg.critic_learning_rate);
ledger.(key).critic1_updates=ledger.(key).critic1_updates+1;
[state.critic2,state.adam_critic2_m,state.adam_critic2_v]=adamupdate(state.critic2, ...
    g.critic2,state.adam_critic2_m,state.adam_critic2_v,step,cfg.critic_learning_rate);
ledger.(key).critic2_updates=ledger.(key).critic2_updates+1;
state.critic_updates=step; delayed=mod(step,cfg.policy_delay)==0;
if delayed
    state.target_critic1=softUpdate(state.target_critic1,state.critic1,cfg.target_tau);
    state.target_critic2=softUpdate(state.target_critic2,state.critic2,cfg.target_tau);
    state.target_updates=state.target_updates+1;
    ledger.(key).target_critic_updates=ledger.(key).target_critic_updates+1;
end
finiteNetwork(state.critic1); finiteNetwork(state.critic2);
finiteNetwork(state.target_critic1); finiteNetwork(state.target_critic2);
info=struct('critic_step',step,'critic1_loss',number(loss.critic1), ...
    'critic2_loss',number(loss.critic2),'critic_total',number(loss.total), ...
    'target_mean',mean(target),'target_action_max',max(abs(td.target_action)), ...
    'actor_updates',0,'target_actor_updates',0,'target_critics_updated',delayed, ...
    'environment_steps',state.environment_steps,'data_role',cfg.data_role,'conclusion_allowed',false);
ledger.(key).successful_calls=ledger.(key).successful_calls+1;
end
