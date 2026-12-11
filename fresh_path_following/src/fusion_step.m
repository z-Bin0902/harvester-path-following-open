function [output,next] = fusion_step(input,policy,committed,cfg)
%FUSION_STEP Pure single-tick fusion kernel, not a closed-loop controller.
% The caller supplies already selected MHE feedback and an admissible MPC
% base. It commits NEXT once per 0.2 s. Repeating the same INPUT/COMMITTED
% pair has no hidden state changes; reusing NEXT at the same tick is rejected.
fields = {'tick','xi','theta','tracking_error','base_command_rad','residual_enabled'};
assert(isstruct(input) && isscalar(input) && all(isfield(input,fields)) && ...
    isempty(setdiff(fieldnames(input),fields)), ...
    'PFCS:Fusion:Input','Only declared measurement, estimate and MPC fields are accepted.');
validateattributes(input.tick,{'double'},{'real','finite','scalar','integer','nonnegative'});
assert(isa(policy,'function_handle'), ...
    'PFCS:Fusion:Policy','A scalar normalized-output policy callback is required.');
assert(islogical(input.residual_enabled) && isscalar(input.residual_enabled), ...
    'PFCS:Fusion:Input','residual_enabled must be a logical scalar.');
if isempty(committed)
    committed = struct('next_tick',0,'history',cfg.initial_history_rad, ...
        'theta_filter',[],'trust',[]);
end
assert(isstruct(committed) && isscalar(committed) && ...
    all(isfield(committed,{'next_tick','history','theta_filter','trust'})), ...
    'PFCS:Fusion:State','Invalid committed state.');
assert(input.tick == committed.next_tick, ...
    'PFCS:Fusion:Tick','Skipped or duplicated committed control tick.');
[obs,filter,estimateDetail] = fusion_observation(input.xi,input.theta, ...
    committed.history,committed.theta_filter,cfg);
[trust,trustDetail] = fusion_trust_step(input.tracking_error,committed.trust,cfg);
if input.residual_enabled
    actorOutput = policy(obs);
    alpha = trustDetail.alpha_current;
else
    actorOutput = 0;
    alpha = 0;
end
[command,action] = fusion_residual_action(actorOutput,alpha, ...
    input.base_command_rad,committed.history(1),cfg);
if ~input.residual_enabled || ~action.actor_valid
    trust.alpha = 0;
end
trustDetail.alpha_next_before_disable = trustDetail.alpha_next;
trustDetail.alpha_next = trust.alpha;
next = struct('next_tick',input.tick+1, ...
    'history',[command;committed.history(1)],'theta_filter',filter,'trust',trust);
output = struct('command_rad',command,'observation',obs,'action',action, ...
    'alpha_used',action.alpha_used,'alpha_next',trust.alpha, ...
    'trust_diagnostic',trustDetail,'feedback',estimateDetail, ...
    'status',"EXPLORATORY_INTERFACE_ONLY",'conclusion_allowed',false);
end
