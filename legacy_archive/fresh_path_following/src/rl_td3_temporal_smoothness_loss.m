function [loss, detail] = rl_td3_temporal_smoothness_loss(actor, pairs, cfg, weight)
%RL_TD3_TEMPORAL_SMOOTHNESS_LOSS Independent, differentiable Actor regularizer.
%   PAIRS has exactly role, obs, next, done and pair_valid. Observations are
%   12-by-N numeric arrays; done/pair_valid are logical 1-by-N rows. Each
%   column is one source transition, never an adjacent random-batch column.
%   The caller must establish same-trajectory, Ts-spaced, valid successors
%   before setting pair_valid. Unknown truncation successors are not valid.
%   Only TRAIN data are accepted; no Truth or other data fields are accepted.
%
%   For each retained observation o, uPrev = o(8)*cfg.action_upper_rad and
%   d(o) = clip(uPrev + step*clip(actor(o),-1,1), lower, upper) - uPrev.
%   LOSS = weight*mean(((d(next)-d(obs))/step).^2).
%   Both Actor evaluations remain on the differentiation trace. Call inside
%   dlfeval to differentiate LOSS with respect to actor.Learnables.
%
%   This is a regularizer on the recorded observation distribution: next's
%   command history is from the collection policy, not a candidate rollout.
%   It neither trains nor updates ACTOR and is not connected to any learner.
%   WEIGHT is explicit: this function does not tune it or choose a policy.
%   With no eligible pairs, return a differentiable zero and num_pairs = 0.

assert(isa(actor,'dlnetwork'), 'PFCS:RLSmooth:Actor', ...
    'A dlnetwork Actor is required.');
required = {'role','obs','next','done','pair_valid'};
assert(isstruct(pairs) && isscalar(pairs) && ...
    isequal(sort(fieldnames(pairs)),sort(required(:))), ...
    'PFCS:RLSmooth:Fields', 'Only the declared transition fields are accepted.');
assert((ischar(pairs.role) || isstring(pairs.role)) && ...
    isscalar(string(pairs.role)) && string(pairs.role) == "TRAIN", ...
    'PFCS:RLSmooth:Split', 'Only TRAIN pairs may define an Actor regularizer.');
assert(isfloat(pairs.obs) && isreal(pairs.obs) && ismatrix(pairs.obs) && ...
    size(pairs.obs,1) == 12 && isfloat(pairs.next) && isreal(pairs.next) && ...
    isequal(size(pairs.next),size(pairs.obs)), ...
    'PFCS:RLSmooth:Shape', 'obs and next must be matching 12-by-N real arrays.');
n = size(pairs.obs,2);
assert(islogical(pairs.done) && isequal(size(pairs.done),[1,n]) && ...
    islogical(pairs.pair_valid) && isequal(size(pairs.pair_valid),[1,n]), ...
    'PFCS:RLSmooth:Mask', 'done and pair_valid must be logical 1-by-N rows.');
assert(isstruct(cfg) && isscalar(cfg) && ...
    all(isfield(cfg,{'action_step_rad','action_lower_rad','action_upper_rad'})), ...
    'PFCS:RLSmooth:Config', 'The command increment and bounds are required.');
limits = [cfg.action_step_rad,cfg.action_lower_rad,cfg.action_upper_rad];
assert(isnumeric(limits) && isreal(limits) && numel(limits) == 3 && ...
    all(isfinite(limits)) && limits(1) > 0 && limits(2) < 0 && limits(3) > 0, ...
    'PFCS:RLSmooth:Config', 'Expected a positive step and bounds spanning zero.');
assert(isnumeric(weight) && isreal(weight) && isscalar(weight) && ...
    isfinite(weight) && weight >= 0, ...
    'PFCS:RLSmooth:Weight', 'The explicit weight must be finite and nonnegative.');

mask = pairs.pair_valid & ~pairs.done;
indices = find(mask);
obs = pairs.obs(:,indices);
next = pairs.next(:,indices);
assert(all(isfinite(obs),'all') && all(isfinite(next),'all'), ...
    'PFCS:RLSmooth:Finite', 'Eligible observations must be finite.');
previous = [obs(8,:),next(8,:)]*cfg.action_upper_rad;
tolerance = 8*eps('single')*max(abs(limits(2:3)));
assert(all(previous >= cfg.action_lower_rad-tolerance & ...
    previous <= cfg.action_upper_rad+tolerance), ...
    'PFCS:RLSmooth:History', 'Eligible command histories must respect bounds.');

prototype = extractdata(actor.Learnables.Value{1});
if isempty(indices)
    % A synthetic zero input keeps every Actor parameter on the trace while
    % never evaluating masked, potentially invalid source observations.
    out = forward(actor,dlarray(zeros(12,1,'like',prototype),'CB'));
    assert(all(isfinite(extractdata(out)),'all'), ...
        'PFCS:RLSmooth:Finite', 'Actor output must be finite.');
    raw = sum(out,'all')*0;
    currentIncrement = dlarray(zeros(1,0,'like',prototype),'CB');
    nextIncrement = currentIncrement;
    difference = currentIncrement;
else
    x = dlarray(cast(obs,'like',prototype),'CB');
    xn = dlarray(cast(next,'like',prototype),'CB');
    currentIncrement = effectiveIncrement(actor,x,cfg);
    nextIncrement = effectiveIncrement(actor,xn,cfg);
    difference = (nextIncrement-currentIncrement)/cfg.action_step_rad;
    raw = mean(difference.^2,'all');
end
loss = weight*raw;
assert(all(isfinite(extractdata(loss)),'all'), ...
    'PFCS:RLSmooth:Finite', 'The weighted penalty must be finite.');
detail = struct('weight',weight,'num_pairs',numel(indices), ...
    'pair_indices',indices,'pair_mask',mask,'unweighted_loss',raw, ...
    'current_increment_rad',currentIncrement, ...
    'next_increment_rad',nextIncrement, ...
    'normalized_increment_difference',difference);
end

function increment = effectiveIncrement(actor,x,cfg)
a = forward(actor,x);
assert(isequal(size(a),[1,size(x,2)]) && ...
    all(isfinite(extractdata(a)),'all'), ...
    'PFCS:RLSmooth:ActorOutput', 'Actor output must be finite and 1-by-N.');
a = min(max(a,-1),1);
previous = x(8,:)*cfg.action_upper_rad;
command = min(max(previous+cfg.action_step_rad*a, ...
    cfg.action_lower_rad),cfg.action_upper_rad);
increment = command-previous;
end
