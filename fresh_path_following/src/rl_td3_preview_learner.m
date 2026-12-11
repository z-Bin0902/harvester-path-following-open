function varargout = rl_td3_preview_learner(action, varargin)
%RL_TD3_PREVIEW_LEARNER TD3 with expert-only cloning and resumable state.
% Twin target minimum, delayed actor, clipped target smoothing and Polyak
% targets follow Fujimoto et al. (2018). BC never supervises online actions.
switch string(action)
    case "create"
        cfg = varargin{1};
        state = struct('cfg',cfg,'actor',network(12,cfg,true), ...
            'critic1',network(13,cfg,false),'critic2',network(13,cfg,false), ...
            'step',0,'actor_step',0,'actor_m',[],'actor_v',[], ...
            'critic1_m',[],'critic1_v',[],'critic2_m',[],'critic2_v',[], ...
            'replay',emptyReplay(),'rng',rng);
        state.target_actor = state.actor;
        state.target_critic1 = state.critic1;
        state.target_critic2 = state.critic2;
        varargout = {state};
    case "append"
        state = varargin{1};
        data = varargin{2};
        names = fieldnames(state.replay);
        for k = 1:numel(names)
            key = names{k};
            value = [state.replay.(key), data.(key)];
            first = max(1,size(value,2)-state.cfg.learn.replay_capacity+1);
            state.replay.(key) = value(:,first:end);
        end
        varargout = {state};
    case "pretrain"
        [varargout{1:nargout}] = pretrain(varargin{:});
    case "update"
        [varargout{1:nargout}] = update(varargin{:});
    case "micro_init"
        varargout = {microInit(varargin{:})};
    case "micro_update"
        [varargout{1:nargout}] = microUpdate(varargin{:});
    case "sample_recovery"
        varargout = {recoveryIndices(varargin{:})};
    case "q_balance"
        varargout = {qBalance(varargin{:})};
    case "complete_returns"
        varargout = {completeReturns(varargin{:})};
    case "calibrate_critics"
        [varargout{1:nargout}] = calibrateCritics(varargin{:});
    case "pair_calibration_scales"
        varargout = {pairCalibrationScales(varargin{:})};
    case "calibrate_action_pairs"
        [varargout{1:nargout}] = calibrateActionPairs(varargin{:});
    case "actor_direction_check"
        varargout = {actorDirectionCheck(varargin{:})};
    case "bounded_actor_init"
        varargout = {boundedActorInit(varargin{:})};
    case "bounded_actor_step"
        [varargout{1:nargout}] = boundedActorStep(varargin{:});
    % BEGIN SMALL JOINT DISPATCH
    case "joint_init"
        varargout = {jointInit(varargin{:})};
    case "joint_append"
        varargout = {jointAppend(varargin{:})};
    case "joint_step"
        [varargout{1:nargout}] = jointStep(varargin{:});
    % END SMALL JOINT DISPATCH
    % BEGIN FROZEN CRITIC DISPATCH
    case "frozen_critic_near_pairs"
        varargout = {attachNearPairs(varargin{:})};
    case "current_policy_critic_init"
        varargout = {currentPolicyCriticInit(varargin{:})};
    case "frozen_critic_init"
        varargout = {frozenCriticInit(varargin{:})};
    case "frozen_critic_continuation_init"
        varargout = {frozenContinuationInit(varargin{:})};
    case "frozen_critic_continuation_step"
        [varargout{1:nargout}] = frozenContinuationStep(varargin{:});
    case "frozen_critic_step"
        [varargout{1:nargout}] = frozenCriticStep(varargin{:});
    % END FROZEN CRITIC DISPATCH
    case "policy"
        s = varargin{1};
        varargout = {struct('schema_version',"PFCS_RL_TD3_PREVIEW_POLICY_V1", ...
            'cfg',s.cfg,'actor',s.actor,'UseExplorationPolicy',false)};
    case "sample_expert"
        varargout = {balancedIndices(varargin{:})};
    otherwise
        error('PFCS:RLPreview:LearnerAction','Unknown learner operation.');
end
end

% BEGIN FROZEN CRITIC IMPLEMENTATION
function p=attachNearPairs(p,t)
% Separate paired supervision; never append its suffixes to TD/MC replay.
assert(p.step==0 && p.actor_updates==0 && isequaln(p.actor,p.target_actor) && ...
    ~isfield(p,'pair_targets'),'PFCS:NearPair:State','Fresh frozen diagnostic state required.');
names={'role','usage','obs','baseline_action','alternative_action','baseline_return', ...
    'alternative_return','remaining','time','baseline_trajectory_id','alternative_trajectory_id'};
assert(isequal(sort(fieldnames(t)),sort(names(:))), ...
    'PFCS:NearPair:Whitelist','Only declared causal paired labels are allowed.');
assert(isscalar(string(t.role)) && string(t.role)=="TRAIN" && ...
    isscalar(string(t.usage)) && string(t.usage)=="PAIRED_RETURN_DIFFERENCE_ONLY", ...
    'PFCS:NearPair:Split','Only TRAIN paired-return labels are allowed.');
n=size(t.obs,2); d=p.data;
assert(n>0 && isequal(size(t.obs),[12,n]) && all(isfinite(t.obs),'all'), ...
    'PFCS:NearPair:Shape','Invalid paired observations.');
rows=names(4:end);
for k=1:numel(rows)
    v=t.(rows{k});
    assert(isnumeric(v) && isreal(v) && isequal(size(v),[1,n]) && all(isfinite(v)), ...
        'PFCS:NearPair:Shape','Invalid paired row.');
end
assert(all(abs(t.baseline_action)<=1) && all(abs(t.alternative_action)<=1) && ...
    all(t.remaining>=0) && all(t.time>=0) && ...
    all(abs(abs(t.alternative_action-t.baseline_action)-.0125)<5e-6), ...
    'PFCS:NearPair:Offset','Expected only the declared near actions.');
ids=[t.baseline_trajectory_id,t.alternative_trajectory_id];
assert(all(ids>=1 & ids==fix(ids)) && numel(unique(t.alternative_trajectory_id))==n && ...
    isempty(intersect(t.alternative_trajectory_id,d.trajectory_id)), ...
    'PFCS:NearPair:Identity','New paired trajectories must be unique and separate.');
for k=1:n
    i=find(d.trajectory_id==t.baseline_trajectory_id(k) & abs(d.time-t.time(k))<1e-10);
    assert(isscalar(i) && ismember(i,d.pairs.base_index) && ~d.intervened(i), ...
        'PFCS:NearPair:Baseline','Pair must match an existing TRAIN probe.');
    assert(max(abs(double(t.obs(:,k))-double(d.obs(:,i))))<1e-7 && ...
        abs(t.baseline_action(k)-double(d.action(i)))<5e-6 && ...
        abs(t.baseline_return(k)-d.returns(i))<1e-8 && ...
        abs(t.remaining(k)-d.remaining(i))<1e-8, ...
        'PFCS:NearPair:Context','Paired baseline context or return changed.');
end
i=d.pairs.base_index; j=d.pairs.alt_index;
q=struct('role',"TRAIN",'usage',"PAIRED_RETURN_DIFFERENCE_ONLY", ...
    'obs',d.obs(:,i),'baseline_action',double(d.action(i)), ...
    'alternative_action',double(d.action(j)),'baseline_return',double(d.returns(i)), ...
    'alternative_return',double(d.returns(j)),'remaining',double(d.remaining(i)), ...
    'time',double(d.time(i)),'baseline_trajectory_id',double(d.trajectory_id(i)), ...
    'alternative_trajectory_id',double(d.trajectory_id(j)));
for k=3:numel(names)
    name=names{k}; q.(name)=[q.(name),t.(name)];
end
p.pair_targets=q;
end

function p=currentPolicyCriticInit(source,d)
% This initializer admits complete pi0 suffixes at their absolute times.
expected={'role','obs','action','returns','time','intervened','trajectory_id', ...
    'pairs','next','reward','done','remaining','next_remaining'};
assert(isequal(sort(fieldnames(d)),sort(expected(:))), ...
    'PFCS:CurrentPolicy:Whitelist','Only declared causal learning fields are allowed.');
assert(isscalar(string(d.role)) && string(d.role)=="TRAIN", ...
    'PFCS:CurrentPolicy:Split','Only TRAIN data may initialize a diagnostic critic.');
n=size(d.obs,2);
assert(n>0 && isequal(size(d.obs),[12,n]) && isequal(size(d.next),[12,n]), ...
    'PFCS:CurrentPolicy:Shape','Invalid observation matrices.');
rows={'action','returns','time','intervened','trajectory_id','reward','done','remaining','next_remaining'};
for k=1:numel(rows)
    v=d.(rows{k});
    assert(isequal(size(v),[1,n]) && all(isfinite(v)), ...
        'PFCS:CurrentPolicy:Shape','Invalid row data.');
end
assert(islogical(d.intervened) && islogical(d.done) && ...
    all(isfinite([d.obs(:);d.next(:)])) && all(abs(d.action)<=1) && ...
    all(d.time>=0) && all(d.remaining>=0) && all(d.next_remaining>=0), ...
    'PFCS:CurrentPolicy:Context','Invalid causal context.');
assert(isequal(sort(fieldnames(d.pairs)),sort({'base_index';'alt_index'})), ...
    'PFCS:CurrentPolicy:Pairs','Invalid pair schema.');
i=double(d.pairs.base_index); j=double(d.pairs.alt_index);
validateattributes(i,{'numeric'},{'row','nonempty','integer','>=',1,'<=',n});
validateattributes(j,{'numeric'},{'row','numel',numel(i),'integer','>=',1,'<=',n});
assert(numel(unique(j))==numel(j) && isequal(sort(j),find(d.intervened)), ...
    'PFCS:CurrentPolicy:Pairs','Each intervention must have exactly one pair.');
for id=unique(d.trajectory_id,'stable')
    k=find(d.trajectory_id==id);
    assert(all(diff(k)==1) && all(abs(diff(d.time(k))-source.cfg.Ts)<1e-8), ...
        'PFCS:CurrentPolicy:Time','Suffix samples must be consecutive in absolute time.');
    assert(sum(d.done(k))==1 && d.done(k(end)), ...
        'PFCS:CurrentPolicy:Terminal','A complete suffix must end at a real terminal.');
    if any(d.intervened(k))
        assert(sum(d.intervened(k))==1 && d.intervened(k(1)), ...
            'PFCS:CurrentPolicy:Prefix','Pre-intervention transitions are forbidden.');
    else
        assert(abs(d.time(k(1)))<1e-10, ...
            'PFCS:CurrentPolicy:Time','The unmodified baseline starts at zero.');
    end
    g=0;
    for z=fliplr(k)
        g=double(d.reward(z))+source.cfg.learn.gamma*g;
        assert(abs(g-d.returns(z))<1e-8, ...
            'PFCS:CurrentPolicy:Return','Complete returns do not match this suffix.');
    end
end
assert(all(~d.intervened(i)) && all(d.intervened(j)) && ...
    all(d.trajectory_id(i)~=d.trajectory_id(j)) && ...
    max(abs(d.time(i)-d.time(j)))<1e-10 && ...
    max(abs(d.remaining(i)-d.remaining(j)))<1e-8 && ...
    max(abs(double(d.obs(:,i))-double(d.obs(:,j))),[],'all')<1e-7, ...
    'PFCS:CurrentPolicy:Pairs','Pairs must share the same causal state and absolute time.');
for z=i
    assert(~any(d.intervened(d.trajectory_id==d.trajectory_id(z))), ...
        'PFCS:CurrentPolicy:Pairs','A pair baseline cannot contain a future intervention.');
end
a=double(extractdata(predict(source.actor,dlarray(single(d.obs),'CB'))));
assert(all(abs(a(~d.intervened)-double(d.action(~d.intervened)))<5e-6) && ...
    all(abs(abs(a(d.intervened)-double(d.action(d.intervened)))-.025)<5e-6), ...
    'PFCS:CurrentPolicy:Policy','Labels must use pi0 after the declared training intervention.');
scales=struct('return_scale',max(1,sqrt(mean(double(d.returns).^2))), ...
    'difference_scale',max(1,sqrt(mean(double(d.returns(j)-d.returns(i)).^2))));
originalRng=rng; cleanup=onCleanup(@()rng(originalRng)); %#ok<NASGU>
q1=extendCriticInput(source.critic1,source.cfg);
q2=extendCriticInput(source.critic2,source.cfg);
p=struct('cfg',source.cfg,'actor',source.actor,'target_actor',source.actor, ...
    'critic1',q1,'critic2',q2,'target_critic1',q1,'target_critic2',q2, ...
    'step',0,'max_steps',3000,'use_distance',true,'distance_scale_m',50, ...
    'target_noise',0,'target_delay',2,'actor_updates',0,'data',d,'scales',scales, ...
    'optimizer',struct('critic1_m',[],'critic1_v',[],'critic2_m',[],'critic2_v',[]));
end

function p=frozenCriticInit(source,data,useDistance)
% Independent diagnostic state. The supplied source remains untouched.
expected={'role','obs','action','returns','time','intervened','trajectory_id', ...
    'pairs','next','reward','done','remaining','next_remaining'};
assert(isequal(sort(fieldnames(data)),sort(expected(:))), ...
    'PFCS:FrozenCritic:Whitelist','Unexpected learning-data fields.');
scales=pairCalibrationScales(data);
n=size(data.obs,2);
assert(isequal(size(data.next),[12,n]) && isequal(size(data.reward),[1,n]) && ...
    isequal(size(data.done),[1,n]) && isequal(size(data.remaining),[1,n]) && ...
    isequal(size(data.next_remaining),[1,n]) && ...
    all(isfinite([data.next(:);data.reward(:);data.remaining(:);data.next_remaining(:)])) && ...
    all(data.remaining>=0) && all(data.next_remaining>=0), ...
    'PFCS:FrozenCritic:Context','Invalid causal replay context.');
ids=unique(data.trajectory_id,'stable');
for id=ids
    k=find(data.trajectory_id==id);
    assert(sum(data.done(k))==1 && data.done(k(end)), ...
        'PFCS:FrozenCritic:Terminal','Only complete terminal trajectories are allowed.');
end
a=extractdata(predict(source.actor,dlarray(single(data.obs),'CB')));
assert(max(abs(double(a(~data.intervened))-double(data.action(~data.intervened))))<5e-6 && ...
    all(abs(double(a(data.intervened))-double(data.action(data.intervened)))<=.05+5e-6), ...
    'PFCS:FrozenCritic:Policy','Labels must continue with the same frozen Actor.');
validateattributes(useDistance,{'logical'},{'scalar'});
originalRng=rng; cleanup=onCleanup(@()rng(originalRng)); %#ok<NASGU>
q1=source.critic1; q2=source.critic2;
if useDistance
    q1=extendCriticInput(q1,source.cfg); q2=extendCriticInput(q2,source.cfg);
end
p=struct('cfg',source.cfg,'actor',source.actor,'target_actor',source.actor, ...
    'critic1',q1,'critic2',q2,'target_critic1',q1,'target_critic2',q2, ...
    'step',0,'max_steps',3000,'use_distance',useDistance,'distance_scale_m',50, ...
    'target_noise',0,'target_delay',2,'actor_updates',0,'data',data,'scales',scales, ...
    'optimizer',struct('critic1_m',[],'critic1_v',[],'critic2_m',[],'critic2_v',[]));
end

function net=extendCriticInput(old,cfg)
net=network(14,cfg,false);
assert(isequal(net.Learnables.Layer,old.Learnables.Layer) && ...
    isequal(net.Learnables.Parameter,old.Learnables.Parameter));
for k=1:height(old.Learnables)
    value=extractdata(old.Learnables.Value{k});
    if old.Learnables.Layer(k)=="hidden1" && old.Learnables.Parameter(k)=="Weights"
        assert(size(value,2)==13,'PFCS:FrozenCritic:Dimension','Expected original Critic.');
        value=[value,zeros(size(value,1),1,'like',value)];
    end
    net.Learnables.Value{k}=dlarray(value);
end
end

function x=frozenCriticInput(obs,action,remaining,useDistance)
x=single([obs;action]);
if useDistance,x=[x;single(remaining/50)];end
x=dlarray(x,'CB');
end

function p=frozenContinuationInit(p)
% Explicit one-time continuation; preserve all learned and optimizer state.
assert(p.step==3000 && p.max_steps==3000 && ~isfield(p,'continuation') && ...
    p.actor_updates==0 && p.target_noise==0 && p.target_delay==2 && ...
    p.use_distance && p.distance_scale_m==50, ...
    'PFCS:Continuation:State','Only the completed fixed 3000-step state may continue.');
assert(isequaln(p.actor,p.target_actor), ...
    'PFCS:Continuation:Actor','Frozen Actor identity differs.');
assert(string(p.data.role)=="TRAIN" && isfield(p,'pair_targets') && ...
    string(p.pair_targets.role)=="TRAIN" && ...
    string(p.pair_targets.usage)=="PAIRED_RETURN_DIFFERENCE_ONLY", ...
    'PFCS:Continuation:Split','Only the existing TRAIN pools may continue.');
assert(isequal(sort(fieldnames(p.optimizer)), ...
    sort({'critic1_m';'critic1_v';'critic2_m';'critic2_v'})), ...
    'PFCS:Continuation:Optimizer','Unexpected Adam state.');
for c=1:2
    net=p.("critic"+c);
    for suffix=["_m","_v"]
        moment=p.optimizer.("critic"+c+suffix);
        assert(istable(moment) && height(moment)==height(net.Learnables) && ...
            isequal(moment.Layer,net.Learnables.Layer) && ...
            isequal(moment.Parameter,net.Learnables.Parameter), ...
            'PFCS:Continuation:Optimizer','Missing or incompatible Adam moments.');
        for k=1:height(moment)
            value=extractdata(moment.Value{k});
            assert(isequal(size(value),size(extractdata(net.Learnables.Value{k}))) && ...
                all(isfinite(value),'all'), ...
                'PFCS:Continuation:Optimizer','Invalid Adam moment values.');
        end
    end
end
p.max_steps=6000;
p.continuation=struct('source_step',3000,'additional_steps',3000,'final_step',6000);
end

function [p,record]=frozenContinuationStep(p,id,aid)
expected=struct('source_step',3000,'additional_steps',3000,'final_step',6000);
assert(isfield(p,'continuation') && isequal(p.continuation,expected) && ...
    p.step>=3000 && p.step<6000 && p.max_steps==6000, ...
    'PFCS:Continuation:Budget','Continuation budget changed or exhausted.');
[p,record]=frozenCriticStepCore(p,id,aid,6000);
end

function [p,record]=frozenCriticStep(p,id,aid)
[p,record]=frozenCriticStepCore(p,id,aid,3000);
end

function [p,record]=frozenCriticStepCore(p,id,aid,limit)
assert(p.step<limit && p.max_steps==limit && p.target_noise==0 && ...
    p.target_delay==2 && p.distance_scale_m==50 && p.actor_updates==0, ...
    'PFCS:FrozenCritic:Budget','Frozen diagnostic limits changed or exhausted.');
d=p.data; cfg=p.cfg.learn;
assert(string(d.role)=="TRAIN",'PFCS:FrozenCritic:Split','Validation cannot update critics.');
assert(isequaln(p.actor,p.target_actor),'PFCS:FrozenCritic:Actor','Frozen target Actor changed.');
validateattributes(id,{'numeric'},{'vector','integer','>=',1,'<=',size(d.obs,2),'numel',cfg.batch_size});
validateattributes(aid,{'numeric'},{'vector','integer','>=',1,'<=',size(d.obs,2),'numel',cfg.batch_size});
id=double(id(:).'); aid=double(aid(:).');
ta=extractdata(predict(p.target_actor,dlarray(single(d.next(:,id)),'CB')));
xn=frozenCriticInput(d.next(:,id),ta,d.next_remaining(id),p.use_distance);
q1=extractdata(predict(p.target_critic1,xn)); q2=extractdata(predict(p.target_critic2,xn));
y=single(d.reward(id))+cfg.gamma*single(~d.done(id)).*min(q1,q2);
x=frozenCriticInput(d.obs(:,id),d.action(id),d.remaining(id),p.use_distance);
xa=frozenCriticInput(d.obs(:,aid),d.action(aid),d.remaining(aid),p.use_distance);
i=d.pairs.base_index; j=d.pairs.alt_index;
x0=frozenCriticInput(d.obs(:,i),d.action(i),d.remaining(i),p.use_distance);
x1=frozenCriticInput(d.obs(:,j),d.action(j),d.remaining(j),p.use_distance);
delta=dlarray(single(d.returns(j)-d.returns(i)),'CB');
if isfield(p,'pair_targets')
    t=p.pair_targets;
    assert(string(t.role)=="TRAIN" && string(t.usage)=="PAIRED_RETURN_DIFFERENCE_ONLY", ...
        'PFCS:NearPair:Split','Paired labels cannot change data role.');
    x0=frozenCriticInput(t.obs,t.baseline_action,t.remaining,p.use_distance);
    x1=frozenCriticInput(t.obs,t.alternative_action,t.remaining,p.use_distance);
    delta=dlarray(single(t.alternative_return-t.baseline_return),'CB');
end
ya=dlarray(single(d.returns(aid)),'CB'); target=dlarray(y,'CB');
[l1,g1,c1]=dlfeval(@jointCriticLoss,p.critic1,x,target,xa,ya,x0,x1,delta,p.scales);
[l2,g2,c2]=dlfeval(@jointCriticLoss,p.critic2,x,target,xa,ya,x0,x1,delta,p.scales);
parts=double(extractdata([c1;c2])); losses=double(extractdata([l1,l2]));
assert(all(isfinite([parts(:);losses(:)])),'PFCS:FrozenCritic:Finite','Nonfinite diagnostic loss.');
p.step=p.step+1; o=p.optimizer;
[p.critic1,o.critic1_m,o.critic1_v]=adamupdate(p.critic1,g1,o.critic1_m,o.critic1_v,p.step,cfg.critic_rate);
[p.critic2,o.critic2_m,o.critic2_v]=adamupdate(p.critic2,g2,o.critic2_m,o.critic2_v,p.step,cfg.critic_rate);
if mod(p.step,p.target_delay)==0
    p.target_critic1=blend(p.target_critic1,p.critic1,cfg.tau);
    p.target_critic2=blend(p.target_critic2,p.critic2,cfg.tau);
end
p.optimizer=o;
record=struct('step',p.step,'indices',uint32(id),'anchor_indices',uint32(aid), ...
    'target_actions',ta,'td_targets',y,'parts',parts,'losses',losses,'actor_updates',0);
end
% END FROZEN CRITIC IMPLEMENTATION

function net = network(n,cfg,isActor)
layers = [featureInputLayer(n,'Normalization','none','Name','input')
    fullyConnectedLayer(cfg.learn.hidden_units,'Name','hidden1')
    reluLayer('Name','relu1')
    fullyConnectedLayer(cfg.learn.hidden_units,'Name','hidden2')
    reluLayer('Name','relu2')
    fullyConnectedLayer(1,'Name','output')];
if isActor
    layers = [layers;tanhLayer('Name','normalized_increment')];
end
net = dlnetwork(layers);
end

function data = emptyReplay()
data = struct('obs',zeros(12,0,'single'),'action',zeros(1,0,'single'), ...
    'next',zeros(12,0,'single'),'reward',zeros(1,0,'single'), ...
    'done',false(1,0),'applied',zeros(1,0,'single'),'expert',false(1,0));
end

function [s,report] = pretrain(s,expert,validation)
cfg = s.cfg;
best = inf;
stale = 0;
epochRows = zeros(cfg.learn.bc_epochs,3);
bestNet = s.actor;
m = []; v = []; iteration = 0;
for epoch = 1:cfg.learn.bc_epochs
    losses = [];
    for k = 1:ceil(size(expert.obs,2)/cfg.learn.batch_size)
        id = balancedIndices(expert,cfg.learn.batch_size);
        x = dlarray(expert.obs(:,id),'CB');
        y = dlarray(expert.action(:,id),'CB');
        [loss,g] = dlfeval(@cloneLoss,s.actor,x,y);
        iteration = iteration+1;
        [s.actor,m,v] = adamupdate(s.actor,g,m,v,iteration,cfg.learn.bc_rate);
        losses(end+1) = double(extractdata(loss)); %#ok<AGROW>
    end
    predicted = extractdata(predict(s.actor,dlarray(validation.obs,'CB')));
    rmse = sqrt(mean((predicted-validation.action).^2));
    epochRows(epoch,:) = [epoch,mean(losses),rmse];
    if rmse < best
        best = rmse;
        bestNet = s.actor;
        bestOptimizer = struct('m',m,'v',v,'iteration',iteration); %#ok<NASGU>
        bestEpoch = epoch;
        stale = 0;
    else
        stale = stale+1;
    end
    if mod(epoch,10)==0
        fprintf('BC epoch %d: validation increment RMSE %.5f\n',epoch,rmse);
    end
    if stale >= cfg.learn.bc_patience
        break;
    end
end
s.actor = bestNet;
s.target_actor = bestNet;
% Offline BC optimizer is saved independently; online Adam starts afresh.
s.pretrain_optimizer = bestOptimizer;
s.rng = rng;
report = struct('epochs',array2table(epochRows(1:epoch,:), ...
    'VariableNames',{'epoch','balanced_mse','validation_increment_rmse'}), ...
    'selected_epoch',bestEpoch,'validation_increment_rmse',double(best), ...
    'train_samples',size(expert.obs,2),'validation_samples',size(validation.obs,2));
end

function id = balancedIndices(data,count)
assert(all(data.expert), 'PFCS:RLPreview:ExpertOnly', ...
    'Cloning accepts expert samples only, never self-generated actions.');
% Balanced straight recovery / cruise / left / right curvature-preview bins.
kappa = data.obs(7,:);
future = data.obs(10:12,:);
kappa(abs(kappa)<0.02) = sum(future(:,abs(kappa)<0.02),1)/3;
group = ones(1,numel(kappa));
group(abs(data.obs(1,:))>0.05 | abs(data.obs(2,:))>0.03) = 2;
group(kappa>0.02) = 3;
group(kappa< -0.02) = 4;
available = unique(group);
id = zeros(1,count);
for k = 1:count
    pool = find(group == available(mod(k-1,numel(available))+1));
    id(k) = pool(randi(numel(pool)));
end
id = id(randperm(count));
end

function [loss,g] = cloneLoss(net,x,y)
loss = mean((forward(net,x)-y).^2,'all');
g = dlgradient(loss,net.Learnables);
end

function [s,stats,detail] = update(s,expert,count,criticsOnly,options)
if nargin < 4
    criticsOnly = false;
end
cfg = s.cfg.learn;
micro = nargin>=5;
detail = struct();
if micro
    detail.replay_indices=zeros(count,cfg.batch_size,'uint32');
    detail.q_coefficient=NaN(count,1);
    detail.bc_mse=NaN(count,1);
end
assert(~isempty(s.replay.action),'PFCS:RLPreview:EmptyReplay','Replay is empty.');
stats = zeros(count,3);
for k = 1:count
    if micro
        id=recoveryIndices(s.replay,cfg.batch_size,s.cfg,options.recovery_threshold_m);
        detail.replay_indices(k,:)=uint32(id);
    else
        id = randi(size(s.replay.obs,2),1,cfg.batch_size);
    end
    x = dlarray(s.replay.obs(:,id),'CB');
    a = dlarray(s.replay.action(:,id),'CB');
    xn = dlarray(s.replay.next(:,id),'CB');
    targetA = extractdata(predict(s.target_actor,xn));
    noise = min(max(cfg.target_noise*randn(size(targetA),'single'), ...
        -cfg.target_noise_clip),cfg.target_noise_clip);
    targetA = dlarray(min(max(targetA+noise,-1),1),'CB');
    q1 = extractdata(predict(s.target_critic1,[xn;targetA]));
    q2 = extractdata(predict(s.target_critic2,[xn;targetA]));
    target = dlarray(s.replay.reward(:,id) + cfg.gamma * ...
        single(~s.replay.done(:,id)).*min(q1,q2),'CB');
    [loss1,g1] = dlfeval(@criticLoss,s.critic1,[x;a],target);
    [loss2,g2] = dlfeval(@criticLoss,s.critic2,[x;a],target);
    s.step = s.step+1;
    [s.critic1,s.critic1_m,s.critic1_v] = adamupdate(s.critic1,g1, ...
        s.critic1_m,s.critic1_v,s.step,cfg.critic_rate);
    [s.critic2,s.critic2_m,s.critic2_v] = adamupdate(s.critic2,g2, ...
        s.critic2_m,s.critic2_v,s.step,cfg.critic_rate);
    actorLossValue = NaN;
    if mod(s.step,cfg.policy_delay)==0
        if ~criticsOnly
            teacherId = balancedIndices(expert,cfg.batch_size);
            tx = dlarray(expert.obs(:,teacherId),'CB');
            ta = dlarray(expert.action(:,teacherId),'CB');
            if micro
                [loss,g,coefficient,bc]=dlfeval(@boundedActorLoss, ...
                    s.actor,s.critic1,x,tx,ta,options);
                detail.q_coefficient(k)=coefficient;
                detail.bc_mse(k)=double(extractdata(bc));
            else
                [loss,g] = dlfeval(@actorLoss,s.actor,s.critic1,x,tx,ta,cfg.expert_bc_weight);
            end
            s.actor_step = s.actor_step+1;
            [s.actor,s.actor_m,s.actor_v] = adamupdate(s.actor,g, ...
                s.actor_m,s.actor_v,s.actor_step,cfg.actor_rate);
            actorLossValue = double(extractdata(loss));
            s.target_actor = blend(s.target_actor,s.actor,cfg.tau);
        end
        s.target_critic1 = blend(s.target_critic1,s.critic1,cfg.tau);
        s.target_critic2 = blend(s.target_critic2,s.critic2,cfg.tau);
    end
    stats(k,:) = [double(extractdata(loss1)),double(extractdata(loss2)),actorLossValue];
end
s.rng = rng;
end

function s=microInit(s,data,role)
% Opt-in experiment only. Do not combine calibrated online critics with
% stale TD3 targets/Adam state or silently reuse the old expert replay.
assert(string(role)=="TRAIN",'PFCS:RLPreview:MicroSplit','Training split required.');
assert(~isempty(data.action) && ~any(data.expert), ...
    'PFCS:RLPreview:MicroReplay','Only declared low-speed Actor transitions initialize replay.');
s.target_actor=s.actor; s.target_critic1=s.critic1; s.target_critic2=s.critic2;
s.step=0; s.actor_step=0;
s.actor_m=[]; s.actor_v=[]; s.critic1_m=[]; s.critic1_v=[];
s.critic2_m=[]; s.critic2_v=[]; s.replay=emptyReplay();
s=rl_td3_preview_learner('append',s,data);
s.cfg.learn.actor_rate=2e-5; s.cfg.learn.policy_delay=4;
s.cfg.learn.exploration_noise=0.05;
% Target smoothing is also local to the observed behavior neighborhood.
s.cfg.learn.target_noise=0.05; s.cfg.learn.target_noise_clip=0.10;
s.micro_tune=struct('recovery_threshold_m',0.2,'q_scale',1, ...
    'q_floor',1,'q_cap',0.1,'max_critic_updates',1800,'max_actor_updates',375, ...
    'bc_weight',1,'sampler',"HALF_SMALL_ERROR_HALF_SIGN_BALANCED_RECOVERY");
s.rng=rng;
end

function [s,stats,detail]=microUpdate(s,expert,count,criticsOnly)
assert(isfield(s,'micro_tune'),'PFCS:RLPreview:MicroInit','Explicit initialization required.');
assert(all(expert.expert),'PFCS:RLPreview:ExpertOnly','Only teacher data may supervise BC.');
validateattributes(count,{'numeric'},{'scalar','integer','positive'});
extra=floor((s.step+count)/s.cfg.learn.policy_delay)-floor(s.step/s.cfg.learn.policy_delay);
assert(s.step+count<=s.micro_tune.max_critic_updates && ...
    s.actor_step+extra*double(~criticsOnly)<=s.micro_tune.max_actor_updates, ...
    'PFCS:RLPreview:MicroBudget','Declared micro-tuning update budget exceeded.');
[s,stats,detail]=update(s,expert,count,criticsOnly,s.micro_tune);
end

function id=recoveryIndices(data,count,cfg,threshold)
ey=double(data.obs(1,:))*cfg.scale.ey_m;
groups={find(abs(ey)<=threshold),find(ey>threshold),find(ey< -threshold)};
present=~cellfun(@isempty,groups);
assert(any(present),'PFCS:RLPreview:EmptyReplay','Replay is empty.');
weights=[0.5,0.25,0.25];
if present(1) && sum(present(2:3))==1,weights(2:3)=0.5;end
weights(~present)=0; weights=weights/sum(weights);
counts=floor(count*weights); remaining=count-sum(counts);
available=find(present);
for k=1:remaining
    j=available(mod(k-1,numel(available))+1); counts(j)=counts(j)+1;
end
id=[];
for k=available
    pool=groups{k}; id=[id,pool(randi(numel(pool),1,counts(k)))]; %#ok<AGROW>
end
id=id(randperm(count));
end

function coefficient=qBalance(q,options)
% Deliberately detach the scale: this is not a quotient-rule objective.
if isa(q,'dlarray'),q=extractdata(q);end
coefficient=min(options.q_cap,options.q_scale/max(mean(abs(double(q)),'all'),options.q_floor));
end

function [loss,g,coefficient,bc]=boundedActorLoss(actor,critic,x,tx,ta,options)
q=forward(critic,[x;forward(actor,x)]);
coefficient=qBalance(q,options);
bc=mean((forward(actor,tx)-ta).^2,'all');
loss=-coefficient*mean(q,'all')+options.bc_weight*bc;
g=dlgradient(loss,actor.Learnables);
end

function [loss,g] = criticLoss(net,x,y)
loss = mean((forward(net,x)-y).^2,'all');
g = dlgradient(loss,net.Learnables);
end

function [loss,g] = actorLoss(actor,critic,x,teacherX,teacherA,weight)
a = forward(actor,x);
q = forward(critic,[x;a]);
bc = mean((forward(actor,teacherX)-teacherA).^2,'all');
loss = -mean(q,'all') + weight*bc;
g = dlgradient(loss,actor.Learnables);
end

function target = blend(target,online,tau)
target = dlupdate(@(a,b) (1-tau)*a+tau*b,target,online.Learnables);
end

function returns=completeReturns(batch,gamma)
% Only one complete terminal trajectory; a truncated tail is unknown.
assert(~isempty(batch.reward) && numel(batch.reward)==numel(batch.done) && ...
    sum(batch.done)==1 && batch.done(end), ...
    'PFCS:RLPreview:CompleteReturn','A complete terminal trajectory is required.');
validateattributes(gamma,{'numeric'},{'scalar','finite','>=',0,'<=',1});
assert(all(isfinite(batch.reward)),'PFCS:RLPreview:ReturnFinite','Nonfinite reward.');
returns=zeros(size(batch.reward)); carry=0;
for k=numel(batch.reward):-1:1
    carry=double(batch.reward(k))+gamma*carry;
    returns(k)=carry;
end
end

function scales=pairCalibrationScales(data)
assert(isfield(data,'role') && isscalar(string(data.role)) && string(data.role)=="TRAIN", ...
    'PFCS:RLPreview:PairSplit','Only training data may set scales or update critics.');
n=size(data.obs,2); p=data.pairs;
assert(n>0 && isequal(size(data.obs),[12,n]) && isequal(size(data.action),[1,n]) && ...
    isequal(size(data.returns),[1,n]) && isequal(size(data.intervened),[1,n]) && ...
    isequal(size(data.time),[1,n]) && ...
    all(isfinite([data.obs(:);data.action(:);data.returns(:);data.time(:)])), ...
    'PFCS:RLPreview:PairData','Invalid paired calibration data.');
assert(~isempty(p.base_index) && isequal(size(p.base_index),size(p.alt_index)) && ...
    all([p.base_index,p.alt_index]>=1 & [p.base_index,p.alt_index]<=n) && ...
    all(mod([p.base_index,p.alt_index],1)==0), ...
    'PFCS:RLPreview:PairIndex','Invalid paired sample indices.');
i=p.base_index; j=p.alt_index;
assert(max(abs(double(data.obs(:,i))-double(data.obs(:,j))),[],'all')<1e-7 && ...
    all(data.time([i,j])==0) && ~any(data.intervened(i)) && all(data.intervened(j)) && ...
    isequal(sort(find(data.intervened)),sort(unique(j))) && ...
    all(abs(double(data.action(j))-double(data.action(i)))>1e-6), ...
    'PFCS:RLPreview:PairIdentity','Pairs must share their initial observation and differ only in first action.');
scales=struct('return_scale',max(1,sqrt(mean(double(data.returns).^2))), ...
    'difference_scale',max(1,sqrt(mean((double(data.returns(j))-double(data.returns(i))).^2))), ...
    'source_role',"TRAIN",'absolute_weight',1,'difference_weight',1);
end

function [s,losses,detail]=calibrateActionPairs(s,data,count)
% Opt-in supervised Q and Q-difference calibration. No TD target update.
scales=pairCalibrationScales(data);
validateattributes(count,{'numeric'},{'scalar','integer','>=',1,'<=',3000});
prediction=double(extractdata(predict(s.actor,dlarray(single(data.obs),'CB'))));
assert(max(abs(prediction(~data.intervened)-double(data.action(~data.intervened))))<5e-6 && ...
    all(abs(prediction(data.intervened)-double(data.action(data.intervened)))<=.05+5e-6), ...
    'PFCS:RLPreview:PairPolicy','Only bounded first-action changes followed by frozen Actor are allowed.');
assert(all(abs(data.action)<=1),'PFCS:RLPreview:PairAction','Actions must respect original bounds.');
if ~isfield(s,'pair_calibration_optimizer')
    o=struct('step',0,'critic1_m',[],'critic1_v',[], ...
        'critic2_m',[],'critic2_v',[],'scales',scales,'training_data',data, ...
        'method',"NORMALIZED_COMPLETE_RETURN_PLUS_PAIRED_DIFFERENCE");
else
    o=s.pair_calibration_optimizer;
    assert(isequaln(o.scales,scales) && isequaln(o.training_data,data), ...
        'PFCS:RLPreview:PairDataChanged','Frozen calibration data and scales cannot change.');
end
assert(o.step+count<=3000,'PFCS:RLPreview:PairBudget','Paired calibration update budget exceeded.');
n=size(data.obs,2); i=data.pairs.base_index; j=data.pairs.alt_index;
x0=dlarray(single([data.obs(:,i);data.action(i)]),'CB');
x1=dlarray(single([data.obs(:,j);data.action(j)]),'CB');
difference=dlarray(single(data.returns(j)-data.returns(i)),'CB');
losses=zeros(count,6); detail=struct('absolute_indices',zeros(count,s.cfg.learn.batch_size,'uint32'), ...
    'pair_base_indices',i,'pair_alt_indices',j,'scales',scales);
for k=1:count
    id=randi(n,1,s.cfg.learn.batch_size); detail.absolute_indices(k,:)=uint32(id);
    x=dlarray(single([data.obs(:,id);data.action(id)]),'CB');
    y=dlarray(single(data.returns(id)),'CB');
    [l1,g1,parts1]=dlfeval(@pairedCriticLoss,s.critic1,x,y,x0,x1,difference,scales);
    [l2,g2,parts2]=dlfeval(@pairedCriticLoss,s.critic2,x,y,x0,x1,difference,scales);
    o.step=o.step+1;
    [s.critic1,o.critic1_m,o.critic1_v]=adamupdate(s.critic1,g1, ...
        o.critic1_m,o.critic1_v,o.step,s.cfg.learn.critic_rate);
    [s.critic2,o.critic2_m,o.critic2_v]=adamupdate(s.critic2,g2, ...
        o.critic2_m,o.critic2_v,o.step,s.cfg.learn.critic_rate);
    losses(k,:)=[double(extractdata(l1)),double(extractdata(l2)), ...
        double(extractdata(parts1)),double(extractdata(parts2))];
    assert(all(isfinite(losses(k,:))),'PFCS:RLPreview:PairFinite','Nonfinite calibration loss.');
end
o.rng=rng; s.pair_calibration_optimizer=o;
end

function [loss,g,parts]=pairedCriticLoss(net,x,y,x0,x1,difference,scales)
absolute=mean(((forward(net,x)-y)/scales.return_scale).^2,'all');
relative=mean(((forward(net,x1)-forward(net,x0)-difference)/scales.difference_scale).^2,'all');
loss=absolute+relative;
g=dlgradient(loss,net.Learnables);
parts=[absolute,relative];
end


% BEGIN BOUNDED ACTOR DIRECTION CHECK
function report=actorDirectionCheck(s,data)
% Admission test only: finite pair ordering does not prove a local gradient.
pairCalibrationScales(data);
i=data.pairs.base_index; j=data.pairs.alt_index;
a=double(extractdata(predict(s.actor,dlarray(single(data.obs),'CB'))));
assert(max(abs(a(~data.intervened)-double(data.action(~data.intervened))))<5e-6, ...
    'PFCS:RLPreview:DirectionPolicy','Direction check requires the frozen behavior Actor.');
deltaA=double(data.action(j))-double(data.action(i));
deltaG=double(data.returns(j))-double(data.returns(i));
assert(all(abs(deltaG)>1e-4),'PFCS:RLPreview:DirectionResolved','All training pairs must be numerically distinguishable.');
offsets=[-.025,0,.025]; rows=table();
for critic=1:2
    net=s.("critic"+critic);
    for offset=offsets
        action=single(a(i)+offset);
        assert(all(abs(action)<1),'PFCS:RLPreview:DirectionBounds','Gradient probes must be interior actions.');
        x=dlarray(single(data.obs(:,i)),'CB'); aa=dlarray(action,'CB');
        [q,slope]=dlfeval(@boundedActionDerivative,net,x,aa);
        q=double(extractdata(q)); slope=double(extractdata(slope));
        predictedChange=slope.*deltaA;
        aligned=isfinite(slope) & sign(predictedChange)==sign(deltaG);
        rows=[rows;table(repmat(critic,numel(i),1),i(:),j(:), ...
            repmat(offset,numel(i),1),action(:),deltaA(:),deltaG(:),q(:),slope(:), ...
            predictedChange(:),aligned(:),'VariableNames',{'critic','base_index','alt_index', ...
            'probe_offset','probe_action','delta_action','actual_delta_return','q','dq_da', ...
            'linear_delta_q','direction_aligned'})]; %#ok<AGROW>
    end
end
report=struct('pass',all(rows.direction_aligned),'rows',rows,'probe_offsets',offsets, ...
    'pair_tolerance',1e-4,'source_role',"TRAIN",'optimizer_updates',0, ...
    'criterion',"BOTH_CRITICS_ALL_TRAIN_PAIRS_ALL_THREE_LOCAL_PROBES");
end

function [q,slope]=boundedActionDerivative(critic,x,a)
q=forward(critic,[x;a]); slope=dlgradient(sum(q,'all'),a);
end
% END BOUNDED ACTOR DIRECTION CHECK

% BEGIN BOUNDED ACTOR UPDATES
function s=boundedActorInit(s,data)
scales=pairCalibrationScales(data);
assert(~isfield(s,'bounded_actor_optimizer'),'PFCS:RLPreview:BoundedReinit','Do not reset an existing bounded experiment.');
admission=actorDirectionCheck(s,data);
assert(admission.pass,'PFCS:RLPreview:BoundedDirection','Actor direction admission failed.');
s.bounded_actor_optimizer=struct('base_actor',s.actor,'training_data',data, ...
    'anchor_actions',double(extractdata(predict(s.actor,dlarray(single(data.obs),'CB')))), ...
    'start_indices',unique(data.pairs.base_index,'stable'),'return_scale',scales.return_scale, ...
    'normalized_limit',deg2rad(.08)/s.cfg.action_step_rad, ...
    'learning_rate',2e-5,'attempts',0,'accepted',0,'m',[],'v',[],'stopped',false, ...
    'admission',admission,'method',"FOUR_START_Q1_PLUS_NORMALIZED_FROZEN_POLICY_PROXIMITY");
end

function [s,record]=boundedActorStep(s)
assert(isfield(s,'bounded_actor_optimizer'),'PFCS:RLPreview:BoundedInit','Explicit bounded initialization required.');
o=s.bounded_actor_optimizer;
assert(~o.stopped && o.attempts<30,'PFCS:RLPreview:BoundedBudget','Bounded update stopped or budget exhausted.');
assert(o.learning_rate==2e-5 && abs(o.normalized_limit*s.cfg.action_step_rad-deg2rad(.08))<1e-12, ...
    'PFCS:RLPreview:BoundedLimits','Declared bounded update limits changed.');
data=o.training_data; x=dlarray(single(data.obs),'CB');
x0=dlarray(single(data.obs(:,o.start_indices)),'CB');
anchor=dlarray(single(o.anchor_actions),'CB');
[loss,grad,parts]=dlfeval(@boundedStartLoss,s.actor,s.critic1,x0,x,anchor,o.return_scale,o.normalized_limit);
assert(all(isfinite(double(extractdata(loss)))),'PFCS:RLPreview:BoundedFinite','Nonfinite Actor loss.');
o.attempts=o.attempts+1;
[candidate,m,v]=adamupdate(s.actor,grad,o.m,o.v,o.accepted+1,o.learning_rate);
a=double(extractdata(predict(candidate,x)));
drift=max(abs(a-o.anchor_actions));
accepted=all(isfinite(a)) && drift<=o.normalized_limit;
if accepted
    s.actor=candidate; o.m=m; o.v=v; o.accepted=o.accepted+1;
else
    o.stopped=true;
end
record=struct('attempt',o.attempts,'accepted',accepted,'accepted_count',o.accepted, ...
    'loss_before',double(extractdata(loss)),'loss_parts',double(extractdata(parts)), ...
    'candidate_command_drift_deg',rad2deg(drift*s.cfg.action_step_rad), ...
    'candidate_actions',a,'gradient',grad,'candidate_actor',candidate, ...
    'stop_reason',"NONE");
if ~accepted,record.stop_reason="COMMAND_DRIFT_LIMIT";end
s.bounded_actor_optimizer=o;
end

function [loss,grad,parts]=boundedStartLoss(actor,critic,x0,x,anchor,scale,limit)
value=-mean(forward(critic,[x0;forward(actor,x0)]),'all')/scale;
proximity=mean(((forward(actor,x)-anchor)/limit).^2,'all');
loss=value+proximity;
grad=dlgradient(loss,actor.Learnables); parts=[value,proximity];
end
% END BOUNDED ACTOR UPDATES

% BEGIN SMALL JOINT TRAINING
function s=jointInit(s,data)
scales=pairCalibrationScales(data);
assert(~isfield(s,'joint_training'),'PFCS:RLPreview:JointReinit','Explicit new experiment only.');
admission=actorDirectionCheck(s,data);
assert(admission.pass,'PFCS:RLPreview:JointDirection','Calibrated source direction must pass.');
s.target_actor=s.actor; s.target_critic1=s.critic1; s.target_critic2=s.critic2;
s.step=0; s.actor_step=0; s.actor_m=[]; s.actor_v=[];
s.critic1_m=[]; s.critic1_v=[]; s.critic2_m=[]; s.critic2_v=[];
s.replay=emptyReplay();
s.joint_training=struct('base_actor',s.actor,'calibration_data',data,'scales',scales, ...
    'actor_rate',2e-5,'policy_delay',2,'max_critic_updates',60,'max_actor_attempts',30, ...
    'normalized_limit',deg2rad(.08)/s.cfg.action_step_rad,'actor_attempts',0, ...
    'stopped',false,'appended_samples',0,'training_batches',0,'admission',admission, ...
    'method',"NORMALIZED_TD_PLUS_FIXED_RETURN_PAIR_ANCHORS_AND_BOUNDED_POLICY_PROXIMITY");
s.rng=rng;
end

function s=jointAppend(s,batch,role)
assert(string(role)=="TRAIN",'PFCS:RLPreview:JointSplit','Validation cannot enter replay.');
assert(isfield(s,'joint_training') && ~s.joint_training.stopped, ...
    'PFCS:RLPreview:JointInit','Joint experiment is not active.');
expected=sort(fieldnames(emptyReplay()));
assert(isequal(sort(fieldnames(batch)),expected) && ~isempty(batch.action) && ...
    ~any(batch.expert) && sum(batch.done)==1 && batch.done(end), ...
    'PFCS:RLPreview:JointReplay','Only complete, non-expert, whitelisted training transitions are allowed.');
assert(all(isfinite([batch.obs(:);batch.next(:);batch.action(:);batch.reward(:);batch.applied(:)])) && ...
    all(abs(batch.action)<=1),'PFCS:RLPreview:JointFinite','Invalid replay data.');
assert(s.joint_training.training_batches<12,'PFCS:RLPreview:JointTrajectoryBudget','Training trajectory budget exceeded.');
s=rl_td3_preview_learner('append',s,batch);
s.joint_training.appended_samples=s.joint_training.appended_samples+numel(batch.action);
s.joint_training.training_batches=s.joint_training.training_batches+1;
assert(size(s.replay.obs,2)==s.joint_training.appended_samples, ...
    'PFCS:RLPreview:JointCapacity','This small experiment must retain every training transition.');
end

function [s,record]=jointStep(s)
assert(isfield(s,'joint_training'),'PFCS:RLPreview:JointInit','Explicit joint initialization required.');
o=s.joint_training; cfg=s.cfg.learn;
assert(~o.stopped && s.step<60 && o.actor_attempts<30, ...
    'PFCS:RLPreview:JointBudget','Joint training stopped or budget exhausted.');
assert(o.actor_rate==2e-5 && o.policy_delay==2 && o.max_critic_updates==60 && ...
    o.max_actor_attempts==30 && abs(o.normalized_limit*s.cfg.action_step_rad-deg2rad(.08))<1e-12, ...
    'PFCS:RLPreview:JointLimits','Predeclared training limits changed.');
assert(~isempty(s.replay.action),'PFCS:RLPreview:EmptyReplay','Fresh training data required.');
d=o.calibration_data; scales=o.scales;
assert(isequaln(scales,pairCalibrationScales(d)));
id=randi(size(s.replay.obs,2),1,cfg.batch_size);
aid=randi(size(d.obs,2),1,cfg.batch_size);
x=dlarray(s.replay.obs(:,id),'CB'); a=dlarray(s.replay.action(:,id),'CB');
xn=dlarray(s.replay.next(:,id),'CB');
ta=extractdata(predict(s.target_actor,xn));
noise=min(max(cfg.target_noise*randn(size(ta),'single'),-cfg.target_noise_clip),cfg.target_noise_clip);
ta=min(max(ta+noise,-1),1);
q1=extractdata(predict(s.target_critic1,[xn;dlarray(ta,'CB')]));
q2=extractdata(predict(s.target_critic2,[xn;dlarray(ta,'CB')]));
y=s.replay.reward(:,id)+cfg.gamma*single(~s.replay.done(:,id)).*min(q1,q2);
target=dlarray(y,'CB');
xa=dlarray(single([d.obs(:,aid);d.action(aid)]),'CB'); ya=dlarray(single(d.returns(aid)),'CB');
i=d.pairs.base_index; j=d.pairs.alt_index;
x0=dlarray(single([d.obs(:,i);d.action(i)]),'CB');
x1=dlarray(single([d.obs(:,j);d.action(j)]),'CB');
delta=dlarray(single(d.returns(j)-d.returns(i)),'CB');
[l1,g1,p1]=dlfeval(@jointCriticLoss,s.critic1,[x;a],target,xa,ya,x0,x1,delta,scales);
[l2,g2,p2]=dlfeval(@jointCriticLoss,s.critic2,[x;a],target,xa,ya,x0,x1,delta,scales);
assert(all(isfinite(double(extractdata([l1,l2])))),'PFCS:RLPreview:JointFinite','Nonfinite Critic loss.');
s.step=s.step+1;
[s.critic1,s.critic1_m,s.critic1_v]=adamupdate(s.critic1,g1,s.critic1_m,s.critic1_v,s.step,cfg.critic_rate);
[s.critic2,s.critic2_m,s.critic2_v]=adamupdate(s.critic2,g2,s.critic2_m,s.critic2_v,s.step,cfg.critic_rate);
record=struct('critic_step',s.step,'replay_indices',id,'calibration_indices',aid, ...
    'target_noise',noise,'target_actions',ta,'td_targets',y, ...
    'critic_loss',[double(extractdata(l1)),double(extractdata(l2))], ...
    'critic_parts',[double(extractdata(p1));double(extractdata(p2))], ...
    'actor_attempted',false,'actor_accepted',false,'actor_attempts',o.actor_attempts, ...
    'actor_updates',s.actor_step,'actor_loss',NaN,'actor_parts',[NaN,NaN], ...
    'command_drift_deg',NaN,'stop_reason',"NONE");
if mod(s.step,o.policy_delay)==0
    % Q uses fresh replay states; the fixed behavior prior covers old AND new training observations.
    pool=dlarray(single([d.obs,s.replay.obs]),'CB');
    anchor=dlarray(extractdata(predict(o.base_actor,pool)),'CB');
    [loss,grad,parts]=dlfeval(@boundedStartLoss,s.actor,s.critic1,x,pool,anchor,scales.return_scale,o.normalized_limit);
    assert(isfinite(double(extractdata(loss))),'PFCS:RLPreview:JointFinite','Nonfinite Actor loss.');
    [candidate,m,v]=adamupdate(s.actor,grad,s.actor_m,s.actor_v,s.actor_step+1,o.actor_rate);
    aa=double(extractdata(predict(candidate,pool)));
    drift=max(abs(aa-double(extractdata(anchor))),[],'all');
    accepted=all(isfinite(aa),'all') && drift<=o.normalized_limit;
    o.actor_attempts=o.actor_attempts+1;
    if accepted
        s.actor=candidate; s.actor_m=m; s.actor_v=v; s.actor_step=s.actor_step+1;
        s.target_actor=blend(s.target_actor,s.actor,cfg.tau);
    else
        o.stopped=true; record.stop_reason="COMMAND_DRIFT_LIMIT";
    end
    s.target_critic1=blend(s.target_critic1,s.critic1,cfg.tau);
    s.target_critic2=blend(s.target_critic2,s.critic2,cfg.tau);
    record.actor_attempted=true; record.actor_accepted=accepted;
    record.actor_attempts=o.actor_attempts; record.actor_updates=s.actor_step;
    record.actor_loss=double(extractdata(loss)); record.actor_parts=double(extractdata(parts));
    record.command_drift_deg=rad2deg(drift*s.cfg.action_step_rad);
    record.actor_gradient=grad; record.candidate_actor=candidate;
end
s.joint_training=o; s.rng=rng;
end

function [loss,g,parts]=jointCriticLoss(net,x,y,xa,ya,x0,x1,delta,scales)
td=mean(((forward(net,x)-y)/scales.return_scale).^2,'all');
absolute=mean(((forward(net,xa)-ya)/scales.return_scale).^2,'all');
relative=mean(((forward(net,x1)-forward(net,x0)-delta)/scales.difference_scale).^2,'all');
loss=td+absolute+relative; g=dlgradient(loss,net.Learnables); parts=[td,absolute,relative];
end
% END SMALL JOINT TRAINING

function [s,losses]=calibrateCritics(s,data,count)
% On-policy Monte Carlo regression, NOT a TD3/Actor update. Only the two
% online critics change. Dedicated Adam state leaves TD3 optimizer/targets,
% replay, counters and Actor untouched; this is not a ready-to-resume policy.
assert(isfield(data,'role') && isscalar(string(data.role)) && string(data.role)=="TRAIN", ...
    'PFCS:RLPreview:CalibrationSplit','Only the training split may update critics.');
validateattributes(count,{'numeric'},{'scalar','integer','>=',1,'<=',3000});
n=size(data.obs,2);
assert(n>0 && size(data.obs,1)==12 && isequal(size(data.action),[1,n]) && ...
    isequal(size(data.returns),[1,n]) && ...
    all(isfinite([data.obs(:);data.action(:);data.returns(:)])), ...
    'PFCS:RLPreview:CalibrationData','Invalid calibration samples.');
predicted=extractdata(predict(s.actor,dlarray(single(data.obs),'CB')));
assert(max(abs(double(predicted)-double(data.action)))<5e-6, ...
    'PFCS:RLPreview:CalibrationPolicy','Returns must follow the frozen Actor without exploration.');
if ~isfield(s,'calibration_optimizer')
    s.calibration_optimizer=struct('step',0,'critic1_m',[],'critic1_v',[], ...
        'critic2_m',[],'critic2_v',[],'method',"FIXED_ACTOR_COMPLETE_RETURN_REGRESSION");
end
o=s.calibration_optimizer;
assert(o.step+count<=3000,'PFCS:RLPreview:CalibrationBudget','Calibration budget exceeded.');
losses=zeros(count,2);
for k=1:count
    id=randi(n,1,s.cfg.learn.batch_size);
    x=dlarray(single([data.obs(:,id);data.action(:,id)]),'CB');
    target=dlarray(single(data.returns(:,id)),'CB');
    [l1,g1]=dlfeval(@criticLoss,s.critic1,x,target);
    [l2,g2]=dlfeval(@criticLoss,s.critic2,x,target);
    o.step=o.step+1;
    [s.critic1,o.critic1_m,o.critic1_v]=adamupdate(s.critic1,g1, ...
        o.critic1_m,o.critic1_v,o.step,s.cfg.learn.critic_rate);
    [s.critic2,o.critic2_m,o.critic2_v]=adamupdate(s.critic2,g2, ...
        o.critic2_m,o.critic2_v,o.step,s.cfg.learn.critic_rate);
    losses(k,:)=[double(extractdata(l1)),double(extractdata(l2))];
end
o.rng=rng; s.calibration_optimizer=o;
end
