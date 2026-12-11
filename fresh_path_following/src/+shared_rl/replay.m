function varargout = replay(op,varargin)
%REPLAY Validated actual-action transitions and bounded sequence replay.
switch string(op)
    case "init"
        c=varargin{1}; varargout={struct('items',{cell(1,c.learn.capacity)}, ...
            'count',0,'cursor',1,'origin',"",'keys',strings(0,1))};
    case "validate"
        varargout={validate(varargin{1},varargin{2})};
    case "validate_diagnostic"
        varargout={validate(varargin{1},varargin{2},"INTEGRATION_DIAGNOSTIC")};
    case "validate_evaluation"
        varargout={validate(varargin{1},varargin{2},"EVALUATION")};
    case "append"
        p=varargin{1}; t=validate(varargin{2},varargin{3});
        key=string(t.episode_id)+":"+string(t.tick);
        assert(~any(p.keys==key),'SharedRL:Duplicate','Duplicate transition identity.');
        assert(p.origin=="" || p.origin==t.origin,'SharedRL:Origin','Cannot mix synthetic and real experience.');
        p.origin=t.origin; p.items{p.cursor}=t;
        if numel(p.keys)<numel(p.items), p.keys(end+1)=key; else, p.keys(p.cursor)=key; end
        p.cursor=mod(p.cursor,numel(p.items))+1; p.count=min(p.count+1,numel(p.items));
        varargout={p};
    case "sample"
        p=varargin{1}; n=varargin{2};
        validateattributes(n,{'double'},{'scalar','integer','positive','<=',p.count});
        id=randperm(p.count,n); varargout={stack(p.items(id)),id};
    case "batch"
        ts=varargin{1}; c=varargin{2};
        ts=cellfun(@(t)validate(t,c),ts,'UniformOutput',false);
        varargout={stack(ts)};
    otherwise
        error('SharedRL:ReplayOperation','Unknown replay operation.');
end
end
function t=validate(t,c,role)
if nargin<3, role="TRAIN"; end
fields={'role','origin','episode_id','tick','obs','next','requested_action', ...
    'rl_command','mpc_command','alpha','applied_command','reward','terminated', ...
    'truncated','next_valid','mode','policy_id'};
assert(isstruct(t) && isscalar(t) && isequal(sort(fieldnames(t)),sort(fields(:))), ...
    'SharedRL:Transition','Unexpected transition fields.');
assert(isscalar(string(t.role)) && string(t.role)==role, ...
    'SharedRL:Split','Only TRAIN experience can enter a learner.');
origins=["SYNTHETIC","TRAIN_ROLLOUT"];
if role=="INTEGRATION_DIAGNOSTIC", origins="PLANT_DIAGNOSTIC"; end
if role=="EVALUATION", origins="EVALUATION_ROLLOUT"; end
assert(isscalar(string(t.origin)) && ismember(string(t.origin),origins), ...
    'SharedRL:Origin','Explicit data origin required.');
assert(isscalar(string(t.episode_id)) && strlength(string(t.episode_id))>0 && ...
    isscalar(string(t.policy_id)) && strlength(string(t.policy_id))>0, ...
    'SharedRL:Transition','Episode and policy identities required.');
validateattributes(t.tick,{'double'},{'real','finite','scalar','integer','nonnegative'});
shared_rl.validate_observation(t.obs,c);
assert(size(t.obs.history,3)==1, ...
    'SharedRL:Transition','A transition contains one sequence pair.');
flags={t.terminated,t.truncated,t.next_valid};
assert(all(cellfun(@(v)islogical(v)&&isscalar(v),flags)) && ~(t.terminated&&t.truncated), ...
    'SharedRL:Termination','Invalid termination flags.');
assert(t.terminated || t.next_valid,'SharedRL:Truncation', ...
    'A nonterminal transition needs a known successor, including time truncations.');
if t.next_valid
    shared_rl.validate_observation(t.next,c);
    assert(size(t.next.history,3)==1,'SharedRL:Transition','One successor required.');
else
    assert(isempty(t.next),'SharedRL:Termination','Unknown terminal successor must be empty.');
end
assert(all(isfinite([t.requested_action,t.rl_command,t.mpc_command,t.alpha, ...
    t.applied_command,t.reward])) && all(cellfun(@isscalar,{t.requested_action, ...
    t.rl_command,t.mpc_command,t.alpha,t.applied_command,t.reward})), ...
    'SharedRL:Transition','Invalid scalar transition values.');
previous=double(t.obs.previous); lo=max(-c.command_max,previous-c.step);
hi=min(c.command_max,previous+c.step);
assert(abs(t.requested_action)<=1+1e-6 && t.alpha>=0 && t.alpha<=1 && ...
    t.applied_command>=lo-1e-7 && t.applied_command<=hi+1e-7, ...
    'SharedRL:ActionLabel','Applied action violates declared limits.');
[expected,~]=shared_rl.action(t.requested_action,previous,c);
assert(abs(expected-t.rl_command)<1e-6,'SharedRL:ActionLabel','RL candidate mapping mismatch.');
switch string(t.mode)
    case "STANDALONE"
        assert(t.alpha==1 && abs(t.applied_command-t.rl_command)<1e-6, ...
            'SharedRL:ActionLabel','Standalone command mismatch.');
    case "FUSION"
        assert(t.mpc_command>=lo-1e-7 && t.mpc_command<=hi+1e-7 && ...
            abs(t.applied_command-((1-t.alpha)*t.mpc_command+t.alpha*t.rl_command))<1e-6, ...
            'SharedRL:ActionLabel','Mixed command mismatch.');
    otherwise
        error('SharedRL:ActionLabel','Unknown execution mode.');
end
if t.next_valid
assert(abs(double(t.next.previous)-t.applied_command)<1e-6, ...
    'SharedRL:History','Successor must contain the actual executed command.');
assert(max(abs(t.obs.history(:,2:end)-t.next.history(:,1:end-1)),[],'all')<1e-6 && ...
    isequal(reshape(t.obs.mask(2:end),1,[]),reshape(t.next.mask(1:end-1),1,[])), ...
    'SharedRL:History','Sequence discontinuity or episode boundary crossing.');
end
end
function b=stack(ts)
assert(~isempty(ts),'SharedRL:Batch','Empty batch.');
origins=cellfun(@(t)string(t.origin),ts);
assert(all(origins==origins(1)),'SharedRL:Origin','Mixed data origins.');
terminal=cellfun(@(t)t.terminated,ts); ids=find(~terminal); next=[];
if ~isempty(ids), next=catObs(ts(ids),'next'); end
b=struct('obs',catObs(ts,'obs'),'next',next,'next_indices',ids, ...
    'reward',single(cellfun(@(t)t.reward,ts)), ...
    'terminated',cellfun(@(t)t.terminated,ts), ...
    'truncated',cellfun(@(t)t.truncated,ts), ...
    'action',single(cellfun(@(t)(t.applied_command-double(t.obs.previous)),ts)), ...
    'origin',origins(1),'role',"TRAIN");
end
function o=catObs(ts,name)
os=cellfun(@(t)t.(name),ts,'UniformOutput',false);
h=cellfun(@(v)v.history,os,'UniformOutput',false);
m=cellfun(@(v)v.mask(:),os,'UniformOutput',false);
p=cellfun(@(v)v.preview,os,'UniformOutput',false);
u=cellfun(@(v)v.previous,os);
o=struct('history',cat(3,h{:}),'mask',cat(2,m{:}),'preview',cat(2,p{:}),'previous',single(u));
end
