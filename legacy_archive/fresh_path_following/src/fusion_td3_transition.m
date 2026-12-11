function out=fusion_td3_transition(mode,varargin)
%FUSION_TD3_TRANSITION Synthetic learning tests and separate collection evidence.
switch string(mode)
    case "build"
        out=build(varargin{:});
    case "batch"
        out=batchOf(varargin{:});
    case "validate_batch"
        out=validateBatch(varargin{:});
    case "build_collection"
        out=build(varargin{:},"COLLECTION_ACCEPTANCE_ONLY");
    case "collection_batch"
        out=batchOf(varargin{:},"COLLECTION_ACCEPTANCE_ONLY");
    case "validate_collection_batch"
        out=validateBatch(varargin{:},"COLLECTION_ACCEPTANCE_ONLY");
    case "build_frozen"
        out=build(varargin{:},"FROZEN");
    case "frozen_batch"
        out=batchOf(varargin{:},"FROZEN");
    case "validate_frozen_batch"
        out=validateBatch(varargin{:},"FROZEN");
    otherwise
        error('PFCS:FusionTD3:TransitionMode','Unknown transition operation.');
end
end

function record=build(before,after,action,meta,cfg,role)
if nargin<6, role="SYNTHETIC_INTERFACE_TEST"; end
if role=="FROZEN", role=cfg.data_role; end
exact(before,{'time_s','context','measurement'});
exact(after,{'time_s','context','measurement'});
exact(action,{'actor_output','exploration_noise','admissible_residual_rad', ...
    'weighted_residual_rad','command_rad'});
exact(meta,{'data_role','source_id','episode_id','policy_version','end_reason'});
checkRole(string(meta.data_role),cfg,role);
textFields={'source_id','episode_id','policy_version','end_reason'};
for k=1:numel(textFields)
    value=string(meta.(textFields{k}));
    assert(isscalar(value) && strlength(value)>0,'PFCS:FusionTD3:Provenance','Missing provenance.');
end
checkSample(before,cfg); checkSample(after,cfg);
assert(abs(after.time_s-before.time_s-cfg.Ts)<1e-10, ...
    'PFCS:FusionTD3:SampleTime','A transition must span exactly one 0.2 s interval.');
names=fieldnames(action);
for k=1:numel(names)
    validateattributes(action.(names{k}),{'double'},{'real','finite','scalar'});
end
assert(abs(action.actor_output)<=1,'PFCS:FusionTD3:ActorOutput','Actor output is after tanh.');
request=action.actor_output+action.exploration_noise;
enabled=before.context(cfg.index.enabled)>0;
if ~enabled, request=0; end
previous=before.context(9)*cfg.fusion.history_scale_rad;
base=before.context(cfg.index.base)*cfg.base_scale;
alpha=before.context(cfg.index.alpha);
[command,applied]=fusion_residual_action(request,alpha,base,previous,cfg.fusion);
assert(max(abs([action.command_rad-command; ...
    action.admissible_residual_rad-applied.admissible_residual_rad; ...
    action.weighted_residual_rad-applied.weighted_correction_rad]))<=1e-12, ...
    'PFCS:FusionTD3:ExecutedAction','Recorded action disagrees with the runtime projection.');
assert(abs(after.context(9)*cfg.fusion.history_scale_rad-command)<=1e-12 && ...
    abs(after.context(10)-before.context(9))<=1e-12, ...
    'PFCS:FusionTD3:History','Next observation must contain the actually sent commands.');
reason=string(meta.end_reason);
assert(ismember(reason,["CONTINUE","PATH_END","TIME_LIMIT","BUDGET_LIMIT"]), ...
    'PFCS:FusionTD3:AbnormalTermination','Abnormal or unknown termination must stop the work package.');
if isFrozen(role)
    assert(action.actor_output==0 && ...
        (reason~="PATH_END" || (after.context(cfg.index.remaining)==0 && before.context(cfg.index.remaining)>0)), ...
        'PFCS:FusionTD3:FrozenPolicy','Frozen Actor or terminal remaining-distance mismatch.');
end
near=nearBoundary(command,before.measurement.delta_rad,after.measurement.delta_rad,cfg);
m=after.measurement;
[reward,terms]=fusion_reward(m.ey,m.ePsi,m.yaw_rate,m.vx,m.kappa, ...
    applied.admissible_residual_rad,near,cfg.fusion);
record=struct('before',before,'after',after,'action',action,'meta',meta, ...
    'schema',schemaFor("TRANSITION",role), ...
    'action_normalized',applied.admissible_residual_rad/cfg.fusion.residual_max_rad, ...
    'reward',reward,'reward_terms',terms,'near_boundary',near, ...
    'terminal',reason=="PATH_END",'truncated',ismember(reason,["TIME_LIMIT","BUDGET_LIMIT"]));
end

function b=batchOf(records,cfg,role)
if nargin<3, role="SYNTHETIC_INTERFACE_TEST"; end
if role=="FROZEN", role=cfg.data_role; end
assert(isstruct(records) && ~isempty(records) && numel(records)<=recordLimit(cfg,role));
n=numel(records);
b=struct('schema',schemaFor("BATCH",role),'data_role',strings(1,n), ...
    'context',zeros(34,n),'next_context',zeros(34,n),'action',zeros(1,n), ...
    'reward',zeros(1,n),'reward_terms',zeros(5,n),'terminal',false(1,n), ...
    'truncated',false(1,n),'time_s',zeros(1,n),'next_time_s',zeros(1,n), ...
    'next_measurement',zeros(6,n),'transition_keys',strings(1,n),'policy_version',strings(1,n));
for k=1:n
    r=records(k);
    check=build(r.before,r.after,r.action,r.meta,cfg,role);
    assert(isequaln(r,check),'PFCS:FusionTD3:RecordTampered','Transition labels changed after construction.');
    b.data_role(k)=string(r.meta.data_role); b.context(:,k)=r.before.context;
    b.next_context(:,k)=r.after.context; b.action(k)=r.action_normalized;
    b.reward(k)=r.reward; b.reward_terms(:,k)=termVector(r.reward_terms);
    b.terminal(k)=r.terminal; b.truncated(k)=r.truncated;
    b.time_s(k)=r.before.time_s; b.next_time_s(k)=r.after.time_s;
    m=r.after.measurement;
    b.next_measurement(:,k)=[m.ey;m.ePsi;m.yaw_rate;m.vx;m.kappa;m.delta_rad];
    b.transition_keys(k)=string(r.meta.source_id)+"/"+string(r.meta.episode_id)+"/"+ ...
        string(round(r.before.time_s/cfg.Ts));
    b.policy_version(k)=string(r.meta.policy_version);
end
b=validateBatch(b,cfg,role);
end

function b=validateBatch(b,cfg,role)
if nargin<3, role="SYNTHETIC_INTERFACE_TEST"; end
if role=="FROZEN", role=cfg.data_role; end
exact(b,{'schema','data_role','context','next_context','action','reward','reward_terms', ...
    'terminal','truncated','time_s','next_time_s','next_measurement','transition_keys','policy_version'});
checkRole(b.data_role,cfg,role);
assert(b.schema==schemaFor("BATCH",role),'PFCS:FusionTD3:DataRole','Batch purpose mismatch.');
n=size(b.context,2);
assert(n>=1 && n<=recordLimit(cfg,role) && isequal(size(b.next_context),[34,n]));
fields={'action','reward','time_s','next_time_s'};
for k=1:numel(fields)
    validateattributes(b.(fields{k}),{'double'},{'real','finite','size',[1,n]});
end
validateattributes(b.next_measurement,{'double'},{'real','finite','size',[6,n]});
validateattributes(b.reward_terms,{'double'},{'real','finite','size',[5,n]});
assert(islogical(b.terminal) && islogical(b.truncated) && ...
    isequal(size(b.terminal),[1,n]) && isequal(size(b.truncated),[1,n]) && ...
    ~any(b.terminal & b.truncated),'PFCS:FusionTD3:EndMask','Invalid termination masks.');
assert(numel(b.data_role)==n && numel(b.transition_keys)==n && numel(b.policy_version)==n && ...
    numel(unique(b.transition_keys))==n && all(strlength(b.transition_keys)>0) && ...
    all(strlength(b.policy_version)>0),'PFCS:FusionTD3:Duplicate','Invalid or duplicated transition identity.');
assert(all(abs(b.next_time_s-b.time_s-cfg.Ts)<1e-10), ...
    'PFCS:FusionTD3:SampleTime','Invalid transition interval.');
[projected,u]=fusion_td3_projection(b.action,b.context,cfg);
fusion_td3_projection(zeros(1,n),b.next_context,cfg);
assert(max(abs(projected-b.action))<=1e-12 && max(abs(b.action))<=1, ...
    'PFCS:FusionTD3:ExecutedAction','Critic action must be feasible and already projected.');
assert(max(abs(b.next_context(9,:)*cfg.fusion.history_scale_rad-u))<=1e-12 && ...
    max(abs(b.next_context(10,:)-b.context(9,:)))<=1e-12, ...
    'PFCS:FusionTD3:History','Batch command history mismatch.');
for k=1:n
    m=b.next_measurement(:,k);
    assert(abs(m(4)-b.next_context(cfg.index.speed,k)*cfg.speed_scale)<=1e-12 && ...
        abs(m(6)-b.next_context(cfg.index.delta,k)*cfg.delta_scale)<=1e-12 && ...
        abs(m(5)-b.next_context(cfg.index.preview(1),k)*cfg.curvature_scale)<=1e-12, ...
        'PFCS:FusionTD3:MeasurementFrame','Measurement and context disagree.');
    near=nearBoundary(u(k),b.context(cfg.index.delta,k)*cfg.delta_scale,m(6),cfg);
    [reward,terms]=fusion_reward(m(1),m(2),m(3),m(4),m(5), ...
        b.action(k)*cfg.fusion.residual_max_rad,near,cfg.fusion);
    assert(abs(reward-b.reward(k))<=1e-12 && ...
        max(abs(termVector(terms)-b.reward_terms(:,k)))<=1e-12, ...
        'PFCS:FusionTD3:Reward','Reward or reward components are inconsistent.');
end
end

function checkRole(actual,cfg,expected)
if isFrozen(expected)
    assert(isfield(cfg,'phase') && isequaln(cfg,fusion_td3_config(cfg.fusion,cfg.phase)) && ...
        cfg.data_role==expected && ~isempty(actual) && all(actual==expected), ...
        'PFCS:FusionTD3:DataRole','Only the declared frozen-policy phase is accepted.');
    return
end
assert(cfg.data_role=="SYNTHETIC_INTERFACE_TEST" && ~cfg.real_training_authorized && ...
    ismember(expected,["SYNTHETIC_INTERFACE_TEST","COLLECTION_ACCEPTANCE_ONLY"]) && ...
    ~isempty(actual) && all(actual==expected), ...
    'PFCS:FusionTD3:DataRole','Collection evidence is separate from learning; TRAIN/DEV/validation are forbidden.');
end

function name=schemaFor(kind,role)
name="PFCS_FUSION_TD3_"+kind+"_V1";
if role=="COLLECTION_ACCEPTANCE_ONLY", name=name+"_COLLECTION_ONLY"; end
if isFrozen(role), name=name+"_"+role; end
end

function yes=isFrozen(role)
yes=ismember(role,["FROZEN_POLICY_TRAIN","FROZEN_CRITIC_INTERFACE_TEST"]);
end

function n=recordLimit(cfg,role)
n=cfg.batch_size;
if isFrozen(role), n=cfg.replay_capacity; end
end

function checkSample(s,cfg)
validateattributes(s.time_s,{'double'},{'real','finite','scalar','nonnegative'});
assert(abs(s.time_s/cfg.Ts-round(s.time_s/cfg.Ts))<1e-9, ...
    'PFCS:FusionTD3:SampleTime','Sample must be on the 5Hz clock.');
validateattributes(s.context,{'double'},{'size',[34,1]});
fusion_td3_projection(0,s.context,cfg);
exact(s.measurement,{'ey','ePsi','yaw_rate','vx','kappa','delta_rad'});
names=fieldnames(s.measurement);
for k=1:numel(names)
    validateattributes(s.measurement.(names{k}),{'double'},{'real','finite','scalar'});
end
m=s.measurement;
assert(m.vx>0 && abs(m.vx-s.context(cfg.index.speed)*cfg.speed_scale)<=1e-12 && ...
    abs(m.delta_rad-s.context(cfg.index.delta)*cfg.delta_scale)<=1e-12 && ...
    abs(m.kappa-s.context(cfg.index.preview(1))*cfg.curvature_scale)<=1e-12, ...
    'PFCS:FusionTD3:MeasurementFrame','Measurement/context frames disagree.');
end

function near=nearBoundary(u,d0,d1,cfg)
f=cfg.fusion;
ratios=[abs(u)/f.command_max_rad,abs(d1)/f.physical_angle_max_rad, ...
    abs((d1-d0)/cfg.Ts)/f.physical_rate_max_rad_s];
near=any(ratios>=cfg.near_boundary_fraction);
end

function values=termVector(t)
values=[t.lateral;t.heading;t.yaw_tracking;t.residual;t.boundary];
end

function exact(s,names)
assert(isstruct(s) && isscalar(s) && isequal(sort(fieldnames(s)),sort(names(:))), ...
    'PFCS:FusionTD3:Fields','Unexpected or missing field; hidden Truth and old policy targets are not accepted.');
end
