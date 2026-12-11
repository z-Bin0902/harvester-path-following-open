function collection=fusion_td3_collect(logs,reference,cfg,identity,probe)
%FUSION_TD3_COLLECT Convert committed Sensor/control logs into 5 Hz evidence.
% No Plant/Truth input, controller calls, optimizers, resampling or interpolation.
exact(logs,{'sensor','controller','trace','applied'});
exact(reference,{'path','config','horizon'});
exact(identity,{'source_id','episode_id','policy_version','end_reason'});
frozen=isfield(cfg,'phase'); limit=41; duration=8;
if frozen
    assert(isequaln(cfg,fusion_td3_config(cfg.fusion,cfg.phase)) && nargin==5 && ...
        string(identity.end_reason)=="PATH_END",'PFCS:FusionCollect:EndReason','TRAIN requires complete declared paths.');
    exact(probe,{'time_s','value'});
    assert((probe.time_s==-1 && probe.value==0) || ...
        (ismember(probe.time_s,[4,16]) && ismember(probe.value,[-.25,.25])), ...
        'PFCS:FusionCollect:Probe','Only the declared single-tick probes are accepted.');
    limit=501; duration=100;
else
    assert(string(identity.end_reason)=="TIME_LIMIT", ...
        'PFCS:FusionCollect:EndReason','This package only authorizes short time-limit cases.');
end
assert(reference.horizon==13 && reference.config.Ts==cfg.Ts);
[time,trace]=canonical(logs.trace,40);
n=numel(time);
assert(n>=2 && n<=limit && abs(time(1))<1e-10 && ...
    max(abs(diff(time)-cfg.Ts))<1e-10 && time(end)<=duration+1e-10, ...
    'PFCS:FusionCollect:Clock','Missing, extra or non-5Hz committed sample.');
sensor=aligned(logs.sensor,12,time);
control=aligned(logs.controller,30,time);
applied=aligned(logs.applied,1,time);
s=fusion_output_schema();
assert(all(trace(:,1)==s.schema_code) && max(abs(trace(:,2)-time))<1e-10 && ...
    isequal(trace(:,3),(0:n-1).'),'PFCS:FusionCollect:Tick','Trace identity mismatch.');
assert(all(sensor(:,1)>.5) && all(control(:,5)>.5) && all(control(:,11)>.5) && ...
    all(control(:,10)<.5) && all(trace(:,20)==0), ...
    'PFCS:FusionCollect:Fault','Invalid reference, disabled controller or fault.');
if frozen
    requests=zeros(n,1);
    if probe.value~=0
        at=find(abs(time-probe.time_s)<1e-10);
        assert(isscalar(at) && at<n && trace(at,17)==1 && trace(at,8)>0, ...
            'PFCS:FusionCollect:Probe','Probe must be executed with positive trust before termination.');
        requests(at)=probe.value;
    end
    assert(max(abs(trace(:,5)-requests))<1e-12 && ...
        max(abs(trace(:,6)-requests*cfg.fusion.residual_max_rad))<1e-12, ...
        'PFCS:FusionCollect:Probe','Logged request differs from the frozen policy plus declared probe.');
else
    assert(all(trace(:,5)==0) && all(trace(:,6:7)==0,'all') && all(trace(:,10)==0), ...
        'PFCS:FusionCollect:ZeroActor','Only zero residual, without exploration, is authorized.');
end
assert(max(abs(applied-trace(:,11)))<=1e-12 && ...
    max(abs(control(:,13)-applied))<=1e-12 && ...
    max(abs(trace(:,13)-applied))<=1e-12, ...
    'PFCS:FusionCollect:Applied','Applied command differs from the controller trace.');
prior=[cfg.fusion.initial_history_rad(1);applied(1:end-1)];
prior2=[cfg.fusion.initial_history_rad(2);prior(1:end-1)];
historyError=max(abs([trace(:,12)-prior;trace(:,39)*cfg.fusion.history_scale_rad-prior; ...
    trace(:,40)*cfg.fusion.history_scale_rad-prior2]));
assert(historyError<=1e-12,'PFCS:FusionCollect:History','Committed command history mismatch.');
if frozen
    assert(all(control(:,3)>=0) && all(control(1:end-1,3)<reference.path.totalLength) && ...
        control(end,3)>=reference.path.totalLength, ...
        'PFCS:FusionCollect:Progress','First endpoint crossing must be the final committed sample.');
else
    assert(all(control(:,3)>=0 & control(:,3)<reference.path.totalLength), ...
        'PFCS:FusionCollect:Progress','Time-limited case unexpectedly reached or passed the endpoint.');
end
samples=cell(1,n); contexts=zeros(34,n);
for k=1:n
    % Pure reference lookup uses the runtime's saved progress, without
    % advancing reference projection, MHE, MPC, trust or command histories.
    p=reference_preview(reference.path,control(k,3),sensor(k,5),reference.horizon,reference.config);
    assert(numel(p.kappa)==14 && abs(p.kappa(1)-control(k,4))<=1e-12, ...
        'PFCS:FusionCollect:Preview','Saved current curvature and reference preview disagree.');
    input=struct('actor_observation',trace(k,s.observation).', ...
        'theta_control',trace(k,s.theta).','vx_measured',sensor(k,5), ...
        'delta_measured',sensor(k,8),'base_command',trace(k,4), ...
        'alpha_used',trace(k,8),'residual_enabled',logical(trace(k,17)), ...
        'remaining_m',max(0,reference.path.totalLength-control(k,3)), ...
        'path_length_m',reference.path.totalLength,'kappa_preview',p.kappa(:));
    contexts(:,k)=fusion_td3_context(input,cfg);
    measurement=struct('ey',control(k,1),'ePsi',control(k,2), ...
        'yaw_rate',sensor(k,7),'vx',sensor(k,5),'kappa',control(k,4),'delta_rad',sensor(k,8));
    samples{k}=struct('time_s',time(k),'context',contexts(:,k),'measurement',measurement);
end
records=cell(1,n-1);
for k=1:n-1
    meta=identity; meta.data_role="COLLECTION_ACCEPTANCE_ONLY";
    meta.end_reason="CONTINUE";
    if k==n-1, meta.end_reason=identity.end_reason; end
    action=struct('actor_output',trace(k,5),'exploration_noise',0, ...
        'admissible_residual_rad',trace(k,7),'weighted_residual_rad',trace(k,10), ...
        'command_rad',applied(k));
    mode="build_collection";
    if frozen
        meta.data_role=cfg.data_role; action.actor_output=0;
        action.exploration_noise=trace(k,5); mode="build_frozen";
    end
    records{k}=fusion_td3_transition(mode,samples{k},samples{k+1},action,meta,cfg);
end
records=[records{:}];
mode="collection_batch"; role="COLLECTION_ACCEPTANCE_ONLY";
if frozen, mode="frozen_batch"; role=cfg.data_role; end
batch=fusion_td3_transition(mode,records,cfg);
collection=struct('schema',"PFCS_FUSION_COLLECTION_V1",'data_role',"COLLECTION_ACCEPTANCE_ONLY", ...
    'records',records,'batch',batch,'time_s',time,'contexts',contexts, ...
    'sample_count',n,'transition_count',n-1,'end_reason',identity.end_reason, ...
    'command_history_error',historyError,'sample_period_error',max(abs(diff(time)-cfg.Ts)), ...
    'actor_updates',0,'critic_updates',0,'conclusion_allowed',false);
collection.data_role=role;
if frozen, collection.schema="PFCS_FUSION_FROZEN_COLLECTION_V1"; end
end

function a=aligned(channel,width,time)
[t,a]=canonical(channel,width);
assert(isequal(size(t),size(time)) && max(abs(t-time))<1e-10, ...
    'PFCS:FusionCollect:Alignment','Channels must share their actual sample times; no interpolation.');
end

function [t,a]=canonical(channel,width)
exact(channel,{'t','values'});
t=channel.t(:); a=channel.values;
assert(isa(t,'double') && isa(a,'double') && isreal(a) && ...
    all(isfinite(t)) && all(isfinite(a),'all') && all(diff(t)>=0) && ...
    isequal(size(a),[numel(t),width]),'PFCS:FusionCollect:Log','Invalid logged channel.');
same=find(diff(t)==0);
assert(isempty(same) || all(abs(a(same,:)-a(same+1,:))<=1e-12,'all'), ...
    'PFCS:FusionCollect:Duplicate','Repeated outputs at one time disagree.');
[t,index]=unique(t,'last'); a=a(index,:);
end

function exact(s,names)
assert(isstruct(s) && isscalar(s) && isequal(sort(fieldnames(s)),sort(names(:))), ...
    'PFCS:FusionCollect:Fields','Only explicitly declared logs/metadata are accepted; no Truth.');
end
