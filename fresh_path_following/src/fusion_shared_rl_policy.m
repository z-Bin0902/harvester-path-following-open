function varargout = fusion_shared_rl_policy(action,varargin)
%FUSION_SHARED_RL_POLICY Original frozen preview Actor, without MHE or MPC input.
% evaluate(policy,sensor,path,reference,history) uses the original seven-value
% committed history. Returned history is provisional: replace element 5 with
% the actually applied mixed command before committing it.
% decode(request,previous,cfg) is also exposed for invalid-output verification.
switch string(action)
    case "evaluate"
        varargout{1}=evaluate(varargin{:});
    case "decode"
        [varargout{1:3}]=decode(varargin{:});
    otherwise
        error('PFCS:SharedRL:Action','Unknown policy operation.');
end
end

function p=evaluate(policy,sensor,path,reference,h)
assert(isstruct(policy) && all(isfield(policy,{'actor','cfg','UseExplorationPolicy'})) ...
    && isequal(policy.UseExplorationPolicy,false), ...
    'PFCS:SharedRL:Policy','A frozen policy with exploration disabled is required.');
cfg=policy.cfg;
assert(cfg.observation_dimension==12 && cfg.Ts==0.2 && ...
    string(cfg.action_semantics)=="NORMALIZED_COMMAND_INCREMENT", ...
    'PFCS:SharedRL:Policy','Expected the original 12-dimensional increment policy.');
validateattributes(h,{'double'},{'real','finite','vector','numel',7});
h=h(:); rs=[];
if h(1)>.5
    rs=struct('initialized',true,'sPrev',h(2),'suspectCount',h(3), ...
        'latchedInvalid',h(4)>.5);
end
[obs,ref,rs,enabled]=rl_td3_preview_observation(sensor,path,rs,reference,cfg, ...
    h(5),h(6),h(7)>.5);
request=0;
if enabled && ref.refValid>.5
    request=double(extractdata(predict(policy.actor,dlarray(single(obs),'CB'))));
end
[command,a,valid]=decode(request,h(5),cfg);
next=h;
if ~isempty(rs)
    next(1:4)=[double(rs.initialized);rs.sPrev;rs.suspectCount;double(rs.latchedInvalid)];
end
% A nonfinite request is flagged, never committed as a command history.
next(5:7)=[h(5);sensor(8);double(enabled)];
if valid, next(5)=command; end
p=struct('schema_version',"PFCS_SHARED_RL_PROPOSAL_V1", ...
    'observation',obs,'actor_output',request,'normalized_action',a, ...
    'command_rad',command,'valid',valid,'enabled',logical(enabled), ...
    'reference_valid',logical(ref.refValid>.5),'reference',ref, ...
    'provisional_history',next);
end

function [u,a,valid]=decode(request,previous,cfg)
valid=isnumeric(request) && isreal(request) && isscalar(request) && isfinite(request);
u=NaN; a=NaN;
if valid
    [u,a]=rl_td3_preview_action(request,previous,cfg);
end
end
