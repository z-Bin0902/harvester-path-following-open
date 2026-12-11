function varargout=speed_branch_policy(op,varargin)
%SPEED_BRANCH_POLICY Preserve all earlier frozen mappings and version the new head.
switch string(op)
 case "create"
  s=varargin{1};q=shared_rl.policy('create',s);q.transform="CENTERED_PRESERVE_CONTEXT_V1";
  if isfield(q.actor,'speed_residual'),q.transform="CENTERED_PRESERVE_CONTEXT_SPEED_BRANCH_V1";end
  q.identity=identity(q);varargout={q};
 case "validate"
  q=varargin{1};purpose=varargin{2};
  if ~isNew(q),shared_rl.equilibrium_policy('validate',q,purpose);return;end
  assert(q.identity==identity(q),'SharedRL:PolicyIdentity','Policy identity changed.');
  branched=q.transform=="CENTERED_PRESERVE_CONTEXT_SPEED_BRANCH_V1";
  assert(isfield(q.actor,'speed_residual')==branched,'SharedRL:PolicyIdentity','Branch/transform mismatch.');
  if branched,assert(isequal(size(q.actor.speed_residual),[3,128]));end
  raw=rmfield(q,'transform');raw.identity=shared_rl.fingerprint(struct('actor',raw.actor,'cfg',raw.cfg));shared_rl.policy('validate',raw,purpose);
 case "evaluate"
  q=varargin{1};o=varargin{2};
  if ~isNew(q),varargout={shared_rl.equilibrium_policy('evaluate',q,o)};return;end
  shared_rl.validate_observation(o,q.cfg);request=double(extractdata(tanh(shared_rl.speed_branch_actor(q.actor,o,q.cfg))));
  assert(all(isfinite(request),'all'));[u,a]=shared_rl.action(request,double(o.previous),q.cfg);
  varargout={struct('request',request,'command',u,'effective',a,'policy_id',q.identity)};
 otherwise,error('SharedRL:Operation','Unknown policy operation.');
end
end
function yes=isNew(q)
yes=isfield(q,'transform') && ismember(q.transform,["CENTERED_PRESERVE_CONTEXT_V1","CENTERED_PRESERVE_CONTEXT_SPEED_BRANCH_V1"]);
end
function h=identity(q),h=shared_rl.fingerprint(struct('actor',q.actor,'cfg',q.cfg,'transform',q.transform));end
