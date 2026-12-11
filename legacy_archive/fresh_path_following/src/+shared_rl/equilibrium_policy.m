function varargout=equilibrium_policy(op,varargin)
%EQUILIBRIUM_POLICY Versioned inference; old policies keep their original mapping.
switch string(op)
 case "create"
  s=varargin{1};q=shared_rl.policy('create',s);q.transform="CENTERED_LOGIT_MASK_REMAINING_V1";
  q.identity=identity(q);varargout={q};
 case "validate"
  q=varargin{1};purpose=varargin{2};
  if ~isfield(q,'transform'),shared_rl.policy('validate',q,purpose);return;end
  assert(q.transform=="CENTERED_LOGIT_MASK_REMAINING_V1" && q.identity==identity(q),'SharedRL:PolicyIdentity','Transformed policy identity changed.');
  raw=rmfield(q,'transform');raw.identity=shared_rl.fingerprint(struct('actor',raw.actor,'cfg',raw.cfg));
  shared_rl.policy('validate',raw,purpose);
 case "evaluate"
  q=varargin{1};o=varargin{2};
  if ~isfield(q,'transform'),varargout={shared_rl.policy('evaluate',q,o)};return;end
  shared_rl.validate_observation(o,q.cfg);
  assert(q.transform=="CENTERED_LOGIT_MASK_REMAINING_V1",'SharedRL:PolicyIdentity','Unknown inference transform.');
  request=double(extractdata(tanh(shared_rl.equilibrium_actor(q.actor,o,q.cfg))));
  assert(all(isfinite(request),'all'),'SharedRL:PolicyFinite','Nonfinite output.');
  [u,a]=shared_rl.action(request,double(o.previous),q.cfg);
  varargout={struct('request',request,'command',u,'effective',a,'policy_id',q.identity)};
 otherwise,error('SharedRL:Operation','Unknown policy operation.');
end
end
function h=identity(q)
h=shared_rl.fingerprint(struct('actor',q.actor,'cfg',q.cfg,'transform',q.transform));
end
