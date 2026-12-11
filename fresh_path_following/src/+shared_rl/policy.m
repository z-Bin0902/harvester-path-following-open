function varargout = policy(op,varargin)
%POLICY One frozen inference implementation for independent and fused use.
switch string(op)
    case "create"
        s=varargin{1}; p=struct('actor',s.actor,'cfg',s.cfg, ...
            'status',"UNTRAINED",'actor_updates',s.actor_updates, ...
            'warmstart_updates',s.warmstart_updates,'actor_optimizer_steps',s.actor_optimizer_steps, ...
            'performance_verified',false,'conclusion_allowed',false);
        if s.origin=="SYNTHETIC", p.status="SYNTHETIC_FIXTURE"; end
        if s.origin=="TRAIN_ROLLOUT" && s.warmstart_updates>0, p.status="PRETRAINED_EXPLORATORY"; end
        if s.origin=="TRAIN_ROLLOUT" && s.actor_updates>0, p.status="TRAINED_EXPLORATORY"; end
        p.identity=shared_rl.fingerprint(struct('actor',p.actor,'cfg',p.cfg));
        varargout={p};
    case "validate"
        p=varargin{1}; purpose=string(varargin{2});
        assert(p.identity==shared_rl.fingerprint(struct('actor',p.actor,'cfg',p.cfg)), ...
            'SharedRL:PolicyIdentity','Policy parameters or configuration changed.');
        assert(ismember(purpose,["SYNTHETIC_TEST","TRAIN","EVALUATION","INTEGRATION_DIAGNOSTIC"]), ...
            'SharedRL:PolicyStatus','Unknown policy purpose.');
        assert((purpose=="SYNTHETIC_TEST" && p.status=="SYNTHETIC_FIXTURE") || ...
            (purpose=="TRAIN" && ismember(p.status,["UNTRAINED","PRETRAINED_EXPLORATORY","TRAINED_EXPLORATORY"])) || ...
            (purpose=="EVALUATION" && ismember(p.status,["PRETRAINED_EXPLORATORY","TRAINED_EXPLORATORY"])) || ...
            (purpose=="INTEGRATION_DIAGNOSTIC" && p.status=="UNTRAINED" && p.actor_optimizer_steps==0), ...
            'SharedRL:PolicyStatus','Policy is not eligible for the requested use.');
    case "evaluate"
        p=varargin{1}; o=varargin{2}; shared_rl.validate_observation(o,p.cfg);
        request=double(extractdata(shared_rl.networks("actor",p.actor,o,p.cfg)));
        assert(all(isfinite(request),'all'),'SharedRL:PolicyFinite','Actor output is nonfinite.');
        [u,a]=shared_rl.action(request,double(o.previous),p.cfg);
        varargout={struct('request',request,'command',u,'effective',a,'policy_id',p.identity)};
    otherwise
        error('SharedRL:PolicyOperation','Unknown policy operation.');
end
end
