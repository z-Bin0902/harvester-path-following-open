function varargout = speed_branch_runtime(op,c,varargin)
%RUNTIME Transactional shared Actor state. No MHE/Plant in the policy input.
switch string(op)
    case "init"
        shared_rl.speed_branch_policy("validate",c.policy,c.purpose);
        assert(isequaln(c.cfg,c.policy.cfg),'SharedRL:PolicyIdentity','Runtime policy configuration mismatch.');
        assert(c.cfg.Ts==c.reference.Ts,'SharedRL:SampleTime','Reference and Actor rates differ.');
        cfg=c.cfg; m=struct('history',zeros(cfg.feature_count,cfg.history_length), ...
            'mask',zeros(1,cfg.history_length),'reference',[], ...
            'previous',0,'previous_increment',0,'last_delta',0,'has_delta',false, ...
            'alpha',0,'next_tick',0,'last_committed',-1,'cache_tick',-1, ...
            'cached',[],'pending',[]);
        varargout={m};
    case "outputs"
        m=varargin{1}; input=varargin{2};
        validateattributes(input.tick,{'double'},{'scalar','integer','nonnegative','finite'});
        if input.tick==m.cache_tick, varargout={m,m.cached}; return; end
        assert(input.tick==m.next_tick && isempty(m.pending),'SharedRL:Tick','Unexpected tick or uncommitted output.');
        [obs,next,ref,enabled]=shared_rl.observation(input.sensor,c.path,c.reference,m,c.vref,c.cfg);
        p=struct('request',0,'command',m.previous); uM=m.previous; alpha=0;
        detail=struct('reason',"DISABLED",'predicted_gain',0);
        if enabled
            p=shared_rl.speed_branch_policy("evaluate",c.policy,obs);
            % Opt-in numerical repair: enforce limits about the actual double
            % predecessor. Network observations and the default path stay intact.
            if isfield(c,'exact_previous_decode') && c.exact_previous_decode
                p.command=shared_rl.action(p.request,m.previous,c.cfg);
            end
            if c.purpose=="TRAIN" && string(input.mode)=="STANDALONE" && ...
                    isfield(c,'exploration_std') && c.exploration_std>0
                validateattributes(c.exploration_std,{'double'},{'scalar','finite','positive','<=',1});
                assert(isfield(c,'exploration_seed'),'SharedRL:Exploration','Explicit episode seed required.');
                stream=RandStream('mrg32k3a','Seed',c.exploration_seed);
                stream.Substream=input.tick+1;
                p.request=min(max(p.request+c.exploration_std*randn(stream),-1),1);
                p.command=shared_rl.action(p.request,m.previous,c.cfg);
            end
            if string(input.mode)=="STANDALONE"
                alpha=1; detail.reason="STANDALONE";
            else
                assert(string(input.mode)=="FUSION",'SharedRL:Mode','Unknown runtime mode.');
                assert(abs(input.mpc_previous-m.previous)<1e-10,'SharedRL:History','MPC predecessor mismatch.');
                uM=input.mpc_command;
                assert(isfinite(uM) && abs(uM)<=c.cfg.command_max+1e-9 && ...
                    abs(uM-m.previous)<=c.cfg.step+1e-9, ...
                    'SharedRL:MPCCandidate','MPC candidate is not admissible.');
                detail.reason="UNHEALTHY";
                if input.healthy
                    x=shared_rl.arbitration("context",obs,uM,p.command,c.cfg);
                    [alpha,detail]=shared_rl.arbitration("select",c.arbiter,x,m.alpha, ...
                        c.policy.identity,c.cfg,c.purpose);
                end
                if input.force_mpc_only, alpha=0; detail.reason="MPC_ONLY"; end
            end
            command=(1-alpha)*uM+alpha*p.command;
        else
            % Rate-limited return to zero, no old disabled-zero exception.
            command=shared_rl.action(-m.previous/c.cfg.step,m.previous,c.cfg);
            next.history=zeros(size(m.history)); next.mask=zeros(size(m.mask));
            next.has_delta=false;
        end
        o=struct('command',command,'rl_command',p.command,'mpc_command',uM, ...
            'request',p.request,'alpha',alpha,'previous',m.previous, ...
            'previous_increment',m.previous_increment,'observation',obs,'reference',ref, ...
            'enabled',enabled,'mode',string(input.mode),'gain',detail.predicted_gain, ...
            'reason',detail.reason,'policy_id',c.policy.identity,'tick',input.tick);
        next.previous=command; next.previous_increment=command-m.previous;
        next.alpha=alpha; next.next_tick=input.tick+1; next.last_committed=input.tick;
        next.pending=[]; next.cached=[]; next.cache_tick=-1;
        m.pending=next; m.cached=o; m.cache_tick=input.tick; varargout={m,o};
    case "commit"
        m=varargin{1}; tick=varargin{2};
        if tick==m.last_committed, varargout={m}; return; end
        assert(tick==m.cache_tick && ~isempty(m.pending),'SharedRL:Commit','No matching pending state.');
        next=m.pending; next.cached=m.cached; next.cache_tick=m.cache_tick; varargout={next};
    case "pack"
        m=varargin{1}; assert(isempty(m.pending),'SharedRL:State','Only committed state may be packed.');
        rs=zeros(4,1);
        if ~isempty(m.reference)
            rs=[double(m.reference.initialized);m.reference.sPrev;m.reference.suspectCount;double(m.reference.latchedInvalid)];
        end
        varargout={[m.history(:);m.mask(:);rs;m.previous;m.previous_increment; ...
            m.last_delta;double(m.has_delta);m.alpha;m.next_tick;m.last_committed]};
    case "unpack"
        v=varargin{1}; m=shared_rl.speed_branch_runtime("init",c); cfg=c.cfg;
        n=cfg.feature_count*cfg.history_length; h=cfg.history_length;
        assert(numel(v)==n+h+11 && all(isfinite(v)), 'SharedRL:State','Invalid packed state.');
        m.history=reshape(v(1:n),cfg.feature_count,h); m.mask=v(n+(1:h)).';
        rs=v(n+h+(1:4));
        if rs(1)>.5, m.reference=struct('initialized',true,'sPrev',rs(2),'suspectCount',rs(3),'latchedInvalid',rs(4)>.5); end
        z=v(n+h+4+(1:7)); m.previous=z(1); m.previous_increment=z(2); m.last_delta=z(3);
        m.has_delta=z(4)>.5; m.alpha=z(5); m.next_tick=z(6); m.last_committed=z(7);
        varargout={m};
    otherwise
        error('SharedRL:RuntimeOperation','Unknown runtime operation.');
end
end
