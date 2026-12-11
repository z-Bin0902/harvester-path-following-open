function varargout = fusion_shared_rl_step(action,varargin)
%FUSION_SHARED_RL_STEP Staged command-mixing interface; contains no MPC solve.
% init(cfg) -> memory
% outputs(memory,input,policy,path,reference,cfg) -> [memory,output]
% commit(memory,tick) -> memory
% input: tick,sensor,mpc_command_rad,mpc_previous_rad,mhe_available,
% mpc_healthy,reference_valid; optional logical force_mpc_only is an ablation.
% MPC availability/fault recovery is external. The ablation changes only the
% weight used for combination; MHE gates and causal trust memory stay active.
% The caller must write output.command_rad to the real MPC lastU on commit.
switch string(action)
    case "init"
        cfg=varargin{1}; checkConfig(cfg);
        h=zeros(7,1); h(5)=cfg.initial_history_rad(1);
        varargout{1}=struct('schema_version',"PFCS_SHARED_RL_STATE_V1", ...
            'history',h,'applied_history',cfg.initial_history_rad(:), ...
            'mpc_previous_rad',h(5),'trust',struct('alpha',cfg.alpha_initial, ...
            'errors',zeros(0,2)),'next_tick',0,'last_committed_tick',-1, ...
            'cached_tick',-1,'cached_output',[],'pending',[]);
    case "outputs"
        [varargout{1:2}]=outputs(varargin{:});
    case "commit"
        varargout{1}=commit(varargin{:});
    otherwise
        error('PFCS:SharedRL:Action','Unknown staged operation.');
end
end

function [m,o]=outputs(m,input,policy,path,reference,cfg)
validateattributes(input.tick,{'double'},{'real','finite','scalar','integer','nonnegative'});
if input.tick==m.cached_tick
    o=m.cached_output; return
end
assert(input.tick==m.next_tick && isempty(m.pending), ...
    'PFCS:SharedRL:Tick','Each new tick requires the preceding pending commit.');
checkConfig(cfg);
assert(abs(policy.cfg.action_step_rad-cfg.command_increment_max_rad)<=1e-12 && ...
    abs(policy.cfg.action_upper_rad-cfg.command_max_rad)<=1e-12 && ...
    abs(policy.cfg.action_lower_rad+cfg.command_max_rad)<=1e-12 && ...
    policy.cfg.Ts==cfg.Ts, ...
    'PFCS:SharedRL:Configuration','Policy and mixing command bounds must agree.');
assert(isfinite(input.mpc_previous_rad) && isscalar(input.mpc_previous_rad) && ...
    abs(input.mpc_previous_rad-m.history(5))<=1e-12 && ...
    abs(m.mpc_previous_rad-m.history(5))<=1e-12, ...
    'PFCS:SharedRL:HistoryMismatch','Both candidates require the same actual predecessor.');
flags={'mhe_available','mpc_healthy','reference_valid'};
for k=1:numel(flags)
    assert(islogical(input.(flags{k})) && isscalar(input.(flags{k})), ...
        'PFCS:SharedRL:Gate','Validity gates must be explicit logical scalars.');
end
forceMPC=false;
if isfield(input,'force_mpc_only')
    assert(islogical(input.force_mpc_only) && isscalar(input.force_mpc_only), ...
        'PFCS:SharedRL:Ablation','Ablation selector must be a logical scalar.');
    forceMPC=input.force_mpc_only;
end
p=fusion_shared_rl_policy("evaluate",policy,input.sensor,path,reference,m.history);
previous=m.history(5); disabled=~p.enabled || ~p.reference_valid || ~input.reference_valid;
gate=input.mhe_available && input.mpc_healthy;
trustDetail=struct('alpha_current',m.trust.alpha,'alpha_next',0, ...
    'window_count',0,'window_ready',false,'weighted_rms',NaN);
if disabled
    % Explicit legacy fusion exception; does not assert normal increment bound.
    command=0; used=0; reason="DISABLED_ZERO_EXCEPTION"; mix=[];
    trust=struct('alpha',0,'errors',zeros(0,2));
else
    alpha=m.trust.alpha;
    if ~gate || forceMPC, alpha=0; end
    mix=fusion_command_mix(input.mpc_command_rad,p.command_rad,previous,alpha,cfg);
    command=mix.command_rad; used=mix.alpha_used; reason=mix.reason;
    if ~gate || ~mix.rl_valid
        trust=struct('alpha',0,'errors',zeros(0,2));
        if ~gate, reason="MHE_OR_MPC_GATE_MPC_ONLY"; end
    else
        [trust,trustDetail]=fusion_trust_step([p.reference.ey;p.reference.ePsi],m.trust,cfg);
        if forceMPC, reason="MPC_ONLY_ABLATION"; end
    end
end
h=p.provisional_history; h(5)=command;
pending=struct('history',h,'applied_history',[command;previous], ...
    'mpc_previous_rad',command,'trust',trust);
o=struct('schema_version',"PFCS_SHARED_RL_OUTPUT_V1", ...
    'tick',input.tick,'time_s',input.tick*cfg.Ts,'observation',p.observation, ...
    'actor_output',p.actor_output,'normalized_action',p.normalized_action, ...
    'rl_command_rad',p.command_rad,'mpc_command_rad',input.mpc_command_rad, ...
    'command_rad',command,'previous_command_rad',previous, ...
    'mpc_previous_next_rad',command,'alpha_current',m.trust.alpha, ...
    'alpha_used',used,'alpha_next',trust.alpha,'rl_valid',p.valid, ...
    'learning_gate',gate,'disabled_zero_exception',disabled, ...
    'reason',reason,'mix',mix,'trust_diagnostic',trustDetail, ...
    'conclusion_allowed',false);
m.pending=pending; m.cached_tick=input.tick; m.cached_output=o;
end

function m=commit(m,tick)
validateattributes(tick,{'double'},{'real','finite','scalar','integer','nonnegative'});
if tick==m.last_committed_tick, return; end
assert(tick==m.next_tick && tick==m.cached_tick && ~isempty(m.pending), ...
    'PFCS:SharedRL:Commit','Only the current computed tick can be committed.');
names=fieldnames(m.pending);
for k=1:numel(names), m.(names{k})=m.pending.(names{k}); end
m.pending=[]; m.last_committed_tick=tick; m.next_tick=tick+1;
end

function checkConfig(c)
assert(c.Ts==0.2 && isfinite(c.alpha_max) && c.alpha_max>0 && c.alpha_max<=1 && ...
    isfinite(c.alpha_initial) && c.alpha_initial>=0 && c.alpha_initial<=c.alpha_max, ...
    'PFCS:SharedRL:Configuration','Require 5 Hz and convex trust bounds.');
validateattributes(c.initial_history_rad,{'double'}, ...
    {'real','finite','vector','numel',2,'>=',-c.command_max_rad,'<=',c.command_max_rad});
end
