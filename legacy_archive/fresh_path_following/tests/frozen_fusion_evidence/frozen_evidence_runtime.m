function varargout=frozen_evidence_runtime(action,c,varargin)
%FUSION_SHARED_RL_RUNTIME Fusion-owned MPC plus the original frozen RL Actor.
% Inputs are Sensor/MHE only. Plant/Truth is not part of this API.
switch string(action)
    case "init"
        ablationEnabled(c);
        assert(c.mpc.uMax==c.fusion.command_max_rad && c.policy.cfg.Ts==c.mpc.Ts, ...
            'PFCS:SharedRL:Configuration','Require common command limits and sample time.');
        m.ref=zeros(4,1); m.lastDelta=0; m.hasDelta=false;
        m.theta=c.nom.modelGain(:); m.hasTheta=false;
        m.mpc=struct('plan',zeros(c.mpc.Np,1),'lastU',c.fusion.initial_history_rad(1), ...
            'failCount',0,'z0',[],'fault',false);
        m.shared=fusion_shared_rl_step("init",c.fusion);
        varargout={m};
    case "pack"
        varargout={pack(c,varargin{1})};
    case "unpack"
        varargout={unpack(c,varargin{1})};
    case "step"
        [varargout{1:4}]=step(c,varargin{:});
    otherwise
        error('PFCS:SharedRL:RuntimeAction','Unknown runtime action.');
end
end

function v=pack(c,m)
assert(isempty(m.shared.pending),'PFCS:SharedRL:PackedState','Pack committed state only.');
z=zeros(c.mpc.Nc+3,1); hasZ=~isempty(m.mpc.z0);
if hasZ, z=m.mpc.z0; end
errors=zeros(c.fusion.trust_window,2); count=size(m.shared.trust.errors,1);
errors(1:count,:)=m.shared.trust.errors;
v=[m.ref;m.lastDelta;double(m.hasDelta);m.theta;double(m.hasTheta); ...
    m.mpc.plan;m.mpc.lastU;m.mpc.failCount;double(m.mpc.fault);double(hasZ);z; ...
    m.shared.history;m.shared.applied_history;m.shared.mpc_previous_rad; ...
    m.shared.trust.alpha;count;errors(:);m.shared.next_tick;m.shared.last_committed_tick];
end

function m=unpack(c,v)
validateattributes(v,{'double'},{'real','finite','vector'});
p=0; m.ref=take(4,1); m.lastDelta=take(1,1); m.hasDelta=take(1,1)>.5;
m.theta=take(4,1); m.hasTheta=take(1,1)>.5;
m.mpc.plan=take(c.mpc.Np,1); m.mpc.lastU=take(1,1);
m.mpc.failCount=take(1,1); m.mpc.fault=take(1,1)>.5;
hasZ=take(1,1)>.5; z=take(c.mpc.Nc+3,1);
if hasZ, m.mpc.z0=z; else, m.mpc.z0=[]; end
% Runtime cache is owned by S-function DWork, not committed numeric state.
m.shared=fusion_shared_rl_step("init",c.fusion);
m.shared.history=take(7,1); m.shared.applied_history=take(2,1);
m.shared.mpc_previous_rad=take(1,1); m.shared.trust.alpha=take(1,1);
count=take(1,1); errors=take(c.fusion.trust_window,2);
assert(count==fix(count) && count>=0 && count<=c.fusion.trust_window, ...
    'PFCS:SharedRL:PackedState','Invalid trust window size.');
m.shared.trust.errors=errors(1:count,:);
m.shared.next_tick=take(1,1); m.shared.last_committed_tick=take(1,1);
assert(p==numel(v),'PFCS:SharedRL:PackedState','Unexpected packed state size.');
    function a=take(n,k)
        a=reshape(v(p+(1:n*k)),n,k); p=p+n*k;
    end
end

function [m,command,diag,trace]=step(c,m,t,sync,estimate)
validateattributes(sync,{'double'},{'real','finite','vector','numel',12});
tick=round(t/c.mpc.Ts);
assert(abs(t-tick*c.mpc.Ts)<1e-9 && tick==m.shared.next_tick, ...
    'PFCS:SharedRL:Tick','Runtime consumes one committed sample per tick.');
assert(abs(m.mpc.lastU-m.shared.history(5))<1e-12, ...
    'PFCS:SharedRL:HistoryMismatch','MPC and RL actual histories disagree.');
s=fusion_shared_rl_output_schema(); trace=zeros(s.width,1); diag=zeros(30,1);
trace(1:3)=[s.schema_code;t;tick]; trace(14)=m.lastDelta;
trace(s.theta)=m.theta;
if sync(1)<=.5
    [m,command,diag,trace]=disable(c,m,tick,sync,diag,trace,1);
    return
end
meas=struct('enable',true,'Xc',sync(2),'Yc',sync(3),'psi',sync(4), ...
    'vx',sync(5),'vy',sync(6),'r',sync(7),'deltaCal',sync(8),'VX',sync(9),'VY',sync(10));
previousDelta=sync(8); if m.hasDelta, previousDelta=m.lastDelta; end
trace(14)=previousDelta;
fb0=fusion_mpc_preprocess(meas,previousDelta,c.sensor,c.mpc);
rs=[];
if m.ref(1)>.5
    rs=struct('initialized',true,'sPrev',m.ref(2),'suspectCount',m.ref(3), ...
        'latchedInvalid',m.ref(4)>.5);
end
[ref,rs]=reference_error(c.path,[fb0.Xc,fb0.Yc,fb0.psi],fb0.vx,rs,c.reference);
m.ref=[double(rs.initialized);rs.sPrev;rs.suspectCount;double(rs.latchedInvalid)];
diag(1:5)=[ref.ey;ref.ePsi;ref.sStar;ref.kappaRef;ref.refValid]; diag(11)=1;
measuredXi=[ref.ey;ref.ePsi;fb0.vy+c.mhe.velocityLever*fb0.r;fb0.r];
[xi,theta,m.theta,m.hasTheta,mi]=fusion_mhe_feedback(estimate,measuredXi,ref,fb0.vx, ...
    m.theta,m.hasTheta,c.mhe,c.nom);
% Experimental contribution selection. The production estimator is unchanged.
assert(isfield(c,'feedback_mode') && ismember(c.feedback_mode,["FULL","STATE_ONLY","PARAMETER_ONLY"]));
if c.feedback_mode=="STATE_ONLY",theta=c.nom.modelGain(:);end
if c.feedback_mode=="PARAMETER_ONLY",xi=measuredXi;end
trace(s.theta)=theta; trace(s.xi)=xi;
trace(15)=double(mi.source=="CURRENT_MHE")+2*double(mi.source=="LAST_FINITE_MHE");
trace(16)=double(mi.state_estimate_used);
m.lastDelta=sync(8); m.hasDelta=true;
if ref.refValid<=.5
    [m,command,diag,trace]=disable(c,m,tick,sync,diag,trace,2);
    return
end
preview=reference_preview(c.path,ref.sStar,fb0.vx,c.mpc.Np,c.reference);
fb=struct('e_y',xi(1),'e_psi',xi(2),'vy',xi(3),'r',xi(4), ...
    'delta',fb0.delta,'deltaDot',fb0.deltaDot,'vx',fb0.vx, ...
    'kappaPrev',preview.kappa,'enable',true);
[base,out,mpcNext]=fusion_mpc_core_step(fb,theta,m.mpc,c.nom,c.mpc);
input=struct('tick',tick,'sensor',sync,'mpc_command_rad',base, ...
    'mpc_previous_rad',m.mpc.lastU,'mhe_available',logical(mi.state_estimate_used), ...
    'mpc_healthy',logical(out.exitflag==1 && ~out.fault),'reference_valid',true, ...
    'force_mpc_only',ablationEnabled(c));
[m.shared,fused]=fusion_shared_rl_step("outputs",m.shared,input,c.policy,c.path,c.reference,c.fusion);
m.shared=fusion_shared_rl_step("commit",m.shared,tick);
command=fused.command_rad;
% Keep the MPC plan; its next optimization must start from the applied mix.
mpcNext.lastU=command; m.mpc=mpcNext;
trace=fillTrace(trace,fused,s); trace(19)=out.baseProjectionRad;
cost=out.cost; if ~isfinite(cost), cost=0; end
diag(6:10)=[out.nlMode;out.exitflag;out.solveTime;out.failCount;double(out.fault)];
diag(12:30)=[cost;command;out.timing.predictionBuild;out.timing.terminalPair; ...
    out.timing.terminalWeight;out.timing.terminalCacheStatus;out.timing.terminalIterations; ...
    out.timing.qpAssembly;out.timing.quadprog;out.timing.qpTotal;out.timing.qpIterations; ...
    out.timing.terminalVxKey;out.timing.warmStartBuild;double(out.warmStart.coldStart); ...
    double(out.warmStart.feasible);out.warmStart.maxViolation;out.warmStart.commandInfNorm; ...
    double(out.iterationLimitHit);out.fallbackCode];
end

function [m,command,diag,trace]=disable(c,m,tick,sync,diag,trace,code)
input=struct('tick',tick,'sensor',sync,'mpc_command_rad',0, ...
    'mpc_previous_rad',m.mpc.lastU,'mhe_available',false,'mpc_healthy',false,'reference_valid',false);
[m.shared,f]=fusion_shared_rl_step("outputs",m.shared,input,c.policy,c.path,c.reference,c.fusion);
m.shared=fusion_shared_rl_step("commit",m.shared,tick); command=f.command_rad;
m.mpc=struct('plan',zeros(c.mpc.Np,1),'lastU',command,'failCount',0,'z0',[],'fault',false);
trace=fillTrace(trace,f,fusion_shared_rl_output_schema()); trace(20)=code; diag(13)=command;
end

function trace=fillTrace(trace,f,s)
trace(4:13)=[f.mpc_command_rad;f.normalized_action;f.rl_command_rad; ...
    f.rl_command_rad-f.mpc_command_rad;f.alpha_used;f.alpha_next; ...
    f.command_rad-f.mpc_command_rad;f.command_rad;f.previous_command_rad;f.mpc_previous_next_rad];
trace(17:18)=[double(f.learning_gate);double(f.rl_valid)];
trace(21:25)=[f.trust_diagnostic.window_count;f.trust_diagnostic.weighted_rms; ...
    f.alpha_current;f.command_rad;s.reason_codes.(char(f.reason))];
trace(s.observation)=f.observation;
end

function yes=ablationEnabled(c)
yes=false;
if isfield(c,'control_variant')
    variant=string(c.control_variant);
    assert(isscalar(variant) && ismember(variant,["FUSION","MPC_ONLY_ABLATION"]), ...
        'PFCS:SharedRL:Variant','Unknown explicit controller variant.');
    yes=variant=="MPC_ONLY_ABLATION";
end
end
