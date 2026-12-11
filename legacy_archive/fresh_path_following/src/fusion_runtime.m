function varargout=fusion_runtime(action,c,varargin)
%FUSION_RUNTIME Explicit, staged state for the independent fusion controller.
% c contains declared model/configuration, Reference, Sensor and policy only.
switch string(action)
    case "init"
        m.ref=zeros(4,1); m.lastDelta=0; m.hasDelta=false;
        m.theta=c.nom.modelGain(:); m.hasTheta=false;
        m.mpc=struct('plan',zeros(c.mpc.Np,1),'lastU',c.fusion.initial_history_rad(1), ...
            'failCount',0,'z0',[],'fault',false);
        m.fusion=struct('next_tick',0,'history',c.fusion.initial_history_rad, ...
            'theta_filter',[],'trust',struct('alpha',c.fusion.alpha_initial,'errors',zeros(0,2)));
        varargout={m};
    case "pack"
        varargout={pack(c,varargin{1})};
    case "unpack"
        varargout={unpack(c,varargin{1})};
    case "step"
        [varargout{1:4}]=step(c,varargin{:});
    otherwise
        error('PFCS:Fusion:RuntimeAction','Unknown runtime action.');
end
end

function v=pack(c,m)
z=zeros(c.mpc.Nc+3,1); hasZ=~isempty(m.mpc.z0);
if hasZ, z=m.mpc.z0; end
f=zeros(4,1); hasFilter=~isempty(m.fusion.theta_filter);
if hasFilter, f=m.fusion.theta_filter; end
errors=zeros(c.fusion.trust_window,2); count=size(m.fusion.trust.errors,1);
errors(1:count,:)=m.fusion.trust.errors;
v=[m.ref;m.lastDelta;double(m.hasDelta);m.theta;double(m.hasTheta); ...
    m.mpc.plan;m.mpc.lastU;m.mpc.failCount;double(m.mpc.fault);double(hasZ);z; ...
    m.fusion.next_tick;m.fusion.history;double(hasFilter);f; ...
    m.fusion.trust.alpha;count;errors(:)];
end

function m=unpack(c,v)
p=0;
m.ref=take(4,1); m.lastDelta=take(1,1); m.hasDelta=take(1,1)>.5;
m.theta=take(4,1); m.hasTheta=take(1,1)>.5;
m.mpc.plan=take(c.mpc.Np,1); m.mpc.lastU=take(1,1);
m.mpc.failCount=take(1,1); m.mpc.fault=take(1,1)>.5;
hasZ=take(1,1)>.5; z=take(c.mpc.Nc+3,1);
if hasZ, m.mpc.z0=z; else, m.mpc.z0=[]; end
m.fusion.next_tick=take(1,1); m.fusion.history=take(2,1);
hasFilter=take(1,1)>.5; f=take(4,1);
if hasFilter, m.fusion.theta_filter=f; else, m.fusion.theta_filter=[]; end
m.fusion.trust.alpha=take(1,1); count=take(1,1);
errors=take(c.fusion.trust_window,2); m.fusion.trust.errors=errors(1:count,:);
assert(p==numel(v),'PFCS:Fusion:PackedState','Unexpected packed state size.');
    function a=take(n,k)
        a=reshape(v(p+(1:n*k)),n,k); p=p+n*k;
    end
end

function [m,command,diag,trace]=step(c,m,t,sync,estimate)
validateattributes(sync,{'double'},{'real','vector','numel',12});
tick=round(t/c.mpc.Ts);
assert(abs(t-tick*c.mpc.Ts)<1e-9 && tick==m.fusion.next_tick, ...
    'PFCS:Fusion:Tick','Controller consumes one committed sample per tick.');
assert(abs(m.mpc.lastU-m.fusion.history(1))<1e-12, ...
    'PFCS:Fusion:HistoryMismatch','MPC and residual histories disagree.');
s=fusion_output_schema(); trace=zeros(s.width,1);
trace(1:3)=[s.schema_code;t;tick]; trace(12)=m.mpc.lastU;
trace(14)=m.lastDelta; diag=zeros(30,1);
if sync(1)<=.5
    [m,command,diag,trace]=disable(c,m,tick,diag,trace,1);
    return
end
assert(all(isfinite(sync(1:10))),'PFCS:Fusion:Sensor','Nonfinite enabled Sensor sample.');
meas=struct('enable',true,'Xc',sync(2),'Yc',sync(3),'psi',sync(4), ...
    'vx',sync(5),'vy',sync(6),'r',sync(7),'deltaCal',sync(8),'VX',sync(9),'VY',sync(10));
previousDelta=sync(8);
if m.hasDelta, previousDelta=m.lastDelta; end
trace(14)=previousDelta;
fb0=fusion_mpc_preprocess(meas,previousDelta,c.sensor,c.mpc);
refState=[];
if m.ref(1)>.5
    refState=struct('initialized',true,'sPrev',m.ref(2), ...
        'suspectCount',m.ref(3),'latchedInvalid',m.ref(4)>.5);
end
[ref,rs]=reference_error(c.path,[fb0.Xc,fb0.Yc,fb0.psi],fb0.vx,refState,c.reference);
m.ref=[double(rs.initialized);rs.sPrev;rs.suspectCount;double(rs.latchedInvalid)];
diag(1:5)=[ref.ey;ref.ePsi;ref.sStar;ref.kappaRef;ref.refValid]; diag(11)=1;
measuredXi=[ref.ey;ref.ePsi;fb0.vy+c.mhe.velocityLever*fb0.r;fb0.r];
[xi,theta,m.theta,m.hasTheta,mi]=fusion_mhe_feedback(estimate,measuredXi,ref,fb0.vx, ...
    m.theta,m.hasTheta,c.mhe,c.nom);
trace(s.theta)=theta; trace(s.xi)=xi;
trace(15)=double(mi.source=="CURRENT_MHE")+2*double(mi.source=="LAST_FINITE_MHE");
trace(16)=double(mi.state_estimate_used);
m.lastDelta=sync(8); m.hasDelta=true;
if ref.refValid<=.5
    [m,command,diag,trace]=disable(c,m,tick,diag,trace,2);
    return
end
preview=reference_preview(c.path,ref.sStar,fb0.vx,c.mpc.Np,c.reference);
fb=struct('e_y',xi(1),'e_psi',xi(2),'vy',xi(3),'r',xi(4), ...
    'delta',fb0.delta,'deltaDot',fb0.deltaDot,'vx',fb0.vx, ...
    'kappaPrev',preview.kappa,'enable',true);
[base,out,mpcNext]=fusion_mpc_core_step(fb,theta,m.mpc,c.nom,c.mpc);
enabled=mi.state_estimate_used && out.exitflag==1 && ~out.fault;
input=struct('tick',tick,'xi',xi,'theta',theta,'tracking_error',[ref.ey;ref.ePsi], ...
    'base_command_rad',base,'residual_enabled',logical(enabled));
[fused,m.fusion]=fusion_step(input,c.policy,m.fusion,c.fusion);
command=fused.command_rad;
% The plan remains a BASE-command plan. Only lastU tracks the applied sum.
mpcNext.lastU=command; m.mpc=mpcNext;
a=fused.action;
trace(4:13)=[base;a.actor_output;a.requested_residual_rad;a.admissible_residual_rad; ...
    fused.alpha_used;fused.alpha_next;a.weighted_correction_rad;command; ...
    a.previous_command_rad;m.mpc.lastU];
trace(17:19)=[double(enabled);double(a.residual_projected);out.baseProjectionRad];
trace(21:22)=[fused.trust_diagnostic.window_count;fused.trust_diagnostic.weighted_rms];
trace(s.observation)=fused.observation;
cost=out.cost; if ~isfinite(cost), cost=0; end
diag(6:10)=[out.nlMode;out.exitflag;out.solveTime;out.failCount;double(out.fault)];
diag(12:30)=[cost;command;out.timing.predictionBuild;out.timing.terminalPair; ...
    out.timing.terminalWeight;out.timing.terminalCacheStatus;out.timing.terminalIterations; ...
    out.timing.qpAssembly;out.timing.quadprog;out.timing.qpTotal;out.timing.qpIterations; ...
    out.timing.terminalVxKey;out.timing.warmStartBuild;double(out.warmStart.coldStart); ...
    double(out.warmStart.feasible);out.warmStart.maxViolation;out.warmStart.commandInfNorm; ...
    double(out.iterationLimitHit);out.fallbackCode];
end

function [m,command,diag,trace]=disable(c,m,tick,diag,trace,code)
% Preserve the baseline's explicit disabled-to-zero exception; log it.
previous=m.mpc.lastU; command=0;
m.mpc=struct('plan',zeros(c.mpc.Np,1),'lastU',0,'failCount',0,'z0',[],'fault',false);
m.fusion.next_tick=tick+1; m.fusion.history=[0;previous];
m.fusion.trust=struct('alpha',0,'errors',zeros(0,2));
trace(20)=code; trace(23:26)=m.theta;
diag(13)=0;
end
