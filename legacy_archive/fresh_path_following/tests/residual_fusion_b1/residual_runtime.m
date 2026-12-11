function varargout=residual_runtime(action,c,varargin)
%RESIDUAL_RUNTIME B1 residual fusion: fusion MPC base + alpha * RL residual.
% Sensor/MHE inputs only (no Plant/Truth). Observation (17): the paper obs10
% (fusion_observation: MHE state, filtered theta, two sent commands) plus the
% measured steering angle and rate, the MPC base command, speed and preview
% curvature at steps 1, 6 and 13. The actor is a plain-matrix MLP; mode
% "explore" adds the bundle's precomputed noise. Commands obey
% fusion_residual_action (amplitude and one-tick increment limits).
switch string(action)
    case "init"
        m.ref=zeros(4,1); m.lastDelta=0; m.hasDelta=false;
        m.theta=c.nom.modelGain(:); m.hasTheta=false;
        m.mpc=struct('plan',zeros(c.mpc.Np,1),'lastU',0,'failCount',0,'z0',[],'fault',false);
        m.filter=zeros(4,1); m.hasFilter=false; m.history=[0;0];
        varargout={m};
    case "pack"
        m=varargin{1}; z=zeros(c.mpc.Nc+3,1); hasZ=~isempty(m.mpc.z0);
        if hasZ, z=m.mpc.z0; end
        varargout={[m.ref;m.lastDelta;double(m.hasDelta);m.theta;double(m.hasTheta);m.mpc.plan; ...
            m.mpc.lastU;m.mpc.failCount;double(m.mpc.fault);double(hasZ);z;m.filter;double(m.hasFilter);m.history]};
    case "unpack"
        v=varargin{1}; p=0;
        m.ref=take(4); m.lastDelta=take(1); m.hasDelta=take(1)>.5; m.theta=take(4); m.hasTheta=take(1)>.5;
        m.mpc.plan=take(c.mpc.Np); m.mpc.lastU=take(1); m.mpc.failCount=take(1); m.mpc.fault=take(1)>.5;
        hasZ=take(1)>.5; z=take(c.mpc.Nc+3); m.mpc.z0=[]; if hasZ, m.mpc.z0=z; end
        m.filter=take(4); m.hasFilter=take(1)>.5; m.history=take(2);
        assert(p==numel(v),'PFCS:ResidualB1:Pack','Unexpected packed state size.');
        varargout={m};
    case "step"
        [varargout{1:4}]=step(c,varargin{:});
    case "trace_index"
        varargout={traceIndex()};
    otherwise
        error('PFCS:ResidualB1:Action','Unknown runtime action.');
end
    function a=take(n)
        a=v(p+(1:n)); a=a(:); p=p+n;
    end
end

function ix=traceIndex()
ix=struct('t',1,'tick',2,'obs',3:19,'a_actor',20,'a_used',21,'base',22,'command',23, ...
    'weighted',24,'admissible',25,'ey',26,'epsi',27,'r',28,'vx',29,'kappa',30, ...
    'refValid',31,'exitflag',32,'near',33,'delta',34,'active',35,'width',35);
end

function [m,command,diag,trace]=step(c,m,t,sync,estimate)
ix=traceIndex(); trace=zeros(ix.width,1); diag=zeros(30,1);
tick=round(t/c.mpc.Ts); trace(ix.t)=t; trace(ix.tick)=tick; trace(ix.delta)=sync(8);
previous=m.mpc.lastU;
if sync(1)<=.5
    [m,command]=hold(c,m,previous); trace(ix.command)=command; diag(13)=command; return
end
meas=struct('enable',true,'Xc',sync(2),'Yc',sync(3),'psi',sync(4),'vx',sync(5), ...
    'vy',sync(6),'r',sync(7),'deltaCal',sync(8),'VX',sync(9),'VY',sync(10));
previousDelta=sync(8); if m.hasDelta, previousDelta=m.lastDelta; end
fb0=fusion_mpc_preprocess(meas,previousDelta,c.sensor,c.mpc);
rs=[];
if m.ref(1)>.5
    rs=struct('initialized',true,'sPrev',m.ref(2),'suspectCount',m.ref(3),'latchedInvalid',m.ref(4)>.5);
end
[ref,rs]=reference_error(c.path,[fb0.Xc,fb0.Yc,fb0.psi],fb0.vx,rs,c.reference);
m.ref=[double(rs.initialized);rs.sPrev;rs.suspectCount;double(rs.latchedInvalid)];
diag(1:5)=[ref.ey;ref.ePsi;ref.sStar;ref.kappaRef;ref.refValid]; diag(11)=1;
measuredXi=[ref.ey;ref.ePsi;fb0.vy+c.mhe.velocityLever*fb0.r;fb0.r];
[xi,theta,m.theta,m.hasTheta]=fusion_mhe_feedback(estimate,measuredXi,ref,fb0.vx,m.theta,m.hasTheta,c.mhe,c.nom);
m.lastDelta=sync(8); m.hasDelta=true;
trace([ix.ey ix.epsi ix.r ix.vx ix.kappa ix.refValid])=[ref.ey;ref.ePsi;fb0.r;fb0.vx;ref.kappaRef;ref.refValid];
if ref.refValid<=.5
    [m,command]=hold(c,m,previous); trace(ix.command)=command; diag(13)=command; return
end
preview=reference_preview(c.path,ref.sStar,fb0.vx,c.mpc.Np,c.reference);
fb=struct('e_y',xi(1),'e_psi',xi(2),'vy',xi(3),'r',xi(4),'delta',fb0.delta,'deltaDot',fb0.deltaDot, ...
    'vx',fb0.vx,'kappaPrev',preview.kappa,'enable',true);
[base,out,mpcNext]=fusion_mpc_core_step(fb,theta,m.mpc,c.nom,c.mpc);
filter=[]; if m.hasFilter, filter=m.filter; end
[obs10,m.filter]=fusion_observation(xi,theta,m.history,filter,c.fusion); m.hasFilter=true;
k=preview.kappa(:);
obs=[obs10;fb0.delta/deg2rad(33);fb0.deltaDot/deg2rad(16);base/deg2rad(32);fb0.vx/2;5.2*k([1 6 13])];
a=actorForward(c.residual.actor,obs); aUsed=a;
if c.residual.mode=="explore" && ~isempty(c.residual.noise)
    aUsed=min(1,max(-1,a+c.residual.noise(min(tick+1,numel(c.residual.noise)))));
end
[command,detail]=fusion_residual_action(aUsed,c.fusion.alpha_max,base,previous,c.fusion);
mpcNext.lastU=command; m.mpc=mpcNext; m.history=[command;m.history(1)];
near=any([abs(command)/c.fusion.command_max_rad,abs(sync(8))/c.fusion.physical_angle_max_rad, ...
    abs(fb0.deltaDot)/c.fusion.physical_rate_max_rad_s]>=.95);
trace(ix.obs)=obs; trace(ix.a_actor)=a; trace(ix.a_used)=aUsed; trace(ix.base)=base;
trace(ix.command)=command; trace(ix.weighted)=detail.weighted_correction_rad;
trace(ix.admissible)=detail.admissible_residual_rad; trace(ix.exitflag)=out.exitflag;
trace(ix.near)=double(near); trace(ix.active)=1;
cost=out.cost; if ~isfinite(cost), cost=0; end
diag(6:10)=[out.nlMode;out.exitflag;out.solveTime;out.failCount;double(out.fault)];
diag(12:13)=[cost;command];
end

function [m,command]=hold(c,m,previous)
% Disabled/invalid reference: ramp the command to zero at the increment limit.
increment=c.fusion.command_increment_max_rad;
command=previous-sign(previous)*min(abs(previous),increment);
m.mpc=struct('plan',zeros(c.mpc.Np,1),'lastU',command,'failCount',0,'z0',[],'fault',false);
m.history=[command;m.history(1)];
end

function a=actorForward(W,x)
h=max(W.W1*x+W.b1,0); h=max(W.W2*h+W.b2,0); a=tanh(W.W3*h+W.b3);
end
