function varargout=residual_command_runtime(action,c,varargin)
%RESIDUAL_COMMAND_RUNTIME Opt-in RL residual after the MHE-ANMPC command (B1R, 2026-10-26).
% u = base + r. Inputs are causal only: sensor sync (12), joint MHE estimate
% (15), ANMPC base command and ANMPC diagnostic (30); no Plant/Truth.
% Observation (17): MHE state/[2 .5 3 1], filtered normalized theta, the two
% previously applied commands/uMax, delta/angleMax, deltaDot/rateMax,
% base/uMax, vx/2, 5.2*kappa preview at steps 1, 6 and 13.
% Residual limits: |r|<=residualMax, |dr|<=residualRate*Ts; r never makes
% the command amplitude (uMax) or one-tick increment (rateMax*Ts) limit
% worse than the base alone, so r=0 is always admissible and a zero actor
% returns the base command bit for bit. Inactive ticks ramp r to zero.
%   m = residual_command_runtime("init",c)
%   v = residual_command_runtime("pack",c,m) / m = ("unpack",c,v)
%   [m,u,trace] = residual_command_runtime("step",c,m,t,sync,estimate,base,diag)
%   ix = residual_command_runtime("trace_index",c)
switch string(action)
    case "init"
        m=struct('r',0,'u',0,'lastDelta',0,'hasDelta',false,'theta',c.thetaCenter(:), ...
            'filter',zeros(4,1),'hasFilter',false,'history',[0;0]);
        varargout={m};
    case "pack"
        m=varargin{1};
        varargout={[m.r;m.u;m.lastDelta;double(m.hasDelta);m.theta;m.filter;double(m.hasFilter);m.history]};
    case "unpack"
        v=varargin{1}; assert(numel(v)==15,'PFCS:Residual:Pack','Unexpected packed state size.');
        m=struct('r',v(1),'u',v(2),'lastDelta',v(3),'hasDelta',v(4)>.5,'theta',v(5:8), ...
            'filter',v(9:12),'hasFilter',v(13)>.5,'history',v(14:15));
        varargout={m};
    case "step"
        [varargout{1:3}]=step(c,varargin{:});
    case "trace_index"
        varargout={traceIndex()};
    otherwise
        error('PFCS:Residual:Action','Unknown residual runtime action.');
end
end

function ix=traceIndex()
ix=struct('t',1,'tick',2,'obs',3:19,'a_actor',20,'a_used',21,'r_target',22,'r',23, ...
    'base',24,'command',25,'ey',26,'epsi',27,'yaw',28,'vx',29,'kappa',30,'refValid',31, ...
    'near',32,'delta',33,'active',34,'mheValid',35,'deltaDot',36,'width',36);
end

function [m,u,tr]=step(c,m,t,sync,estimate,base,diag)
ix=traceIndex(); tr=zeros(ix.width,1); tick=round(t/c.Ts);
deltaDot=0; if m.hasDelta, deltaDot=(sync(8)-m.lastDelta)/c.Ts; end
m.lastDelta=sync(8); m.hasDelta=true;
tr([ix.t ix.tick ix.delta ix.deltaDot])=[t;tick;sync(8);deltaDot];
tr([ix.ey ix.epsi ix.yaw ix.vx ix.kappa ix.refValid])=[diag(1);diag(2);sync(7);sync(5);diag(4);diag(5)];
active=sync(1)>.5 && diag(11)>.5 && diag(5)>.5 && isfinite(base) && all(isfinite(diag(1:4))) && all(isfinite(sync(5:8)));
slew=c.residualRate*c.Ts;
if active
    mheValid=estimate(2)>.5 && all(isfinite(estimate(3:10)));
    if mheValid
        xi=estimate(3:6); m.theta=estimate(7:10);
    else
        xi=[diag(1);diag(2);sync(6);sync(7)];
    end
    normalized=(m.theta(:)-c.thetaCenter(:))./c.thetaScale(:);
    if m.hasFilter
        m.filter=m.filter+c.thetaBeta*(normalized-m.filter);
    else
        m.filter=normalized; m.hasFilter=true;
    end
    preview=reference_preview(c.path,diag(3),max(sync(5),.1),c.Np,c.refCfg); k=preview.kappa(:);
    obs=[xi(:)./c.stateScale(:);m.filter;m.history/c.uMax;sync(8)/c.angleMax;deltaDot/c.rateMax; ...
        base/c.uMax;sync(5)/2;5.2*k([1 6 13])];
    a=actorForward(c.actor,obs); aUsed=a;
    if c.mode=="explore" && ~isempty(c.noise)
        aUsed=min(1,max(-1,a+c.noise(min(tick+1,numel(c.noise)))));
    end
    target=min(max(aUsed*c.residualMax,m.r-slew),m.r+slew);
    tr(ix.obs)=obs; tr([ix.a_actor ix.a_used ix.active ix.mheValid])=[a;aUsed;1;double(mheValid)];
else
    target=m.r-sign(m.r)*min(abs(m.r),slew);
end
lo=min(m.u-c.incMax,base); hi=max(m.u+c.incMax,base);
lo=max(lo,min(-c.uMax,base)); hi=min(hi,max(c.uMax,base));
r=min(max(target,lo-base),hi-base);
u=base+r;
near=any([abs(u)/c.uMax,abs(sync(8))/c.angleMax,abs(deltaDot)/c.rateMax]>=.95);
m.r=r; m.u=u; m.history=[u;m.history(1)];
tr([ix.r_target ix.r ix.base ix.command ix.near])=[target;r;base;u;double(near)];
end

function a=actorForward(W,x)
h=max(W.W1*x+W.b1,0); h=max(W.W2*h+W.b2,0); a=tanh(W.W3*h+W.b3);
end
