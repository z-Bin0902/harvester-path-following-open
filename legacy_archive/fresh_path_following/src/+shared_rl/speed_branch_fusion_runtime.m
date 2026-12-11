function varargout = speed_branch_fusion_runtime(op,c,varargin)
%FUSION_RUNTIME Existing independent fusion MPC; new shared-Actor arbitration.
switch string(op)
    case "init"
        assert(c.mpc.Ts==c.cfg.Ts && c.sensor.Tsync==c.cfg.Ts && ...
            c.mhe.Tsync==c.cfg.Ts && abs(c.mpc.uMax-c.cfg.command_max)<1e-12, ...
            'SharedRL:SampleTime','Fusion interfaces or command bounds differ.');
        m=struct('recovery_done',false,'shared',shared_rl.speed_branch_runtime("init",c),'ref',zeros(4,1), ...
            'last_delta',0,'has_delta',false,'theta',c.nom.modelGain(:),'has_theta',false, ...
            'mpc',struct('plan',zeros(c.mpc.Np,1),'lastU',0,'failCount',0,'z0',[],'fault',false));
        varargout={m};
    case "pack"
        m=varargin{1}; z=zeros(c.mpc.Nc+3,1); hasZ=~isempty(m.mpc.z0);
        if hasZ, z=m.mpc.z0; end
        varargout={[double(m.recovery_done);m.ref;m.last_delta;double(m.has_delta);m.theta;double(m.has_theta); ...
            m.mpc.plan;m.mpc.lastU;m.mpc.failCount;double(m.mpc.fault);double(hasZ);z; ...
            shared_rl.speed_branch_runtime("pack",c,m.shared)]};
    case "unpack"
        v=varargin{1}; p=0;
        m.recovery_done=take(1)>.5; m.ref=take(4); m.last_delta=take(1); m.has_delta=take(1)>.5;
        m.theta=take(4); m.has_theta=take(1)>.5;
        m.mpc.plan=take(c.mpc.Np); m.mpc.lastU=take(1); m.mpc.failCount=take(1);
        m.mpc.fault=take(1)>.5; hasZ=take(1)>.5; z=take(c.mpc.Nc+3);
        if hasZ, m.mpc.z0=z; else, m.mpc.z0=[]; end
        m.shared=shared_rl.speed_branch_runtime("unpack",c,v(p+1:end)); varargout={m};
    case "step"
        [varargout{1:4}]=step(c,varargin{:});
    otherwise
        error('SharedRL:FusionOperation','Unknown fusion runtime operation.');
end
    function a=take(n)
        a=v(p+(1:n)); p=p+n;
    end
end
function [m,u,diag,trace]=step(c,m,t,sync,estimate)
validateattributes(sync,{'double'},{'real','finite','vector','numel',12});
tick=round(t/c.cfg.Ts);
assert(abs(t-tick*c.cfg.Ts)<1e-9 && tick==m.shared.next_tick, ...
    'SharedRL:Tick','Fusion runtime requires one call per committed tick.');
assert(abs(m.mpc.lastU-m.shared.previous)<1e-12,'SharedRL:History','MPC and RL histories differ.');
input=struct('tick',tick,'sensor',sync,'mode',"FUSION",'mpc_command',m.mpc.lastU, ...
    'mpc_previous',m.mpc.lastU,'healthy',false,'force_mpc_only',c.force_mpc_only);
out=[]; mpcNext=m.mpc; measuredEy=inf; measuredHeading=inf;
if sync(1)>.5
    meas=struct('enable',true,'Xc',sync(2),'Yc',sync(3),'psi',sync(4), ...
        'vx',sync(5),'vy',sync(6),'r',sync(7),'deltaCal',sync(8),'VX',sync(9),'VY',sync(10));
    previous=sync(8); if m.has_delta, previous=m.last_delta; end
    fb0=fusion_mpc_preprocess(meas,previous,c.sensor,c.mpc); rs=[];
    if m.ref(1)>.5
        rs=struct('initialized',true,'sPrev',m.ref(2),'suspectCount',m.ref(3),'latchedInvalid',m.ref(4)>.5);
    end
    [ref,rs]=reference_error(c.path,[fb0.Xc,fb0.Yc,fb0.psi],fb0.vx,rs,c.reference);
    m.ref=[double(rs.initialized);rs.sPrev;rs.suspectCount;double(rs.latchedInvalid)];
    measuredEy=ref.ey;measuredHeading=ref.ePsi;
    if ref.refValid>.5
        measured=[ref.ey;ref.ePsi;fb0.vy+c.mhe.velocityLever*fb0.r;fb0.r];
        [xi,theta,m.theta,m.has_theta,mi]=fusion_mhe_feedback(estimate,measured,ref,fb0.vx, ...
            m.theta,m.has_theta,c.mhe,c.nom);
        preview=reference_preview(c.path,ref.sStar,fb0.vx,c.mpc.Np,c.reference);
        fb=struct('e_y',xi(1),'e_psi',xi(2),'vy',xi(3),'r',xi(4),'delta',fb0.delta, ...
            'deltaDot',fb0.deltaDot,'vx',fb0.vx,'kappaPrev',preview.kappa,'enable',true);
        [input.mpc_command,out,mpcNext]=fusion_mpc_core_step(fb,theta,m.mpc,c.nom,c.mpc);
        input.healthy=logical(mi.state_estimate_used && out.exitflag==1 && ~out.fault);
    end
    m.last_delta=sync(8); m.has_delta=true;
end
% Causal measured-error handback, latched until this episode ends.
if ~isempty(c.recovery_ticks)
 assert(c.purpose=="TRAIN");
 [active,m.recovery_done]=shared_rl.retention_handover(tick,c.recovery_ticks,m.recovery_done,measuredEy,measuredHeading,c.recovery_threshold);
 if active,input.mode="STANDALONE";end
end
[m.shared,o]=shared_rl.speed_branch_runtime("outputs",c,m.shared,input);
m.shared=shared_rl.speed_branch_runtime("commit",c,m.shared,tick);
u=o.command; mpcNext.lastU=u; m.mpc=mpcNext;
[diag,trace]=shared_rl.trace(o,c.cfg);
if ~isempty(out)
    diag(6:10)=[out.nlMode;out.exitflag;out.solveTime;out.failCount;double(out.fault)];
    diag(12)=out.cost;
end
end
