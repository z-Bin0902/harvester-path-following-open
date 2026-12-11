function [applied,next,trace]=fusion13_step(sensor,estimate,mpc,diag,previous,h,cfg,path,reference)
% Compute both candidates on this vehicle's measurements and last applied command.
policy=cfg.policy; mode=cfg.mode;
refState=[];
if h(1)>.5
    refState=struct('initialized',true,'sPrev',h(2),'suspectCount',h(3),'latchedInvalid',h(4)>.5);
end
[obs,ref,refState,enabled]=dense_runtime_observation(sensor,path,refState,reference, ...
    policy.cfg,previous,h(5),h(6)>.5);
next=h;
if ~isempty(refState)
    next(1:4)=[refState.initialized;refState.sPrev;refState.suspectCount;refState.latchedInvalid];
end
next(5:6)=[sensor(8);enabled];
action=0;
if enabled && ref.refValid>.5
    action=double(extractdata(predict(policy.actor,dlarray(single(obs),'CB'))));
end
rlValid=isfinite(action) && enabled && ref.refValid>.5;
if isfinite(action)
    [rl,action]=rl_td3_preview_action(action,previous,policy.cfg);
else
    rl=previous;
end
uMax=policy.cfg.action_upper_rad; step=policy.cfg.action_step_rad;
lo=max(-uMax,previous-step); hi=min(uMax,previous+step);
mpcFinite=isfinite(mpc);
if mpcFinite
    bounded=min(hi,max(lo,mpc));
    if abs(mpc-bounded)<=1e-12, bounded=mpc; end
else
    bounded=min(hi,max(lo,0));
end
validReference=enabled && ref.refValid>.5 && diag(5)>.5;
mheValid=estimate(2)>.5 && estimate(14)>.5;
mpcHealthy=mpcFinite && diag(7)==1 && diag(10)<.5 && diag(30)==0;
healthy=validReference && mheValid && mpcHealthy && rlValid;
speed=min(1,max(0,(sensor(5)-cfg.speed_low)/(cfg.speed_high-cfg.speed_low)));
curvatures=[obs(7);obs(10:22)];
peak=max(abs(curvatures));
curve=0;
if peak>1e-12
    curve=max(0,min(sign(curvatures(1))*curvatures)/peak);
end
rmsValue=NaN; windowCount=0;
switch mode
    case "preview"
        target=cfg.cap*speed*curve;
        used=min(target,h(7)+cfg.cap/cfg.preview_samples)*double(healthy);
        next(7)=used;
    case "half"
        target=cfg.constant_fraction; used=target*double(healthy);
    case "error"
        target=h(7); used=target*double(healthy);
        if healthy
            count=round(h(8)); errors=[h(9:11),h(12:14)];
            memory=struct('alpha',h(7),'errors',errors(1:count,:));
            [memory,detail]=fusion_trust_step([ref.ey;ref.ePsi],memory,cfg.trust);
            windowCount=detail.window_count; rmsValue=detail.weighted_rms;
            next(7:14)=0; next(7:8)=[memory.alpha;windowCount];
            next(9:8+windowCount)=memory.errors(:,1); next(12:11+windowCount)=memory.errors(:,2);
        else
            next(7:14)=0;
        end
    case "zero"
        target=0; used=0;
    case "one"
        target=1; used=1;
    otherwise
        error('PFCS:Fusion13:Mode','Unknown allocation rule %s.',mode);
end
if mode=="zero"
    applied=mpc; % Dedicated reproduction of the independent MHE-MPC, including exceptions.
elseif mode=="one"
    applied=rl;  % Dedicated reproduction of independent PPO, including its hold on invalid reference.
elseif ~validReference
    applied=min(hi,max(lo,0)); used=0;
else
    limits=struct('alpha_max',1,'command_max_rad',uMax,'command_increment_max_rad',step);
    mix=fusion_command_mix(bounded,rl,previous,used,limits);
    applied=mix.command_rad; used=mix.alpha_used;
end
trace=[previous;mpc;bounded;rl;applied;target;used;speed;curve;healthy;rlValid;action; ...
    bounded-mpc;validReference;mheValid;mpcHealthy;rmsValue;windowCount;obs];
end
