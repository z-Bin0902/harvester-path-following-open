function [next, J] = mhe_joint_model(x, rho, w, input, cfg)
%MHE_JOINT_MODEL RK4; a 3-vector holds the interval input constant.
% A 3-by-2 input linearly interpolates measured delta/vx between endpoints
% already available to MHE. Reference curvature is left-held unless the
% opt-in stage curvature below is supplied.
% J=d(next)/d([x;rho;w]). The process residual is an acceleration,
% constant on this interval; it is NOT sent to the MPC prediction model.
% Opt-in (2026-10-23): a struct input {du, kappaStage} supplies the known
% path curvature at every RK stage (mhe_joint_kappa_stage); du keeps the
% legacy delta/vx semantics. kappaStage does not depend on decision
% variables, so the Jacobian expressions below are unchanged.
next = x(:);
stageKappa=isstruct(input);
if stageKappa
    kappaStage=input.kappaStage; input=input.du;
end

% Legacy vector inputs remain identical at all forty RK stages.
d=input(1); v=max(input(2),cfg.vxFloor); k=input(3);
linearInput=size(input,2)==2;
integrationSteps=cfg.substeps;
% Endpoint reconstruction needs the verified finer RK4 grid. Legacy ZOH
% keeps its original arithmetic; no estimator/controller weight changes.
if linearInput, integrationSteps=2*cfg.substeps; end
if stageKappa
    integrationSteps=size(kappaStage,1);
    if integrationSteps~=2*cfg.substeps || size(kappaStage,2)~=4
        error('PFCS:JointMHE:KappaStage','kappaStage must be (2*substeps)-by-4.');
    end
end
h=cfg.Tsync/integrationSteps;
if linearInput
    startInput=input(:,1); changeInput=input(:,2)-startInput;
    stageTime=[0,.5,.5,1];
end
lf=cfg.nom.lf; lr=cfg.nom.lr; lc=cfg.nom.lc;
scale=abs(cfg.theta0); th=cfg.theta0+scale.*rho;
cd=cos(d); floorDen=cfg.denominatorFloor;
if nargout<2
    % The line search dominates call count. Keep the identical RK4 stages
    % local, without a structure-valued RHS call at every stage.
    K=zeros(4,4);
    for j=1:integrationSteps
        for stage=1:4
            if linearInput
                fraction=(j-1+stageTime(stage))/integrationSteps;
                d=startInput(1)+fraction*changeInput(1);
                v=max(startInput(2)+fraction*changeInput(2),cfg.vxFloor); cd=cos(d);
            end
            if stageKappa, k=kappaStage(j,stage); end
            if stage==1
                q=next;
            elseif stage<4
                q=next+h*K(:,stage-1)/2;
            else
                q=next+h*K(:,3);
            end
            ey=q(1); e=q(2); vy=q(3); r=q(4);
            c=cos(e); s=sin(e); vc=vy+lc*r;
            den=max(1-k*ey,floorDen); num=v*c-vc*s;
            af=atan2(vy+lf*r,v); ar=atan2(vy-lr*r,v)-d;
            K(:,stage)=[v*s+vc*c; r-k*num/den; ...
                th(1)*af+th(2)*ar*cd-v*r+w(1); ...
                th(3)*af-th(4)*ar*cd+w(2)];
        end
        next=next+h*(K(:,1)+2*K(:,2)+2*K(:,3)+K(:,4))/6;
    end
    return
end
J = [eye(4),zeros(4,6)];
K=zeros(4,4); SK=zeros(4,10,4);
A=zeros(4); B=zeros(4); G=[zeros(4,8),[zeros(2);eye(2)]];
for j = 1:integrationSteps
    for stage=1:4
        if linearInput
            fraction=(j-1+stageTime(stage))/integrationSteps;
            d=startInput(1)+fraction*changeInput(1);
            v=max(startInput(2)+fraction*changeInput(2),cfg.vxFloor); cd=cos(d);
        end
        if stageKappa, k=kappaStage(j,stage); end
        if stage==1
            q=next; Q=J;
        elseif stage<4
            q=next+h*K(:,stage-1)/2; Q=J+h*SK(:,:,stage-1)/2;
        else
            q=next+h*K(:,3); Q=J+h*SK(:,:,3);
        end
        ey=q(1); e=q(2); vy=q(3); r=q(4);
        c=cos(e); s=sin(e); vc=vy+lc*r;
        den=max(1-k*ey,floorDen); num=v*c-vc*s;
        af=atan2(vy+lf*r,v); ar=atan2(vy-lr*r,v)-d;
        K(:,stage)=[v*s+vc*c; r-k*num/den; ...
            th(1)*af+th(2)*ar*cd-v*r+w(1); ...
            th(3)*af-th(4)*ar*cd+w(2)];
        gf=v/(v*v+(vy+lf*r)^2); gr=v/(v*v+(vy-lr*r)^2);
        A(1,:)=[0,num,c,lc*c];
        denEy=-k*double(1-k*ey>floorDen);
        A(2,:)=[k*num*denEy/den^2,k*(v*s+vc*c)/den,k*s/den,1+k*lc*s/den];
        A(3,3:4)=[th(1)*gf+th(2)*gr*cd,th(1)*gf*lf-th(2)*gr*lr*cd-v];
        A(4,3:4)=[th(3)*gf-th(4)*gr*cd,th(3)*gf*lf+th(4)*gr*lr*cd];
        B(3,1:2)=[af,ar*cd]; B(4,3:4)=[af,-ar*cd];
        G(:,5:8)=B.*scale';
        SK(:,:,stage)=A*Q+G;
    end
    next=next+h*(K(:,1)+2*K(:,2)+2*K(:,3)+K(:,4))/6;
    J=J+h*(SK(:,:,1)+2*SK(:,:,2)+2*SK(:,:,3)+SK(:,:,4))/6;
end
end
