function out = mhe_joint_solve(Y, U, prior, cfg, seed)
%MHE_JOINT_SOLVE Joint constrained single-shooting MHE.
% Eliminating xi_{i+1}=F(xi_i,theta,w_i) is exact: xi0, all four theta,
% and each interval's independent two-dimensional w are optimized together.
% Public diagnostic action: mhe_joint_solve("evaluate",problem,z,[],[]).
if isstring(Y) || ischar(Y)
    out=evaluate(U.Y,U.U,U.prior,U.cfg,prior,true);
    return
end
N=size(Y,2)-1;
linearInput=isfield(cfg,'inputReconstruction') && string(cfg.inputReconstruction)=="linear_measured";
curvatureMode=mhe_joint_curvature_mode(cfg);
endpointInput=linearInput || curvatureMode;
if N<1 || N>cfg.Ne || size(U,2)~=N+double(endpointInput)
    error('PFCS:JointMHE:Window','Invalid joint estimation window.');
end
if curvatureMode
    % Stage curvature depends only on measured stations, never on decision
    % variables: evaluate the known path once per solve, not per iteration.
    cfg.kappaStageCache=cell(1,N);
    for i=1:N
        cfg.kappaStageCache{i}=mhe_joint_kappa_stage(U(4,i),U(4,i+1),cfg);
    end
end
if nargin<5 || isempty(seed)
    seed=[min(max(Y(:,1),cfg.stateLower),cfg.stateUpper);zeros(4+2*N,1)];
end
lb=[cfg.stateLower;cfg.runtime.parameterLower;repmat(-cfg.processBound,N,1)];
ub=[cfg.stateUpper;cfg.runtime.parameterUpper;repmat(cfg.processBound,N,1)];
seed=min(max(seed,lb),ub);
cachedZ=[]; cached=[]; cachedFull=false;
options=optimoptions('fmincon','Algorithm','sqp','Display','off', ...
    'SpecifyObjectiveGradient',true,'SpecifyConstraintGradient',true, ...
    'MaxIterations',cfg.maxIterations,'MaxFunctionEvaluations',2000, ...
    'OptimalityTolerance',cfg.optimalityTolerance, ...
    'ConstraintTolerance',cfg.constraintTolerance, ...
    'StepTolerance',cfg.stepTolerance);
clockStart=tic;
[z,~,exitflag,solver]=fmincon(@objective,seed,[],[],[],[],lb,ub,@constraints,options);
ev=getEvaluation(z,true);
out=ev; out.z=z; out.rho=z(5:8);
out.theta=cfg.theta0+abs(cfg.theta0).*out.rho;
out.x=ev.X(:,end); out.w=reshape(z(9:end),2,N);
out.exitflag=exitflag; out.iterations=solver.iterations;
out.optimality=solver.firstorderopt; out.functionCount=solver.funcCount;
out.solveTimeMs=1000*toc(clockStart);
out.violation=max([0;lb-z;z-ub;ev.c]);
out.usable=all(isfinite([z;ev.X(:);ev.cost])) && ...
    out.violation<=cfg.runtime.constraintTolerance;
% exitflag, cost improvement, PE and wall time are diagnostics, not gates.
    function ev=getEvaluation(zv,needGradient)
        if isempty(cachedZ) || ~isequal(zv,cachedZ) || (needGradient && ~cachedFull)
            cached=evaluate(Y,U,prior,cfg,zv,needGradient); cachedZ=zv;
            cachedFull=needGradient;
        end
        ev=cached;
    end
    function [f,g]=objective(zv)
        ev=getEvaluation(zv,nargout>1); f=ev.cost;
        if nargout>1, g=ev.gradient; end
    end
    function [c,ceq,gc,gceq]=constraints(zv)
        ev=getEvaluation(zv,nargout>2); c=ev.c; ceq=[];
        if nargout>2, gc=ev.constraintGradient; gceq=[]; end
    end
end

function out=evaluate(Y,U,prior,cfg,z,needGradient)
arrivalPenaltyMode="joint";
if isfield(cfg,'arrivalPenaltyMode')
    arrivalPenaltyMode=string(cfg.arrivalPenaltyMode);
end
if ~isscalar(arrivalPenaltyMode) || ismissing(arrivalPenaltyMode) || ...
        ~any(arrivalPenaltyMode==["joint","state_marginal"])
    error('PFCS:JointMHE:ArrivalPenaltyMode', ...
        'arrivalPenaltyMode must be joint or state_marginal.');
end
N=size(Y,2)-1; nz=numel(z);
X=zeros(4,N+1); X(:,1)=z(1:4);
if needGradient
    D=zeros(4,nz,N+1); D(:,1:4,1)=eye(4);
end
for i=1:N
    intervalInput=mhe_joint_interval_input(U,i,cfg);
    if needGradient
        [X(:,i+1),J]=mhe_joint_model(X(:,i),z(5:8),z(7+2*i:8+2*i),intervalInput,cfg);
        Di=J(:,1:4)*D(:,:,i); Di(:,5:8)=Di(:,5:8)+J(:,5:8);
        Di(:,7+2*i:8+2*i)=Di(:,7+2*i:8+2*i)+J(:,9:10);
        D(:,:,i+1)=Di;
    else
        X(:,i+1)=mhe_joint_model(X(:,i),z(5:8),z(7+2*i:8+2*i),intervalInput,cfg);
    end
end
if arrivalPenaltyMode=="state_marginal"
    L=chol(prior.covariance(1:4,1:4),'lower');
    ra=[L\(z(1:4)-prior.mean(1:4));zeros(4,1)];
else
    L=chol(prior.covariance,'lower');
    ra=L\(z(1:8)-prior.mean);
end
res=X-Y; res(2,:)=atan2(sin(res(2,:)),cos(res(2,:)));
rm=res./cfg.measurementStd;
rw=z(9:end)./repmat(cfg.processStd,N,1);
out.costParts=[ra'*ra;sum(rm(:).^2);rw'*rw];
out.cost=sum(out.costParts);
out.X=X; out.c=[reshape(X-cfg.stateUpper,[],1);reshape(cfg.stateLower-X,[],1)];
if ~needGradient, return; end
if arrivalPenaltyMode=="state_marginal"
    Ja=zeros(8,nz); Ja(1:4,1:4)=L\eye(4);
else
    Ja=[L\eye(8),zeros(8,nz-8)];
end
Jm=reshape(permute(D./cfg.measurementStd,[1,3,2]),[],nz);
Jw=[zeros(2*N,8),diag(1./repmat(cfg.processStd,N,1))];
out.gradient=2*(Ja'*ra+Jm'*rm(:)+Jw'*rw);
out.residual=[ra;rm(:);rw]; out.jacobian=[Ja;Jm;Jw];
Ds=reshape(permute(D,[1,3,2]),[],nz);
out.constraintGradient=[Ds;-Ds]';
end
