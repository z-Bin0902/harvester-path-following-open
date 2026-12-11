function out = mhe_ablation_solve(problem, seed, mode, varargin)
%MHE_ABLATION_SOLVE Offline parameter-prior/process-residual diagnostics.
% out = mhe_ablation_solve(problem,seed,mode) optimizes one approved ablation.
% out = mhe_ablation_solve('evaluate',problem,z,mode) never calls fmincon.
% problem contains Y, U, prior and cfg, as used by mhe_joint_solve.
% Modes: baseline, no_process, no_parameter_prior, neither.
% The baseline is evaluation-only: its completed results must be reused.
% Production dynamics, state constraints, scaling and derivatives are reused.

if ischar(problem) || isstring(problem)
    if ~isscalar(string(problem)) || string(problem) ~= "evaluate" || numel(varargin) ~= 1
        error('PFCS:MHEAblation:Action','Only the evaluate action is supported.');
    end
    p=seed; z=mode; diagnosticMode=validateMode(varargin{1});
    validateProblem(p);
    [lb,ub]=bounds(p,diagnosticMode);
    validateSeed(z,lb);
    out=evaluateDiagnostic(p,z,diagnosticMode);
    out=solutionFields(out,p,z,diagnosticMode,lb,ub);
    out.exitflag=NaN; out.iterations=0; out.optimality=NaN;
    out.functionCount=0; out.solveTimeMs=0; out.optimizationPerformed=false;
    return
end
if nargin ~= 3
    error('PFCS:MHEAblation:Arguments','Expected problem, seed and mode.');
end
mode=validateMode(mode);
if mode == "baseline"
    error('PFCS:MHEAblation:BaselineReuse','Baseline optimization is forbidden; reuse sealed results.');
end
validateProblem(problem);
Y=problem.Y; cfg=problem.cfg; N=size(Y,2)-1;
[lb,ub]=bounds(problem,mode);
if isempty(seed)
    seed=[min(max(Y(:,1),cfg.stateLower),cfg.stateUpper);zeros(4+2*N,1)];
end
validateSeed(seed,lb);
seed=min(max(seed,lb),ub);
cachedZ=[]; cached=[];
options=optimoptions('fmincon','Algorithm','sqp','Display','off', ...
    'SpecifyObjectiveGradient',true,'SpecifyConstraintGradient',true, ...
    'MaxIterations',cfg.maxIterations,'MaxFunctionEvaluations',2000, ...
    'OptimalityTolerance',cfg.optimalityTolerance, ...
    'ConstraintTolerance',cfg.constraintTolerance, ...
    'StepTolerance',cfg.stepTolerance);
clockStart=tic;
[z,~,exitflag,solver]=fmincon(@objective,seed,[],[],[],[],lb,ub,@constraints,options);
out=getEvaluation(z);
out=solutionFields(out,problem,z,mode,lb,ub);
out.exitflag=exitflag; out.iterations=solver.iterations;
out.optimality=solver.firstorderopt; out.functionCount=solver.funcCount;
out.solveTimeMs=1000*toc(clockStart); out.optimizationPerformed=true;

    function ev=getEvaluation(zv)
        if isempty(cachedZ) || ~isequal(zv,cachedZ)
            cached=evaluateDiagnostic(problem,zv,mode); cachedZ=zv;
        end
        ev=cached;
    end
    function [f,g]=objective(zv)
        ev=getEvaluation(zv); f=ev.cost;
        if nargout>1, g=ev.gradient; end
    end
    function [c,ceq,gc,gceq]=constraints(zv)
        ev=getEvaluation(zv); c=ev.c; ceq=[];
        if nargout>2, gc=ev.constraintGradient; gceq=[]; end
    end
end

function out=evaluateDiagnostic(p,z,mode)
% This production action evaluates dynamics/constraints but never optimizes.
out=mhe_joint_solve('evaluate',p,z,[],[]);
N=size(p.Y,2)-1; nz=numel(z); nMeasurement=4*(N+1);
if numel(out.residual) ~= 8+nMeasurement+2*N
    error('PFCS:MHEAblation:Schema','Production residual layout has changed.');
end
if mode == "no_parameter_prior" || mode == "neither"
    % Profiling a joint Gaussian over its parameter component leaves the
    % state marginal covariance Pxx, not the conditional state covariance.
    Lx=chol(p.prior.covariance(1:4,1:4),'lower');
    ra=Lx\(z(1:4)-p.prior.mean(1:4));
    Ja=[Lx\eye(4),zeros(4,nz-4)];
    rm=out.residual(9:8+nMeasurement);
    rw=out.residual(9+nMeasurement:end);
    Jm=out.jacobian(9:8+nMeasurement,:);
    Jw=out.jacobian(9+nMeasurement:end,:);
    out.residual=[ra;rm;rw]; out.jacobian=[Ja;Jm;Jw];
    out.costParts=[ra'*ra;rm'*rm;rw'*rw];
    out.cost=sum(out.costParts);
    out.gradient=2*(Ja'*ra+Jm'*rm+Jw'*rw);
    nArrival=4;
else
    nArrival=8;
end
out.arrivalRows=1:nArrival;
out.measurementRows=nArrival+(1:nMeasurement);
out.processRows=nArrival+nMeasurement+(1:2*N);
out.arrivalRowCount=nArrival; out.measurementRowCount=nMeasurement;
end

function out=solutionFields(out,p,z,mode,lb,ub)
N=size(p.Y,2)-1;
out.z=z; out.rho=z(5:8);
out.theta=p.cfg.theta0+abs(p.cfg.theta0).*out.rho;
out.x=out.X(:,end); out.w=reshape(z(9:end),2,N);
out.mode=mode;
out.violation=max([0;lb-z;z-ub;out.c]);
out.usable=all(isfinite([z;out.X(:);out.cost])) && ...
    out.violation<=p.cfg.runtime.constraintTolerance;
end

function [lb,ub]=bounds(p,mode)
cfg=p.cfg; N=size(p.Y,2)-1;
lb=[cfg.stateLower;cfg.runtime.parameterLower;repmat(-cfg.processBound,N,1)];
ub=[cfg.stateUpper;cfg.runtime.parameterUpper;repmat(cfg.processBound,N,1)];
if mode == "no_process" || mode == "neither"
    lb(9:end)=0; ub(9:end)=0;
end
end

function mode=validateMode(mode)
mode=string(mode);
if ~isscalar(mode) || ~ismember(mode,["baseline","no_process","no_parameter_prior","neither"])
    error('PFCS:MHEAblation:Mode','Unknown ablation mode.');
end
end

function validateProblem(p)
if ~isstruct(p) || ~isscalar(p) || ~all(isfield(p,{'Y','U','prior','cfg'}))
    error('PFCS:MHEAblation:Problem','Problem must contain Y, U, prior and cfg.');
end
N=size(p.Y,2)-1; cfg=p.cfg;
linearInput=isfield(cfg,'inputReconstruction') && string(cfg.inputReconstruction)=="linear_measured";
if size(p.Y,1)~=4 || N<1 || N>cfg.Ne || size(p.U,2)~=N+double(linearInput)
    error('PFCS:MHEAblation:Window','Invalid joint estimation window.');
end
end

function validateSeed(z,lb)
if ~isnumeric(z) || ~iscolumn(z) || numel(z)~=numel(lb) || any(~isfinite(z))
    error('PFCS:MHEAblation:Seed','Expected a finite column vector with the production z layout.');
end
end
