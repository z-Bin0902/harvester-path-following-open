function out=full_history_solve(p,seed,mode,varargin)
% Isolated full-history objective ablation. Production evaluation is reused.
if ischar(p) || isstring(p)
    assert(string(p)=="evaluate" && numel(varargin)==1);
    out=evaluateDiagnostic(seed,mode,string(varargin{1}));return
end
mode=string(mode);validate(p,mode);
N=size(p.Y,2)-1;cfg=p.cfg;[lb,ub]=bounds(p,mode);
assert(iscolumn(seed) && numel(seed)==numel(lb) && all(isfinite(seed)));
seed=min(max(seed,lb),ub);cachedZ=[];cached=[];
options=optimoptions('fmincon','Algorithm','sqp','Display','off', ...
    'SpecifyObjectiveGradient',true,'SpecifyConstraintGradient',true, ...
    'MaxIterations',cfg.maxIterations,'MaxFunctionEvaluations',2000, ...
    'OptimalityTolerance',cfg.optimalityTolerance,'ConstraintTolerance',cfg.constraintTolerance, ...
    'StepTolerance',cfg.stepTolerance);
start=tic;[z,~,exitflag,solver]=fmincon(@objective,seed,[],[],[],[],lb,ub,@constraints,options);
out=getEvaluation(z);out.z=z;out.rho=z(5:8);out.w=reshape(z(9:end),2,N);out.x=out.X(:,end);
out.exitflag=exitflag;out.iterations=solver.iterations;out.functionCount=solver.funcCount;
out.optimality=solver.firstorderopt;out.solverMessage=solver.message;out.solveTimeMs=1000*toc(start);
out.violation=max([0;lb-z;z-ub;out.c]);
out.usable=all(isfinite([z;out.X(:);out.cost])) && out.violation<=cfg.runtime.constraintTolerance;
out.converged=out.usable && exitflag>0;
out.firstOrderToleranceMet=out.optimality<=cfg.optimalityTolerance;
    function ev=getEvaluation(zv)
        if isempty(cachedZ) || ~isequal(zv,cachedZ)
            cached=evaluateDiagnostic(p,zv,mode);cachedZ=zv;
        end
        ev=cached;
    end
    function [f,g]=objective(zv)
        ev=getEvaluation(zv);f=ev.cost;if nargout>1,g=ev.gradient;end
    end
    function [c,ceq,gc,gceq]=constraints(zv)
        ev=getEvaluation(zv);c=ev.c;ceq=[];
        if nargout>2,gc=ev.constraintGradient;gceq=[];end
    end
end
function out=evaluateDiagnostic(p,z,mode)
validate(p,mode);out=mhe_joint_solve('evaluate',p,z);
N=size(p.Y,2)-1;assert(numel(out.residual)==8+4*(N+1)+2*N);
if ismember(mode,["basic","process_only"])
    out.residual=out.residual(9:end);out.jacobian=out.jacobian(9:end,:);
    out.costParts(1)=0;out.cost=sum(out.costParts);
    out.gradient=2*(out.jacobian'*out.residual);nArrival=0;
else,nArrival=8;
end
out.measurementRows=nArrival+(1:4*(N+1));out.processRows=nArrival+4*(N+1)+(1:2*N);
out.mode=char(mode);[out.lower,out.upper]=bounds(p,mode);
end
function [lb,ub]=bounds(p,mode)
N=size(p.Y,2)-1;cfg=p.cfg;
lb=[cfg.stateLower;cfg.runtime.parameterLower;repmat(-cfg.processBound,N,1)];
ub=[cfg.stateUpper;cfg.runtime.parameterUpper;repmat(cfg.processBound,N,1)];
if ismember(mode,["basic","prior_only"]),lb(9:end)=0;ub(9:end)=0;end
end
function validate(p,mode)
assert(ismember(mode,["basic","prior_only","process_only","full"]));
N=size(p.Y,2)-1;assert(N>=1 && N<=p.cfg.Ne && size(p.Y,1)==4 && isequal(size(p.U),[3,N]));
assert(string(p.cfg.inputReconstruction)=="zoh");
end
