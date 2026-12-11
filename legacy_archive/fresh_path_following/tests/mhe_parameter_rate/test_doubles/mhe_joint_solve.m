function out=mhe_joint_solve(Y,~,prior,cfg,seed)
% Test-only deterministic solver double; never calls an optimizer or Plant.
global MHE_RATE_TEST_CAPTURE
k=numel(MHE_RATE_TEST_CAPTURE.calls)+1;
MHE_RATE_TEST_CAPTURE.calls{k}=struct('cfg',cfg,'prior',prior,'seed',seed);
N=size(Y,2)-1;
out.usable=MHE_RATE_TEST_CAPTURE.usable(k);
out.rho=cfg.runtime.parameterUpper;
out.theta=cfg.theta0+abs(cfg.theta0).*out.rho;
out.X=Y; out.x=Y(:,end); out.w=zeros(2,N);
out.exitflag=1; out.solveTimeMs=0; out.cost=0; out.costParts=zeros(3,1);
out.optimality=0; out.iterations=0; out.functionCount=0;
out.violation=double(~out.usable);
end
