function [projected,info]=mhe_joint_project_prior(meanValue,P,lower,upper)
%MHE_JOINT_PROJECT_PRIOR Mahalanobis projection of a joint Gaussian mean.
% Exhaustive active sets solve the four-parameter strictly convex box QP.
% State changes follow the original covariance coupling; covariance is not
% collapsed at a bound. This is not an exact truncated Gaussian posterior.
rho=meanValue(5:8); projected=meanValue;
info=struct('active',false,'distance_squared',0,'active_set',zeros(4,1));
if all(rho>=lower & rho<=upper),return;end
R=(P(5:8,5:8)+P(5:8,5:8)')/2; chol(R);
best=inf; bestRho=[]; bestStatus=[];
for code=1:80
    status=mod(floor(code./(3.^(0:3))),3).';
    active=find(status~=0); target=lower(active);
    high=status(active)==2; target(high)=upper(active(high));
    delta=R(:,active)*(R(active,active)\(target-rho(active)));
    candidate=rho+delta; candidate(active)=target;
    if any(candidate<lower-1e-12 | candidate>upper+1e-12),continue;end
    value=delta'*(R\delta);
    if value<best, best=value;bestRho=candidate;bestStatus=status;end
end
assert(~isempty(bestRho),'PFCS:JointMHE:PriorProjection','No finite feasible prior projection.');
bestRho=min(max(bestRho,lower),upper); delta=bestRho-rho;
projected(1:4)=meanValue(1:4)+P(1:4,5:8)*(R\delta);
projected(5:8)=bestRho;
info.active=true;info.distance_squared=delta'*(R\delta);info.active_set=bestStatus;
end
