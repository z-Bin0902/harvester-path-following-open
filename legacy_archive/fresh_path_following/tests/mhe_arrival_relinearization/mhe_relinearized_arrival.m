function [next,d]=mhe_relinearized_arrival(cfg,prior,y,u,anchor)
% Offline candidate: relinearize ONLY the leaving transition at the last MHE
% trajectory. Retain original arrival/measurement/process quadratics.
% anchor fields x,rho,w come from the previous usable window's first interval.
% No full-window posterior is recycled, and no retained measurement is added.
assert(isequal(size(y),[4,1]) && all(isfinite(y)));
assert(all(isfield(anchor,{'x','rho','w'})));
zbar=[anchor.x;anchor.rho;anchor.w];
assert(isequal(size(zbar),[10,1]) && all(isfinite(zbar)));
H=[eye(4),zeros(4)];R=diag(cfg.measurementStd.^2);
P=prior.covariance;m=prior.mean;chol(P);
e=y-H*m;e(2)=atan2(sin(e(2)),cos(e(2)));
K=(P*H')/(H*P*H'+R);
mp=m+K*e;
Pp=(eye(8)-K*H)*P*(eye(8)-K*H)'+K*R*K';
projected=false;
if isfield(cfg,'arrivalConstraint') && string(cfg.arrivalConstraint)=="box_mean_projection"
    [mp,di]=mhe_joint_project_prior(mp,Pp,cfg.runtime.parameterLower,cfg.runtime.parameterUpper);
    projected=di.active;
end
[fbar,J]=mhe_joint_model(anchor.x,anchor.rho,anchor.w,u,cfg);
F=[J(:,1:8);zeros(4),eye(4)];G=[J(:,9:10);zeros(4,2)];
% Affine correction is essential: the anchor is a linearization point,
% not a replacement for the historical prior mean or its process mean zero.
xp=fbar+J(:,1:8)*(mp-zbar(1:8))-J(:,9:10)*anchor.w;
Pnew=F*Pp*F'+G*diag(cfg.processStd.^2)*G';
next=prior;next.mean=[xp;mp(5:8)];next.covariance=(Pnew+Pnew')/2;
next.measurementsAbsorbed=prior.measurementsAbsorbed+1;
chol(next.covariance);
assert(all(isfinite([next.mean;next.covariance(:)])));
assert(all(next.mean(5:8)>=cfg.runtime.parameterLower-1e-12 & next.mean(5:8)<=cfg.runtime.parameterUpper+1e-12));
d=struct('anchor',anchor,'posterior_mean',mp,'posterior_covariance',Pp, ...
    'F',F,'G',G,'fbar',fbar,'J',J,'box_projection_active',projected, ...
    'measurement_factors_absorbed',1,'retained_measurements_absorbed',0, ...
    'affine_correction',J(:,1:8)*(mp-zbar(1:8))-J(:,9:10)*anchor.w);
end
