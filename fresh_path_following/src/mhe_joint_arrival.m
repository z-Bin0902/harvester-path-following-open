function prior = mhe_joint_arrival(action, cfg, prior, leavingY, leavingU)
%MHE_JOINT_ARRIVAL Joint Gaussian marginalization of ONLY leaving data.
% Coordinates are q=[xi;rho], theta=theta0+abs(theta0).*rho. Full covariance
% retains state/parameter coupling. No retained-window posterior is reused.
if string(action)=="init"
    prior.mean=zeros(8,1);
    prior.covariance=diag(cfg.initialStd.^2);
    prior.measurementsAbsorbed=0;
    return
end
if string(action)~="shift"
    error('PFCS:JointMHE:ArrivalAction','Unknown arrival action.');
end
H=[eye(4),zeros(4)]; R=diag(cfg.measurementStd.^2);
P=prior.covariance; m=prior.mean;
e=leavingY-H*m; e(2)=atan2(sin(e(2)),cos(e(2)));
K=(P*H')/(H*P*H'+R);
mp=m+K*e;
Pp=(eye(8)-K*H)*P*(eye(8)-K*H)'+K*R*K';
if isfield(cfg,'arrivalConstraint') && string(cfg.arrivalConstraint)=="box_mean_projection"
    % Constrain the coupled Gaussian mode before propagating dynamics.
    % Retain Pp: this is a mean-consistency repair, not a truncated-posterior
    % covariance or a claim that parameter uncertainty has disappeared.
    mp=mhe_joint_project_prior(mp,Pp,cfg.runtime.parameterLower,cfg.runtime.parameterUpper);
end
[xp,J]=mhe_joint_model(mp(1:4),mp(5:8),zeros(2,1),leavingU,cfg);
F=[J(:,1:8);zeros(4),eye(4)]; G=[J(:,9:10);zeros(4,2)];
Pnew=F*Pp*F'+G*diag(cfg.processStd.^2)*G';
prior.mean=[xp;mp(5:8)];
prior.covariance=(Pnew+Pnew')/2;
prior.measurementsAbsorbed=prior.measurementsAbsorbed+1;
end
