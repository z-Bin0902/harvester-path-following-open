function xNext = fusion_mpc_prediction_step(x, u, kappa, theta, vx, nom, ccfg)
%FUSION_MPC_PREDICTION_STEP RK4 of the paper's saturated five-state model.
% Projection enforces the declared mechanical angle after each substep;
% instantaneous rate saturation is inside every RHS evaluation.
% Internal integration resolution only: the control tick and horizon do
% not change. Use current nominal/estimated coefficients, never Plant.
% Slip derivatives are bounded by 1/vx. The absolute row-sum bound
% below covers the vehicle (vy,r) block without relying on cancellation.
% Keep h*rateBound <= 1 and h <= 0.01 s; rtiSubsteps remains a minimum
% and permits independent finer-step convergence checks.
vxm = max(vx,ccfg.vxFloor);
a = abs(theta(:));
rateBound = max([(a(1)+a(2)+nom.lf*a(1)+nom.lr*a(2))/vxm+vxm, ...
    (a(3)+a(4)+nom.lf*a(3)+nom.lr*a(4))/vxm, 1/ccfg.actuatorTau]);
nSubsteps = max([ccfg.rtiSubsteps,ceil(ccfg.Ts/0.01),ceil(ccfg.Ts*rateBound)]);
xNext = x(:);
h = ccfg.Ts/nSubsteps;
for j = 1:nSubsteps
    k1 = fusion_mpc_nl_dynamics(xNext,u,kappa,theta,vx,nom,ccfg);
    k2 = fusion_mpc_nl_dynamics(xNext+h*k1/2,u,kappa,theta,vx,nom,ccfg);
    k3 = fusion_mpc_nl_dynamics(xNext+h*k2/2,u,kappa,theta,vx,nom,ccfg);
    k4 = fusion_mpc_nl_dynamics(xNext+h*k3,u,kappa,theta,vx,nom,ccfg);
    xNext = xNext+h*(k1+2*k2+2*k3+k4)/6;
    xNext(5) = min(max(xNext(5),-ccfg.deltaSoftMax),ccfg.deltaSoftMax);
end
end
