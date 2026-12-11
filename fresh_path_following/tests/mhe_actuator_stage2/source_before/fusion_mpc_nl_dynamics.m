function dx = fusion_mpc_nl_dynamics(x, u, kappa, theta, vx, nom, ccfg)
%FUSION_MPC_NL_DYNAMICS Paper five-state nominal prediction, independent implementation.
% x = [e_y; e_psi; vy; r; delta]. No Plant/Truth or steering-rate input.
% Vehicle equations: theta-affine linear tire forces with atan2 slip.
% Actuator: first-order lag with hard instantaneous rate and angle limits.

if numel(x) ~= 5
    error('PFCS:PaperPrediction:StateSize', 'Expected five prediction states.');
end
vxm = max(vx, ccfg.vxFloor);
ey = x(1); epsi = x(2); vy = x(3); r = x(4); delta = x(5);
vcp = vy + nom.lc*r;
sdot = (vxm*cos(epsi) - vcp*sin(epsi)) / ...
    max(1-kappa*ey, ccfg.frenetDenominatorFloor);
af = atan2(vy+nom.lf*r, vxm);
ar = atan2(vy-nom.lr*r, vxm)-delta;
cd = cos(delta);
dx = zeros(5,1);
dx(1) = vxm*sin(epsi)+vcp*cos(epsi);
dx(2) = r-kappa*sdot;
dx(3) = theta(1)*af+theta(2)*ar*cd-vxm*r;
dx(4) = theta(3)*af-theta(4)*ar*cd;
dx(5) = min(max((u-delta)/ccfg.actuatorTau, ...
    -ccfg.rateMax), ccfg.rateMax);
if (delta >= ccfg.deltaSoftMax && dx(5) > 0) || ...
        (delta <= -ccfg.deltaSoftMax && dx(5) < 0)
    dx(5) = 0;
end
end



