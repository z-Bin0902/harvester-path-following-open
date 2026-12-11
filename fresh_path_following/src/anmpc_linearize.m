function [A, B, w] = anmpc_linearize(xOp, uOp, kappa, theta, vx, ...
    nom, ccfg)
%ANMPC_LINEARIZE Affine model about an operating point (G08).
%
% Central finite differences of anmpc_nl_dynamics give
%   xdot ~= A x + B u + w,  w = f(xOp,uOp) - A xOp - B uOp,
% exact to O(h^2) at the operating point. LTV mode passes xOp = 0, uOp = 0
% (linearization about the reference trajectory); the RTI nonlinear mode
% passes the rolled-out trajectory point. The model is affine in theta by
% construction (theta enters f linearly at fixed operating point), which
% CV3 verifies numerically because G10 reuses this property.

h = 1e-6;
n = 5;
A = zeros(n, n);
for j = 1:n
    e = zeros(n, 1);
    e(j) = h;
    fp = anmpc_nl_dynamics(xOp + e, uOp, kappa, theta, vx, nom, ccfg);
    fm = anmpc_nl_dynamics(xOp - e, uOp, kappa, theta, vx, nom, ccfg);
    A(:, j) = (fp - fm) / (2 * h);
end
fp = anmpc_nl_dynamics(xOp, uOp + h, kappa, theta, vx, nom, ccfg);
fm = anmpc_nl_dynamics(xOp, uOp - h, kappa, theta, vx, nom, ccfg);
B = (fp - fm) / (2 * h);

f0 = anmpc_nl_dynamics(xOp, uOp, kappa, theta, vx, nom, ccfg);
w = f0 - A * xOp - B * uOp;
end



