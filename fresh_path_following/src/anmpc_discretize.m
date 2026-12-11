function [Ad, Bd, wd] = anmpc_discretize(A, B, w, Ts)
%ANMPC_DISCRETIZE Exact ZOH discretization of an affine model (G08).
%
% xdot = A x + B u + w  --ZOH-->  x+ = Ad x + Bd u + wd
% via the augmented matrix exponential (input and affine term held over
% the tick, consistent with the configured ZOH command chain).

n = size(A, 1);
M = zeros(n + 2, n + 2);
M(1:n, 1:n) = A;
M(1:n, n + 1) = B;
M(1:n, n + 2) = w;
E = expm(M * Ts);
Ad = E(1:n, 1:n);
Bd = E(1:n, n + 1);
wd = E(1:n, n + 2);
end



