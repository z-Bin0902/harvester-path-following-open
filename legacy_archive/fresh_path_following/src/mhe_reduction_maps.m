function maps = mhe_reduction_maps()
%MHE_REDUCTION_MAPS Nested parameter models M4 -> M2 -> M1 -> M0 (G09-A).
%
% Fixed in advance so the model dimension cannot be chosen after seeing
% which one looks best. Each map is expressed in the NORMALIZED coordinate
% rho = D^-1 (theta - theta0), D = diag(|theta0|), where every map is
% LINEAR -- so each reduced model keeps the theta-affine prediction that
% G10 depends on.
%
%   M4  four independent effective coefficients, rho free in R^4
%   M2  per-axle scales: theta = [sf*t10, sr*t20, sf*t30, sr*t40].
%       With sigma_f = 1 - sf and sigma_r = 1 - sr (theta0 < 0 flips the
%       sign of the normalized deviation), rho = T2 * [sigma_f; sigma_r].
%   M1  one common stiffness scale: rho = T1 * sigma
%   M0  theta frozen at theta0, state-only MHE
%
% Reduced-model information follows I_k = T_k' * I_4 * T_k and sensitivity
% S_k = S_4 * T_k, which is exactly the IV1c consistency check: the
% 2-parameter physical model can never exceed rank 2, while M4 itself is
% free to reach rank 4 whenever the front and rear slip sequences are not
% collinear. Rank 2 is a property of the reduced MODEL, not a consequence of
% the load being held fixed.

maps.M4.name = "M4";
maps.M4.dimension = 4;
maps.M4.T = eye(4);
maps.M4.description = "four independent effective coefficients";

maps.M2.name = "M2";
maps.M2.dimension = 2;
maps.M2.T = [1 0; 0 1; 1 0; 0 1];
maps.M2.description = "per-axle stiffness scales (sigma_f, sigma_r)";

maps.M1.name = "M1";
maps.M1.dimension = 1;
maps.M1.T = ones(4, 1);
maps.M1.description = "single common stiffness scale";

maps.M0.name = "M0";
maps.M0.dimension = 0;
maps.M0.T = zeros(4, 0);
maps.M0.description = "theta frozen at theta0; state-only MHE";

maps.order = ["M4", "M2", "M1", "M0"];
end
