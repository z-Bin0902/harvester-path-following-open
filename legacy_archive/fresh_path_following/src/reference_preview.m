function prev = reference_preview(path, sStar, vx, Np, cfg)
%REFERENCE_PREVIEW Curvature (and pose) preview along the path (G06).
%
% Samples the reference at the arc lengths the vehicle is expected to cover
% over the prediction horizon, using the CURRENT measured speed (user
% decision 2026-07-24) and the fixed 10 Hz reference sampling:
%
%   s_k = sStar + k * max(vx,0) * Ts,   k = 0..Np
%
% Np is owned by the controller gate (G08); G06 fixes only the semantics.
% kappa is right-continuous and 0 on the end-tangent extension. The speed
% preview channel (Scenario speed profile) is declared in G06 but is
% populated once the Scenario schema exists (G11); it is not fabricated
% here.
%
% Outputs: prev.s, prev.kappa, prev.psi, prev.X, prev.Y, prev.onExtension
% (each 1 x (Np+1)), plus prev.ds (arc-length step actually used).

if nargin < 5 || isempty(cfg)
    cfg = reference_config();
end
if ~(isscalar(Np) && isfinite(Np) && Np >= 0 && Np == floor(Np))
    error('PFCS:G06ReferencePreview:Horizon', ...
        'Np must be a nonnegative integer.');
end

ds = max(vx, 0) * cfg.Ts;
n = Np + 1;
prev.ds = ds;
prev.s = sStar + (0:Np) * ds;
prev.kappa = zeros(1, n);
prev.psi = zeros(1, n);
prev.X = zeros(1, n);
prev.Y = zeros(1, n);
prev.onExtension = false(1, n);

for k = 1:n
    q = reference_path_eval(path, prev.s(k));
    prev.kappa(k) = q.kappa;
    prev.psi(k) = q.psi;
    prev.X(k) = q.X;
    prev.Y(k) = q.Y;
    prev.onExtension(k) = q.onExtension;
end
end
