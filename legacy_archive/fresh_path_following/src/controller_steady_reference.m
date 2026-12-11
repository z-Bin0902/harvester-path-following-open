function [xref, ok] = controller_steady_reference(kappa, theta, vx, nom, ccfg, n)
%CONTROLLER_STEADY_REFERENCE Steady cornering state of the prediction model on the path.
% Opt-in (ccfg.referenceModel=="steady_state", 2026-10-24). For constant
% curvature kappa and speed vx it solves rows 1-4 of controller_nl_dynamics = 0
% with e_y = 0 for z = [e_psi; vy; r; delta], the actuator at rest
% (deltaDot = 0). With rear-wheel steering and a control point ahead of the
% front axle the steady heading error is not zero, which is why a zero
% heading reference biases the vehicle inside the bend. Newton iteration
% with a central-difference Jacobian; ok=false (caller keeps its yaw-rate
% reference) when it does not converge or |delta| exceeds deltaSoftMax.
second = n == 6;
z = [0; 0; max(vx, ccfg.vxFloor)*kappa; 0];
ok = false;
for iteration = 1:20
    F = residual(z);
    if max(abs(F)) <= 1e-12
        ok = true;
        break;
    end
    J = zeros(4); h = 1e-7;
    for j = 1:4
        e = zeros(4, 1); e(j) = h;
        J(:, j) = (residual(z + e) - residual(z - e)) / (2*h);
    end
    z = z - J \ F;
    if any(~isfinite(z))
        break;
    end
end
ok = ok && abs(z(4)) <= ccfg.deltaSoftMax;
xref = zeros(n, 1);
xref(2:5) = z;

    function F = residual(zz)
        x = [0; zz];
        if second
            x = [x; 0];
        end
        % Rows 1-4 do not depend on the command; the actuator rows are at rest.
        d = controller_nl_dynamics(x, zz(4), kappa, theta, vx, nom, ccfg);
        F = d(1:4);
    end
end
