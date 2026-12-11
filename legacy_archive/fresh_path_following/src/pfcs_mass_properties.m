function props = pfcs_mass_properties(massModel, time)
%PFCS_MASS_PROPERTIES Parallel-axis mass/CG/inertia law for Plant-Known.
%   Single source of truth for the scheduled vehicle mass properties. The
%   payload mass mg(t) is interpolated (linear, endpoint hold), then total
%   mass, longitudinal CG (measured from the rear-axle centre, positive
%   forward), CG height, yaw inertia (parallel-axis theorem) and the axle
%   distances are computed from one primitive model. They are therefore
%   mutually consistent at every instant, including strictly between
%   schedule nodes, which independent per-field interpolation cannot
%   guarantee because Iz is nonlinear in the payload mass.
%
%   massModel fields:
%     L               constant wheelbase [m]
%     chassisMass     [kg]
%     chassisX        chassis CG behind-to-forward distance from rear axle [m]
%     chassisH        chassis CG height [m]
%     chassisIz       chassis yaw inertia about its own CG [kg m^2]
%     loadX, loadH    carried-load CG longitudinal position and height [m]
%     loadIzPerMass   carried-load own yaw inertia per unit mass [m^2]
%     time            payload schedule time [s], scalar or increasing vector
%     payload         payload (grain) mass at each time [kg]
%
%   time (query) may be a scalar (Plant RHS) or a vector (offline audit).
%   props fields match the query size: m, mg, lf, lr, hG, Iz, xG.

    if numel(massModel.time) == 1
        mg = repmat(massModel.payload(1), size(time));
    else
        boundedTime = min(max(time, massModel.time(1)), ...
            massModel.time(end));
        mg = interp1(massModel.time, massModel.payload, ...
            boundedTime, 'linear');
    end
    mg = reshape(mg, size(time));

    m = massModel.chassisMass + mg;
    xG = (massModel.chassisMass * massModel.chassisX + ...
        mg * massModel.loadX) ./ m;
    hG = (massModel.chassisMass * massModel.chassisH + ...
        mg * massModel.loadH) ./ m;
    Iz = massModel.chassisIz + ...
        massModel.chassisMass * (massModel.chassisX - xG).^2 + ...
        massModel.loadIzPerMass * mg + ...
        mg .* (massModel.loadX - xG).^2;

    props.m = m;
    props.mg = mg;
    props.xG = xG;
    props.lr = xG;
    props.lf = massModel.L - xG;
    props.hG = hG;
    props.Iz = Iz;
end
