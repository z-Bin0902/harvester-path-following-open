function nom = controller_theta_nominal(PFCS)
%CONTROLLER_THETA_NOMINAL Frozen nominal theta0 and geometry (G08).
%
% theta0 is defined at the EMPTY nominal load (USER 2026-07-25), consistent
% with the vy measurement station x_ref = 1.40 m (G07). Signs follow the
% contract: C_alpha < 0, so every theta component is negative.
%
%   theta = [Cf/m; Cr/m; lf*Cf/Iz; lr*Cr/Iz]
%
% Axle stiffness lumps the two wheels at their static loads through the
% plant's load-exponent law. The tire group is UNVALIDATED (G04), so theta0
% inherits that status; geometry and mass are measured.

if nargin < 1 || isempty(PFCS)
    PFCS = init_pfcs18_params();
end
p = PFCS.plant;

props = pfcs_mass_properties(p.massModel, 0.0);   % empty (payload(0) = 0)
m = props.m;
lf = props.lf;
lr = props.lr;
Iz = props.Iz;

% Per-axle cornering stiffness at the empty static wheel loads (signed,
% negative), using the same load-exponent law as the plant tire model.
FzF = m * PFCS.plant.g * lr / (lf + lr) / 2;
FzR = m * PFCS.plant.g * lf / (lf + lr) / 2;
CwF = p.Calpha0(1) * (FzF / p.Fz0(1))^p.loadExponent;
CwR = p.Calpha0(3) * (FzR / p.Fz0(3))^p.loadExponent;
Cf = 2 * CwF;
Cr = 2 * CwR;

nom.m = m;
nom.Iz = Iz;
nom.lf = lf;
nom.lr = lr;
nom.Cf = Cf;
nom.Cr = Cr;
nom.theta0 = [Cf/m; Cr/m; lf*Cf/Iz; lr*Cr/Iz];

% Control-point lever arm from the nominal CG (G06 x_c minus empty CG
% station measured from the rear axle).
refCfg = reference_config();
nom.lc = refCfg.controlPointX - lr;

% Actuator model (measured identification, G04).
nom.steerWn = p.steerWn;
nom.steerZeta = p.steerZeta;

nom.parameter_status = "THETA0_FROM_UNVALIDATED_TIRES_MEASURED_GEOMETRY";

if any(nom.theta0 >= 0)
    error('PFCS:G08ThetaNominal:Sign', ...
        'theta0 must be negative (C_alpha < 0 contract).');
end
end
