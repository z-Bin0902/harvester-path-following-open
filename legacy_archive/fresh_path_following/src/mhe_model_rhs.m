function dx = mhe_model_rhs(x, u, theta, d, nom)
%MHE_MODEL_RHS Estimation model for the MHE identifiability study (G09-A).
%
% State x = [Xref; Yref; psi; vx; vy; r; delta; deltaDot] (8).
%
% The steering sub-model is selected by the declared runtime field
% nom.runtime.steeringModelId: "ACTUATOR_CMDLINE" (legacy G09-A second-order
% actuator driven by the applied command) or "MEASUREMENT_SMOOTHED"
% (double-integrator smoothing states pinned by the causal steering
% measurement rows; no command input).  The legacy model is the default.
%
% Pose and body velocities are carried at the FIXED STRUCTURAL reference
% point scfg.xRef = 1.40 m ahead of the rear axle -- not at the centre of
% mass. Two consequences, both deliberate:
%   * the GNSS antenna offset is the constant structural 3.20 - 1.40 =
%     1.80 m, so no CG knowledge enters the measurement map;
%   * the axle distances in the slip angles are the constant structural
%     a_f = L - xRef and a_r = xRef, so the slip-angle kinematics are EXACT
%     rather than a nominal-CG approximation.
% The true CG migrates with the grain load (e = xRef - x_CG goes from 0
% empty to about -0.16 m full). Referring the lateral equation to xRef adds
% an e*rdot term, and with e frozen over the window that term is absorbed
% EXACTLY into the first two coefficients and the lateral disturbance:
%
%   thetabar_1 = theta_1 + e*theta_3,  thetabar_2 = theta_2 - e*theta_4
%   dbar_y     = d_y     + e*d_r
%
% so nothing is left unmodelled and no unknown CG appears anywhere. What the
% load migration does is shift the EFFECTIVE coefficients away from their
% physical counterparts; that shift is reported, never hidden inside a
% "nominal lr" fudge.
%
% vx is a STATE, not a known input. G07 provides no independent noiseless
% longitudinal-speed channel: vx^m and vy^m are both derived from the same
% GNSS ground-velocity pair, so treating vx as exact while also using the
% GNSS residuals would double-count information and introduce an
% errors-in-variables bias. The 7-state variant with vx known is retained
% separately, and only as the VX_KNOWN_UPPER_BOUND optimistic case.
%
% theta = [thetabar_1; thetabar_2; theta_3; theta_4], all negative
% (C_alpha < 0). The first two are the EFFECTIVE coefficients at the
% structural station defined above; they equal the physical Cf/m and Cr/m
% only at the empty nominal load, where e = 0 and theta0 is defined.
% theta_3 = lf*Cf/Iz and theta_4 = lr*Cr/Iz keep their physical meaning
% because rdot does not depend on which body point carries the velocity
% state; lf, lr inside them are the TRUE (unknown) CG distances and stay
% lumped.
% d = [dbar_y; d_r; d_x] are window-constant nuisance accelerations. They
% exist so an external disturbance cannot be absorbed into theta and pass as
% a parameter change, and they are never fed forward to the controller.
% The first entry is the EFFECTIVE lateral disturbance at the structural
% station: referring the lateral equation to xRef adds e*rdot, and d_r rides
% in rdot, so
%
%   dbar_y = d_y + e * d_r,   e = xRef - x_CG
%
% exactly as thetabar_1 = theta_1 + e*theta_3. At the empty nominal load
% (e = 0) it coincides with the disturbance at the centre of mass.
% d_x lumps the unmodelled longitudinal speed loop and longitudinal forces
% through vxdot = vy*r + d_x and is eliminated as a free nuisance.
%
% dx is affine in theta by construction: the M4 -> M2 -> M1 reductions are
% linear reparameterizations of theta, so they preserve that affinity.

% The input-measurement model carries six body states; the calibrated
% measured steering angle arrives through u and owns the rear slip angle.
% The two 8-state models keep delta/deltaDot as states 7 and 8.
modelId = steeringModelId(nom);
if modelId == "STEER_MEASUREMENT_INPUT"
    if numel(x) ~= 6 || ~isscalar(u) || ~isreal(u)
        error('PFCS:MHEModel:InputDimensions', ...
            'The input-measurement model needs a 6-state vector and a scalar steer input.');
    end
    delta = u;
else
    if numel(x) ~= 8
        error('PFCS:MHEModel:StateDimensions', ...
            'The 8-state steering models need an 8-state vector.');
    end
    delta = x(7);
end
psi = x(3);
vx = x(4);
vy = x(5);
r = x(6);

vxSafe = max(vx, nom.vxFloor);
alphaFront = atan2(vy + nom.aFront * r, vxSafe);
alphaRear = atan2(vy - nom.aRear * r, vxSafe) - delta;
cosDelta = cos(delta);

if numel(d) >= 3
    dx4 = vy * r + d(3);
else
    % Longitudinal force effects are Plant-side (speed loop) and are not
    % modelled; only the kinematic coupling term is kept over the window.
    dx4 = vy * r;
end

dx = zeros(numel(x), 1);
dx(1) = vx * cos(psi) - vy * sin(psi);
dx(2) = vx * sin(psi) + vy * cos(psi);
dx(3) = r;
dx(4) = dx4;
dx(5) = theta(1) * alphaFront + theta(2) * alphaRear * cosDelta ...
    - vx * r + d(1);
dx(6) = theta(3) * alphaFront - theta(4) * alphaRear * cosDelta + d(2);

% Declared causal steering sub-model.
%   STEER_MEASUREMENT_INPUT: 6-state body model; the steering angle is the
%       causal calibrated measured input, so no steering states exist.
%   MEASUREMENT_SMOOTHED:    8-state double-integrator smoothing model whose
%       delta/deltaDot states are pinned by the causal steering rows.
%   ACTUATOR_CMDLINE:        legacy G09-A identification model: a known
%       second-order actuator driven by the applied command (the Plant's
%       unvalidated play state z_h is NOT modelled).
switch modelId
    case "STEER_MEASUREMENT_INPUT"
        % No steering states: the six body equations are complete.
    case "MEASUREMENT_SMOOTHED"
        dx(7) = x(8);
        dx(8) = 0;
    case "ACTUATOR_CMDLINE"
        [dx(7), dx(8)] = steeringDynamics(delta, x(8), u, nom);
    otherwise
        error('PFCS:MHEModel:SteeringModel', ...
            'Unknown steering model id "%s".', modelId);
end
end

function id = steeringModelId(nom)
% The declared steering model id lives in the runtime profile.  When absent
% (minimal hand-built configs, legacy callers) the G09-A actuator model is
% the default, so no caller changes behaviour unless it declares the new id.
if isstruct(nom) && isfield(nom, 'runtime') && ...
        isfield(nom.runtime, 'steeringModelId')
    id = string(nom.runtime.steeringModelId);
    if ~isscalar(id)
        error('PFCS:MHEModel:SteeringModel', ...
            'runtime.steeringModelId must be a scalar string.');
    end
    return;
end
id = "ACTUATOR_CMDLINE";
end

function [deltaDerivative, deltaAcceleration] = steeringDynamics( ...
        delta, deltaRate, command, nom)
% Match the known Plant steering hard-state boundary semantics.  The MHE
% does not model the Plant's unvalidated play state, but its declared known
% second-order actuator must not integrate through the same mechanical
% angle/rate limits used to constrain accepted estimator trajectories.
command = min(max(command, -nom.deltaMax), nom.deltaMax);
deltaDerivative = deltaRate;
deltaAcceleration = nom.steerWn^2*(command-delta) - ...
    2*nom.steerZeta*nom.steerWn*deltaRate;
tol = nom.projectionTolerance;

if deltaRate >= nom.deltaRateMax-tol && deltaAcceleration > 0
    deltaAcceleration = 0;
elseif deltaRate <= -nom.deltaRateMax+tol && deltaAcceleration < 0
    deltaAcceleration = 0;
end

if delta >= nom.deltaMax-tol
    if deltaDerivative > 0
        deltaDerivative = 0;
    end
    if deltaRate >= 0 && deltaAcceleration > 0
        deltaAcceleration = 0;
    end
elseif delta <= -nom.deltaMax+tol
    if deltaDerivative < 0
        deltaDerivative = 0;
    end
    if deltaRate <= 0 && deltaAcceleration < 0
        deltaAcceleration = 0;
    end
end
end
