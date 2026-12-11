function plant_known_18state_sfun(block)
%PLANT_KNOWN_18STATE_SFUN Transparent 18-state double-track Plant-Known.
%
% Continuous states (18):
%   [X; Y; psi; vx; vy; r; omega_FL; omega_FR; omega_RL; omega_RR;
%    alphae_FL; alphae_FR; alphae_RL; alphae_RR;
%    delta; deltaDot; z_h; xi_v]
%
% Input ports:
%   1 (scalar, no direct feedthrough): delta_cmd
%   2 (8, direct feedthrough):
%       [vx_ref; Fdx; Fdy; Md; hDx; hDy; mux; muy]
%
% Fdx and Fdy are body-axis external forces. hDx and hDy are their
% nonnegative application heights above the contact plane. Md is an
% external yaw moment about the current centre of gravity.
%
% Output (43), with the legacy output indices 1:33 preserved:
%   1:6   [X;Y;psi;vx;vy;r]
%   7:8   [delta;deltaDot]
%   9:12  omega(4)
%   13:16 alphae(4)
%   17:20 Fz_raw(4)
%   21:24 Fx(4), in individual wheel frames
%   25:28 Fy(4), in individual wheel frames
%   29:33 [ax;ay;valid;implicitResidual;implicitIterations]
%   34:43 [z_h;xi_v;Tdrive;Traw;m;lf;lr;hG;Iz;mg]
%
% The one dialog parameter must be a scalar PFCS.plant struct. The vehicle
% mass properties come from a single primitive model, so they cannot become
% internally inconsistent. Required massModel fields are:
%   massModel.L, chassisMass, chassisX, chassisH, chassisIz,
%   loadX, loadH, loadIzPerMass, time, payload
% time and payload have equal length; time is a scalar or strictly
% increasing. m, CG, hG, Iz, lf and lr are recomputed by the parallel-axis
% law (pfcs_mass_properties) at every RHS from the interpolated payload,
% so they stay consistent even strictly between schedule nodes.
%
% Required fixed-parameter fields are:
%   tf, tr, g
%   wheelRadius(1|4), wheelInertia(1|4)
%   Ckappa(1|4), Calpha0(1|4), Fz0(1|4)
%   loadExponent(1|4), sigmaAlpha(1|4)
%   cRr(1|4), omegaRr(1|4)
%   vEps, FzMin, lambdaF
%   steerWn, steerZeta, deltaMax, deltaRateMax
%   hysteresisHalfWidth, hysteresisRate
%   speedKp, speedKi, speedAntiWindupTime
%   driveTorqueMin, driveTorqueMax
%   speedIntegratorMin, speedIntegratorMax
%   implicitTolerance, implicitMaxIterations, implicitRelaxation
%   x0(18)
%
% Calpha0 is the signed per-wheel small-angle derivative dFy/dalpha and
% must be strictly negative. The longitudinal candidate force and Fiala
% lateral candidate force are jointly limited by a friction ellipse; this
% is not a complete combined-Fiala law.
%
% Parameter scheduling is prescribed and quasi-static: it changes m, CG
% geometry, hG and Iz without adding a separate mass-flow momentum state.
% The same-RHS load closure includes the external-force height explicitly:
%   pitch transfer moment = m*ax*hG - Fdx*hDx
%   roll transfer moment  = m*ay*hG - Fdy*hDy
%
% z_h is a continuous rate-limited command-shaping (play-like) lag, NOT a
% rate-independent backlash operator: inside its half-width band the command
% does not move it, and outside it approaches the command at a bounded rate.
% Its parameters are UNVALIDATED; the physical steering play/backlash is
% deferred to G04. xi_v is the internal continuous speed-PI integral state
% with back-calculation anti-windup.
%
% Fz_raw is never clipped in the output. FzMin is used only for numerical
% continuation inside the tire equations. If any validity gate fails, all
% 18 state derivatives are frozen for that evaluation; valid is false and
% raw diagnostic outputs remain visible. A solver minor-step trial outside
% the projected steering-rate bound uses the existing clipped RHS extension
% instead of freezing every vehicle derivative. Accepted-state validity and
% the hard Projection bounds are unchanged.

setup(block);
end

function setup(block)
block.NumDialogPrms = 1;
block.DialogPrmsTunable = {'Nontunable'};

block.NumInputPorts = 2;
block.NumOutputPorts = 1;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;

block.InputPort(1).Dimensions = 1;
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = false;

block.InputPort(2).Dimensions = 8;
block.InputPort(2).DatatypeID = 0;
block.InputPort(2).Complexity = 'Real';
block.InputPort(2).DirectFeedthrough = true;

block.OutputPort(1).Dimensions = 43;
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';

block.NumContStates = 18;
block.SampleTimes = [0 0];
block.SimStateCompliance = 'DefaultSimState';

block.RegBlockMethod('CheckParameters', @CheckParameters);
block.RegBlockMethod('PostPropagationSetup', @PostPropagationSetup);
block.RegBlockMethod('InitializeConditions', @InitializeConditions);
block.RegBlockMethod('Outputs', @Outputs);
block.RegBlockMethod('Derivatives', @Derivatives);
block.RegBlockMethod('Projection', @Projection);
block.RegBlockMethod('Terminate', @Terminate);
end

function CheckParameters(block)
normalizePlant(block.DialogPrm(1).Data);
end

function PostPropagationSetup(block)
% One latched validity flag. It never changes the 18 continuous states; it
% only records that the Plant has left its valid operating domain so the
% invalid condition cannot silently flicker back to valid.
block.NumDworks = 1;
block.Dwork(1).Name = 'fault_latched';
block.Dwork(1).Dimensions = 1;
block.Dwork(1).DatatypeID = 0;
block.Dwork(1).Complexity = 'Real';
block.Dwork(1).UsedAsDiscState = true;
end

function InitializeConditions(block)
p = normalizePlant(block.DialogPrm(1).Data);
block.ContStates.Data = p.x0;
block.Dwork(1).Data = 0;
end

function Outputs(block)
p = normalizePlant(block.DialogPrm(1).Data);
x = block.ContStates.Data(:);
% The current command affects only dz_h/dt. None of the 43 instantaneous
% outputs depends algebraically on it, so Outputs must not read port 1 after
% that port is declared non-direct-feedthrough. Using the current z_h as a
% finite command surrogate makes dz_h/dt zero inside this diagnostic
% evaluation without changing any output quantity.
u = [x(17); block.InputPort(2).Data(:)];
ev = evaluatePlant(x, u, p, block.CurrentTime, ~block.IsMajorTimeStep);
ev = applyFaultLatch(block, ev, true);

block.OutputPort(1).Data = [ ...
    x(1:6); ...
    x(15:16); ...
    x(7:10); ...
    x(11:14); ...
    ev.FzRaw; ...
    ev.Fx; ...
    ev.Fy; ...
    ev.ax; ...
    ev.ay; ...
    double(ev.valid); ...
    ev.residual; ...
    double(ev.iterations); ...
    x(17); ...
    x(18); ...
    ev.Tdrive; ...
    ev.Traw; ...
    ev.scheduled.m; ...
    ev.scheduled.lf; ...
    ev.scheduled.lr; ...
    ev.scheduled.hG; ...
    ev.scheduled.Iz; ...
    ev.scheduled.mg];
end

function Derivatives(block)
p = normalizePlant(block.DialogPrm(1).Data);
x = block.ContStates.Data(:);
u = [block.InputPort(1).Data; block.InputPort(2).Data(:)];
ev = evaluatePlant(x, u, p, block.CurrentTime, ~block.IsMajorTimeStep);
ev = applyFaultLatch(block, ev, false);
block.Derivatives.Data = ev.dx;
end

function ev = applyFaultLatch(block, ev, mayLatch)
% Latch invalidity: once the Plant leaves its valid domain at an accepted
% (major) step, hold valid=false and freeze the derivatives for the rest of
% the run so an out-of-domain trajectory cannot silently recover. Only
% Outputs may set the latch (major steps); Derivatives only applies it. The
% Analysis layer terminates and classifies the run from this latched flag.
latched = block.Dwork(1).Data > 0.5;
if mayLatch && ~ev.valid && block.IsMajorTimeStep
    block.Dwork(1).Data = 1;
    latched = true;
end
if latched
    ev.dx(:) = 0;
    ev.valid = false;
end
end

function Projection(block)
% Enforce all four hard state invariants after every solver step.
p = normalizePlant(block.DialogPrm(1).Data);
x = block.ContStates.Data(:);

x(15) = clampValue(x(15), -p.deltaMax, p.deltaMax);
x(16) = clampValue(x(16), -p.deltaRateMax, p.deltaRateMax);
x(17) = clampValue(x(17), -p.deltaMax, p.deltaMax);
x(18) = clampValue(x(18), ...
    p.speedIntegratorMin, p.speedIntegratorMax);

tol = p.projectionTolerance;
if x(15) >= p.deltaMax - tol && x(16) > 0
    x(16) = 0;
elseif x(15) <= -p.deltaMax + tol && x(16) < 0
    x(16) = 0;
end

block.ContStates.Data = x;
end

function Terminate(~)
end

function ev = evaluatePlant(x, u, p, time, isSolverTrial)
scheduled = pfcs_mass_properties(p.massModel, time);

finiteState = all(isfinite(x));
xEvaluation = x;
xEvaluation(~isfinite(xEvaluation)) = 0;

finiteInputs = numel(u) == 9 && all(isfinite(u));
uEvaluation = zeros(9, 1);
if numel(u) == 9
    uEvaluation = u;
    uEvaluation(~isfinite(uEvaluation)) = 0;
end

deltaCommand = clampValue(uEvaluation(1), ...
    -p.deltaMax, p.deltaMax);
vxReference = uEvaluation(2);
Fdx = uEvaluation(3);
Fdy = uEvaluation(4);
Md = uEvaluation(5);
hDx = uEvaluation(6);
hDy = uEvaluation(7);
muXInput = uEvaluation(8);
muYInput = uEvaluation(9);

vx = xEvaluation(4);
vy = xEvaluation(5);
yawRate = xEvaluation(6);
omega = xEvaluation(7:10);
alphaEffective = xEvaluation(11:14);

deltaState = xEvaluation(15);
deltaRateState = xEvaluation(16);
hysteresisState = xEvaluation(17);
speedIntegralState = xEvaluation(18);
delta = clampValue(deltaState, -p.deltaMax, p.deltaMax);
deltaRate = clampValue(deltaRateState, ...
    -p.deltaRateMax, p.deltaRateMax);
hysteresisOutput = clampValue(hysteresisState, ...
    -p.deltaMax, p.deltaMax);

wheelbase = scheduled.lf + scheduled.lr;
[deltaRL, deltaRR] = rearAckermann(delta, wheelbase, p.tr);
wheelAngle = [0; 0; deltaRL; deltaRR];
wheelX = [scheduled.lf; scheduled.lf; ...
    -scheduled.lr; -scheduled.lr];
wheelY = [p.tf/2; -p.tf/2; p.tr/2; -p.tr/2];

vix = vx - yawRate .* wheelY;
viy = vy + yawRate .* wheelX;
cosDelta = cos(wheelAngle);
sinDelta = sin(wheelAngle);
Vx = vix .* cosDelta + viy .* sinDelta;
Vy = -vix .* sinDelta + viy .* cosDelta;

% Forward-operation regularization removes atan2(0,0), but does not make
% reverse operation valid. vLongMin remains a separate validity gate.
VxRegularized = sqrt(Vx.^2 + p.vEps.^2);
alphaInstantaneous = atan2(Vy, VxRegularized);

slipDenominator = max([abs(Vx), ...
    abs(p.wheelRadius .* omega), ...
    p.vEps .* ones(4, 1)], [], 2);
kappa = (p.wheelRadius .* omega - Vx) ./ slipDenominator;

muXSafe = max(muXInput, p.muMin);
muYSafe = max(muYInput, p.muMin);

[Tdrive, Traw, speedIntegralDot] = speedController( ...
    vx, vxReference, speedIntegralState, p);

algebra = solveImplicitAcceleration(alphaEffective, kappa, ...
    wheelAngle, wheelX, wheelY, Fdx, Fdy, hDx, hDy, ...
    muXSafe, muYSafe, scheduled, p);

ax = algebra.acceleration(1);
ay = algebra.acceleration(2);
yawMoment = sum(wheelX .* algebra.FYBody - ...
    wheelY .* algebra.FXBody) + Md;
yawAcceleration = yawMoment / scheduled.Iz;

% Plant-Known is front-wheel drive in this first formal implementation.
omegaTorque = [0.5*Tdrive; 0.5*Tdrive; 0; 0];
rollingResistanceTorque = p.cRr .* algebra.FzSafe .* ...
    p.wheelRadius .* tanh(omega ./ p.omegaRr);
omegaDot = (omegaTorque - p.wheelRadius .* algebra.Fx - ...
    rollingResistanceTorque) ./ p.wheelInertia;

alphaEffectiveDot = (VxRegularized ./ p.sigmaAlpha) .* ...
    (alphaInstantaneous - alphaEffective);

hysteresisDot = hysteresisDynamics(deltaCommand, ...
    hysteresisOutput, p);
[deltaDot, deltaDDot] = steeringDynamics( ...
    delta, deltaRate, hysteresisOutput, p);

% Keep projected states from integrating farther out of their domains.
hysteresisDot = boundedDerivative(hysteresisState, ...
    hysteresisDot, -p.deltaMax, p.deltaMax, ...
    p.projectionTolerance);
speedIntegralDot = boundedDerivative(speedIntegralState, ...
    speedIntegralDot, p.speedIntegratorMin, ...
    p.speedIntegratorMax, p.projectionTolerance);

psi = xEvaluation(3);
dx = zeros(18, 1);
dx(1) = vx*cos(psi) - vy*sin(psi);
dx(2) = vx*sin(psi) + vy*cos(psi);
dx(3) = yawRate;
dx(4) = ax + vy*yawRate;
dx(5) = ay - vx*yawRate;
dx(6) = yawAcceleration;
dx(7:10) = omegaDot;
dx(11:14) = alphaEffectiveDot;
dx(15) = deltaDot;
dx(16) = deltaDDot;
dx(17) = hysteresisDot;
dx(18) = speedIntegralDot;

finiteEvaluation = all(isfinite([dx; algebra.FzRaw; ...
    algebra.Fx; algebra.Fy; ax; ay; algebra.residual; ...
    Tdrive; Traw]));
positiveFriction = muXInput > p.muMin && muYInput > p.muMin;
forwardOperation = all(Vx > p.vLongMin) && ...
    vxReference >= p.vLongMin;
alphaInRange = all(abs(alphaEffective) < p.alphaValidMax);
steeringInRange = abs(xEvaluation(15)) <= ...
    p.deltaMax + p.projectionTolerance && ...
    abs(xEvaluation(17)) <= ...
    p.deltaMax + p.projectionTolerance;
rateInRange = abs(xEvaluation(16)) <= ...
    p.deltaRateMax + p.projectionTolerance;
integratorInRange = xEvaluation(18) >= ...
    p.speedIntegratorMin-p.projectionTolerance && ...
    xEvaluation(18) <= ...
    p.speedIntegratorMax+p.projectionTolerance;
forceHeightsValid = hDx >= 0 && hDy >= 0;

validExceptRate = finiteState && finiteInputs && finiteEvaluation && ...
    positiveFriction && forwardOperation && alphaInRange && ...
    steeringInRange && integratorInRange && forceHeightsValid && ...
    algebra.loadValid && algebra.converged;
valid = validExceptRate && rateInRange;
% Newton/Jacobian trial states are not accepted physical states. Freezing
% all 18 derivatives for an infinitesimal trial rate overshoot creates a
% spurious jump in vehicle translation/velocity RHS at the actuator bound.
% Only this minor-step continuation is exempted; outputs still report the
% raw validity, all other gates remain active, and major-step violations
% still freeze/latch exactly as before. steeringDynamics and Projection
% retain the original equations and numerical/physical limits.
if ~validExceptRate || (~rateInRange && ~isSolverTrial)
    dx(:) = 0;
end

ev.dx = dx;
ev.FzRaw = algebra.FzRaw;
ev.Fx = algebra.Fx;
ev.Fy = algebra.Fy;
ev.ax = ax;
ev.ay = ay;
ev.residual = algebra.residual;
ev.iterations = algebra.iterations;
ev.valid = valid;
ev.Tdrive = Tdrive;
ev.Traw = Traw;
ev.scheduled = scheduled;
end

function algebra = solveImplicitAcceleration(alphaEffective, kappa, ...
        wheelAngle, wheelX, wheelY, Fdx, Fdy, hDx, hDy, ...
        muX, muY, scheduled, p)
% Simultaneous damped-Newton solution of both acceleration equations.
% A finite-difference 2-by-2 Jacobian and backtracking are used. A damped
% fixed-point step is the fallback when the local Newton step is unsuitable.
aTrial = [Fdx/scheduled.m; Fdy/scheduled.m];
converged = false;
residual = inf;
iterations = 0;

for iteration = 1:p.implicitMaxIterations
    force = forceAtAcceleration(aTrial, alphaEffective, kappa, ...
        wheelAngle, wheelX, wheelY, Fdx, Fdy, hDx, hDy, ...
        muX, muY, scheduled, p);
    residualVector = force.acceleration - aTrial;
    residual = norm(residualVector, inf);
    iterations = iteration;

    if ~isfinite(residual)
        break;
    end
    if residual <= p.implicitTolerance
        converged = true;
        break;
    end
    if iteration >= p.implicitMaxIterations
        break;
    end

    jacobian = zeros(2, 2);
    jacobianValid = true;
    for column = 1:2
        differenceStep = p.implicitDifferenceStep * ...
            max(1, abs(aTrial(column)));
        perturbedAcceleration = aTrial;
        perturbedAcceleration(column) = ...
            perturbedAcceleration(column) + differenceStep;
        perturbedForce = forceAtAcceleration(perturbedAcceleration, ...
            alphaEffective, kappa, wheelAngle, wheelX, wheelY, ...
            Fdx, Fdy, hDx, hDy, muX, muY, scheduled, p);
        perturbedResidual = perturbedForce.acceleration - ...
            perturbedAcceleration;
        jacobian(:, column) = ...
            (perturbedResidual-residualVector)/differenceStep;
        jacobianValid = jacobianValid && ...
            all(isfinite(jacobian(:, column)));
    end

    acceptedNewtonStep = false;
    if jacobianValid && rcond(jacobian) > sqrt(eps)
        newtonStep = -jacobian \ residualVector;
        stepScale = 1;
        for lineSearch = 1:p.implicitLineSearchSteps
            candidateAcceleration = aTrial + stepScale*newtonStep;
            candidateForce = forceAtAcceleration(candidateAcceleration, ...
                alphaEffective, kappa, wheelAngle, wheelX, wheelY, ...
                Fdx, Fdy, hDx, hDy, muX, muY, scheduled, p);
            candidateResidual = candidateForce.acceleration - ...
                candidateAcceleration;
            if all(isfinite(candidateResidual)) && ...
                    norm(candidateResidual, inf) < residual
                aTrial = candidateAcceleration;
                acceptedNewtonStep = true;
                break;
            end
            stepScale = 0.5*stepScale;
        end
    end

    if ~acceptedNewtonStep
        aTrial = aTrial + p.implicitRelaxation .* residualVector;
    end
end

algebra.acceleration = force.acceleration;
algebra.FzRaw = force.FzRaw;
algebra.FzSafe = force.FzSafe;
algebra.Fx = force.Fx;
algebra.Fy = force.Fy;
algebra.FXBody = force.FXBody;
algebra.FYBody = force.FYBody;
algebra.residual = residual;
algebra.iterations = iterations;
algebra.converged = converged;
algebra.loadValid = all(force.FzRaw > p.FzMin);
end

function force = forceAtAcceleration(aTrial, alphaEffective, kappa, ...
        wheelAngle, wheelX, wheelY, Fdx, Fdy, hDx, hDy, ...
        muX, muY, scheduled, p)
wheelbase = scheduled.lf + scheduled.lr;

% An external force applied at CG height creates no quasi-static transfer
% by itself: m*a*hG and Fd*hD cancel when that force is the sole cause of
% acceleration and hD=hG. A contact-plane force has hD=0.
pitchTransferMoment = scheduled.m*aTrial(1)*scheduled.hG - Fdx*hDx;
frontAxleLoad = scheduled.m*p.g*scheduled.lr/wheelbase - ...
    pitchTransferMoment/wheelbase;
rearAxleLoad = scheduled.m*p.g*scheduled.lf/wheelbase + ...
    pitchTransferMoment/wheelbase;

rollTransferMoment = scheduled.m*aTrial(2)*scheduled.hG - Fdy*hDy;
frontTransfer = p.lambdaF*rollTransferMoment/p.tf;
rearTransfer = (1-p.lambdaF)*rollTransferMoment/p.tr;
FzRaw = [ ...
    frontAxleLoad/2 - frontTransfer; ...
    frontAxleLoad/2 + frontTransfer; ...
    rearAxleLoad/2 - rearTransfer; ...
    rearAxleLoad/2 + rearTransfer];

% Numerical continuation only. The unclipped values above are output and
% determine validity, so a lifted/underloaded wheel is never reported valid.
FzSafe = max(FzRaw, p.FzMin .* ones(4, 1));

stiffnessMagnitude = -p.Calpha0 .* ...
    (FzSafe ./ p.Fz0) .^ p.loadExponent;
alphaForTire = min(max(alphaEffective, -p.alphaValidMax), ...
    p.alphaValidMax);

FxCandidate = p.Ckappa .* kappa;
FyCandidate = zeros(4, 1);
for i = 1:4
    lateralCapacity = muY * FzSafe(i);
    alphaSlide = atan(3*lateralCapacity/stiffnessMagnitude(i));
    if abs(alphaForTire(i)) < alphaSlide
        tangentSlip = tan(alphaForTire(i));
        FyCandidate(i) = ...
            -stiffnessMagnitude(i)*tangentSlip + ...
            stiffnessMagnitude(i)^2/(3*lateralCapacity) * ...
                abs(tangentSlip)*tangentSlip - ...
            stiffnessMagnitude(i)^3/(27*lateralCapacity^2) * ...
                tangentSlip^3;
    else
        FyCandidate(i) = -lateralCapacity*sign(alphaForTire(i));
    end
end

normalizedDemand = sqrt( ...
    (FxCandidate ./ (muX .* FzSafe)).^2 + ...
    (FyCandidate ./ (muY .* FzSafe)).^2);
ellipseScale = ones(4, 1);
saturated = normalizedDemand > 1;
ellipseScale(saturated) = 1 ./ normalizedDemand(saturated);
Fx = ellipseScale .* FxCandidate;
Fy = ellipseScale .* FyCandidate;

cosDelta = cos(wheelAngle);
sinDelta = sin(wheelAngle);
FXBody = Fx .* cosDelta - Fy .* sinDelta;
FYBody = Fx .* sinDelta + Fy .* cosDelta;

force.acceleration = [ ...
    (sum(FXBody) + Fdx)/scheduled.m; ...
    (sum(FYBody) + Fdy)/scheduled.m];
force.FzRaw = FzRaw;
force.FzSafe = FzSafe;
force.Fx = Fx;
force.Fy = Fy;
force.FXBody = FXBody;
force.FYBody = FYBody;

if isempty(wheelX) || isempty(wheelY)
    error('PFCS:plant_known_18state_sfun:InternalGeometry', ...
        'Wheel geometry must contain four contact positions.');
end
end

function [deltaRL, deltaRR] = rearAckermann(delta, wheelbase, rearTrack)
% Robust atan2 form of ideal rear-axle Ackermann geometry.
numerator = wheelbase*sin(delta);
deltaRL = atan2(numerator, ...
    wheelbase*cos(delta) + 0.5*rearTrack*sin(delta));
deltaRR = atan2(numerator, ...
    wheelbase*cos(delta) - 0.5*rearTrack*sin(delta));
end

function hysteresisDot = hysteresisDynamics( ...
        deltaCommand, hysteresisOutput, p)
% Rate-limited command-shaping (play-like) lag with a deadband; this is NOT
% a rate-independent backlash operator. Inside the half-width band the
% command does not move z_h; outside it approaches the command at a bounded
% rate. Parameters are UNVALIDATED and the physical steering play is
% deferred to G04.
errorFromBand = deltaCommand - hysteresisOutput;
hysteresisDot = p.hysteresisRate * sign(errorFromBand) * ...
    max(abs(errorFromBand)-p.hysteresisHalfWidth, 0);
end

function [Tdrive, Traw, integralDot] = speedController( ...
        vx, vxReference, integralState, p)
speedError = vxReference - vx;
Traw = p.speedKp*speedError + p.speedKi*integralState;
Tdrive = clampValue(Traw, ...
    p.driveTorqueMin, p.driveTorqueMax);
integralDot = speedError + ...
    (Tdrive-Traw)/(p.speedKi*p.speedAntiWindupTime);
end

function [deltaDot, deltaDDot] = steeringDynamics( ...
        delta, deltaRate, hysteresisOutput, p)
deltaDot = deltaRate;
deltaDDot = p.steerWn^2*(hysteresisOutput-delta) - ...
    2*p.steerZeta*p.steerWn*deltaRate;
tol = p.projectionTolerance;

if deltaRate >= p.deltaRateMax - tol && deltaDDot > 0
    deltaDDot = 0;
elseif deltaRate <= -p.deltaRateMax + tol && deltaDDot < 0
    deltaDDot = 0;
end

if delta >= p.deltaMax - tol
    if deltaDot > 0
        deltaDot = 0;
    end
    if deltaRate >= 0 && deltaDDot > 0
        deltaDDot = 0;
    end
elseif delta <= -p.deltaMax + tol
    if deltaDot < 0
        deltaDot = 0;
    end
    if deltaRate <= 0 && deltaDDot < 0
        deltaDDot = 0;
    end
end
end

function derivative = boundedDerivative( ...
        state, derivative, lowerBound, upperBound, tolerance)
if state >= upperBound-tolerance && derivative > 0
    derivative = 0;
elseif state <= lowerBound+tolerance && derivative < 0
    derivative = 0;
end
end

function massModel = normalizeMassModel(raw)
if ~isstruct(raw) || ~isscalar(raw)
    error('PFCS:plant_known_18state_sfun:InvalidMassModel', ...
        'PFCS.plant.massModel must be a scalar struct.');
end

scalarFields = {'L','chassisMass','chassisX','chassisH','chassisIz', ...
    'loadX','loadH','loadIzPerMass'};
for i = 1:numel(scalarFields)
    name = scalarFields{i};
    if ~isfield(raw, name)
        error('PFCS:plant_known_18state_sfun:MissingMassModelField', ...
            'PFCS.plant.massModel.%s is required.', name);
    end
    requireFiniteRealScalar(raw.(name), ['massModel.' name]);
    massModel.(name) = double(raw.(name));
end

vectorFields = {'time','payload'};
for i = 1:numel(vectorFields)
    name = vectorFields{i};
    if ~isfield(raw, name)
        error('PFCS:plant_known_18state_sfun:MissingMassModelField', ...
            'PFCS.plant.massModel.%s is required.', name);
    end
    value = raw.(name);
    if ~isnumeric(value) || ~isreal(value) || ~isvector(value) || ...
            isempty(value) || any(~isfinite(value(:)))
        error('PFCS:plant_known_18state_sfun:InvalidMassModelVector', ...
            ['PFCS.plant.massModel.%s must be a nonempty finite ', ...
             'real numeric vector.'], name);
    end
    massModel.(name) = double(value(:));
end

if numel(massModel.time) ~= numel(massModel.payload)
    error('PFCS:plant_known_18state_sfun:MassModelSizeMismatch', ...
        'massModel.time and massModel.payload must have equal length.');
end
if numel(massModel.time) > 1 && any(diff(massModel.time) <= 0)
    error('PFCS:plant_known_18state_sfun:NonmonotonicMassModelTime', ...
        'massModel.time must be strictly increasing.');
end

mustBeStrictlyPositive(massModel.L, 'massModel.L');
mustBeStrictlyPositive(massModel.chassisMass, 'massModel.chassisMass');
mustBeStrictlyPositive(massModel.chassisIz, 'massModel.chassisIz');
mustBeNonnegative(massModel.chassisH, 'massModel.chassisH');
mustBeNonnegative(massModel.loadH, 'massModel.loadH');
mustBeNonnegative(massModel.loadIzPerMass, 'massModel.loadIzPerMass');
mustBeNonnegative(massModel.payload, 'massModel.payload');
if massModel.chassisX <= 0 || massModel.chassisX >= massModel.L || ...
        massModel.loadX <= 0 || massModel.loadX >= massModel.L
    error('PFCS:plant_known_18state_sfun:MassModelCgOutsideWheelbase', ...
        'chassisX and loadX must lie strictly inside (0, L).');
end
end

function p = normalizePlant(raw)
if ~isstruct(raw) || ~isscalar(raw)
    error('PFCS:plant_known_18state_sfun:InvalidPlant', ...
        'The dialog parameter must be a scalar PFCS.plant struct.');
end

required = { ...
    'massModel','tf','tr','g', ...
    'wheelRadius','wheelInertia','Ckappa','Calpha0','Fz0', ...
    'loadExponent','sigmaAlpha','cRr','omegaRr', ...
    'vEps','FzMin','lambdaF', ...
    'steerWn','steerZeta','deltaMax','deltaRateMax', ...
    'hysteresisHalfWidth','hysteresisRate', ...
    'speedKp','speedKi','speedAntiWindupTime', ...
    'driveTorqueMin','driveTorqueMax', ...
    'speedIntegratorMin','speedIntegratorMax', ...
    'implicitTolerance','implicitMaxIterations', ...
    'implicitRelaxation','x0'};
for i = 1:numel(required)
    if ~isfield(raw, required{i})
        error('PFCS:plant_known_18state_sfun:MissingPlantField', ...
            'PFCS.plant.%s is required.', required{i});
    end
end

p = raw;
p.massModel = normalizeMassModel(raw.massModel);
p.muMin = optionalScalar(raw, 'muMin', 1e-6);
p.alphaValidMax = optionalScalar(raw, ...
    'alphaValidMax', pi/2-1e-3);
p.vLongMin = optionalScalar(raw, 'vLongMin', 0);
p.projectionTolerance = optionalScalar(raw, ...
    'projectionTolerance', 1e-10);
p.implicitDifferenceStep = optionalScalar(raw, ...
    'implicitDifferenceStep', 1e-6);
p.implicitLineSearchSteps = optionalScalar(raw, ...
    'implicitLineSearchSteps', 8);

scalarNames = { ...
    'tf','tr','g','vEps','FzMin','lambdaF', ...
    'steerWn','steerZeta','deltaMax','deltaRateMax', ...
    'hysteresisHalfWidth','hysteresisRate', ...
    'speedKp','speedKi','speedAntiWindupTime', ...
    'driveTorqueMin','driveTorqueMax', ...
    'speedIntegratorMin','speedIntegratorMax', ...
    'implicitTolerance','implicitMaxIterations','implicitRelaxation'};
for i = 1:numel(scalarNames)
    name = scalarNames{i};
    requireFiniteRealScalar(p.(name), name);
    p.(name) = double(p.(name));
end

p.wheelRadius = expandFour(p.wheelRadius, 'wheelRadius');
p.wheelInertia = expandFour(p.wheelInertia, 'wheelInertia');
p.Ckappa = expandFour(p.Ckappa, 'Ckappa');
p.Calpha0 = expandFour(p.Calpha0, 'Calpha0');
p.Fz0 = expandFour(p.Fz0, 'Fz0');
p.loadExponent = expandFour(p.loadExponent, 'loadExponent');
p.sigmaAlpha = expandFour(p.sigmaAlpha, 'sigmaAlpha');
p.cRr = expandFour(p.cRr, 'cRr');
p.omegaRr = expandFour(p.omegaRr, 'omegaRr');

if ~isnumeric(p.x0) || ~isreal(p.x0) || ...
        numel(p.x0) ~= 18 || any(~isfinite(p.x0(:)))
    error('PFCS:plant_known_18state_sfun:InvalidInitialState', ...
        'PFCS.plant.x0 must contain 18 finite real values.');
end
p.x0 = double(p.x0(:));

mustBeStrictlyPositive(p.tf, 'tf');
mustBeStrictlyPositive(p.tr, 'tr');
mustBeStrictlyPositive(p.g, 'g');
mustBeStrictlyPositive(p.wheelRadius, 'wheelRadius');
mustBeStrictlyPositive(p.wheelInertia, 'wheelInertia');
mustBeStrictlyPositive(p.Ckappa, 'Ckappa');
mustBeStrictlyPositive(p.Fz0, 'Fz0');
mustBeNonnegative(p.loadExponent, 'loadExponent');
mustBeStrictlyPositive(p.sigmaAlpha, 'sigmaAlpha');
mustBeNonnegative(p.cRr, 'cRr');
mustBeStrictlyPositive(p.omegaRr, 'omegaRr');
mustBeStrictlyPositive(p.vEps, 'vEps');
mustBeStrictlyPositive(p.FzMin, 'FzMin');
mustBeStrictlyPositive(p.steerWn, 'steerWn');
mustBeNonnegative(p.steerZeta, 'steerZeta');
mustBeStrictlyPositive(p.deltaMax, 'deltaMax');
mustBeStrictlyPositive(p.deltaRateMax, 'deltaRateMax');
mustBeNonnegative(p.hysteresisHalfWidth, ...
    'hysteresisHalfWidth');
mustBeStrictlyPositive(p.hysteresisRate, 'hysteresisRate');
mustBeStrictlyPositive(p.speedKp, 'speedKp');
mustBeStrictlyPositive(p.speedKi, 'speedKi');
mustBeStrictlyPositive(p.speedAntiWindupTime, ...
    'speedAntiWindupTime');
mustBeStrictlyPositive(p.implicitTolerance, 'implicitTolerance');
mustBeStrictlyPositive(p.muMin, 'muMin');
mustBeNonnegative(p.vLongMin, 'vLongMin');
mustBeNonnegative(p.projectionTolerance, 'projectionTolerance');
mustBeStrictlyPositive(p.implicitDifferenceStep, ...
    'implicitDifferenceStep');

if any(p.Calpha0 >= 0)
    error('PFCS:plant_known_18state_sfun:InvalidCorneringSlope', ...
        'Every per-wheel Calpha0 must be strictly negative.');
end
if p.lambdaF < 0 || p.lambdaF > 1
    error('PFCS:plant_known_18state_sfun:InvalidLoadSplit', ...
        'lambdaF must lie in [0,1].');
end
if p.implicitRelaxation <= 0 || p.implicitRelaxation > 1
    error('PFCS:plant_known_18state_sfun:InvalidImplicitRelaxation', ...
        'implicitRelaxation must lie in (0,1].');
end
if p.implicitMaxIterations < 1 || ...
        p.implicitMaxIterations ~= floor(p.implicitMaxIterations)
    error('PFCS:plant_known_18state_sfun:InvalidImplicitIterations', ...
        'implicitMaxIterations must be a positive integer.');
end
if p.implicitLineSearchSteps < 1 || ...
        p.implicitLineSearchSteps ~= floor(p.implicitLineSearchSteps)
    error('PFCS:plant_known_18state_sfun:InvalidLineSearchIterations', ...
        'implicitLineSearchSteps must be a positive integer.');
end
if p.deltaMax >= pi/2
    error('PFCS:plant_known_18state_sfun:InvalidSteeringLimit', ...
        'deltaMax must be less than pi/2.');
end
if p.hysteresisHalfWidth >= p.deltaMax
    error('PFCS:plant_known_18state_sfun:InvalidHysteresisBand', ...
        'hysteresisHalfWidth must be less than deltaMax.');
end
if p.alphaValidMax <= 0 || p.alphaValidMax >= pi/2
    error('PFCS:plant_known_18state_sfun:InvalidAlphaLimit', ...
        'alphaValidMax must lie in (0,pi/2).');
end
if p.driveTorqueMin >= p.driveTorqueMax || ...
        p.driveTorqueMin > 0 || p.driveTorqueMax < 0
    error('PFCS:plant_known_18state_sfun:InvalidTorqueLimits', ...
        ['driveTorqueMin must be below driveTorqueMax and the ', ...
         'closed interval must contain zero.']);
end
if p.speedIntegratorMin >= p.speedIntegratorMax || ...
        p.speedIntegratorMin > 0 || p.speedIntegratorMax < 0
    error('PFCS:plant_known_18state_sfun:InvalidIntegratorLimits', ...
        ['speedIntegratorMin must be below speedIntegratorMax and ', ...
         'the closed interval must contain zero.']);
end

wheelbase = p.massModel.L;
minimumAckermannDenominator = wheelbase*cos(p.deltaMax) - ...
    0.5*p.tr*abs(sin(p.deltaMax));
if minimumAckermannDenominator <= 0
    error('PFCS:plant_known_18state_sfun:AckermannSingularity', ...
        'Geometry and deltaMax permit an Ackermann denominator singularity.');
end

% Verify axle distances and static wheel loads across the whole payload
% schedule with the same parallel-axis law the Plant evaluates online.
if numel(p.massModel.time) == 1
    scheduleGrid = p.massModel.time;
else
    scheduleGrid = linspace(p.massModel.time(1), ...
        p.massModel.time(end), 128).';
end
gridProps = pfcs_mass_properties(p.massModel, scheduleGrid);
if any(gridProps.lf <= 0) || any(gridProps.lr <= 0)
    error('PFCS:plant_known_18state_sfun:NonpositiveAxleDistance', ...
        'Scheduled CG places lf or lr outside the wheelbase.');
end
frontStatic = gridProps.m .* p.g .* gridProps.lr ./ wheelbase;
rearStatic = gridProps.m .* p.g .* gridProps.lf ./ wheelbase;
minimumStaticWheelLoad = min([frontStatic/2; rearStatic/2]);
if minimumStaticWheelLoad <= p.FzMin
    error('PFCS:plant_known_18state_sfun:InvalidFzMinimum', ...
        'FzMin must be below every scheduled static wheel load.');
end
if abs(p.x0(15)) > p.deltaMax || ...
        abs(p.x0(16)) > p.deltaRateMax || ...
        abs(p.x0(17)) > p.deltaMax
    error('PFCS:plant_known_18state_sfun:InvalidInitialSteering', ...
        'Initial delta, deltaDot and z_h must respect their limits.');
end
if p.x0(18) < p.speedIntegratorMin || ...
        p.x0(18) > p.speedIntegratorMax
    error('PFCS:plant_known_18state_sfun:InvalidInitialIntegrator', ...
        'Initial xi_v must respect its limits.');
end
end

function value = optionalScalar(source, name, defaultValue)
if isfield(source, name)
    value = source.(name);
else
    value = defaultValue;
end
requireFiniteRealScalar(value, name);
value = double(value);
end

function value = expandFour(value, name)
if ~isnumeric(value) || ~isreal(value) || ...
        any(~isfinite(value(:))) || ...
        ~(isscalar(value) || numel(value) == 4)
    error('PFCS:plant_known_18state_sfun:InvalidFourVector', ...
        'PFCS.plant.%s must be one or four finite real values.', name);
end
value = double(value(:));
if isscalar(value)
    value = repmat(value, 4, 1);
end
end

function requireFiniteRealScalar(value, name)
if ~isnumeric(value) || ~isreal(value) || ...
        ~isscalar(value) || ~isfinite(value)
    error('PFCS:plant_known_18state_sfun:InvalidScalar', ...
        'PFCS.plant.%s must be a finite real scalar.', name);
end
end

function mustBeStrictlyPositive(value, name)
if any(value <= 0)
    error('PFCS:plant_known_18state_sfun:NonpositiveValue', ...
        'PFCS.plant.%s must be strictly positive.', name);
end
end

function mustBeNonnegative(value, name)
if any(value < 0)
    error('PFCS:plant_known_18state_sfun:NegativeValue', ...
        'PFCS.plant.%s must be nonnegative.', name);
end
end

function value = clampValue(value, lowerBound, upperBound)
value = min(max(value, lowerBound), upperBound);
end
