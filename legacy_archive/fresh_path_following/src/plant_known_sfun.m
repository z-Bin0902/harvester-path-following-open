function plant_known_sfun(block)
%PLANT_KNOWN_SFUN Transparent planar double-track truth-plant S-function.
%
% Continuous states (16):
%   [X; Y; psi; vx; vy; r; omega_FL; omega_FR; omega_RL; omega_RR;
%    alphae_FL; alphae_FR; alphae_RL; alphae_RR; delta; deltaDot]
%
% Input (7):
%   [Tdrive; delta_cmd; Fdx; Fdy; Md; mux; muy]
%
% Output (33):
%   [X;Y;psi;vx;vy;r;delta;deltaDot;omega(4);alphae(4);
%    Fz_raw(4);Fx(4);Fy(4);ax;ay;valid;residual;iterations]
%
% The one dialog parameter must be PFCS.plant, a scalar struct with:
%   m, Iz, lf, lr, tf, tr, hG, g
%   wheelRadius(1|4), wheelInertia(1|4)
%   Ckappa(1|4), Calpha0(1|4), Fz0(1|4)
%   loadExponent(1|4), sigmaAlpha(1|4)
%   cRr(1|4), omegaRr(1|4)
%   vEps, FzMin, lambdaF
%   steerWn, steerZeta, deltaMax, deltaRateMax
%   implicitTolerance, implicitMaxIterations, implicitRelaxation
%   x0(16)
%
% Optional numerical-validity fields:
%   muMin              default 1e-6
%   alphaValidMax      default pi/2-1e-3
%   vLongMin           default 0
%   projectionTolerance default 1e-10
%   implicitDifferenceStep default 1e-6
%   implicitLineSearchSteps default 8
%
% Calpha0 is a PER-WHEEL signed small-angle slope and must be negative.
% Fz_raw is never clipped in the output. FzMin is used only inside tire
% constitutive equations to keep an invalid iterate finite; valid is false
% whenever any raw wheel load is not strictly greater than FzMin.
% Fdx/Fdy are interpreted by the confirmed quasi-static m*a*h load-transfer
% closure as equivalent forces acting through the contact-plane load path.
% Forces applied at another height require a different load-transfer model.
% If any validity gate fails, the continuous states are frozen for that
% evaluation while raw loads/residuals remain visible and valid stays false.

setup(block);
end

function setup(block)
block.NumDialogPrms = 1;
block.DialogPrmsTunable = {'Nontunable'};

block.NumInputPorts = 1;
block.NumOutputPorts = 1;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;

block.InputPort(1).Dimensions = 7;
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = true;

block.OutputPort(1).Dimensions = 33;
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';

block.NumContStates = 16;
block.SampleTimes = [0 0];
block.SimStateCompliance = 'DefaultSimState';

block.RegBlockMethod('CheckParameters', @CheckParameters);
block.RegBlockMethod('InitializeConditions', @InitializeConditions);
block.RegBlockMethod('Outputs', @Outputs);
block.RegBlockMethod('Derivatives', @Derivatives);
block.RegBlockMethod('Projection', @Projection);
block.RegBlockMethod('Terminate', @Terminate);
end

function CheckParameters(block)
normalizePlant(block.DialogPrm(1).Data);
end

function InitializeConditions(block)
p = normalizePlant(block.DialogPrm(1).Data);
block.ContStates.Data = p.x0;
end

function Outputs(block)
p = normalizePlant(block.DialogPrm(1).Data);
x = block.ContStates.Data(:);
u = block.InputPort(1).Data(:);
ev = evaluatePlant(x, u, p);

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
    double(ev.iterations)];
end

function Derivatives(block)
p = normalizePlant(block.DialogPrm(1).Data);
x = block.ContStates.Data(:);
u = block.InputPort(1).Data(:);
ev = evaluatePlant(x, u, p);
block.Derivatives.Data = ev.dx;
end

function Projection(block)
% Enforce the steering position/rate invariant after each solver step.
p = normalizePlant(block.DialogPrm(1).Data);
x = block.ContStates.Data(:);

x(15) = clampValue(x(15), -p.deltaMax, p.deltaMax);
x(16) = clampValue(x(16), -p.deltaRateMax, p.deltaRateMax);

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

function ev = evaluatePlant(x, u, p)
vx = x(4);
vy = x(5);
yawRate = x(6);
omega = x(7:10);
alphaEffective = x(11:14);

deltaState = x(15);
deltaRateState = x(16);
delta = clampValue(deltaState, -p.deltaMax, p.deltaMax);
deltaRate = clampValue(deltaRateState, ...
    -p.deltaRateMax, p.deltaRateMax);

L = p.lf + p.lr;
[deltaRL, deltaRR] = rearAckermann(delta, L, p.tr);
wheelAngle = [0; 0; deltaRL; deltaRR];
wheelX = [p.lf; p.lf; -p.lr; -p.lr];
wheelY = [p.tf/2; -p.tf/2; p.tr/2; -p.tr/2];

vix = vx - yawRate .* wheelY;
viy = vy + yawRate .* wheelX;
cosDelta = cos(wheelAngle);
sinDelta = sin(wheelAngle);
Vx = vix .* cosDelta + viy .* sinDelta;
Vy = -vix .* sinDelta + viy .* cosDelta;

% Forward-operation regularization. It removes atan2(0,0), but it does
% not make reverse operation physically valid; vLongMin is a validity gate.
VxRegularized = sqrt(Vx.^2 + p.vEps.^2);
alphaInstantaneous = atan2(Vy, VxRegularized);

slipDenominator = max([abs(Vx), ...
    abs(p.wheelRadius .* omega), ...
    p.vEps .* ones(4, 1)], [], 2);
kappa = (p.wheelRadius .* omega - Vx) ./ slipDenominator;

muXInput = u(6);
muYInput = u(7);
muXSafe = max(muXInput, p.muMin);
muYSafe = max(muYInput, p.muMin);

algebra = solveImplicitAcceleration(alphaEffective, kappa, ...
    wheelAngle, wheelX, wheelY, u(3), u(4), ...
    muXSafe, muYSafe, p);

ax = algebra.acceleration(1);
ay = algebra.acceleration(2);
yawMoment = sum(wheelX .* algebra.FYBody - ...
    wheelY .* algebra.FXBody) + u(5);
yawAcceleration = yawMoment / p.Iz;

omegaTorque = [0.5*u(1); 0.5*u(1); 0; 0];
rollingResistanceTorque = p.cRr .* algebra.FzSafe .* ...
    p.wheelRadius .* tanh(omega ./ p.omegaRr);
omegaDot = (omegaTorque - p.wheelRadius .* algebra.Fx - ...
    rollingResistanceTorque) ./ p.wheelInertia;

alphaEffectiveDot = (VxRegularized ./ p.sigmaAlpha) .* ...
    (alphaInstantaneous - alphaEffective);

[deltaDot, deltaDDot] = steeringDynamics( ...
    delta, deltaRate, u(2), p);

psi = x(3);
dx = zeros(16, 1);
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

finiteInputs = all(isfinite(u));
finiteEvaluation = all(isfinite([dx; algebra.FzRaw; ...
    algebra.Fx; algebra.Fy; ax; ay; algebra.residual]));
positiveFriction = isfinite(muXInput) && isfinite(muYInput) && ...
    muXInput > p.muMin && muYInput > p.muMin;
forwardOperation = all(Vx > p.vLongMin);
alphaInRange = all(abs(alphaEffective) < p.alphaValidMax);
steeringInRange = abs(deltaState) <= ...
    p.deltaMax + p.projectionTolerance && ...
    abs(deltaRateState) <= ...
    p.deltaRateMax + p.projectionTolerance;

valid = finiteInputs && finiteEvaluation && positiveFriction && ...
    forwardOperation && alphaInRange && steeringInRange && ...
    algebra.loadValid && algebra.converged;
if ~valid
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
end

function algebra = solveImplicitAcceleration(alphaEffective, kappa, ...
        wheelAngle, wheelX, wheelY, Fdx, Fdy, muX, muY, p)
% Simultaneous damped Newton solution of the two acceleration equations.
% A finite-difference 2-by-2 Jacobian and backtracking are used; a damped
% fixed-point step is the fallback when the local Newton step is unsuitable.
aTrial = [Fdx/p.m; Fdy/p.m];
converged = false;
residual = inf;
iterations = 0;

for iteration = 1:p.implicitMaxIterations
    force = forceAtAcceleration(aTrial, alphaEffective, kappa, ...
        wheelAngle, wheelX, wheelY, Fdx, Fdy, muX, muY, p);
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
            Fdx, Fdy, muX, muY, p);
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
                Fdx, Fdy, muX, muY, p);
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
        wheelAngle, wheelX, wheelY, Fdx, Fdy, muX, muY, p)
L = p.lf + p.lr;
frontAxleLoad = p.m*p.g*p.lr/L - p.m*aTrial(1)*p.hG/L;
rearAxleLoad = p.m*p.g*p.lf/L + p.m*aTrial(1)*p.hG/L;
lateralMoment = p.m*aTrial(2)*p.hG;

frontTransfer = p.lambdaF*lateralMoment/p.tf;
rearTransfer = (1-p.lambdaF)*lateralMoment/p.tr;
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
    (sum(FXBody) + Fdx)/p.m; ...
    (sum(FYBody) + Fdy)/p.m];
force.FzRaw = FzRaw;
force.FzSafe = FzSafe;
force.Fx = Fx;
force.Fy = Fy;
force.FXBody = FXBody;
force.FYBody = FYBody;

% Keep these arguments explicit in this function signature: their presence
% documents that all four contact positions share this force evaluation.
if isempty(wheelX) || isempty(wheelY)
    error('PFCS:plant_known_sfun:InternalGeometry', ...
        'Wheel geometry must contain four contact positions.');
end
end

function [deltaRL, deltaRR] = rearAckermann(delta, L, rearTrack)
% Robust atan2 form of ideal rear-axle Ackermann geometry.
numerator = L*sin(delta);
deltaRL = atan2(numerator, ...
    L*cos(delta) + 0.5*rearTrack*sin(delta));
deltaRR = atan2(numerator, ...
    L*cos(delta) - 0.5*rearTrack*sin(delta));
end

function [deltaDot, deltaDDot] = steeringDynamics( ...
        delta, deltaRate, deltaCommand, p)
deltaCommand = clampValue(deltaCommand, -p.deltaMax, p.deltaMax);
deltaDot = deltaRate;
deltaDDot = p.steerWn^2*(deltaCommand-delta) - ...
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

function p = normalizePlant(raw)
if ~isstruct(raw) || ~isscalar(raw)
    error('PFCS:plant_known_sfun:InvalidPlant', ...
        'The dialog parameter must be a scalar PFCS.plant struct.');
end

required = { ...
    'm','Iz','lf','lr','tf','tr','hG','g', ...
    'wheelRadius','wheelInertia','Ckappa','Calpha0','Fz0', ...
    'loadExponent','sigmaAlpha','cRr','omegaRr', ...
    'vEps','FzMin','lambdaF', ...
    'steerWn','steerZeta','deltaMax','deltaRateMax', ...
    'implicitTolerance','implicitMaxIterations', ...
    'implicitRelaxation','x0'};
for i = 1:numel(required)
    if ~isfield(raw, required{i})
        error('PFCS:plant_known_sfun:MissingPlantField', ...
            'PFCS.plant.%s is required.', required{i});
    end
end

p = raw;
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
    'm','Iz','lf','lr','tf','tr','hG','g', ...
    'vEps','FzMin','lambdaF','steerWn','steerZeta', ...
    'deltaMax','deltaRateMax','implicitTolerance', ...
    'implicitMaxIterations','implicitRelaxation'};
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
        numel(p.x0) ~= 16 || any(~isfinite(p.x0(:)))
    error('PFCS:plant_known_sfun:InvalidInitialState', ...
        'PFCS.plant.x0 must contain 16 finite real values.');
end
p.x0 = double(p.x0(:));

mustBeStrictlyPositive(p.m, 'm');
mustBeStrictlyPositive(p.Iz, 'Iz');
mustBeStrictlyPositive(p.lf, 'lf');
mustBeStrictlyPositive(p.lr, 'lr');
mustBeStrictlyPositive(p.tf, 'tf');
mustBeStrictlyPositive(p.tr, 'tr');
mustBeNonnegative(p.hG, 'hG');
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
mustBeStrictlyPositive(p.implicitTolerance, 'implicitTolerance');
mustBeStrictlyPositive(p.muMin, 'muMin');
mustBeNonnegative(p.vLongMin, 'vLongMin');
mustBeNonnegative(p.projectionTolerance, 'projectionTolerance');
mustBeStrictlyPositive(p.implicitDifferenceStep, ...
    'implicitDifferenceStep');

if any(p.Calpha0 >= 0)
    error('PFCS:plant_known_sfun:InvalidCorneringSlope', ...
        'Every per-wheel Calpha0 must be strictly negative.');
end
if p.lambdaF < 0 || p.lambdaF > 1
    error('PFCS:plant_known_sfun:InvalidLoadSplit', ...
        'lambdaF must lie in [0,1].');
end
if p.implicitRelaxation <= 0 || p.implicitRelaxation > 1
    error('PFCS:plant_known_sfun:InvalidImplicitRelaxation', ...
        'implicitRelaxation must lie in (0,1].');
end
if p.implicitMaxIterations < 1 || ...
        p.implicitMaxIterations ~= floor(p.implicitMaxIterations)
    error('PFCS:plant_known_sfun:InvalidImplicitIterations', ...
        'implicitMaxIterations must be a positive integer.');
end
if p.implicitLineSearchSteps < 1 || ...
        p.implicitLineSearchSteps ~= floor(p.implicitLineSearchSteps)
    error('PFCS:plant_known_sfun:InvalidLineSearchIterations', ...
        'implicitLineSearchSteps must be a positive integer.');
end
if p.deltaMax >= pi/2
    error('PFCS:plant_known_sfun:InvalidSteeringLimit', ...
        'deltaMax must be less than pi/2.');
end
if p.alphaValidMax <= 0 || p.alphaValidMax >= pi/2
    error('PFCS:plant_known_sfun:InvalidAlphaLimit', ...
        'alphaValidMax must lie in (0,pi/2).');
end

L = p.lf + p.lr;
minimumAckermannDenominator = L*cos(p.deltaMax) - ...
    0.5*p.tr*abs(sin(p.deltaMax));
if minimumAckermannDenominator <= 0
    error('PFCS:plant_known_sfun:AckermannSingularity', ...
        'Geometry and deltaMax permit an Ackermann denominator singularity.');
end

staticLoads = [ ...
    p.m*p.g*p.lr/(2*L); ...
    p.m*p.g*p.lr/(2*L); ...
    p.m*p.g*p.lf/(2*L); ...
    p.m*p.g*p.lf/(2*L)];
if any(staticLoads <= p.FzMin)
    error('PFCS:plant_known_sfun:InvalidFzMinimum', ...
        'FzMin must be below all four static wheel loads.');
end
if abs(p.x0(15)) > p.deltaMax || ...
        abs(p.x0(16)) > p.deltaRateMax
    error('PFCS:plant_known_sfun:InvalidInitialSteering', ...
        'Initial delta and deltaDot must respect their limits.');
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
    error('PFCS:plant_known_sfun:InvalidFourVector', ...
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
    error('PFCS:plant_known_sfun:InvalidScalar', ...
        'PFCS.plant.%s must be a finite real scalar.', name);
end
end

function mustBeStrictlyPositive(value, name)
if any(value <= 0)
    error('PFCS:plant_known_sfun:NonpositiveValue', ...
        'PFCS.plant.%s must be strictly positive.', name);
end
end

function mustBeNonnegative(value, name)
if any(value < 0)
    error('PFCS:plant_known_sfun:NegativeValue', ...
        'PFCS.plant.%s must be nonnegative.', name);
end
end

function value = clampValue(value, lowerBound, upperBound)
value = min(max(value, lowerBound), upperBound);
end
