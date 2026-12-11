function [residual, J, rollout] = mhe_sensitive_objective(w, map, win, ...
    arrival, rows, mcfg, scfg, computeJacobian)
%MHE_SENSITIVE_OBJECTIVE Window residual plus exact forward-sensitivity Jacobian.
%
% Declared only for the measured-steer input model
% (runtime.steeringModelId = "STEER_MEASUREMENT_INPUT") together with
% runtime.jacobianMethod = "FORWARD_SENSITIVITY".  The six body states
% [X;Y;psi;vx;vy;r] are integrated with the calibrated measured steering
% angle as a causal ZOH input; the steering channel contributes no residual
% rows.  The Jacobian is the derivative of the residual with respect to the
% decision w = [x0; eta; d], obtained by integrating the variational
% equations (RK4 on the linearized system evaluated at the RK4 stage
% states) alongside the state in ONE pass over the window.  The rho
% sensitivity columns are propagated only when the mode actually carries a
% parameter decision, which keeps the M0 Jacobian at 9 columns.
%
% Outputs: residual alone, [residual, J] for lsqnonlin with
% SpecifyObjectiveGradient, and rollout as an optional third output for the
% seed/trajectory checks in mhe_core_solve.

if nargin < 8 || isempty(computeJacobian)
    computeJacobian = nargout >= 2;
end
if ~(isscalar(computeJacobian) && (islogical(computeJacobian) || ...
        (isnumeric(computeJacobian) && isfinite(computeJacobian))))
    error('PFCS:MHESensitive:JacobianRequest', ...
        'computeJacobian must be a finite logical scalar.');
end
computeJacobian = logical(computeJacobian);

if string(mcfg.runtime.steeringModelId) ~= "STEER_MEASUREMENT_INPUT" || ...
        string(mcfg.runtime.jacobianMethod) ~= "FORWARD_SENSITIVITY"
    error('PFCS:MHESensitive:Declaration', ...
        'The sensitive objective requires the declared measured-steer input model and sensitivity Jacobian.');
end
if mcfg.stateCount ~= 6
    error('PFCS:MHESensitive:StateCount', ...
        'The measured-steer input model must carry six body states.');
end

x0 = w(map.xIndex);
eta = w(map.etaIndex);
rho = map.T * eta;
d = w(map.dIndex);
theta = mcfg.theta0 + diag(abs(mcfg.theta0)) * rho;

validateWindow(win);
if any(string([win.events.name]) == "steer")
    error('PFCS:MHESensitive:SteerRow', ...
        'The steering channel is a causal input and must not contribute residual rows.');
end

nEvent = numel(win.events);
nData = numel(rows.value);
zPred = zeros(nData, 1);
if computeJacobian
    Jdata = zeros(nData, map.decisionLength);
    np = numel(map.etaIndex);
    C = decisionToStateMap(map, abs(mcfg.theta0), np);
end

rollout.eventStates = zeros(6, nEvent);
rollout.eventTimes = zeros(nEvent, 1);

% ---- one integration pass over the window with inline derivatives ----
theta0 = mcfg.theta0;
Dtheta = abs(theta0);
aF = mcfg.aFront;
aR = mcfg.aRear;
vxFloor = mcfg.vxFloor;
historyT = win.steerHistory.t(:);
historyU = win.steerHistory.u(:);
dt = win.dtIntegrate;
x = x0;
if computeJacobian
    Phi = [eye(6), zeros(6, 3 + 4 * (np > 0))]; % z = [x0; rho?; d]
end
t = win.tStart;
kEvent = 1;
kInput = find(historyT > t + 1e-12, 1, 'first');
rowCursor = 0;

while kEvent <= nEvent
    tEvent = win.events(kEvent).t;
    if tEvent < t - 1e-12 * max([1, abs(t), abs(tEvent)])
        error('PFCS:MHESensitive:EventOrder', ...
            'Measurement events are not in nondecreasing time order.');
    end
    if tEvent > t + 1e-12 * max([1, abs(t)])
        h = min(dt, tEvent - t);
        if ~isempty(kInput)
            h = min(h, historyT(kInput) - t);
        end
        if ~(h > 0)
            error('PFCS:MHESensitive:StepCollapse', ...
                'Integration step collapsed at t=%.17g.', t);
        end
        if computeJacobian
            [x, Phi] = stepSensitive(x, Phi, t, h, rho, d, historyT, ...
                historyU, kInput, theta0, Dtheta, aF, aR, vxFloor);
        else
            x = stepState(x, t, h, rho, d, historyT, historyU, kInput, ...
                theta0, Dtheta, aF, aR, vxFloor);
        end
        t = t + h;
        if ~isempty(kInput) && historyT(kInput) <= t + 1e-12
            kInput = kInput + 1;
            if kInput > numel(historyT)
                kInput = [];
            end
        end
        continue;
    end

    % Sample this event (all events at this time are consumed in order).
    event = win.events(kEvent);
    [value, H] = sampleEvent(x, event, scfg, mcfg);
    comp = event.components(:);
    n = numel(comp);
    zPred(rowCursor + 1:rowCursor + n) = value(comp);
    if computeJacobian
        Jdata(rowCursor + 1:rowCursor + n, :) = H(comp, :) * Phi * C;
    end
    rowCursor = rowCursor + n;
    rollout.eventStates(:, kEvent) = x;
    rollout.eventTimes(kEvent) = t;
    kEvent = kEvent + 1;
end

% Continue the same causal rollout to the tick for the published estimate.
while t < win.tTick - 1e-12
    h = min(dt, win.tTick - t);
    if ~isempty(kInput)
        h = min(h, historyT(kInput) - t);
    end
    if ~(h > 0)
        error('PFCS:MHESensitive:StepCollapse', ...
            'Integration step collapsed at t=%.17g.', t);
    end
    if computeJacobian
        [x, Phi] = stepSensitive(x, Phi, t, h, rho, d, historyT, ...
            historyU, kInput, theta0, Dtheta, aF, aR, vxFloor);
    else
        x = stepState(x, t, h, rho, d, historyT, historyU, kInput, ...
            theta0, Dtheta, aF, aR, vxFloor);
    end
    t = t + h;
    if ~isempty(kInput) && historyT(kInput) <= t + 1e-12
        kInput = kInput + 1;
        if kInput > numel(historyT)
            kInput = [];
        end
    end
end
rollout.xTick = x;
rollout.tTick = win.tTick;
rollout.theta = theta;
rollout.disturbance = d;

if rowCursor ~= nData
    error('PFCS:MHESensitive:RowCount', ...
        'Predicted %d measurement rows but the window declares %d.', ...
        rowCursor, nData);
end

difference = zPred - rows.value;
difference(rows.isAngle) = atan2(sin(difference(rows.isAngle)), ...
    cos(difference(rows.isAngle)));
dataResidual = difference ./ rows.sigma;
if computeJacobian
    Jdata = Jdata ./ rows.sigma;
end

if arrival.initialized
    priorResidual = (w - map.prior) ./ sqrt(map.priorVariance);
    Jprior = diag(1 ./ sqrt(map.priorVariance));
else
    priorIndex = [map.etaIndex; map.dIndex];
    priorResidual = (w(priorIndex) - map.prior(priorIndex)) ./ ...
        sqrt(map.priorVariance(priorIndex));
    Jprior = zeros(numel(priorIndex), map.decisionLength);
    Jprior(:, priorIndex) = diag(1 ./ sqrt(map.priorVariance(priorIndex)));
end

residual = [dataResidual; priorResidual];
if any(~isfinite(residual))
    error('PFCS:MHECore:ResidualFinite', ...
        'The MHE residual contains NaN or Inf.');
end
if computeJacobian
    J = [Jdata; Jprior];
    if any(~isfinite(J(:)))
        error('PFCS:MHECore:ResidualFinite', ...
            'The MHE sensitivity Jacobian contains NaN or Inf.');
    end
else
    J = zeros(0, map.decisionLength);
end
end

function [x, Phi] = stepSensitive(x, Phi, t, h, rho, d, historyT, ...
    historyU, kInput, theta0, Dtheta, aF, aR, vxFloor)
% One RK4 step on the state plus the linearized system, with the RHS and
% its exact derivatives inlined.  The ZOH steer input is read through the
% incremental change index with the same value semantics as the previous
% find-based lookup, so the state trajectory is unchanged: the step is
% clipped at the next input change, hence the midpoint still holds the
% current value and the endpoint takes the new value only when the step
% lands exactly on the change.
if isempty(kInput)
    iu = numel(historyT);
    u0 = historyU(iu);
    uEnd = u0;
else
    iu = kInput - 1;
    u0 = historyU(iu);
    if t + h >= historyT(kInput) - 1e-12
        uEnd = historyU(kInput);
    else
        uEnd = u0;
    end
end
uHalf = u0;
[k1, A1, B1] = rhsDerivatives(x, rho, d, u0, theta0, Dtheta, aF, aR, ...
    vxFloor);
[k2, A2, B2] = rhsDerivatives(x + h/2*k1, rho, d, uHalf, theta0, ...
    Dtheta, aF, aR, vxFloor);
[k3, A3, B3] = rhsDerivatives(x + h/2*k2, rho, d, uHalf, theta0, ...
    Dtheta, aF, aR, vxFloor);
[k4, A4, B4] = rhsDerivatives(x + h*k3, rho, d, uEnd, theta0, Dtheta, ...
    aF, aR, vxFloor);

nRho = size(Phi, 2) - 9;               % 0 or 4 rho columns
Bpad1 = [zeros(6, 6), B1(:, 1:nRho), B1(:, 5:7)];
Bpad2 = [zeros(6, 6), B2(:, 1:nRho), B2(:, 5:7)];
Bpad3 = [zeros(6, 6), B3(:, 1:nRho), B3(:, 5:7)];
Bpad4 = [zeros(6, 6), B4(:, 1:nRho), B4(:, 5:7)];
Kp1 = A1*Phi + Bpad1;
Kp2 = A2*(Phi + h/2*Kp1) + Bpad2;
Kp3 = A3*(Phi + h/2*Kp2) + Bpad3;
Kp4 = A4*(Phi + h*Kp3) + Bpad4;
x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
Phi = Phi + h/6*(Kp1 + 2*Kp2 + 2*Kp3 + Kp4);
end

function x = stepState(x, t, h, rho, d, historyT, historyU, kInput, ...
        theta0, Dtheta, aF, aR, vxFloor)
%STEPSTATE Exact state portion of stepSensitive without variational work.
% The input-change and RK4 stage semantics are intentionally identical.
if isempty(kInput)
    iu = numel(historyT);
    u0 = historyU(iu);
    uEnd = u0;
else
    iu = kInput - 1;
    u0 = historyU(iu);
    if t + h >= historyT(kInput) - 1e-12
        uEnd = historyU(kInput);
    else
        uEnd = u0;
    end
end
uHalf = u0;
[k1, ~, ~] = rhsDerivatives(x, rho, d, u0, theta0, Dtheta, aF, aR, ...
    vxFloor);
[k2, ~, ~] = rhsDerivatives(x + h/2*k1, rho, d, uHalf, theta0, ...
    Dtheta, aF, aR, vxFloor);
[k3, ~, ~] = rhsDerivatives(x + h/2*k2, rho, d, uHalf, theta0, ...
    Dtheta, aF, aR, vxFloor);
[k4, ~, ~] = rhsDerivatives(x + h*k3, rho, d, uEnd, theta0, Dtheta, ...
    aF, aR, vxFloor);
x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end

function [f, A, B] = rhsDerivatives(x, rho, d, u, theta0, Dtheta, aF, ...
    aR, vxFloor)
% Six-state body RHS with the measured steering angle as the causal input,
% plus its exact derivatives.  theta = theta0 + diag(|theta0|) * rho, so the
% rho derivative folds the |theta0| scale into B.
theta = theta0 + Dtheta .* rho;

psi = x(3);
vx = x(4);
vy = x(5);
r = x(6);
delta = u;

vxSafe = max(vx, vxFloor);
gvx = double(vx > vxFloor);
uF = vy + aF * r;
vF = vxSafe;
uR = vy - aR * r;
vR = vxSafe;
sF = 1 / (uF*uF + vF*vF);
sR = 1 / (uR*uR + vR*vR);
alphaFront = atan2(uF, vF);
alphaRear = atan2(uR, vR) - delta;
cosDelta = cos(delta);

cpsi = cos(psi);
spsi = sin(psi);

f = zeros(6, 1);
f(1) = vx*cpsi - vy*spsi;
f(2) = vx*spsi + vy*cpsi;
f(3) = r;
f(4) = vy*r + d(3);
f(5) = theta(1)*alphaFront + theta(2)*alphaRear*cosDelta - vx*r + d(1);
f(6) = theta(3)*alphaFront - theta(4)*alphaRear*cosDelta + d(2);

dAF_dvx = -uF*sF*gvx;
dAF_dvy = vF*sF;
dAF_dr = aF*vF*sF;
dAR_dvx = -uR*sR*gvx;
dAR_dvy = vR*sR;
dAR_dr = -aR*vR*sR;

A = zeros(6, 6);
A(1, 3) = -vx*spsi - vy*cpsi;
A(1, 4) = cpsi;
A(1, 5) = -spsi;
A(2, 3) = vx*cpsi - vy*spsi;
A(2, 4) = spsi;
A(2, 5) = cpsi;
A(3, 6) = 1;
A(4, 5) = r;
A(4, 6) = vy;
A(5, 4) = theta(1)*dAF_dvx + theta(2)*dAR_dvx*cosDelta - r;
A(5, 5) = theta(1)*dAF_dvy + theta(2)*dAR_dvy*cosDelta;
A(5, 6) = theta(1)*dAF_dr + theta(2)*dAR_dr*cosDelta - vx;
A(6, 4) = theta(3)*dAF_dvx - theta(4)*dAR_dvx*cosDelta;
A(6, 5) = theta(3)*dAF_dvy - theta(4)*dAR_dvy*cosDelta;
A(6, 6) = theta(3)*dAF_dr - theta(4)*dAR_dr*cosDelta;

% B = df/d[rho; d], columns 1:4 = rho, 5:7 = d.
B = zeros(6, 7);
B(4, 7) = 1;
B(5, 1) = alphaFront*Dtheta(1);
B(5, 2) = alphaRear*cosDelta*Dtheta(2);
B(5, 5) = 1;
B(6, 3) = alphaFront*Dtheta(3);
B(6, 4) = -alphaRear*cosDelta*Dtheta(4);
B(6, 6) = 1;
end

function [value, H] = sampleEvent(x, event, scfg, mcfg)
% Same physical map as sensor_measurement_model (with the structural
% reference station offset mcfg.xRef), plus the exact state Jacobian.
switch string(event.name)
    case "gnss"
        dxA = scfg.antennaX - mcfg.xRef;
        aY = scfg.antennaY;
        cpsi = cos(x(3));
        spsi = sin(x(3));
        Xa = x(1) + dxA*cpsi - aY*spsi;
        Ya = x(2) + dxA*spsi + aY*cpsi;
        vxA = x(4) - x(6)*aY;
        vyA = x(5) + x(6)*dxA;
        VX = vxA*cpsi - vyA*spsi;
        VY = vxA*spsi + vyA*cpsi;
        value = [Xa; Ya; x(3); VX; VY];
        H = zeros(5, 6);
        H(1, 1) = 1;
        H(1, 3) = -dxA*spsi - aY*cpsi;
        H(2, 2) = 1;
        H(2, 3) = dxA*cpsi - aY*spsi;
        H(3, 3) = 1;
        H(4, 3) = -VY;
        H(4, 4) = cpsi;
        H(4, 5) = -spsi;
        H(4, 6) = -aY*cpsi - dxA*spsi;
        H(5, 3) = VX;
        H(5, 4) = spsi;
        H(5, 5) = cpsi;
        H(5, 6) = -aY*spsi + dxA*cpsi;
    case "imu"
        if any(event.components(:) > 1)
            error('PFCS:MHESensitive:ImuComponents', ...
                'The sensitivity objective supports only the declared baseline IMU component (yaw rate).');
        end
        % Only the yaw-rate component is declared for identification, so
        % the accelerometer entries are never selected and stay unfilled.
        value = [x(6); 0; 0];
        H = zeros(3, 6);
        H(1, 6) = 1;
    case "steer"
        error('PFCS:MHESensitive:SteerChannel', ...
            'The steering channel is a causal input and produces no measurement rows.');
    otherwise
        error('PFCS:MHESensitive:Channel', ...
            'Unknown sensor channel "%s".', string(event.name));
end
end

function C = decisionToStateMap(map, Dtheta, np)
% z = [x0; rho?; d] = C * w with w = [x0; eta; d] and rho = T*eta.
nz = 6 + 4 * (np > 0) + 3;
C = zeros(nz, map.decisionLength);
C(1:6, map.xIndex) = eye(6);
if np > 0
    C(7:10, map.etaIndex) = diag(Dtheta) * map.T;
end
C(end - 2:end, map.dIndex) = eye(3);
if np > 0 && any(size(map.T) ~= [4, np])
    error('PFCS:MHESensitive:ReductionMap', ...
        'The reduction map does not match the declared parameter dimension.');
end
end

function validateWindow(win)
% Fail-closed causality re-check on the window actually handed in, mirroring
% the contract enforced by mhe_window_measurements.
if ~isstruct(win) || ~isfield(win, 'tTick') || ~isfield(win, 'events') || ...
        ~isfield(win, 'tStart') || ~isfield(win, 'dtIntegrate') || ...
        ~isfield(win, 'steerHistory')
    error('PFCS:MHESensitive:Window', ...
        'The sensitive objective requires a complete causal window with a steer-input history.');
end
tAvail = [win.events.tAvail];
tSample = [win.events.t];
if any(~isfinite(tAvail)) || any(~isfinite(tSample))
    error('PFCS:MHESensitive:Window', ...
        'A window event carries a non-finite time stamp.');
end
if any(tAvail > win.tTick + 1e-12) || any(tAvail < tSample - 1e-12)
    error('PFCS:MHESensitive:Window', ...
        'A window event violates the causal availability contract.');
end
if any(tSample < win.tStart - 1e-12) || any(tSample > win.tTick + 1e-12)
    error('PFCS:MHESensitive:Window', ...
        'A window event lies outside [tStart, tTick].');
end
if win.tStart < win.steerHistory.t(1) - 1e-12
    error('PFCS:MHESensitive:Window', ...
        'The window starts before the first recorded steer input: back-fill is acausal.');
end
end
