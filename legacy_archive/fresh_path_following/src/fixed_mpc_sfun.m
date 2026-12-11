function fixed_mpc_sfun(block)
%FIXED_MPC_SFUN Discrete fixed-parameter rear-steering MPC smoke baseline.
%
% Input:
%   [ey; epsi; vy; r; vx; kappa_ref]
%
% Output:
%   [delta_cmd; solve_ok; J]
%
% Sign convention:
%   x-forward, y-left, positive yaw/curvature to the left.
%   Positive delta_cmd steers the rear wheels to the left and therefore
%   produces a negative direct yaw moment. Cf and Cr are derivatives
%   dFy/dalpha and MUST be negative.
%
% Required PFCS.ctrl fields:
%   Ts, N, m, Iz, lf, lr, Cf, Cr, Q, R, Rd,
%   delta_min, delta_max, delta_rate_max, vx_min
%
% Optional PFCS.ctrl fields:
%   Qf                 terminal weight, default Q
%   delta_init         initial previous command, default 0
%   fail_return_rate   failed-solve return rate [rad/s], default
%                      delta_rate_max; set to zero for strict hold
%   qp_regularization  Hessian regularization, default 1e-9

setup(block);
end

function setup(block)
ctrl = readControllerConfiguration();

block.NumDialogPrms = 0;
block.NumInputPorts = 1;
block.NumOutputPorts = 1;

block.SetPreCompInpPortInfoToDynamic;
block.InputPort(1).Dimensions = 6;
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode = 'Sample';

block.SetPreCompOutPortInfoToDynamic;
block.OutputPort(1).Dimensions = 3;
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';
block.OutputPort(1).SamplingMode = 'Sample';

block.SampleTimes = [ctrl.Ts 0];
block.SimStateCompliance = 'DefaultSimState';

block.RegBlockMethod('PostPropagationSetup', @PostPropagationSetup);
block.RegBlockMethod('InitializeConditions', @InitializeConditions);
block.RegBlockMethod('Outputs', @Outputs);
block.RegBlockMethod('Update', @Update);
end

function PostPropagationSetup(block)
% delta_prev is the actual discrete controller memory. delta_pending is
% staging memory so repeated Outputs evaluations do not alter delta_prev.
block.NumDworks = 2;

block.Dwork(1).Name = 'delta_prev';
block.Dwork(1).Dimensions = 1;
block.Dwork(1).DatatypeID = 0;
block.Dwork(1).Complexity = 'Real';
block.Dwork(1).UsedAsDiscState = true;

block.Dwork(2).Name = 'delta_pending';
block.Dwork(2).Dimensions = 1;
block.Dwork(2).DatatypeID = 0;
block.Dwork(2).Complexity = 'Real';
block.Dwork(2).UsedAsDiscState = false;
end

function InitializeConditions(block)
ctrl = readControllerConfiguration();
delta0 = clamp(ctrl.delta_init, ctrl.delta_min, ctrl.delta_max);
block.Dwork(1).Data = delta0;
block.Dwork(2).Data = delta0;
end

function Outputs(block)
ctrl = readControllerConfiguration();
measurement = double(block.InputPort(1).Data(:));
deltaPrev = double(block.Dwork(1).Data);

if all(isfinite(measurement)) && isfinite(deltaPrev) && measurement(5) >= 0
    [deltaCmd, solveOk, cost] = ...
        solveFixedHorizonQp(measurement, deltaPrev, ctrl);
else
    [deltaCmd, solveOk, cost] = failedSolveCommand(deltaPrev, ctrl);
end

block.Dwork(2).Data = deltaCmd;
block.OutputPort(1).Data = [deltaCmd; solveOk; cost];
end

function Update(block)
block.Dwork(1).Data = block.Dwork(2).Data;
end

function [deltaCmd, solveOk, cost] = ...
        solveFixedHorizonQp(measurement, deltaPrev, ctrl)
ey = measurement(1);
epsi = wrapAngle(measurement(2));
vy = measurement(3);
yawRate = measurement(4);
vx = max(measurement(5), ctrl.vx_min);
kappaRef = measurement(6);

x0 = [ey; epsi; vy; yawRate];
[Ad, Bd, gd] = discreteRearSteerModel(vx, kappaRef, ctrl);
[Sx, Su, Sg] = predictionMatrices(Ad, Bd, gd, ctrl.N);

Qbar = kron(eye(ctrl.N), ctrl.Q);
terminalRows = (ctrl.N - 1) * 4 + (1:4);
Qbar(terminalRows, terminalRows) = ctrl.Qf;
Rbar = ctrl.R * eye(ctrl.N);
Rdbar = ctrl.Rd * eye(ctrl.N);

D = eye(ctrl.N) - diag(ones(ctrl.N - 1, 1), -1);
dPrevious = [deltaPrev; zeros(ctrl.N - 1, 1)];
xFree = Sx * x0 + Sg;

H = 2 * (Su' * Qbar * Su + Rbar + D' * Rdbar * D);
H = 0.5 * (H + H') + ctrl.qp_regularization * eye(ctrl.N);
f = 2 * (Su' * Qbar * xFree - D' * Rdbar * dPrevious);

deltaStep = ctrl.delta_rate_max * ctrl.Ts;
stepBound = deltaStep * ones(ctrl.N, 1);
Aineq = [D; -D];
bineq = [stepBound + dPrevious; stepBound - dPrevious];
lb = ctrl.delta_min * ones(ctrl.N, 1);
ub = ctrl.delta_max * ones(ctrl.N, 1);
initialGuess = clamp(deltaPrev, ctrl.delta_min, ctrl.delta_max) ...
    * ones(ctrl.N, 1);

solution = [];
exitFlag = -Inf;
if exist('quadprog', 'file') == 2
    try
        options = qpOptions();
        [solution, ~, exitFlag] = quadprog( ...
            H, f, Aineq, bineq, [], [], lb, ub, initialGuess, options);
    catch
        solution = [];
        exitFlag = -Inf;
    end
end

if exitFlag > 0 && numel(solution) == ctrl.N ...
        && all(isfinite(solution))
    deltaCmd = solution(1);
    deltaCmd = clamp(deltaCmd, deltaPrev - deltaStep, ...
        deltaPrev + deltaStep);
    deltaCmd = clamp(deltaCmd, ctrl.delta_min, ctrl.delta_max);

    predictedState = xFree + Su * solution;
    deltaIncrement = D * solution - dPrevious;
    cost = predictedState' * Qbar * predictedState ...
        + solution' * Rbar * solution ...
        + deltaIncrement' * Rdbar * deltaIncrement;
    solveOk = 1;
else
    [deltaCmd, solveOk, cost] = failedSolveCommand(deltaPrev, ctrl);
end
end

function [Ad, Bd, gd] = discreteRearSteerModel(vx, kappaRef, ctrl)
% Low-speed fixed kinematic prediction used only for the first end-to-end
% Simulink smoke test. The controlled point is the front-axle center:
%
%   ey_dot    = vx*epsi
%   epsi_dot  = -(vx/L)*delta_r - vx*kappa_ref
%
% vy and r remain in the I/O contract for the later dynamic fixed-MPC and
% MHE-ANMPC model, but carry zero weight in this first smoke baseline.
Ac = zeros(4, 4);
Ac(1, 2) = vx;
Ac(3, 3) = -4;
Ac(4, 4) = -4;

Bc = [0; -vx/(ctrl.lf + ctrl.lr); 0; 0];
gc = [0; -vx * kappaRef; 0; 0];

% Exact ZOH discretization of both input and affine curvature term.
augmented = [Ac, Bc, gc; zeros(2, 6)];
transition = expm(augmented * ctrl.Ts);
Ad = transition(1:4, 1:4);
Bd = transition(1:4, 5);
gd = transition(1:4, 6);
end

function [Sx, Su, Sg] = predictionMatrices(Ad, Bd, gd, horizon)
nx = size(Ad, 1);
Sx = zeros(nx * horizon, nx);
Su = zeros(nx * horizon, horizon);
Sg = zeros(nx * horizon, 1);

powers = cell(horizon + 1, 1);
powers{1} = eye(nx);
for idx = 1:horizon
    powers{idx + 1} = Ad * powers{idx};
end

affineAccumulation = zeros(nx, 1);
for predictionStep = 1:horizon
    rows = (predictionStep - 1) * nx + (1:nx);
    Sx(rows, :) = powers{predictionStep + 1};
    affineAccumulation = Ad * affineAccumulation + gd;
    Sg(rows) = affineAccumulation;

    for controlStep = 1:predictionStep
        powerIndex = predictionStep - controlStep + 1;
        Su(rows, controlStep) = powers{powerIndex} * Bd;
    end
end
end

function [deltaCmd, solveOk, cost] = failedSolveCommand(deltaPrev, ctrl)
returnStep = ctrl.fail_return_rate * ctrl.Ts;
if abs(deltaPrev) <= returnStep
    deltaCmd = 0;
else
    deltaCmd = deltaPrev - sign(deltaPrev) * returnStep;
end
deltaCmd = clamp(deltaCmd, ctrl.delta_min, ctrl.delta_max);
solveOk = 0;
cost = NaN;
end

function options = qpOptions()
persistent cachedOptions
if isempty(cachedOptions)
    cachedOptions = optimoptions('quadprog', ...
        'Display', 'off', ...
        'Algorithm', 'active-set');
end
options = cachedOptions;
end

function ctrl = readControllerConfiguration()
if evalin('base', 'exist(''PFCS'', ''var'')') ~= 1
    error('PFCS:MissingConfiguration', ...
        'Base-workspace structure PFCS is required.');
end

PFCS = evalin('base', 'PFCS');
if ~isstruct(PFCS) || ~isfield(PFCS, 'ctrl') || ~isstruct(PFCS.ctrl)
    error('PFCS:MissingControllerConfiguration', ...
        'PFCS.ctrl must be a structure.');
end
ctrl = PFCS.ctrl;

required = {'Ts', 'N', 'm', 'Iz', 'lf', 'lr', 'Cf', 'Cr', ...
    'Q', 'R', 'Rd', 'delta_min', 'delta_max', ...
    'delta_rate_max', 'vx_min'};
for idx = 1:numel(required)
    if ~isfield(ctrl, required{idx})
        error('PFCS:MissingControllerParameter', ...
            'PFCS.ctrl.%s is required.', required{idx});
    end
end

if isvector(ctrl.Q) && numel(ctrl.Q) == 4
    ctrl.Q = diag(ctrl.Q(:));
end
if ~isfield(ctrl, 'Qf')
    ctrl.Qf = ctrl.Q;
elseif isvector(ctrl.Qf) && numel(ctrl.Qf) == 4
    ctrl.Qf = diag(ctrl.Qf(:));
end
if ~isfield(ctrl, 'control_point_offset')
    ctrl.control_point_offset = 0;
end
if ~isfield(ctrl, 'delta_init')
    ctrl.delta_init = 0;
end
if ~isfield(ctrl, 'fail_return_rate')
    ctrl.fail_return_rate = ctrl.delta_rate_max;
end
if ~isfield(ctrl, 'qp_regularization')
    ctrl.qp_regularization = 1e-9;
end

validateattributes(ctrl.Ts, {'double'}, ...
    {'real', 'finite', 'scalar', 'positive'}, mfilename, 'PFCS.ctrl.Ts');
validateattributes(ctrl.N, {'double'}, ...
    {'real', 'finite', 'scalar', 'integer', 'positive'}, ...
    mfilename, 'PFCS.ctrl.N');
validateattributes(ctrl.m, {'double'}, ...
    {'real', 'finite', 'scalar', 'positive'}, mfilename, 'PFCS.ctrl.m');
validateattributes(ctrl.Iz, {'double'}, ...
    {'real', 'finite', 'scalar', 'positive'}, mfilename, 'PFCS.ctrl.Iz');
validateattributes(ctrl.lf, {'double'}, ...
    {'real', 'finite', 'scalar', 'positive'}, mfilename, 'PFCS.ctrl.lf');
validateattributes(ctrl.lr, {'double'}, ...
    {'real', 'finite', 'scalar', 'positive'}, mfilename, 'PFCS.ctrl.lr');
validateattributes(ctrl.control_point_offset, {'double'}, ...
    {'real', 'finite', 'scalar', 'nonnegative'}, ...
    mfilename, 'PFCS.ctrl.control_point_offset');
validateattributes(ctrl.Cf, {'double'}, ...
    {'real', 'finite', 'scalar', '<', 0}, mfilename, 'PFCS.ctrl.Cf');
validateattributes(ctrl.Cr, {'double'}, ...
    {'real', 'finite', 'scalar', '<', 0}, mfilename, 'PFCS.ctrl.Cr');
validateattributes(ctrl.R, {'double'}, ...
    {'real', 'finite', 'scalar', 'nonnegative'}, mfilename, 'PFCS.ctrl.R');
validateattributes(ctrl.Rd, {'double'}, ...
    {'real', 'finite', 'scalar', 'nonnegative'}, mfilename, 'PFCS.ctrl.Rd');
validateattributes(ctrl.delta_min, {'double'}, ...
    {'real', 'finite', 'scalar'}, mfilename, 'PFCS.ctrl.delta_min');
validateattributes(ctrl.delta_max, {'double'}, ...
    {'real', 'finite', 'scalar'}, mfilename, 'PFCS.ctrl.delta_max');
validateattributes(ctrl.delta_rate_max, {'double'}, ...
    {'real', 'finite', 'scalar', 'nonnegative'}, ...
    mfilename, 'PFCS.ctrl.delta_rate_max');
validateattributes(ctrl.vx_min, {'double'}, ...
    {'real', 'finite', 'scalar', 'positive'}, ...
    mfilename, 'PFCS.ctrl.vx_min');
validateattributes(ctrl.delta_init, {'double'}, ...
    {'real', 'finite', 'scalar'}, mfilename, 'PFCS.ctrl.delta_init');
validateattributes(ctrl.fail_return_rate, {'double'}, ...
    {'real', 'finite', 'scalar', 'nonnegative'}, ...
    mfilename, 'PFCS.ctrl.fail_return_rate');
validateattributes(ctrl.qp_regularization, {'double'}, ...
    {'real', 'finite', 'scalar', 'positive'}, ...
    mfilename, 'PFCS.ctrl.qp_regularization');

ctrl.Q = validateWeight(ctrl.Q, 'PFCS.ctrl.Q');
ctrl.Qf = validateWeight(ctrl.Qf, 'PFCS.ctrl.Qf');
if ctrl.delta_min >= ctrl.delta_max ...
        || ctrl.delta_min > 0 || ctrl.delta_max < 0
    error('PFCS:InvalidSteeringBounds', ...
        'Steering bounds must satisfy delta_min < 0 < delta_max.');
end
end

function weight = validateWeight(weight, name)
validateattributes(weight, {'double'}, ...
    {'real', 'finite', 'size', [4 4]}, mfilename, name);
if norm(weight - weight', 'fro') > 1e-10
    error('PFCS:InvalidStateWeight', ...
        '%s must be symmetric positive semidefinite.', name);
end
weight = 0.5 * (weight + weight');
if min(eig(weight)) < -1e-10
    error('PFCS:InvalidStateWeight', ...
        '%s must be symmetric positive semidefinite.', name);
end
end

function value = clamp(value, lowerBound, upperBound)
value = min(max(value, lowerBound), upperBound);
end

function angle = wrapAngle(angle)
angle = atan2(sin(angle), cos(angle));
end
