function speed_pi_sfun(block)
%SPEED_PI_SFUN Discrete speed PI controller with back-calculation anti-windup.
%
% Input:
%   [vx_ref; vx_meas]
%
% Output:
%   [Tdrive; Traw]
%
% Dialog parameter:
%   PFCS.speed, with fields
%     Ts, Kp, Ki, Kaw, Tmin, Tmax
%   and optional field
%     I0
%
% The discrete state is the integral torque contribution I. The update is
%
%   I(k+1) = I(k) + Ts*(Ki*e + Kaw*(Tdrive - Traw)).
%
% Tmin must be negative and Tmax must be positive, so Tdrive represents
% signed total wheel-end drive/brake torque.

setup(block);
end

function setup(block)
block.NumDialogPrms = 1;
block.DialogPrmsTunable = {'Nontunable'};

cfg = validateConfig(block.DialogPrm(1).Data);

block.NumInputPorts = 1;
block.InputPort(1).Dimensions = 2;
block.InputPort(1).DimensionsMode = 'Fixed';
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode = 'Sample';

block.NumOutputPorts = 1;
block.OutputPort(1).Dimensions = 2;
block.OutputPort(1).DimensionsMode = 'Fixed';
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';
block.OutputPort(1).SamplingMode = 'Sample';

block.SampleTimes = [cfg.Ts, 0];
block.SimStateCompliance = 'DefaultSimState';
block.SupportsMultipleExecInstances = true;

block.RegBlockMethod('CheckParameters', @checkParameters);
block.RegBlockMethod('PostPropagationSetup', @postPropagationSetup);
block.RegBlockMethod('InitializeConditions', @initializeConditions);
block.RegBlockMethod('Outputs', @outputs);
block.RegBlockMethod('Update', @update);
end

function checkParameters(block)
validateConfig(block.DialogPrm(1).Data);
end

function postPropagationSetup(block)
block.NumDworks = 1;
block.Dwork(1).Name = 'IntegralTorque';
block.Dwork(1).Dimensions = 1;
block.Dwork(1).DatatypeID = 0;
block.Dwork(1).Complexity = 'Real';
block.Dwork(1).UsedAsDiscState = true;
end

function initializeConditions(block)
cfg = validateConfig(block.DialogPrm(1).Data);
block.Dwork(1).Data = cfg.I0;
end

function outputs(block)
cfg = validateConfig(block.DialogPrm(1).Data);
u = block.InputPort(1).Data;

speedError = u(1) - u(2);
integralTorque = block.Dwork(1).Data;
rawTorque = cfg.Kp * speedError + integralTorque;
driveTorque = saturate(rawTorque, cfg.Tmin, cfg.Tmax);

block.OutputPort(1).Data = [driveTorque; rawTorque];
end

function update(block)
cfg = validateConfig(block.DialogPrm(1).Data);
u = block.InputPort(1).Data;

speedError = u(1) - u(2);
integralTorque = block.Dwork(1).Data;
rawTorque = cfg.Kp * speedError + integralTorque;
driveTorque = saturate(rawTorque, cfg.Tmin, cfg.Tmax);

backCalculation = cfg.Kaw * (driveTorque - rawTorque);
block.Dwork(1).Data = integralTorque + ...
    cfg.Ts * (cfg.Ki * speedError + backCalculation);
end

function value = saturate(value, lowerLimit, upperLimit)
value = min(max(value, lowerLimit), upperLimit);
end

function cfg = validateConfig(cfg)
if ~(isstruct(cfg) && isscalar(cfg))
    error('PFCS:SpeedPI:InvalidParameter', ...
        'The dialog parameter must be the scalar structure PFCS.speed.');
end

requiredFields = {'Ts', 'Kp', 'Ki', 'Kaw', 'Tmin', 'Tmax'};
for idx = 1:numel(requiredFields)
    fieldName = requiredFields{idx};
    if ~isfield(cfg, fieldName)
        error('PFCS:SpeedPI:MissingField', ...
            'PFCS.speed.%s is required.', fieldName);
    end
    requireFiniteScalar(cfg.(fieldName), fieldName);
end

if ~isfield(cfg, 'I0')
    cfg.I0 = 0;
else
    requireFiniteScalar(cfg.I0, 'I0');
end

if cfg.Ts <= 0
    error('PFCS:SpeedPI:InvalidSampleTime', ...
        'PFCS.speed.Ts must be greater than zero.');
end
if cfg.Kp < 0 || cfg.Ki < 0 || cfg.Kaw < 0
    error('PFCS:SpeedPI:InvalidGain', ...
        'PFCS.speed.Kp, Ki, and Kaw must be nonnegative.');
end
if ~(cfg.Tmin < 0 && cfg.Tmax > 0 && cfg.Tmin < cfg.Tmax)
    error('PFCS:SpeedPI:InvalidTorqueLimits', ...
        'PFCS.speed must satisfy Tmin < 0 < Tmax.');
end
if cfg.I0 < cfg.Tmin || cfg.I0 > cfg.Tmax
    error('PFCS:SpeedPI:InvalidInitialState', ...
        'PFCS.speed.I0 must lie in [Tmin, Tmax].');
end
end

function requireFiniteScalar(value, fieldName)
if ~(isnumeric(value) && isreal(value) && isscalar(value) && isfinite(value))
    error('PFCS:SpeedPI:InvalidField', ...
        'PFCS.speed.%s must be a finite real numeric scalar.', fieldName);
end
end
