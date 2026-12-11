function path_reference_sfun(block)
%PATH_REFERENCE_SFUN Continuous Level-2 MATLAB S-function for path errors.
%
% Input:
%   [X; Y; psi; vx; vy; r]
%
% Output:
%   [ey; epsi; kappa_ref; y_ref; psi_ref]
%
% The spatial sinusoid is evaluated at a body-fixed control point:
%   Xc = X + controlPointOffset*cos(psi)
%   Yc = Y + controlPointOffset*sin(psi)
%   y_ref(Xc) = y0 + A*sin(k*(Xc - x0) + phase).
%
% PFCS.path fields:
%   Required: A (or amplitude), k (or wavenumber)
%   Optional: x0 (or x_origin), y0 (or y_offset),
%             phase (or phi); optional fields default to zero.
%
% Coordinates are x-forward, y-left, z-up. Positive ey is to the left
% of the local path tangent, and positive curvature denotes a left turn.

setup(block);
end

function setup(block)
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
block.OutputPort(1).Dimensions = 5;
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';
block.OutputPort(1).SamplingMode = 'Sample';

% Continuous sample time with direct feedthrough and no continuous state.
block.SampleTimes = [0 0];
block.SimStateCompliance = 'DefaultSimState';

block.RegBlockMethod('Start', @Start);
block.RegBlockMethod('Outputs', @Outputs);
end

function Start(~)
% Fail during model initialization if the path configuration is invalid.
readPathConfiguration();
end

function Outputs(block)
path = readPathConfiguration();
u = double(block.InputPort(1).Data(:));

X = u(1);
Y = u(2);
psi = u(3);

Xcontrol = X + path.controlPointOffset*cos(psi);
Ycontrol = Y + path.controlPointOffset*sin(psi);

theta = path.k * (Xcontrol - path.x0) + path.phase;
yRef = path.y0 + path.A * sin(theta);
dyDx = path.A * path.k * cos(theta);
d2yDx2 = -path.A * path.k^2 * sin(theta);

psiRef = atan(dyDx);
kappaRef = d2yDx2 / (1 + dyDx^2)^(3/2);

% The reference point is evaluated at the current X. Project the
% displacement onto the path-left normal [-sin(psiRef), cos(psiRef)].
ey = cos(psiRef) * (Ycontrol - yRef);
epsi = wrapAngle(psi - psiRef);

block.OutputPort(1).Data = ...
    [ey; epsi; kappaRef; yRef; psiRef];
end

function path = readPathConfiguration()
if evalin('base', 'exist(''PFCS'', ''var'')') ~= 1
    error('PFCS:MissingConfiguration', ...
        'Base-workspace structure PFCS is required.');
end

PFCS = evalin('base', 'PFCS');
if ~isstruct(PFCS) || ~isfield(PFCS, 'path') || ~isstruct(PFCS.path)
    error('PFCS:MissingPathConfiguration', ...
        'PFCS.path must be a structure.');
end

cfg = PFCS.path;
path.A = requiredAlias(cfg, {'A', 'amplitude'});
path.k = requiredAlias(cfg, {'k', 'wavenumber'});
path.x0 = optionalAlias(cfg, {'x0', 'x_origin'}, 0);
path.y0 = optionalAlias(cfg, {'y0', 'y_offset'}, 0);
path.phase = optionalAlias(cfg, {'phase', 'phi'}, 0);
path.controlPointOffset = optionalAlias(cfg, ...
    {'control_point_offset', 'lookahead'}, 0);

names = fieldnames(path);
for idx = 1:numel(names)
    value = path.(names{idx});
    validateattributes(value, {'double'}, ...
        {'real', 'finite', 'scalar'}, mfilename, names{idx});
end
end

function value = requiredAlias(cfg, aliases)
for idx = 1:numel(aliases)
    if isfield(cfg, aliases{idx})
        value = cfg.(aliases{idx});
        return;
    end
end
error('PFCS:MissingPathParameter', ...
    'PFCS.path must contain field "%s" (alias "%s").', ...
    aliases{1}, aliases{2});
end

function value = optionalAlias(cfg, aliases, defaultValue)
for idx = 1:numel(aliases)
    if isfield(cfg, aliases{idx})
        value = cfg.(aliases{idx});
        return;
    end
end
value = defaultValue;
end

function angle = wrapAngle(angle)
% Toolbox-independent wrap to [-pi, pi].
angle = atan2(sin(angle), cos(angle));
end
