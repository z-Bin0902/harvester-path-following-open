function path = reference_compound_omega_path(opts, cfg)
%REFERENCE_COMPOUND_OMEGA_PATH Three crop rows joined by smooth omega turns.
%
% The path starts at the lower-left row, travels right, uses an outward
% omega turn to enter the middle row in the opposite direction, then uses
% the mirrored omega turn to enter the upper row.  Linear-curvature
% transitions make position, heading and curvature continuous.  No Plant
% or controller data enter this purely geometric constructor.

if nargin < 1 || isempty(opts)
    opts = struct();
end
if nargin < 2 || isempty(cfg)
    cfg = reference_config();
end

lineLength = positiveOption(opts, 'length', 60.0);
rowSpacing = positiveOption(opts, 'rowSpacing', cfg.omegaRowSpacing);
radius = positiveOption(opts, 'radius', cfg.radiusMin);
transitionLength = positiveOption(opts, 'transitionLength', ...
    cfg.omegaTransitionLength);
sampleStep = positiveOption(opts, 'sampleStep', cfg.omegaSampleStep);
initialPose = vectorOption(opts, 'initialPose', [0, 0, 0]);

if radius < cfg.radiusMin-cfg.tolKappaDomain || ...
        radius > cfg.radiusMax+cfg.tolKappaDomain
    error('PFCS:ReferenceCompoundOmega:Radius', ...
        'radius must lie inside the declared [%.3g, %.3g] m range.', ...
        cfg.radiusMin, cfg.radiusMax);
end
if rowSpacing >= 2*radius
    error('PFCS:ReferenceCompoundOmega:Spacing', ...
        ['The omega construction is reserved for row spacing smaller ' ...
         'than the diameter 2*radius.']);
end
if sampleStep > 0.05
    error('PFCS:ReferenceCompoundOmega:SampleStep', ...
        'sampleStep must not exceed 0.05 m.');
end

[turn, holdLength] = solveOmegaTurn(radius, rowSpacing, ...
    transitionLength, sampleStep);
turnMirror = turn;
for i = 1:numel(turnMirror)
    turnMirror(i).kappa0 = -turnMirror(i).kappa0;
    turnMirror(i).kappa1 = -turnMirror(i).kappa1;
end
primitives = [linePrimitive(lineLength); turn; ...
    linePrimitive(lineLength); turnMirror; linePrimitive(lineLength)];
[segments, samples, endPose] = samplePrimitiveChain( ...
    primitives, initialPose, sampleStep);

path.type = "sampled_curvature_chain";
path.name = "compound_omega";
path.segments = segments;
path.nSegments = numel(segments);
path.totalLength = samples.s(end);
path.startPose = initialPose(:).';
path.endPose = endPose;
path.kappaDomain = [0, 1/radius];
path.samples = samples;
path.omega.schema_version = "PFCS_COMPOUND_OMEGA_PATH_V1";
path.omega.line_length_m = lineLength;
path.omega.row_spacing_m = rowSpacing;
path.omega.minimum_radius_m = radius;
path.omega.transition_length_m = transitionLength;
path.omega.negative_arc_hold_length_m = holdLength;
path.omega.sample_step_max_m = sampleStep;
path.omega.turn_length_m = sum([turn.length]);
path.omega.curvature_continuity_required = true;
path.omega.forward_only = true;
path.omega.expected_row_y_m = initialPose(2) + [0, 1, 2]*rowSpacing;
end

function [turn, holdLength] = solveOmegaTurn(radius, rowSpacing, ...
        transitionLength, sampleStep)
residual = @(hold) turnLateralDisplacement(radius, transitionLength, ...
    hold, sampleStep) - rowSpacing;
lower = 0;
fLower = residual(lower);
if fLower < 0
    error('PFCS:ReferenceCompoundOmega:TransitionLength', ...
        ['transitionLength is too large to connect the requested row ' ...
         'spacing with the declared minimum radius.']);
end
upper = pi*radius/2;
fUpper = residual(upper);
while fUpper > 0 && upper < 20*radius
    upper = 1.5*upper;
    fUpper = residual(upper);
end
if fUpper > 0
    error('PFCS:ReferenceCompoundOmega:NoSolution', ...
        'Unable to bracket a forward omega-turn solution.');
end
holdLength = fzero(residual, [lower, upper]);
turn = omegaPrimitives(radius, transitionLength, holdLength);
end

function y = turnLateralDisplacement(radius, transitionLength, ...
        holdLength, sampleStep)
turn = omegaPrimitives(radius, transitionLength, holdLength);
[~, samples] = samplePrimitiveChain(turn, [0, 0, 0], sampleStep);
y = samples.Y(end);
end

function primitives = omegaPrimitives(radius, transitionLength, holdLength)
kappa = 1/radius;
positiveHold = pi*radius + 2*holdLength + transitionLength;
primitives = [ ...
    primitive("transition", transitionLength, 0, -kappa); ...
    primitive("arc", holdLength, -kappa, -kappa); ...
    primitive("transition", 2*transitionLength, -kappa, kappa); ...
    primitive("arc", positiveHold, kappa, kappa); ...
    primitive("transition", 2*transitionLength, kappa, -kappa); ...
    primitive("arc", holdLength, -kappa, -kappa); ...
    primitive("transition", transitionLength, -kappa, 0)];
end

function item = linePrimitive(lengthM)
item = primitive("line", lengthM, 0, 0);
end

function item = primitive(type, lengthM, kappa0, kappa1)
item = struct('type', string(type), 'length', double(lengthM), ...
    'kappa0', double(kappa0), 'kappa1', double(kappa1));
end

function [segments, samples, endPose] = samplePrimitiveChain( ...
        primitives, initialPose, sampleStep)
template = struct('type', "", 's0', 0, 'length', 0, 'kappa', 0, ...
    'kappa0', 0, 'kappa1', 0, 'X0', 0, 'Y0', 0, 'psi0', 0);
segments = repmat(template, numel(primitives), 1);
sValues = 0;
xValues = initialPose(1);
yValues = initialPose(2);
psiValues = initialPose(3);
kappaValues = primitives(1).kappa0;
sCurrent = 0;
xCurrent = initialPose(1);
yCurrent = initialPose(2);
psiCurrent = initialPose(3);

for i = 1:numel(primitives)
    item = primitives(i);
    segments(i).type = item.type;
    segments(i).s0 = sCurrent;
    segments(i).length = item.length;
    segments(i).kappa0 = item.kappa0;
    segments(i).kappa1 = item.kappa1;
    if abs(item.kappa0) >= abs(item.kappa1)
        segments(i).kappa = item.kappa0;
    else
        segments(i).kappa = item.kappa1;
    end
    segments(i).X0 = xCurrent;
    segments(i).Y0 = yCurrent;
    segments(i).psi0 = psiCurrent;

    nStep = max(1, ceil(item.length/sampleStep));
    h = item.length/nStep;
    for j = 1:nStep
        fraction0 = (j-1)/nStep;
        fraction1 = j/nStep;
        kappa0 = item.kappa0 + ...
            (item.kappa1-item.kappa0)*fraction0;
        kappa1 = item.kappa0 + ...
            (item.kappa1-item.kappa0)*fraction1;
        deltaPsi = h*(kappa0+kappa1)/2;
        if abs(kappa1-kappa0) <= eps(max(1, abs(kappa0))) && ...
                abs(kappa0) > 0
            psiNext = psiCurrent + deltaPsi;
            xNext = xCurrent + ...
                (sin(psiNext)-sin(psiCurrent))/kappa0;
            yNext = yCurrent - ...
                (cos(psiNext)-cos(psiCurrent))/kappa0;
        else
            psiMid = psiCurrent + h*(3*kappa0+kappa1)/8;
            xNext = xCurrent + h*cos(psiMid);
            yNext = yCurrent + h*sin(psiMid);
            psiNext = psiCurrent + deltaPsi;
        end
        sCurrent = segments(i).s0 + j*h;
        xCurrent = xNext;
        yCurrent = yNext;
        psiCurrent = psiNext;
        sValues(end+1, 1) = sCurrent; %#ok<AGROW>
        xValues(end+1, 1) = xCurrent; %#ok<AGROW>
        yValues(end+1, 1) = yCurrent; %#ok<AGROW>
        psiValues(end+1, 1) = psiCurrent; %#ok<AGROW>
        kappaValues(end+1, 1) = kappa1; %#ok<AGROW>
    end
end

samples = struct('s', sValues(:), 'X', xValues(:), ...
    'Y', yValues(:), 'psi', psiValues(:), ...
    'kappa', kappaValues(:));
endPose = [xCurrent, yCurrent, psiCurrent];
end

function value = positiveOption(opts, name, defaultValue)
if isfield(opts, name) && ~isempty(opts.(name))
    value = opts.(name);
else
    value = defaultValue;
end
if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ...
        ~isfinite(value) || value <= 0
    error('PFCS:ReferenceCompoundOmega:Option', ...
        '%s must be a finite positive scalar.', name);
end
value = double(value);
end

function value = vectorOption(opts, name, defaultValue)
if isfield(opts, name) && ~isempty(opts.(name))
    value = opts.(name);
else
    value = defaultValue;
end
if ~isnumeric(value) || ~isreal(value) || numel(value) ~= 3 || ...
        any(~isfinite(value(:)))
    error('PFCS:ReferenceCompoundOmega:InitialPose', ...
        '%s must be a finite three-element vector.', name);
end
value = double(value(:).');
end
