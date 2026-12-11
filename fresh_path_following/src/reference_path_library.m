function path = reference_path_library(name, opts)
%REFERENCE_PATH_LIBRARY Named formal-candidate paths (G06 path set).
%
% Names (documented path classes only; the formal scenario set is chosen at
% G11 from these classes plus the measured working-path import):
%   'straight'   line of opts.length (default 60 m)
%   'turn_left'  line(leadIn) + arc(+1/R, arcAngle) + line(leadOut)
%   'turn_right' line(leadIn) + arc(-1/R, arcAngle) + line(leadOut)
%   's_bend'     line(leadIn) + arc(+1/R) + line(insert) + arc(-1/R)
%                + line(leadOut); the standalone S-bend test inserts at
%                least 10 m (about two vehicle lengths, user 2026-07-24)
%   'compound_omega' three parallel rows joined by two mirrored outward
%                omega turns with continuous position, heading and
%                curvature (user-approved replacement for the matrix
%                S-bend on 2026-08-26)
%
% opts (all optional): radius (default 5.2 m), arcAngle (default pi/2),
% leadIn (20 m), leadOut (20 m), insert (10 m, s_bend), length (60 m,
% straight), initialPose (default [0 0 0]).

if nargin < 2
    opts = struct();
end
cfg = reference_config();

radius = getOpt(opts, 'radius', cfg.radiusMin);
arcAngle = getOpt(opts, 'arcAngle', pi / 2);
leadIn = getOpt(opts, 'leadIn', 20.0);
leadOut = getOpt(opts, 'leadOut', 20.0);
insert = getOpt(opts, 'insert', 10.0);
lineLength = getOpt(opts, 'length', 60.0);
initialPose = getOpt(opts, 'initialPose', [0, 0, 0]);

if radius < cfg.radiusMin - 1e-9 || radius > cfg.radiusMax + 1e-9
    error('PFCS:G06PathLibrary:Radius', ...
        'Turn radius %.4g m is outside the formal range [%.3g, %.3g] m.', ...
        radius, cfg.radiusMin, cfg.radiusMax);
end
if ~(isfinite(arcAngle) && arcAngle > 0)
    error('PFCS:G06PathLibrary:ArcAngle', ...
        'arcAngle must be a positive finite angle in rad.');
end

kappa = 1.0 / radius;
arcLen = radius * arcAngle;

switch string(name)
    case "straight"
        segments = lineSeg(lineLength);
    case "turn_left"
        segments = [lineSeg(leadIn); arcSeg(arcLen, kappa); ...
            lineSeg(leadOut)];
    case "turn_right"
        segments = [lineSeg(leadIn); arcSeg(arcLen, -kappa); ...
            lineSeg(leadOut)];
    case "s_bend"
        if insert < 10.0
            error('PFCS:G06PathLibrary:SBendInsert', ...
                ['The standalone S-bend requires an insert of at least ' ...
                '10 m between the opposite arcs (got %.4g m).'], insert);
        end
        segments = [lineSeg(leadIn); arcSeg(arcLen, kappa); ...
            lineSeg(insert); arcSeg(arcLen, -kappa); lineSeg(leadOut)];
    case "compound_omega"
        omegaOptions = opts;
        omegaOptions.radius = radius;
        omegaOptions.length = lineLength;
        omegaOptions.initialPose = initialPose;
        path = reference_compound_omega_path(omegaOptions, cfg);
        return;
    otherwise
        error('PFCS:G06PathLibrary:Name', ...
            'Unknown path name "%s".', string(name));
end

spec.initialPose = initialPose;
spec.segments = segments;
spec.name = string(name);
path = reference_path_builder(spec, cfg);
end

function value = getOpt(opts, fieldName, defaultValue)
if isfield(opts, fieldName) && ~isempty(opts.(fieldName))
    value = opts.(fieldName);
else
    value = defaultValue;
end
end

function seg = lineSeg(len)
seg = struct('type', 'line', 'length', len, 'kappa', 0);
end

function seg = arcSeg(len, kappa)
seg = struct('type', 'arc', 'length', len, 'kappa', kappa);
end
