function path = reference_path_builder(spec, cfg)
%REFERENCE_PATH_BUILDER Build a G1 line-arc chain path from a segment spec.
%
% spec.initialPose : [X0 Y0 psi0] start pose (inertial frame, G01 signs)
% spec.segments    : struct array with fields
%                      type   'line' | 'arc'
%                      length arc length [m], > 0 and finite
%                      kappa  signed curvature [1/m]: 0 for 'line'; for
%                             'arc', |kappa| inside the formal domain
%                             [1/radiusMax, 1/radiusMin] (kappa > 0 left)
% spec.name        : optional label (char or string)
%
% The chain is propagated in closed form segment by segment, so position and
% heading are continuous by construction (G1, "slope continuity" per the
% user decision 2026-07-24); curvature may jump at junctions. The formal
% curvature domain is enforced here; reference_path_validate re-checks any
% path struct independently (for imported/measured chains).

if nargin < 2 || isempty(cfg)
    cfg = reference_config();
end

if ~isfield(spec, 'initialPose') || numel(spec.initialPose) ~= 3 || ...
        ~all(isfinite(spec.initialPose))
    error('PFCS:G06PathBuilder:InitialPose', ...
        'spec.initialPose must be a finite [X0 Y0 psi0] triple.');
end
if ~isfield(spec, 'segments') || isempty(spec.segments)
    error('PFCS:G06PathBuilder:NoSegments', ...
        'spec.segments must contain at least one segment.');
end

nSeg = numel(spec.segments);
segments = repmat(struct('type', "", 's0', 0, 'length', 0, ...
    'kappa', 0, 'X0', 0, 'Y0', 0, 'psi0', 0), nSeg, 1);

X = spec.initialPose(1);
Y = spec.initialPose(2);
psi = spec.initialPose(3);
s0 = 0;

for i = 1:nSeg
    seg = spec.segments(i);
    if ~isfield(seg, 'type') || ~isfield(seg, 'length') || ...
            ~isfield(seg, 'kappa')
        error('PFCS:G06PathBuilder:SegmentFields', ...
            'Segment %d must define type, length and kappa.', i);
    end
    segType = string(seg.type);
    segLen = seg.length;
    kappa = seg.kappa;
    if ~isscalar(segLen) || ~isfinite(segLen) || segLen <= 0
        error('PFCS:G06PathBuilder:SegmentLength', ...
            'Segment %d length must be finite and > 0.', i);
    end
    if ~isscalar(kappa) || ~isfinite(kappa)
        error('PFCS:G06PathBuilder:SegmentKappa', ...
            'Segment %d curvature must be a finite scalar.', i);
    end

    switch segType
        case "line"
            if kappa ~= 0
                error('PFCS:G06PathBuilder:LineKappa', ...
                    'Segment %d is a line but kappa is nonzero.', i);
            end
        case "arc"
            mag = abs(kappa);
            if mag < cfg.kappaMagMin - cfg.tolKappaDomain || ...
                    mag > cfg.kappaMagMax + cfg.tolKappaDomain
                error('PFCS:G06PathBuilder:KappaDomain', ...
                    ['Segment %d |kappa|=%.6g is outside the formal ' ...
                    'domain [%.6g, %.6g] (turn radius %.3g..%.3g m).'], ...
                    i, mag, cfg.kappaMagMin, cfg.kappaMagMax, ...
                    cfg.radiusMin, cfg.radiusMax);
            end
        otherwise
            error('PFCS:G06PathBuilder:SegmentType', ...
                'Segment %d type must be ''line'' or ''arc''.', i);
    end

    segments(i).type = segType;
    segments(i).s0 = s0;
    segments(i).length = segLen;
    segments(i).kappa = kappa;
    segments(i).X0 = X;
    segments(i).Y0 = Y;
    segments(i).psi0 = psi;

    % Closed-form propagation to the segment end (G1 by construction).
    if kappa == 0
        X = X + segLen * cos(psi);
        Y = Y + segLen * sin(psi);
    else
        psiEnd = psi + kappa * segLen;
        X = X + (sin(psiEnd) - sin(psi)) / kappa;
        Y = Y - (cos(psiEnd) - cos(psi)) / kappa;
        psi = psiEnd;
    end
    s0 = s0 + segLen;
end

path.type = "line_arc_chain";
path.name = "unnamed";
if isfield(spec, 'name') && ~isempty(spec.name)
    path.name = string(spec.name);
end
path.segments = segments;
path.nSegments = nSeg;
path.totalLength = s0;
path.startPose = spec.initialPose(:).';
path.endPose = [X, Y, psi];
path.kappaDomain = [cfg.kappaMagMin, cfg.kappaMagMax];
end
