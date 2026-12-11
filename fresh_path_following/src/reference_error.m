function [out, state] = reference_error(path, pose, vx, state, cfg)
%REFERENCE_ERROR Nearest-point (Frenet) error of the control point (G06).
%
% Inputs
%   path  : line-arc chain from reference_path_builder
%   pose  : [Xc Yc psi] planar pose of the control point. Upstream owns the
%           mapping to the control point (G07 sensor lever arm for the
%           controllers, true CG offset for Analysis); Reference never sees
%           Plant internals.
%   vx    : current measured longitudinal speed [m/s] (window sizing)
%   state : [] on the first call, else the state returned by the last call
%   cfg   : optional reference_config() override
%
% Outputs (declared G06 semantics)
%   out.sStar        nearest-point arc length [m]
%   out.ey           lateral error, left of path positive (= n_hat.(p - P))
%   out.ePsi         wrapped heading error psi - psi_ref(sStar), (-pi, pi]
%   out.kappaRef     path curvature at sStar (right-continuous)
%   out.segIndex     segment index (0 back-ext, nSeg+1 end-ext)
%   out.distToSegEnd arc length from sStar to the next curvature junction
%   out.pathEnd      sStar reached the true path end (extension active)
%   out.atWindowEdge constrained minimum pinned at the tracking window edge
%   out.suspectCount consecutive suspect ticks so far
%   out.refValid     1 while the reference error is trustworthy; latched 0
%                    after |e_y| > eyMax or persistent suspect (fail-loud,
%                    no silent relocation during a run)
%
% First call (state = []) performs the global initialization over the whole
% path; later calls search a bounded window around the previous solution,
% with the arc-length increment bounded and a small backward correction
% allowed. Ties are broken toward the previous solution (or the smallest s
% at initialization).

if nargin < 5 || isempty(cfg)
    cfg = reference_config();
end
if nargin < 4 || isempty(state)
    state = struct('initialized', false, 'sPrev', NaN, ...
        'suspectCount', 0, 'latchedInvalid', false);
end

p = [pose(1), pose(2)];
latchedBefore = state.latchedInvalid;

if state.initialized
    sAnchor = state.sPrev;
    forward = cfg.windowGain * max(vx, 0) * cfg.Ts + cfg.windowMargin;
    sLo = max(sAnchor - cfg.windowBack, 0);
    sHi = min(sAnchor + forward, path.totalLength + cfg.extensionLength);
else
    sLo = 0;
    sHi = path.totalLength;   % initialization must land on the true path
end

[sStar, bestDist] = projectInWindow(path, p, sLo, sHi, state, cfg);

q = reference_path_eval(path, sStar);
nHat = [-sin(q.psi), cos(q.psi)];
out.sStar = sStar;
out.ey = nHat(1) * (p(1) - q.X) + nHat(2) * (p(2) - q.Y);
out.ePsi = atan2(sin(pose(3) - q.psi), cos(pose(3) - q.psi));
out.kappaRef = q.kappa;
out.segIndex = q.segIndex;
out.distance = bestDist;
out.onExtension = q.onExtension;

if q.onExtension || q.segIndex >= path.nSegments
    out.distToSegEnd = inf;
elseif q.segIndex < 1
    out.distToSegEnd = -sStar;
else
    nextS0 = path.segments(q.segIndex).s0 + ...
        path.segments(q.segIndex).length;
    out.distToSegEnd = nextS0 - sStar;
end

out.pathEnd = sStar >= path.totalLength - cfg.tolEdge;
out.atWindowEdge = state.initialized && ...
    (sStar >= sHi - cfg.tolEdge || sStar <= sLo + cfg.tolEdge) && ...
    ~(sLo <= cfg.tolEdge && sStar <= sLo + cfg.tolEdge);

suspectTick = out.atWindowEdge || abs(out.ePsi) > cfg.ePsiSuspect;
if suspectTick
    out.suspectCount = state.suspectCount + 1;
else
    out.suspectCount = 0;
end

validNow = abs(out.ey) <= cfg.eyMax && out.suspectCount < cfg.suspectLimit;
latched = latchedBefore || ~validNow;
out.refValid = double(~latched);
out.latchedInvalid = latched;

% State update: freeze the tracker once invalid is latched (fail-loud; the
% run is terminated and classified by Analysis, never silently relocated).
if ~latchedBefore
    state.sPrev = sStar;
    state.suspectCount = out.suspectCount;
    state.initialized = true;
end
state.latchedInvalid = latched;
end

function [sBest, dBest] = projectInWindow(path, p, sLo, sHi, state, cfg)
% Per-segment closed-form projection, constrained to [sLo, sHi].
if isfield(path, 'samples') && ...
        string(path.type) == "sampled_curvature_chain"
    [sBest, dBest] = projectSampledPath(path, p, sLo, sHi, state, cfg);
    return;
end
segs = path.segments;
nSeg = numel(segs);
candS = zeros(nSeg + 1, 1);
candD = inf(nSeg + 1, 1);
nCand = 0;

for i = 1:nSeg
    segLo = segs(i).s0;
    segHi = segs(i).s0 + segs(i).length;
    lo = max(sLo, segLo);
    hi = min(sHi, segHi);
    if lo > hi
        continue;
    end
    sCand = projectSegment(segs(i), p, lo - segLo, hi - segLo) + segLo;
    q = reference_path_eval(path, min(sCand, segHi - eps(segHi)));
    nCand = nCand + 1;
    candS(nCand) = sCand;
    candD(nCand) = hypot(p(1) - q.X, p(2) - q.Y);
end

% End-tangent extension candidate when the window reaches past the end.
if sHi > path.totalLength
    pe = path.endPose;
    tHat = [cos(pe(3)), sin(pe(3))];
    u = tHat(1) * (p(1) - pe(1)) + tHat(2) * (p(2) - pe(2));
    lo = max(sLo - path.totalLength, 0);
    hi = sHi - path.totalLength;
    sCand = path.totalLength + min(max(u, lo), hi);
    q = reference_path_eval(path, sCand);
    nCand = nCand + 1;
    candS(nCand) = sCand;
    candD(nCand) = hypot(p(1) - q.X, p(2) - q.Y);
end

if nCand == 0
    error('PFCS:G06ReferenceError:EmptyWindow', ...
        'The projection window [%.6g, %.6g] covers no path segment.', ...
        sLo, sHi);
end

candS = candS(1:nCand);
candD = candD(1:nCand);
dMin = min(candD);
tied = find(candD <= dMin + cfg.tolTie);
if numel(tied) > 1
    if state.initialized
        [~, k] = min(abs(candS(tied) - state.sPrev));
    else
        [~, k] = min(candS(tied));
    end
    pick = tied(k);
else
    pick = tied;
end
sBest = candS(pick);
dBest = candD(pick);
end

function [sBest, dBest] = projectSampledPath(path, p, sLo, sHi, state, cfg)
pathHi = min(sHi, path.totalLength);
pathLo = min(sLo, path.totalLength);
inside = path.samples.s > pathLo & path.samples.s < pathHi;
sGrid = unique([pathLo; path.samples.s(inside); pathHi]);
xGrid = interp1(path.samples.s, path.samples.X, sGrid, 'linear');
yGrid = interp1(path.samples.s, path.samples.Y, sGrid, 'linear');

candS = zeros(max(numel(sGrid)-1, 0) + 1, 1);
candD = inf(size(candS));
nCand = 0;
for i = 1:numel(sGrid)-1
    dx = xGrid(i+1)-xGrid(i);
    dy = yGrid(i+1)-yGrid(i);
    chordSquared = dx*dx + dy*dy;
    if chordSquared <= 0
        fraction = 0;
    else
        fraction = ((p(1)-xGrid(i))*dx + ...
            (p(2)-yGrid(i))*dy)/chordSquared;
        fraction = min(max(fraction, 0), 1);
    end
    xCandidate = xGrid(i) + fraction*dx;
    yCandidate = yGrid(i) + fraction*dy;
    nCand = nCand + 1;
    candS(nCand) = sGrid(i) + fraction*(sGrid(i+1)-sGrid(i));
    candD(nCand) = hypot(p(1)-xCandidate, p(2)-yCandidate);
end

if sHi > path.totalLength
    pe = path.endPose;
    tHat = [cos(pe(3)), sin(pe(3))];
    u = tHat(1)*(p(1)-pe(1)) + tHat(2)*(p(2)-pe(2));
    lo = max(sLo-path.totalLength, 0);
    hi = sHi-path.totalLength;
    sCandidate = path.totalLength + min(max(u, lo), hi);
    q = reference_path_eval(path, sCandidate);
    nCand = nCand + 1;
    candS(nCand) = sCandidate;
    candD(nCand) = hypot(p(1)-q.X, p(2)-q.Y);
end
if nCand == 0
    error('PFCS:G06ReferenceError:EmptySampledWindow', ...
        'The sampled projection window covers no path interval.');
end

candS = candS(1:nCand);
candD = candD(1:nCand);
dMin = min(candD);
tied = find(candD <= dMin + cfg.tolTie);
if numel(tied) > 1
    if state.initialized
        [~, index] = min(abs(candS(tied)-state.sPrev));
    else
        [~, index] = min(candS(tied));
    end
    pick = tied(index);
else
    pick = tied;
end
sBest = candS(pick);
dBest = candD(pick);
end

function sLoc = projectSegment(seg, p, loLoc, hiLoc)
% Unconstrained closed-form projection onto one segment, then clamped to
% the allowed local range [loLoc, hiLoc].
if seg.kappa == 0
    tHat = [cos(seg.psi0), sin(seg.psi0)];
    u = tHat(1) * (p(1) - seg.X0) + tHat(2) * (p(2) - seg.Y0);
    sLoc = min(max(u, loLoc), hiLoc);
else
    % Arc centre sits 1/kappa along the start left-normal.
    nHat0 = [-sin(seg.psi0), cos(seg.psi0)];
    Cx = seg.X0 + nHat0(1) / seg.kappa;
    Cy = seg.Y0 + nHat0(2) / seg.kappa;
    phi = atan2(p(2) - Cy, p(1) - Cx);
    % Radial angle of the path point: psi(s) -/+ pi/2 for kappa >/< 0.
    raw = phi + sign(seg.kappa) * pi / 2 - seg.psi0;
    raw = atan2(sin(raw), cos(raw));
    sLoc = min(max(raw / seg.kappa, loLoc), hiLoc);
end
end
