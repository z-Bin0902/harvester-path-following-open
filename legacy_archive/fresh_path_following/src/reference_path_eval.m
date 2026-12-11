function q = reference_path_eval(path, s)
%REFERENCE_PATH_EVAL Closed-form pose/curvature of a line-arc chain at s.
%
% Conventions (declared in G06):
%   * kappa(s) is right-continuous: segment i covers s in [s0_i, s0_i+L_i).
%   * s >= totalLength evaluates the virtual end-tangent extension
%     (kappa = 0, segIndex = nSegments+1, onExtension = true).
%   * s < 0 evaluates the start-tangent back-extension (kappa = 0,
%     segIndex = 0, onExtension = true). Formal runs never score there.
%
% Outputs: q.X, q.Y, q.psi, q.kappa, q.segIndex, q.onExtension.

segs = path.segments;
nSeg = numel(segs);

if s < 0
    p0 = path.startPose;
    q.X = p0(1) + s * cos(p0(3));
    q.Y = p0(2) + s * sin(p0(3));
    q.psi = p0(3);
    q.kappa = 0;
    q.segIndex = 0;
    q.onExtension = true;
    return;
end

if s >= path.totalLength
    pe = path.endPose;
    ds = s - path.totalLength;
    q.X = pe(1) + ds * cos(pe(3));
    q.Y = pe(2) + ds * sin(pe(3));
    q.psi = pe(3);
    q.kappa = 0;
    q.segIndex = nSeg + 1;
    q.onExtension = true;
    return;
end

if isfield(path, 'samples') && ...
        string(path.type) == "sampled_curvature_chain"
    q.X = interp1(path.samples.s, path.samples.X, s, 'linear');
    q.Y = interp1(path.samples.s, path.samples.Y, s, 'linear');
    q.psi = interp1(path.samples.s, path.samples.psi, s, 'linear');
    q.kappa = interp1(path.samples.s, path.samples.kappa, s, 'linear');
    segmentEnds = [segs.s0] + [segs.length];
    idx = find(s < segmentEnds, 1, 'first');
    if isempty(idx)
        idx = nSeg;
    end
    q.segIndex = idx;
    q.onExtension = false;
    return;
end

idx = nSeg;
for i = 1:nSeg - 1
    if s < segs(i + 1).s0
        idx = i;
        break;
    end
end

seg = segs(idx);
sLoc = s - seg.s0;
if seg.kappa == 0
    q.X = seg.X0 + sLoc * cos(seg.psi0);
    q.Y = seg.Y0 + sLoc * sin(seg.psi0);
    q.psi = seg.psi0;
else
    psiS = seg.psi0 + seg.kappa * sLoc;
    q.X = seg.X0 + (sin(psiS) - sin(seg.psi0)) / seg.kappa;
    q.Y = seg.Y0 - (cos(psiS) - cos(seg.psi0)) / seg.kappa;
    q.psi = psiS;
end
q.kappa = seg.kappa;
q.segIndex = idx;
q.onExtension = false;
end
