function report = reference_path_validate(path, cfg)
%REFERENCE_PATH_VALIDATE Independently re-check a line-arc chain path.
%
% Recomputes every segment end pose in closed form and compares it with the
% next segment start pose (G1 continuity: position and heading continuous;
% curvature jumps allowed). Also re-checks the formal curvature domain,
% segment lengths and cumulative arc length. Intended both for freshly
% built paths and for imported/measured chains.

if nargin < 2 || isempty(cfg)
    cfg = reference_config();
end

if isfield(path, 'samples') && ...
        string(path.type) == "sampled_curvature_chain"
    report = validateSampledCurvaturePath(path, cfg);
    return;
end

segs = path.segments;
nSeg = numel(segs);

maxPosResidual = 0;
maxPsiResidual = 0;
kappaDomainOk = true;
lengthsOk = true;
arcLengthOk = true;

sExpected = 0;
for i = 1:nSeg
    seg = segs(i);
    if ~(isfinite(seg.length) && seg.length > 0)
        lengthsOk = false;
    end
    if abs(seg.s0 - sExpected) > cfg.tolEdge
        arcLengthOk = false;
    end
    sExpected = sExpected + seg.length;

    mag = abs(seg.kappa);
    if seg.type == "line"
        if mag ~= 0
            kappaDomainOk = false;
        end
    else
        if mag < cfg.kappaMagMin - cfg.tolKappaDomain || ...
                mag > cfg.kappaMagMax + cfg.tolKappaDomain
            kappaDomainOk = false;
        end
    end

    % Closed-form end pose of this segment.
    if seg.kappa == 0
        Xe = seg.X0 + seg.length * cos(seg.psi0);
        Ye = seg.Y0 + seg.length * sin(seg.psi0);
        psiE = seg.psi0;
    else
        psiE = seg.psi0 + seg.kappa * seg.length;
        Xe = seg.X0 + (sin(psiE) - sin(seg.psi0)) / seg.kappa;
        Ye = seg.Y0 - (cos(psiE) - cos(seg.psi0)) / seg.kappa;
    end

    if i < nSeg
        nxt = segs(i + 1);
        posResidual = hypot(nxt.X0 - Xe, nxt.Y0 - Ye);
        psiResidual = abs(atan2(sin(nxt.psi0 - psiE), cos(nxt.psi0 - psiE)));
        maxPosResidual = max(maxPosResidual, posResidual);
        maxPsiResidual = max(maxPsiResidual, psiResidual);
    else
        endResidual = hypot(path.endPose(1) - Xe, path.endPose(2) - Ye);
        maxPosResidual = max(maxPosResidual, endResidual);
    end
end

report.maxJoinPosResidual = maxPosResidual;
report.maxJoinPsiResidual = maxPsiResidual;
report.kappaDomainOk = kappaDomainOk;
report.lengthsOk = lengthsOk;
report.arcLengthOk = arcLengthOk;
report.totalLengthError = abs(path.totalLength - sExpected);
report.pass = kappaDomainOk && lengthsOk && arcLengthOk && ...
    maxPosResidual <= cfg.tolJoinPos && ...
    maxPsiResidual <= cfg.tolJoinPsi && ...
    report.totalLengthError <= cfg.tolEdge;
end

function report = validateSampledCurvaturePath(path, cfg)
samples = path.samples;
required = {'s', 'X', 'Y', 'psi', 'kappa'};
fieldsOk = all(isfield(samples, required));
if ~fieldsOk
    error('PFCS:G06PathValidate:SampleFields', ...
        'A sampled-curvature path lacks required sample arrays.');
end
n = numel(samples.s);
sizesOk = n >= 2 && numel(samples.X) == n && ...
    numel(samples.Y) == n && numel(samples.psi) == n && ...
    numel(samples.kappa) == n;
finiteOk = sizesOk && all(isfinite(samples.s(:))) && ...
    all(isfinite(samples.X(:))) && all(isfinite(samples.Y(:))) && ...
    all(isfinite(samples.psi(:))) && all(isfinite(samples.kappa(:)));
arcLengthOk = finiteOk && samples.s(1) == 0 && ...
    all(diff(samples.s(:)) > 0) && ...
    abs(samples.s(end)-path.totalLength) <= cfg.tolEdge;
kappaDomainOk = finiteOk && ...
    max(abs(samples.kappa(:))) <= ...
    cfg.kappaMagMax + cfg.tolKappaDomain;

segments = path.segments;
lengthsOk = numel(segments) == path.nSegments && ...
    all(isfinite([segments.length])) && all([segments.length] > 0);
segmentArcLengthOk = lengthsOk && ...
    abs(sum([segments.length])-path.totalLength) <= cfg.tolEdge;
if numel(segments) > 1
    joinKappa = abs([segments(1:end-1).kappa1] - ...
        [segments(2:end).kappa0]);
    maxKappaResidual = max(joinKappa);
else
    maxKappaResidual = 0;
end
startResidual = hypot(samples.X(1)-path.startPose(1), ...
    samples.Y(1)-path.startPose(2));
endResidual = hypot(samples.X(end)-path.endPose(1), ...
    samples.Y(end)-path.endPose(2));
headingResidual = abs(atan2(sin(samples.psi(end)-path.endPose(3)), ...
    cos(samples.psi(end)-path.endPose(3))));

report.maxJoinPosResidual = max(startResidual, endResidual);
report.maxJoinPsiResidual = headingResidual;
report.maxJoinKappaResidual = maxKappaResidual;
report.kappaDomainOk = kappaDomainOk;
report.curvatureContinuous = ...
    maxKappaResidual <= cfg.tolJoinKappa;
report.lengthsOk = lengthsOk;
report.arcLengthOk = arcLengthOk && segmentArcLengthOk;
report.totalLengthError = abs(samples.s(end)-path.totalLength);
report.pass = fieldsOk && sizesOk && finiteOk && report.arcLengthOk && ...
    kappaDomainOk && report.curvatureContinuous && ...
    report.maxJoinPosResidual <= cfg.tolJoinPos && ...
    report.maxJoinPsiResidual <= cfg.tolJoinPsi;
end
