function report = verify_reference_path_and_preview()
%VERIFY_REFERENCE_PATH_AND_PREVIEW Read-only G06 audit for the Reference module.
%
% Expectations were declared in the G06 theory submission BEFORE this
% program and the Reference sources were written. It only exercises the
% reference_* functions and compares against those declarations. It
% modifies no existing model, source file or result. Scope: Reference only
% (no Plant, no controller).
%
% Declared G06 checks:
%   RV1 builder/validator: the library paths (straight, turn_left R=5.2,
%       turn_right R=5.8, s_bend R=5.2 insert>=10) are G1 continuous
%       (junction position/heading residuals ~1e-12) with |kappa| inside
%       the formal domain; the user-confirmed constants are in the config;
%       out-of-domain radius, short S-bend insert and a corrupted chain are
%       rejected.
%   RV2 projection inverse: points constructed at P(s) + e*n_hat(s) with a
%       heading offset recover s, e_y and e_psi to numerical precision on
%       lines and arcs of both signs, in windowed tracking and at global
%       initialization, with the exact segment curvature.
%   RV3 signs: a point left of a straight path gives e_y > 0 and a heading
%       rotated left gives e_psi > 0 (G01); left/right arcs give
%       kappa = +/-1/R; a mirrored S-bend gives antisymmetric
%       (e_y, e_psi, kappa) with equal s*.
%   RV4 preview: kappa_prev matches the exact piecewise-constant curvature
%       at s* + k*vx*Ts across a line->arc junction (right-continuous),
%       and past the path end the extension returns kappa = 0 with the
%       frozen end heading; the junction-distance channel agrees.
%   RV5 tracking: riding the S-bend with sinusoidal lateral/heading offsets
%       keeps s* on the true arc length to 1e-6 with refValid = 1 through
%       the junctions and onto the end extension (path_end flagged); a
%       teleported pose pins the window edge and latches invalid after the
%       declared suspect limit; an |e_y| ramp beyond 2.0 m latches invalid
%       immediately and never silently relocates; an initialization beyond
%       the envelope is rejected.
%
% Status: UNVALIDATED_SMOKE_TEST_ONLY. Passing confirms only that the
% implementation obeys the declared G06 geometry and error semantics; it
% does not validate control performance or any physical parameter.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
addpath(rootDir, srcDir);

required = {'reference_config', 'reference_path_builder', ...
    'reference_path_validate', 'reference_path_eval', ...
    'reference_path_library', 'reference_error', 'reference_preview'};
for i = 1:numel(required)
    if exist(required{i}, 'file') ~= 2
        error('PFCS:G06ReferenceAudit:MissingSource', ...
            'src/%s.m is required.', required{i});
    end
end

runId = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
resultDir = fullfile(rootDir, 'results', 'g06_reference_audit', ...
    ['run_' runId]);
if ~exist(resultDir, 'dir')
    mkdir(resultDir);
end

cfg = reference_config();
meta = auditMeta(cfg);

[checks.RV1, rv1Data] = assessBuilder(cfg);
checks.RV2 = assessProjectionInverse(cfg);
checks.RV3 = assessSigns(cfg);
[checks.RV4, rv4Data] = assessPreview(cfg);
[checks.RV5, rv5Data] = assessTracking(cfg);
checks.overall_pass = checks.RV1.pass && checks.RV2.pass && ...
    checks.RV3.pass && checks.RV4.pass && checks.RV5.pass;

plotAudit(rv1Data, rv4Data, rv5Data, meta, ...
    fullfile(resultDir, 'G06_reference_audit.png'));

summaryPath = fullfile(resultDir, 'g06_reference_audit_summary.txt');
writeSummary(summaryPath, meta, checks);

matPath = fullfile(resultDir, 'g06_reference_audit_results.mat');
save(matPath, 'meta', 'checks', 'cfg', 'rv1Data', 'rv4Data', 'rv5Data');

report.status = meta.status;
report.conclusion_allowed = meta.conclusion_allowed;
report.overall_pass = checks.overall_pass;
report.result_dir = string(resultDir);
report.summary_file = string(summaryPath);
report.results_file = string(matPath);
report.checks = checks;

fprintf('\nG06 reference audit: pass=%d\n', checks.overall_pass);
fprintf('Status: %s; conclusion_allowed=false\n', meta.status);
fprintf('Results: %s\n\n', resultDir);
end

function meta = auditMeta(cfg)
meta.status = "UNVALIDATED_SMOKE_TEST_ONLY";
meta.conclusion_allowed = false;
meta.gate = "G06";
meta.scope = "Reference only (no Plant, no controller)";
meta.parameter_source = "USER_CONFIRMED_G06_2026_07_24";
meta.control_point_x = cfg.controlPointX;
meta.sample_time = cfg.Ts;
meta.radius_range = [cfg.radiusMin, cfg.radiusMax];
meta.ey_max = cfg.eyMax;
meta.predictions_declared_before_run = true;
meta.created = string(datetime('now', 'TimeZone', 'local'));
end

function state = trackingState(sPrev)
state = struct('initialized', true, 'sPrev', sPrev, ...
    'suspectCount', 0, 'latchedInvalid', false);
end

function pose = probePose(path, s, ey, dPsi)
q = reference_path_eval(path, s);
pose = [q.X - ey * sin(q.psi), q.Y + ey * cos(q.psi), q.psi + dPsi];
end

function [metrics, data] = assessBuilder(cfg)
data.paths = { ...
    reference_path_library('straight'), ...
    reference_path_library('turn_left', struct('radius', 5.2)), ...
    reference_path_library('turn_right', struct('radius', 5.8)), ...
    reference_path_library('s_bend', struct('radius', 5.2, 'insert', 10))};

maxPos = 0;
maxPsi = 0;
allValid = true;
for i = 1:numel(data.paths)
    v = reference_path_validate(data.paths{i}, cfg);
    maxPos = max(maxPos, v.maxJoinPosResidual);
    maxPsi = max(maxPsi, v.maxJoinPsiResidual);
    allValid = allValid && v.pass;
end
metrics.max_join_pos_residual = maxPos;
metrics.max_join_psi_residual = maxPsi;
metrics.library_paths_valid = allValid;

metrics.config_matches_user = cfg.controlPointX == 4.0 && ...
    cfg.controlPointY == 0.0 && cfg.Ts == 0.1 && ...
    cfg.radiusMin == 5.2 && cfg.radiusMax == 5.8 && cfg.eyMax == 2.0;

% Negative tests: each must be rejected with a PFCS:G06 identifier.
badSpec.initialPose = [0, 0, 0];
badSpec.segments = [ ...
    struct('type', 'line', 'length', 10, 'kappa', 0); ...
    struct('type', 'arc', 'length', 5, 'kappa', 1/4.0)];
metrics.rejects_out_of_domain_radius = ...
    expectError(@() reference_path_builder(badSpec, cfg), ...
    'PFCS:G06PathBuilder:KappaDomain');
metrics.rejects_short_sbend_insert = ...
    expectError(@() reference_path_library('s_bend', ...
    struct('insert', 5)), 'PFCS:G06PathLibrary:SBendInsert');
metrics.rejects_library_radius = ...
    expectError(@() reference_path_library('turn_left', ...
    struct('radius', 4.5)), 'PFCS:G06PathLibrary:Radius');

corrupted = data.paths{2};
corrupted.segments(2).X0 = corrupted.segments(2).X0 + 1.0e-3;
vBad = reference_path_validate(corrupted, cfg);
metrics.rejects_corrupted_chain = ~vBad.pass;

metrics.pass = allValid && ...
    maxPos <= cfg.tolJoinPos && maxPsi <= cfg.tolJoinPsi && ...
    metrics.config_matches_user && ...
    metrics.rejects_out_of_domain_radius && ...
    metrics.rejects_short_sbend_insert && ...
    metrics.rejects_library_radius && ...
    metrics.rejects_corrupted_chain;
end

function ok = expectError(fcn, identifier)
ok = false;
try
    fcn();
catch err
    ok = strcmp(err.identifier, identifier);
end
end

function metrics = assessProjectionInverse(cfg)
vx = 1.25;
cases = { ...
    struct('path', reference_path_library('turn_left', ...
    struct('radius', 5.2)), 'radius', 5.2, 'kappaSign', 1), ...
    struct('path', reference_path_library('turn_right', ...
    struct('radius', 5.8)), 'radius', 5.8, 'kappaSign', -1)};

sErrMax = 0;
eyErrMax = 0;
ePsiErrMax = 0;
kappaExact = true;
nProbes = 0;

for c = 1:numel(cases)
    path = cases{c}.path;
    R = cases{c}.radius;
    arcLen = R * pi / 2;
    s0Arc = 20.0;
    kappaArc = cases{c}.kappaSign / R;
    sGrid = [5, 15, s0Arc + 2, s0Arc + arcLen/2, s0Arc + arcLen - 2, ...
        s0Arc + arcLen + 5, s0Arc + arcLen + 15];
    eGrid = [-1.5, -0.5, 0, 0.5, 1.5];
    dPsiGrid = deg2rad([-20, 0, 20]);

    for si = 1:numel(sGrid)
        s = sGrid(si);
        if s >= s0Arc && s < s0Arc + arcLen
            kappaExp = kappaArc;
        else
            kappaExp = 0;
        end
        for ei = 1:numel(eGrid)
            for pi_ = 1:numel(dPsiGrid)
                pose = probePose(path, s, eGrid(ei), dPsiGrid(pi_));
                out = reference_error(path, pose, vx, ...
                    trackingState(s - 0.3), cfg);
                sErrMax = max(sErrMax, abs(out.sStar - s));
                eyErrMax = max(eyErrMax, abs(out.ey - eGrid(ei)));
                ePsiErrMax = max(ePsiErrMax, ...
                    abs(out.ePsi - dPsiGrid(pi_)));
                kappaExact = kappaExact && out.kappaRef == kappaExp;
                nProbes = nProbes + 1;
            end
        end
    end

    % Global initialization subset (state = []).
    for s = [5, s0Arc + arcLen/2, s0Arc + arcLen + 15]
        if s >= s0Arc && s < s0Arc + arcLen
            kappaExp = kappaArc;
        else
            kappaExp = 0;
        end
        for e = [-0.5, 0.5]
            pose = probePose(path, s, e, 0);
            out = reference_error(path, pose, vx, [], cfg);
            sErrMax = max(sErrMax, abs(out.sStar - s));
            eyErrMax = max(eyErrMax, abs(out.ey - e));
            kappaExact = kappaExact && out.kappaRef == kappaExp;
            nProbes = nProbes + 1;
        end
    end
end

metrics.probe_count = nProbes;
metrics.max_s_error = sErrMax;
metrics.max_ey_error = eyErrMax;
metrics.max_epsi_error = ePsiErrMax;
metrics.kappa_exact = kappaExact;
metrics.pass = sErrMax <= 1e-6 && eyErrMax <= 1e-9 && ...
    ePsiErrMax <= 1e-12 && kappaExact;
end

function metrics = assessSigns(cfg)
vx = 1.25;

% Straight path along +X: hand-checkable absolute geometry.
straight = reference_path_library('straight', struct('length', 60));
out = reference_error(straight, [10, 0.5, deg2rad(10)], vx, [], cfg);
metrics.straight_s = out.sStar;
metrics.straight_ey = out.ey;
metrics.straight_epsi_deg = rad2deg(out.ePsi);
leftPointPositive = abs(out.sStar - 10) <= 1e-9 && ...
    abs(out.ey - 0.5) <= 1e-12 && ...
    abs(out.ePsi - deg2rad(10)) <= 1e-12 && out.kappaRef == 0;

% Arc curvature signs at the arc midpoint.
turnL = reference_path_library('turn_left', struct('radius', 5.2));
turnR = reference_path_library('turn_right', struct('radius', 5.8));
sMidL = 20 + 5.2 * pi / 4;
sMidR = 20 + 5.8 * pi / 4;
outL = reference_error(turnL, probePose(turnL, sMidL, 0, 0), vx, [], cfg);
outR = reference_error(turnR, probePose(turnR, sMidR, 0, 0), vx, [], cfg);
metrics.kappa_left = outL.kappaRef;
metrics.kappa_right = outR.kappaRef;
arcSignsOk = outL.kappaRef == 1/5.2 && outR.kappaRef == -1/5.8;

% Mirror antisymmetry on the S-bend (arc signs swapped, poses mirrored
% about the X axis).
sBend = reference_path_library('s_bend', struct('radius', 5.2));
mirrorSpec.initialPose = [0, 0, 0];
mirrorSpec.segments = [ ...
    struct('type', 'line', 'length', 20, 'kappa', 0); ...
    struct('type', 'arc', 'length', 5.2 * pi / 2, 'kappa', -1/5.2); ...
    struct('type', 'line', 'length', 10, 'kappa', 0); ...
    struct('type', 'arc', 'length', 5.2 * pi / 2, 'kappa', 1/5.2); ...
    struct('type', 'line', 'length', 20, 'kappa', 0)];
mirrorSpec.name = "s_bend_mirrored";
sBendM = reference_path_builder(mirrorSpec, cfg);

arcLen = 5.2 * pi / 2;
sGrid = [10, 20 + arcLen/2, 20 + arcLen + 5, ...
    20 + arcLen + 10 + arcLen/2, 20 + 2*arcLen + 10 + 5];
mirrorResidual = 0;
for s = sGrid
    for e = [-0.8, 0.8]
        for dPsi = deg2rad([-15, 15])
            pose = probePose(sBend, s, e, dPsi);
            poseM = [pose(1), -pose(2), -pose(3)];
            a = reference_error(sBend, pose, vx, ...
                trackingState(s - 0.3), cfg);
            b = reference_error(sBendM, poseM, vx, ...
                trackingState(s - 0.3), cfg);
            mirrorResidual = max(mirrorResidual, max(abs([ ...
                a.ey + b.ey, a.ePsi + b.ePsi, ...
                a.kappaRef + b.kappaRef, a.sStar - b.sStar])));
        end
    end
end
metrics.mirror_antisymmetry_residual = mirrorResidual;

metrics.pass = leftPointPositive && arcSignsOk && ...
    mirrorResidual <= 1e-9;
end

function [metrics, data] = assessPreview(cfg)
vx = 1.25;
Np = 24;
turnL = reference_path_library('turn_left', struct('radius', 5.2));
arcLen = 5.2 * pi / 2;
s0Arc = 20.0;

% Junction crossing: s* half a metre before the arc; sample k=4 lands
% exactly on the junction and must take the arc curvature
% (right-continuous convention).
sStar = s0Arc - 0.5;
prev = reference_preview(turnL, sStar, vx, Np, cfg);
kappaExp = zeros(1, Np + 1);
for k = 0:Np
    sk = sStar + k * vx * cfg.Ts;
    if sk >= s0Arc && sk < s0Arc + arcLen
        kappaExp(k + 1) = 1/5.2;
    end
end
metrics.junction_kappa_exact = isequal(prev.kappa, kappaExp);
metrics.junction_sample_index = find(prev.kappa ~= 0, 1, 'first') - 1;
data.previewJunction = prev;
data.previewKappaExpected = kappaExp;
data.previewSStar = sStar;

% The junction-distance channel of reference_error agrees.
out = reference_error(turnL, probePose(turnL, sStar, 0, 0), vx, ...
    trackingState(sStar - 0.1), cfg);
metrics.dist_to_junction_error = abs(out.distToSegEnd - 0.5);

% Path end: samples past the end use the tangent extension with kappa = 0
% and the frozen end heading.
sEnd = turnL.totalLength - 0.3;
prevEnd = reference_preview(turnL, sEnd, vx, Np, cfg);
endPsi = turnL.endPose(3);
metrics.extension_kappa_zero = all(prevEnd.kappa == 0);
metrics.extension_flag_correct = ...
    isequal(prevEnd.onExtension, prevEnd.s >= turnL.totalLength);
metrics.extension_psi_error = max(abs( ...
    prevEnd.psi(prevEnd.onExtension) - endPsi));
metrics.extension_finite = all(isfinite([prevEnd.X, prevEnd.Y]));
data.previewEnd = prevEnd;

metrics.pass = metrics.junction_kappa_exact && ...
    metrics.junction_sample_index == 4 && ...
    metrics.dist_to_junction_error <= 1e-9 && ...
    metrics.extension_kappa_zero && ...
    metrics.extension_flag_correct && ...
    metrics.extension_psi_error <= 1e-12 && ...
    metrics.extension_finite;
end

function [metrics, data] = assessTracking(cfg)
vx = 1.25;
ds = vx * cfg.Ts;

% Sweep the S-bend with sinusoidal lateral/heading offsets, across both
% junction pairs and onto the end extension.
sBend = reference_path_library('s_bend', struct('radius', 5.2));
S = sBend.totalLength;
nTicks = ceil((S + 5 - 1) / ds) + 1;
sTrue = 1 + ds * (0:nTicks - 1);
tGrid = cfg.Ts * (0:nTicks - 1);
eyTrue = 0.5 * sin(2*pi*tGrid/8);
dPsiTrue = deg2rad(10) * sin(2*pi*tGrid/6);

sweep.sStar = zeros(1, nTicks);
sweep.ey = zeros(1, nTicks);
sweep.refValid = zeros(1, nTicks);
sweep.pathEnd = false(1, nTicks);
sweep.suspect = zeros(1, nTicks);
sweep.edge = false(1, nTicks);
state = [];
for k = 1:nTicks
    pose = probePose(sBend, sTrue(k), eyTrue(k), dPsiTrue(k));
    [out, state] = reference_error(sBend, pose, vx, state, cfg);
    sweep.sStar(k) = out.sStar;
    sweep.ey(k) = out.ey;
    sweep.refValid(k) = out.refValid;
    sweep.pathEnd(k) = out.pathEnd;
    sweep.suspect(k) = out.suspectCount;
    sweep.edge(k) = out.atWindowEdge;
end
data.sweep = sweep;
data.sweepSTrue = sTrue;
data.sweepEyTrue = eyTrue;

metrics.sweep_ticks = nTicks;
metrics.sweep_max_s_error = max(abs(sweep.sStar - sTrue));
metrics.sweep_max_ey_error = max(abs(sweep.ey - eyTrue));
metrics.sweep_all_valid = all(sweep.refValid == 1);
metrics.sweep_max_suspect = max(sweep.suspect);
metrics.sweep_any_edge = any(sweep.edge);
pathEndConsistent = ~any(sweep.pathEnd & (sTrue < S - 1e-3)) && ...
    all(sweep.pathEnd(sTrue > S + 1e-3));
metrics.sweep_path_end_consistent = pathEndConsistent;

% Teleport: +5 m along a straight path pins the window edge and latches
% invalid after cfg.suspectLimit consecutive suspect ticks; a later return
% to the nominal pose must NOT clear the latch (fail-loud).
straight = reference_path_library('straight', struct('length', 60));
nPre = 20;
nJump = cfg.suspectLimit + 2;
nBack = 5;
tele.refValid = zeros(1, nPre + nJump + nBack);
tele.edge = false(1, nPre + nJump + nBack);
state = [];
sCont = 1;
for k = 1:nPre + nJump + nBack
    if k > nPre && k <= nPre + nJump
        sPose = sCont + 5;
    else
        sPose = sCont;
    end
    pose = probePose(straight, sPose, 0, 0);
    [out, state] = reference_error(straight, pose, vx, state, cfg);
    tele.refValid(k) = out.refValid;
    tele.edge(k) = out.atWindowEdge;
    sCont = sCont + ds;
end
data.teleport = tele;
metrics.teleport_valid_before = all(tele.refValid(1:nPre) == 1);
metrics.teleport_edge_on_jump = all(tele.edge(nPre + 1:nPre + ...
    cfg.suspectLimit));
latchTick = find(tele.refValid == 0, 1, 'first');
metrics.teleport_latch_tick = latchTick;
metrics.teleport_latched_at_limit = ~isempty(latchTick) && ...
    latchTick == nPre + cfg.suspectLimit;
metrics.teleport_stays_latched = ~isempty(latchTick) && ...
    all(tele.refValid(latchTick:end) == 0);

% Lateral-error ramp beyond the envelope: latch at the first violating
% tick and stay latched even after the offset returns to zero.
nRamp = 100;
eyRamp = [linspace(0, 2.5, nRamp/2), linspace(2.5, 0, nRamp/2)];
ramp.refValid = zeros(1, nRamp);
state = [];
sPose = 1;
for k = 1:nRamp
    pose = probePose(straight, sPose, eyRamp(k), 0);
    [out, state] = reference_error(straight, pose, vx, state, cfg);
    ramp.refValid(k) = out.refValid;
    sPose = sPose + ds;
end
data.ramp = ramp;
data.rampEy = eyRamp;
firstViolation = find(abs(eyRamp) > cfg.eyMax, 1, 'first');
rampLatchTick = find(ramp.refValid == 0, 1, 'first');
metrics.ramp_first_violation_tick = firstViolation;
metrics.ramp_latch_tick = rampLatchTick;
metrics.ramp_latched_at_violation = ~isempty(rampLatchTick) && ...
    rampLatchTick == firstViolation;
metrics.ramp_stays_latched = all(ramp.refValid(firstViolation:end) == 0);

% Initialization outside the envelope is rejected outright.
outInit = reference_error(straight, probePose(straight, 10, 2.5, 0), ...
    vx, [], cfg);
metrics.init_reject_beyond_envelope = outInit.refValid == 0;

metrics.pass = metrics.sweep_max_s_error <= 1e-6 && ...
    metrics.sweep_max_ey_error <= 1e-9 && ...
    metrics.sweep_all_valid && ...
    metrics.sweep_max_suspect == 0 && ...
    ~metrics.sweep_any_edge && ...
    pathEndConsistent && ...
    metrics.teleport_valid_before && ...
    metrics.teleport_edge_on_jump && ...
    metrics.teleport_latched_at_limit && ...
    metrics.teleport_stays_latched && ...
    metrics.ramp_latched_at_violation && ...
    metrics.ramp_stays_latched && ...
    metrics.init_reject_beyond_envelope;
end

function plotAudit(rv1Data, rv4Data, rv5Data, meta, filePath)
figure('Visible', 'off', 'Position', [100 100 1200 720]);

subplot(2, 2, 1);
hold on;
names = cell(1, numel(rv1Data.paths));
for i = 1:numel(rv1Data.paths)
    path = rv1Data.paths{i};
    sPlot = linspace(0, path.totalLength, 400);
    XY = zeros(numel(sPlot), 2);
    for k = 1:numel(sPlot)
        q = reference_path_eval(path, sPlot(k));
        XY(k, :) = [q.X, q.Y];
    end
    plot(XY(:, 1), XY(:, 2), 'LineWidth', 1.2);
    names{i} = char(path.name);
end
grid on; axis equal;
xlabel('X [m]'); ylabel('Y [m]');
title('RV1 library paths (G1 line-arc chains)');
legend(names, 'Interpreter', 'none', 'Location', 'best');

subplot(2, 2, 2);
yyaxis left;
semilogy(rv5Data.sweepSTrue, ...
    max(abs(rv5Data.sweep.sStar - rv5Data.sweepSTrue), 1e-18), ...
    'LineWidth', 1.0);
ylabel('|s* - s_{true}| [m]');
yyaxis right;
plot(rv5Data.sweepSTrue, rv5Data.sweep.ey, 'LineWidth', 1.0);
ylabel('e_y [m]');
grid on; xlabel('s_{true} [m]');
title('RV5 S-bend tracking sweep');

subplot(2, 2, 3);
stairs(rv4Data.previewJunction.s, rv4Data.previewJunction.kappa, ...
    'LineWidth', 1.4);
hold on;
stairs(rv4Data.previewJunction.s, rv4Data.previewKappaExpected, '--', ...
    'LineWidth', 1.0);
grid on; xlabel('s [m]'); ylabel('\kappa [1/m]');
title('RV4 curvature preview across the junction');
legend({'preview', 'declared'}, 'Location', 'best');

subplot(2, 2, 4);
plot(rv5Data.teleport.refValid, 'LineWidth', 1.4);
hold on;
plot(rv5Data.ramp.refValid, 'LineWidth', 1.4);
grid on; ylim([-0.1 1.1]);
xlabel('tick'); ylabel('refValid');
title('RV5 fail-loud latches (teleport, e_y ramp)');
legend({'teleport +5 m', 'e_y ramp > 2 m'}, 'Location', 'best');

sgtitle(sprintf('G06 reference audit (%s, conclusion_allowed=false)', ...
    meta.status), 'Interpreter', 'none');
exportgraphics(gcf, filePath, 'Resolution', 300);
close(gcf);
end

function writeSummary(path, meta, checks)
fid = fopen(path, 'w');
if fid < 0
    error('PFCS:G06ReferenceAudit:SummaryOpen', ...
        'Cannot open the audit summary path.');
end
cleaner = onCleanup(@() fclose(fid));

fprintf(fid, 'Gate: %s\n', meta.gate);
fprintf(fid, 'Scope: %s\n', meta.scope);
fprintf(fid, 'Status: %s\n', meta.status);
fprintf(fid, 'Conclusion allowed: %d\n', meta.conclusion_allowed);
fprintf(fid, 'Parameter source: %s\n', meta.parameter_source);
fprintf(fid, 'Control point x (rear-axle frame): %.3f m\n', ...
    meta.control_point_x);
fprintf(fid, 'Reference sample time: %.3f s\n', meta.sample_time);
fprintf(fid, 'Formal turn radius range: [%.3f, %.3f] m\n', ...
    meta.radius_range(1), meta.radius_range(2));
fprintf(fid, 'Predictions declared before run: %d\n', ...
    meta.predictions_declared_before_run);
fprintf(fid, 'Overall pass: %d\n\n', checks.overall_pass);

writeBlock(fid, 'RV1 builder/validator + config', checks.RV1);
writeBlock(fid, 'RV2 projection inverse', checks.RV2);
writeBlock(fid, 'RV3 sign conventions + mirror', checks.RV3);
writeBlock(fid, 'RV4 curvature preview', checks.RV4);
writeBlock(fid, 'RV5 tracking, latches, initialization', checks.RV5);

fprintf(fid, ['\nInterpretation: this audit confirms only that the ' ...
    'Reference implementation obeys the G06 geometry, sign and error ' ...
    'semantics declared before the run. It does not validate control ' ...
    'performance or any physical parameter.\n']);
end

function writeBlock(fid, name, metrics)
fprintf(fid, '%s pass: %d\n', name, metrics.pass);
fields = fieldnames(metrics);
for i = 1:numel(fields)
    field = fields{i};
    if strcmp(field, 'pass')
        continue;
    end
    value = metrics.(field);
    if isempty(value)
        fprintf(fid, '  %s: []\n', field);
    elseif isscalar(value) && isnumeric(value)
        fprintf(fid, '  %s: %.9g\n', field, value);
    elseif isscalar(value) && islogical(value)
        fprintf(fid, '  %s: %d\n', field, value);
    end
end
fprintf(fid, '\n');
end
