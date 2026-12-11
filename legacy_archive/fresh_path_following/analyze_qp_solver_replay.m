function report = analyze_qp_solver_replay(sourceMat)
%ANALYZE_QP_SOLVER_REPLAY Offline replay of captured G08 failure/slow QPs.
%
% This is a diagnostic program, not a controller configuration. It never
% changes the live solver, constraints, weights, fallback, command or CV5
% pass rule. The input MAT must come from run_g08_controller_audit with the
% audit-only two-phase QP snapshot capture enabled.
%
% Exact full-row variants:
%   IP200       current interior-point-convex profile, replayed verbatim
%   IP1000      diagnostic-only raised iteration ceiling
%   AS_RAW200   active-set with the controller's stored numeric z0
%   AS_FEAS200  active-set with a shifted, hard-feasible numeric seed
%   JAC_IP200   exact variable/row/objective scaling; Jacobi on Huu and
%               declared physical scales for the zero-Hessian slacks
%
% All candidate solutions are restored to the original physical variables
% and judged with the same 1e-7 scaled KKT gate used by CV3. Subsampling is
% deliberately absent because it changes the shared-slack epigraph and
% must not be confounded with a solver-algorithm diagnosis.

rootDir = fileparts(mfilename('fullpath'));
addpath(rootDir, fullfile(rootDir, 'src'));

if nargin < 1 || strlength(string(sourceMat)) == 0
    sourceMat = latestSnapshotMat(rootDir);
end
sourceMat = char(sourceMat);
if exist(sourceMat, 'file') ~= 2
    error('PFCS:G08Replay:MissingInput', ...
        'QP snapshot MAT does not exist: %s', sourceMat);
end

loaded = load(sourceMat, 'cv5Data', 'ccfg', 'nom');
if ~isfield(loaded, 'cv5Data') || ~isfield(loaded, 'ccfg')
    error('PFCS:G08Replay:InputSchema', ...
        'Input MAT must contain cv5Data and ccfg.');
end
records = flattenSnapshots(loaded.cv5Data);
if isempty(records)
    error('PFCS:G08Replay:NoSnapshots', ...
        'Input MAT contains no captured QP snapshots.');
end

runId = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
resultDir = fullfile(fileparts(sourceMat), ['qp_replay_' runId]);
if ~exist(resultDir, 'dir')
    mkdir(resultDir);
end

opts.ip200 = makeOptions("interior-point-convex", 200);
opts.ip1000 = makeOptions("interior-point-convex", 1000);
opts.as200 = makeOptions("active-set", 200);
kktTolerance = 1e-7;
repeats = 3;

% Warm each implementation path before recording wall-clock distributions.
qWarm = records{1}.qp;
seedWarm = feasibleShiftedSeed(qWarm);
solveOriginal(qWarm, opts.ip200, qWarm.initialGuess);
solveOriginal(qWarm, opts.ip1000, qWarm.initialGuess);
solveOriginal(qWarm, opts.as200, qWarm.initialGuess);
solveOriginal(qWarm, opts.as200, seedWarm);
solveJacobiScaled(qWarm, opts.ip200, seedWarm, loaded.ccfg);

n = numel(records);
details = cell(n, 1);
rows = repmat(emptyRow(), n, 1);
variantNames = ["ip200", "ip1000", "asRaw200", ...
    "asFeas200", "jacIp200"];

for i = 1:n
    rec = records{i};
    qp = rec.qp;
    [seedFeasible, seedInfo] = feasibleShiftedSeed(qp);
    rawViolation = primalViolation(qp, qp.initialGuess);

    % Rotate execution order by snapshot to avoid giving one variant every
    % cold or every late CPU slot. Each QP/variant is repeated independently
    % and the median solver-only time is retained.
    variantSolvers = { ...
        @() solveOriginal(qp, opts.ip200, qp.initialGuess), ...
        @() solveOriginal(qp, opts.ip1000, qp.initialGuess), ...
        @() solveOriginal(qp, opts.as200, qp.initialGuess), ...
        @() solveOriginal(qp, opts.as200, seedFeasible), ...
        @() solveJacobiScaled(qp, opts.ip200, seedFeasible, loaded.ccfg)};
    order = circshift(1:numel(variantSolvers), [0, mod(i - 1, 5)]);
    variants = struct();
    timeSamples = struct();
    for r = 1:repeats
        for j = order
            name = variantNames(j);
            candidate = variantSolvers{j}();
            if r == 1
                variants.(name) = candidate;
                timeSamples.(name) = nan(repeats, 1);
            end
            timeSamples.(name)(r) = candidate.solverTime;
        end
    end
    for j = 1:numel(variantNames)
        name = variantNames(j);
        variants.(name).solverTimeSamples = timeSamples.(name);
        variants.(name).solverTime = median(timeSamples.(name));
        if name == "asFeas200"
            variants.(name).seedBuildTime = seedInfo.seconds;
        end
        variants.(name).totalTime = variants.(name).solverTime + ...
            variants.(name).seedBuildTime;
        variants.(name).kkt = physicalKkt(qp, variants.(name));
        variants.(name).valid = variants.(name).exitflag == 1 && ...
            variants.(name).kkt.scaledMaximum <= kktTolerance;
    end

    reference = chooseReference(variants);
    for j = 1:numel(variantNames)
        name = variantNames(j);
        variants.(name) = compareToReference( ...
            qp, variants.(name), reference);
    end

    spectrum = qpSpectrum(qp, loaded.ccfg);
    tight = sharedSlackTightRows(qp, reference);
    rows(i) = makeRow(rec, qp, rawViolation, seedInfo, spectrum, ...
        variants, tight);

    details{i}.identity = rmfield(rec, 'qp');
    details{i}.spectrum = spectrum;
    details{i}.rawSeedViolation = rawViolation;
    details{i}.feasibleSeed = seedInfo;
    details{i}.reference = reference;
    details{i}.variants = variants;
    details{i}.sharedSlackTightRows = tight;
end

diagnostics = struct2table(rows);
csvPath = fullfile(resultDir, 'g08_qp_replay_table.csv');
writetable(diagnostics, csvPath);

summary = summarizeReplay(diagnostics, kktTolerance);
summaryPath = fullfile(resultDir, 'g08_qp_replay_summary.txt');
writeSummary(summaryPath, sourceMat, summary, diagnostics, repeats);

matPath = fullfile(resultDir, 'g08_qp_replay_results.mat');
save(matPath, 'sourceMat', 'diagnostics', 'details', 'summary', ...
    'kktTolerance', 'repeats');

report.status = "DIAGNOSTIC_ONLY";
report.controller_modified = false;
report.constraint_rows_modified = false;
report.source_mat = string(sourceMat);
report.result_dir = string(resultDir);
report.summary_file = string(summaryPath);
report.table_file = string(csvPath);
report.results_file = string(matPath);
report.summary = summary;

fprintf('\nG08 QP replay audit: %d captured QPs (%d original failures)\n', ...
    height(diagnostics), sum(diagnostics.stored_failure));
fprintf('Full-row solver validity: IP200=%d IP1000=%d AS_RAW200=%d ', ...
    summary.ip200.valid_count, summary.ip1000.valid_count, ...
    summary.asRaw200.valid_count);
fprintf('AS_FEAS200=%d JAC_IP200=%d\n', ...
    summary.asFeas200.valid_count, summary.jacIp200.valid_count);
fprintf('Results: %s\n\n', resultDir);
end

function sourceMat = latestSnapshotMat(rootDir)
auditDir = fullfile(rootDir, 'results', 'g08_controller_audit');
dirs = dir(fullfile(auditDir, 'run_*'));
[~, order] = sort([dirs.datenum], 'descend');
for i = order
    candidate = fullfile(dirs(i).folder, dirs(i).name, ...
        'g08_controller_audit_results.mat');
    if exist(candidate, 'file') ~= 2
        continue;
    end
    probe = load(candidate, 'cv5Data');
    if isfield(probe, 'cv5Data') && isfield(probe.cv5Data, 'cases') && ...
            any(cellfun(@(x) isfield(x, 'qpSnapshots') && ...
            ~isempty(x.qpSnapshots), probe.cv5Data.cases))
        sourceMat = candidate;
        return;
    end
end
error('PFCS:G08Replay:NoCapturedRun', ...
    'No G08 audit MAT with QP snapshots was found.');
end

function records = flattenSnapshots(cv5Data)
records = cell(0, 1);
for c = 1:numel(cv5Data.cases)
    run = cv5Data.cases{c};
    if ~isfield(run, 'qpSnapshots')
        continue;
    end
    for k = 1:numel(run.qpSnapshots)
        records{end + 1, 1} = run.qpSnapshots{k}; %#ok<AGROW>
    end
end
end

function options = makeOptions(algorithm, maxIterations)
% Set the iteration ceiling AFTER choosing Algorithm. In R2023b changing
% to active-set otherwise silently replaces 200 by its much larger default.
options = optimoptions('quadprog', ...
    'Algorithm', char(algorithm), ...
    'Display', 'off', ...
    'MaxIterations', maxIterations, ...
    'OptimalityTolerance', 1e-8, ...
    'ConstraintTolerance', 1e-8);
end

function result = solveOriginal(qp, options, x0)
t = tic;
[z, cost, exitflag, output, lambda] = quadprog( ...
    qp.H, qp.f, qp.Aineq, qp.bineq, [], [], qp.lb, qp.ub, x0, options);
result.solverTime = toc(t);
result.seedBuildTime = 0;
result.totalTime = result.solverTime;
result.z = z;
result.costReturned = cost;
result.exitflag = exitflag;
result.output = output;
result.lambda = lambda;
result.iterations = outputIterations(output);
result.transform = "none";
end

function result = solveJacobiScaled(qp, options, x0Physical, ccfg)
% H has three structural zero diagonals for the linear shared slacks, so a
% full Jacobi scale is undefined. Apply Jacobi only to the positive command
% block and use declared physical envelopes for the three slack scales.
tTransform = tic;
Nc = size(qp.H, 1) - 3;
hDiag = diag(qp.H(1:Nc, 1:Nc));
if any(~isfinite(hDiag)) || any(hDiag <= 0)
    error('PFCS:G08Replay:JacobiCommandBlock', ...
        'The command Hessian diagonal must be finite and positive.');
end
d = [1 ./ sqrt(hDiag); ...
    ccfg.deltaSoftMax; ...
    ccfg.rateMax; ...
    ccfg.eySoftMax];

Hscaled = (d * d.') .* qp.H;
fScaled = d .* qp.f;
AvariableScaled = qp.Aineq .* d.';

% Positive row normalization is exactly feasible-set preserving.
rowMagnitude = max([max(abs(AvariableScaled), [], 2), ...
    abs(qp.bineq), 1e-12 * ones(size(qp.bineq))], [], 2);
rowScale = 1 ./ rowMagnitude;
Ascaled = rowScale .* AvariableScaled;
bscaled = rowScale .* qp.bineq;

% Positive objective scaling is minimizer preserving. Physical-coordinate
% KKT below maps multipliers back and rejects any loss of actual accuracy.
objectiveScale = 1 / max([1; abs(fScaled)]);
Hscaled = objectiveScale * Hscaled;
fScaled = objectiveScale * fScaled;

y0 = x0Physical ./ d;
lbScaled = qp.lb ./ d;
ubScaled = qp.ub ./ d;
transformTime = toc(tTransform);
t = tic;
[y, cost, exitflag, output, lambdaScaled] = quadprog( ...
    Hscaled, fScaled, Ascaled, bscaled, [], [], ...
    lbScaled, ubScaled, y0, options);
result.solverTime = toc(t);
result.seedBuildTime = transformTime;
result.totalTime = result.solverTime + transformTime;
result.z = d .* y;
result.costReturned = cost;
result.exitflag = exitflag;
result.output = output;
result.iterations = outputIterations(output);
result.transform = "jacobi_command_physical_slack";
result.variableScale = d;
result.rowScale = rowScale;
result.objectiveScale = objectiveScale;
result.lambda.ineqlin = ...
    rowScale .* lambdaScaled.ineqlin / objectiveScale;
result.lambda.eqlin = lambdaScaled.eqlin / objectiveScale;
result.lambda.lower = ...
    lambdaScaled.lower ./ d / objectiveScale;
result.lambda.upper = ...
    lambdaScaled.upper ./ d / objectiveScale;
end

function iterations = outputIterations(output)
iterations = NaN;
if isfield(output, 'iterations')
    iterations = output.iterations;
end
end

function [seed, info] = feasibleShiftedSeed(qp)
t = tic;
Nc = size(qp.H, 1) - 3;
if qp.initialGuessProvided && numel(qp.initialGuessRaw) == Nc + 3
    previous = qp.initialGuessRaw(:);
else
    previous = qp.initialGuess(:);
end

candidate = [previous(2:Nc); previous(Nc)];
U = zeros(Nc, 1);
last = qp.lastU;
for k = 1:Nc
    lo = max(qp.lb(k), last - qp.rateBound(k));
    hi = min(qp.ub(k), last + qp.rateBound(k));
    U(k) = min(max(candidate(k), lo), hi);
    last = U(k);
end

seed = [U; zeros(3, 1)];
for j = 1:3
    column = qp.Aineq(:, Nc + j);
    rows = find(column < 0);
    required = (qp.Aineq(rows, 1:Nc) * U - qp.bineq(rows)) ./ ...
        (-column(rows));
    seed(Nc + j) = max([0; required]);
end
seed = min(max(seed, qp.lb), qp.ub);
info.seconds = toc(t);
info.max_violation = primalViolation(qp, seed);
info.is_feasible = info.max_violation <= 1e-10;
info.shifted = true;
end

function violation = primalViolation(qp, z)
if isempty(z) || numel(z) ~= numel(qp.f)
    violation = inf;
    return;
end
lower = qp.lb - z;
upper = z - qp.ub;
violation = max([0; qp.Aineq * z - qp.bineq; ...
    lower(isfinite(lower)); upper(isfinite(upper))]);
end

function residual = physicalKkt(qp, result)
if isempty(result.z) || ~isfield(result, 'lambda') || ...
        ~isstruct(result.lambda)
    residual = infiniteKkt();
    return;
end
z = result.z;
lambda = result.lambda;
required = {'ineqlin', 'lower', 'upper'};
if any(~isfield(lambda, required))
    residual = infiniteKkt();
    return;
end

stationarity = qp.H*z + qp.f + qp.Aineq.'*lambda.ineqlin ...
    - lambda.lower + lambda.upper;
ineqSlack = qp.bineq - qp.Aineq*z;
lowerFinite = isfinite(qp.lb);
upperFinite = isfinite(qp.ub);
lowerSlack = z(lowerFinite) - qp.lb(lowerFinite);
upperSlack = qp.ub(upperFinite) - z(upperFinite);

raw.stationarity = norm(stationarity, inf);
raw.primal = max([0; -ineqSlack; -lowerSlack; -upperSlack]);
raw.dual = max([0; -lambda.ineqlin; ...
    -lambda.lower(lowerFinite); -lambda.upper(upperFinite)]);
raw.complementarity = max([0; ...
    abs(lambda.ineqlin .* ineqSlack); ...
    abs(lambda.lower(lowerFinite) .* lowerSlack); ...
    abs(lambda.upper(upperFinite) .* upperSlack)]);

stationarityScale = max([1; abs(qp.H*z); abs(qp.f); ...
    abs(qp.Aineq.'*lambda.ineqlin); abs(lambda.lower); ...
    abs(lambda.upper)]);
primalScale = max([1; abs(qp.Aineq*z); abs(qp.bineq); abs(z); ...
    abs(qp.lb(lowerFinite)); abs(qp.ub(upperFinite))]);
dualScale = max([1; lambda.ineqlin; lambda.lower(lowerFinite); ...
    lambda.upper(upperFinite)]);
ineqMagnitude = max(abs(qp.Aineq*z), abs(qp.bineq));
ineqCompScale = max(1, ...
    abs(lambda.ineqlin) .* max(1, ineqMagnitude));
lowerMagnitude = max(abs(z(lowerFinite)), abs(qp.lb(lowerFinite)));
lowerCompScale = max(1, ...
    abs(lambda.lower(lowerFinite)) .* max(1, lowerMagnitude));
upperMagnitude = max(abs(z(upperFinite)), abs(qp.ub(upperFinite)));
upperCompScale = max(1, ...
    abs(lambda.upper(upperFinite)) .* max(1, upperMagnitude));

residual.stationarity = raw.stationarity;
residual.primal = raw.primal;
residual.dual = raw.dual;
residual.complementarity = raw.complementarity;
residual.scaledStationarity = max(abs(stationarity) ./ stationarityScale);
residual.scaledPrimal = raw.primal / primalScale;
residual.scaledDual = raw.dual / dualScale;
residual.scaledComplementarity = max([0; ...
    abs(lambda.ineqlin .* ineqSlack) ./ ineqCompScale; ...
    abs(lambda.lower(lowerFinite) .* lowerSlack) ./ lowerCompScale; ...
    abs(lambda.upper(upperFinite) .* upperSlack) ./ upperCompScale]);
residual.scaledMaximum = max([residual.scaledStationarity, ...
    residual.scaledPrimal, residual.scaledDual, ...
    residual.scaledComplementarity]);
end

function residual = infiniteKkt()
residual.stationarity = inf;
residual.primal = inf;
residual.dual = inf;
residual.complementarity = inf;
residual.scaledStationarity = inf;
residual.scaledPrimal = inf;
residual.scaledDual = inf;
residual.scaledComplementarity = inf;
residual.scaledMaximum = inf;
end

function reference = chooseReference(variants)
preference = ["ip1000", "asFeas200", "asRaw200", ...
    "jacIp200", "ip200"];
for name = preference
    candidate = variants.(name);
    if candidate.valid
        reference = candidate;
        reference.variant = name;
        return;
    end
end
reference = variants.ip1000;
reference.variant = "none_valid";
end

function result = compareToReference(qp, result, reference)
if isempty(result.z) || isempty(reference.z)
    result.maxCommandDifference = inf;
    result.firstCommandDifference = inf;
    result.relativeObjectiveDifference = inf;
    return;
end
Nc = size(qp.H, 1) - 3;
result.maxCommandDifference = ...
    max(abs(result.z(1:Nc) - reference.z(1:Nc)));
result.firstCommandDifference = abs(result.z(1) - reference.z(1));
objective = 0.5 * result.z.' * qp.H * result.z + qp.f.' * result.z;
referenceObjective = 0.5 * reference.z.' * qp.H * reference.z + ...
    qp.f.' * reference.z;
result.physicalObjective = objective;
result.relativeObjectiveDifference = ...
    abs(objective - referenceObjective) / max(1, abs(referenceObjective));
end

function spectrum = qpSpectrum(qp, ccfg)
Nc = size(qp.H, 1) - 3;
Huu = (qp.H(1:Nc, 1:Nc) + qp.H(1:Nc, 1:Nc).') / 2;
e = eig(Huu);
spectrum.huuCondition = cond(Huu);
spectrum.huuMinEigenvalue = min(e);
spectrum.huuMaxEigenvalue = max(e);
spectrum.fullHRank = rank(qp.H);
spectrum.fullHCondition = cond(qp.H);
spectrum.pNorm2 = norm(qp.P, 2);

guNorm = vecnorm(qp.Gu, 2, 1);
spectrum.guColumnNormMin = min(guNorm);
spectrum.guColumnNormMax = max(guNorm);
spectrum.guColumnNormSpan = max(guNorm) / min(guNorm);
spectrum.guFirstOverLast = guNorm(1) / guNorm(end);

Q = diag([ccfg.qEy, ccfg.qEpsi, ccfg.qVy, ccfg.qR, ...
    ccfg.qDelta, ccfg.qDeltaDot]);
Qblk = kron(eye(ccfg.Np), Q);
Qblk(end-5:end, end-5:end) = qp.P;
[V, D] = eig((Qblk + Qblk.') / 2);
sqrtQ = V * diag(sqrt(max(diag(D), 0))) * V.';
weightedNorm = vecnorm(sqrtQ * qp.Gu, 2, 1);
spectrum.weightedGuNormSpan = max(weightedNorm) / min(weightedNorm);
spectrum.weightedGuFirstOverLast = weightedNorm(1) / weightedNorm(end);
end

function tight = sharedSlackTightRows(qp, reference)
tight = nan(1, 3);
if isempty(reference.z) || ~reference.valid
    return;
end
Nc = size(qp.H, 1) - 3;
row = 2 * Nc;
Np = (size(qp.Aineq, 1) - 2 * Nc) / 6;
slack = qp.bineq - qp.Aineq * reference.z;
for j = 1:3
    rows = row + (1:2 * Np);
    scale = max(1, max(abs(qp.bineq(rows))));
    tight(j) = sum(abs(slack(rows)) <= 1e-7 * scale);
    row = row + 2 * Np;
end
end

function row = emptyRow()
row.case_name = "";
row.time_s = NaN;
row.tick = NaN;
row.stored_failure = false;
row.stored_qp_slow = false;
row.stored_core_slow = false;
row.nl_mode = NaN;
row.kappa_now = NaN;
row.preview_abs_kappa_max = NaN;
row.stored_exitflag = NaN;
row.stored_iterations = NaN;
row.stored_qp_time_s = NaN;
row.raw_seed_max_violation = NaN;
row.feasible_seed_max_violation = NaN;
row.feasible_seed_build_s = NaN;
row.huu_condition = NaN;
row.p_norm_2 = NaN;
row.gu_column_span = NaN;
row.gu_first_over_last = NaN;
row.weighted_gu_column_span = NaN;
row.tight_delta_rows = NaN;
row.tight_delta_dot_rows = NaN;
row.tight_ey_rows = NaN;
names = ["ip200", "ip1000", "asRaw200", "asFeas200", "jacIp200"];
for name = names
    row.(name + "_exitflag") = NaN;
    row.(name + "_iterations") = NaN;
    row.(name + "_time_s") = NaN;
    row.(name + "_total_time_s") = NaN;
    row.(name + "_valid") = false;
    row.(name + "_scaled_kkt") = NaN;
    row.(name + "_u0_diff_rad") = NaN;
    row.(name + "_objective_rel_diff") = NaN;
end
end

function row = makeRow(rec, qp, rawViolation, seedInfo, spectrum, ...
        variants, tight)
row = emptyRow();
row.case_name = string(rec.caseName);
row.time_s = rec.time;
row.tick = rec.tick;
row.stored_failure = rec.trigger.failure;
row.stored_qp_slow = rec.trigger.qpSlow;
row.stored_core_slow = rec.trigger.coreSlow;
row.nl_mode = rec.nlMode;
row.kappa_now = rec.feedback.kappaPrev(1);
row.preview_abs_kappa_max = max(abs(rec.feedback.kappaPrev));
row.stored_exitflag = qp.exitflag;
row.stored_iterations = qp.iterations;
row.stored_qp_time_s = qp.quadprogTime;
row.raw_seed_max_violation = rawViolation;
row.feasible_seed_max_violation = seedInfo.max_violation;
row.feasible_seed_build_s = seedInfo.seconds;
row.huu_condition = spectrum.huuCondition;
row.p_norm_2 = spectrum.pNorm2;
row.gu_column_span = spectrum.guColumnNormSpan;
row.gu_first_over_last = spectrum.guFirstOverLast;
row.weighted_gu_column_span = spectrum.weightedGuNormSpan;
row.tight_delta_rows = tight(1);
row.tight_delta_dot_rows = tight(2);
row.tight_ey_rows = tight(3);

names = ["ip200", "ip1000", "asRaw200", "asFeas200", "jacIp200"];
for name = names
    v = variants.(name);
    row.(name + "_exitflag") = v.exitflag;
    row.(name + "_iterations") = v.iterations;
    row.(name + "_time_s") = v.solverTime;
    row.(name + "_total_time_s") = v.totalTime;
    row.(name + "_valid") = v.valid;
    row.(name + "_scaled_kkt") = v.kkt.scaledMaximum;
    row.(name + "_u0_diff_rad") = v.firstCommandDifference;
    row.(name + "_objective_rel_diff") = v.relativeObjectiveDifference;
end
end

function summary = summarizeReplay(T, kktTolerance)
summary.snapshot_count = height(T);
summary.original_failure_count = sum(T.stored_failure);
summary.original_slow_success_count = ...
    sum(~T.stored_failure & (T.stored_qp_slow | T.stored_core_slow));
summary.all_ltv = all(T.nl_mode == 0);
summary.failure_all_ltv = all(T.nl_mode(T.stored_failure) == 0);
summary.failure_at_nonzero_current_kappa = sum( ...
    abs(T.kappa_now(T.stored_failure)) > 1e-12);
summary.raw_seed_infeasible_count = sum(T.raw_seed_max_violation > 1e-8);
summary.feasible_seed_failure_count = ...
    sum(T.feasible_seed_max_violation > 1e-10);
summary.huu_condition = distribution(T.huu_condition);
summary.p_norm_2 = distribution(T.p_norm_2);
summary.gu_column_span = distribution(T.gu_column_span);
summary.weighted_gu_column_span = ...
    distribution(T.weighted_gu_column_span);
summary.kkt_tolerance = kktTolerance;

names = ["ip200", "ip1000", "asRaw200", "asFeas200", "jacIp200"];
for name = names
    valid = T.(name + "_valid");
    summary.(name).valid_count = sum(valid);
    summary.(name).failure_subset_valid_count = ...
        sum(valid & T.stored_failure);
    summary.(name).time = distribution(T.(name + "_time_s"));
    summary.(name).total_time = ...
        distribution(T.(name + "_total_time_s"));
    summary.(name).iterations = ...
        distribution(T.(name + "_iterations"));
    summary.(name).max_scaled_kkt = ...
        max(T.(name + "_scaled_kkt"));
    summary.(name).max_u0_difference_rad = ...
        max(T.(name + "_u0_diff_rad"));
    summary.(name).max_relative_objective_difference = ...
        max(T.(name + "_objective_rel_diff"));
end
end

function stats = distribution(x)
x = x(isfinite(x));
stats.n = numel(x);
if isempty(x)
    stats.min = NaN;
    stats.median = NaN;
    stats.p95 = NaN;
    stats.max = NaN;
else
    stats.min = min(x);
    stats.median = median(x);
    stats.p95 = prctile(x, 95);
    stats.max = max(x);
end
end

function writeSummary(path, sourceMat, summary, T, repeats)
fid = fopen(path, 'w');
if fid < 0
    error('PFCS:G08Replay:SummaryOpen', ...
        'Cannot open replay summary path.');
end
cleanupObject = onCleanup(@() fclose(fid));
fprintf(fid, 'Status: DIAGNOSTIC_ONLY\n');
fprintf(fid, 'Controller modified: 0\n');
fprintf(fid, 'Constraint rows modified: 0\n');
fprintf(fid, 'Source MAT: %s\n', sourceMat);
fprintf(fid, 'Timing repetitions per QP/variant: %d\n', repeats);
fprintf(fid, 'Physical scaled-KKT tolerance: %.3g\n\n', ...
    summary.kkt_tolerance);
fprintf(fid, 'Snapshots: %d; original failures: %d; slow successes: %d\n', ...
    summary.snapshot_count, summary.original_failure_count, ...
    summary.original_slow_success_count);
fprintf(fid, 'All captured QPs LTV: %d; all failed QPs LTV: %d\n', ...
    summary.all_ltv, summary.failure_all_ltv);
fprintf(fid, 'Failed QPs with nonzero current kappa: %d\n', ...
    summary.failure_at_nonzero_current_kappa);
fprintf(fid, 'Raw z0 infeasible count: %d; constructed seed failures: %d\n', ...
    summary.raw_seed_infeasible_count, ...
    summary.feasible_seed_failure_count);
writeDistribution(fid, 'Huu condition', summary.huu_condition);
writeDistribution(fid, 'norm(P,2)', summary.p_norm_2);
writeDistribution(fid, 'raw Gu column span', summary.gu_column_span);
writeDistribution(fid, 'weighted Gu column span', ...
    summary.weighted_gu_column_span);

names = ["ip200", "ip1000", "asRaw200", "asFeas200", "jacIp200"];
fprintf(fid, '\nFull 200-row replay variants\n');
for name = names
    s = summary.(name);
    fprintf(fid, '\n%s: valid=%d/%d; failed-QP valid=%d/%d\n', ...
        name, s.valid_count, summary.snapshot_count, ...
        s.failure_subset_valid_count, summary.original_failure_count);
    writeDistribution(fid, 'solver seconds', s.time);
    writeDistribution(fid, 'end-to-end seconds', s.total_time);
    writeDistribution(fid, 'iterations', s.iterations);
    fprintf(fid, ['  max_scaled_kkt=%.9g max_u0_diff_rad=%.9g ' ...
        'max_relative_objective_diff=%.9g\n'], ...
        s.max_scaled_kkt, s.max_u0_difference_rad, ...
        s.max_relative_objective_difference);
end

fprintf(fid, '\nOriginal failed snapshots\n');
F = T(T.stored_failure, :);
for i = 1:height(F)
    fprintf(fid, ['  %s t=%.1f mode=%g kappa=%.6g ' ...
        'stored_iter=%g raw_z0_violation=%.3g\n'], ...
        F.case_name(i), F.time_s(i), F.nl_mode(i), F.kappa_now(i), ...
        F.stored_iterations(i), F.raw_seed_max_violation(i));
end
fprintf(fid, ['\nInterpretation guard: IP1000 is diagnosis only. ' ...
    'No raised iteration limit, algorithm switch, scaling, slack change, ' ...
    'constraint subsampling or CV5 relaxation has been applied to the ' ...
    'controller by this audit.\n']);
delete(cleanupObject);
end

function writeDistribution(fid, name, stats)
fprintf(fid, '  %-26s n=%d min=%.9g median=%.9g p95=%.9g max=%.9g\n', ...
    name, stats.n, stats.min, stats.median, stats.p95, stats.max);
end
