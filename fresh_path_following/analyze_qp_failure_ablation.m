function report = analyze_qp_failure_ablation(sourceMat, replayMat)
%ANALYZE_QP_FAILURE_ABLATION Diagnostic factorization of failed controller QPs.
%
% This offline-only audit asks which structural component makes the current
% interior-point profile stall. It uses only the captured QPs whose original
% solve hit the iteration limit and whose independently verified active-set
% reference has all three shared slacks equal to zero.
%
% Factorial variants (all retain the original command objective):
%   FULL_RATE     28 variables, 50 hard-rate rows; shared slacks remain as
%                 zero-Hessian lower-bounded linear variables but their 150
%                 inactive epigraph rows are removed.
%   COMMAND_ALL   25 command variables, all 200 rows with shared slacks fixed
%                 to zero. For these snapshots this is locally equivalent
%                 because the verified reference slacks are zero.
%   COMMAND_RATE  25 command variables and only 50 hard-rate rows.
%
% This is not a proposed controller and changes no source configuration.

if nargin < 1 || strlength(string(sourceMat)) == 0
    error('PFCS:G08Ablation:SourceRequired', ...
        'The captured G08 audit MAT path is required.');
end
if nargin < 2 || strlength(string(replayMat)) == 0
    error('PFCS:G08Ablation:ReplayRequired', ...
        'The verified G08 replay MAT path is required.');
end
sourceMat = char(sourceMat);
replayMat = char(replayMat);
source = load(sourceMat, 'cv5Data');
replay = load(replayMat, 'details');
records = flattenSnapshots(source.cv5Data);
if numel(records) ~= numel(replay.details)
    error('PFCS:G08Ablation:RecordMismatch', ...
        'Source snapshots and replay details must have identical ordering.');
end

options = optimoptions('quadprog', ...
    'Algorithm', 'interior-point-convex', ...
    'Display', 'off', ...
    'MaxIterations', 200, ...
    'OptimalityTolerance', 1e-8, ...
    'ConstraintTolerance', 1e-8);
repeats = 3;

failureIndex = find(cellfun(@(x) x.trigger.failure, records));
rows = repmat(emptyRow(), numel(failureIndex), 1);
details = cell(numel(failureIndex), 1);

for j = 1:numel(failureIndex)
    i = failureIndex(j);
    rec = records{i};
    qp = rec.qp;
    reference = replay.details{i}.reference;
    Nc = size(qp.H, 1) - 3;
    if ~reference.valid || max(abs(reference.z(Nc + 1:end))) > 1e-8
        error('PFCS:G08Ablation:NonzeroReferenceSlack', ...
            ['Failure ablation requires a valid reference with zero ' ...
            'shared slacks.']);
    end

    specs.fullRate = makeSpec(qp.H, qp.f, ...
        qp.Aineq(1:2*Nc, :), qp.bineq(1:2*Nc), ...
        qp.lb, qp.ub, qp.initialGuess, Nc);
    specs.commandAll = makeSpec(qp.H(1:Nc, 1:Nc), qp.f(1:Nc), ...
        qp.Aineq(:, 1:Nc), qp.bineq, ...
        qp.lb(1:Nc), qp.ub(1:Nc), qp.initialGuess(1:Nc), Nc);
    specs.commandRate = makeSpec(qp.H(1:Nc, 1:Nc), qp.f(1:Nc), ...
        qp.Aineq(1:2*Nc, 1:Nc), qp.bineq(1:2*Nc), ...
        qp.lb(1:Nc), qp.ub(1:Nc), qp.initialGuess(1:Nc), Nc);

    names = ["fullRate", "commandAll", "commandRate"];
    variants = struct();
    for name = names
        variants.(name) = repeatedSolve(specs.(name), options, ...
            reference.z(1:Nc), repeats);
    end

    rows(j) = makeRow(rec, variants);
    details{j}.identity = rmfield(rec, 'qp');
    details{j}.reference = reference;
    details{j}.variants = variants;
end

diagnostics = struct2table(rows);
summary.failure_count = height(diagnostics);
summary.fullRate = summarizeVariant(diagnostics, "fullRate");
summary.commandAll = summarizeVariant(diagnostics, "commandAll");
summary.commandRate = summarizeVariant(diagnostics, "commandRate");

runId = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
resultDir = fullfile(fileparts(replayMat), ['failure_ablation_' runId]);
if ~exist(resultDir, 'dir')
    mkdir(resultDir);
end
csvPath = fullfile(resultDir, 'g08_qp_failure_ablation_table.csv');
writetable(diagnostics, csvPath);
summaryPath = fullfile(resultDir, 'g08_qp_failure_ablation_summary.txt');
writeSummary(summaryPath, sourceMat, replayMat, summary);
matPath = fullfile(resultDir, 'g08_qp_failure_ablation_results.mat');
save(matPath, 'sourceMat', 'replayMat', 'diagnostics', ...
    'details', 'summary', 'repeats');

report.status = "DIAGNOSTIC_ONLY";
report.controller_modified = false;
report.result_dir = string(resultDir);
report.summary_file = string(summaryPath);
report.table_file = string(csvPath);
report.results_file = string(matPath);
report.summary = summary;

fprintf('\nG08 failed-QP structural ablation: %d QPs\n', ...
    summary.failure_count);
fprintf('Converged: FULL_RATE=%d COMMAND_ALL=%d COMMAND_RATE=%d\n', ...
    summary.fullRate.converged_count, ...
    summary.commandAll.converged_count, ...
    summary.commandRate.converged_count);
fprintf('Results: %s\n\n', resultDir);
end

function records = flattenSnapshots(cv5Data)
records = cell(0, 1);
for c = 1:numel(cv5Data.cases)
    run = cv5Data.cases{c};
    for k = 1:numel(run.qpSnapshots)
        records{end + 1, 1} = run.qpSnapshots{k}; %#ok<AGROW>
    end
end
end

function spec = makeSpec(H, f, A, b, lb, ub, x0, commandCount)
spec.H = H;
spec.f = f;
spec.A = A;
spec.b = b;
spec.lb = lb;
spec.ub = ub;
spec.x0 = x0;
spec.commandCount = commandCount;
end

function result = repeatedSolve(spec, options, referenceU, repeats)
times = nan(repeats, 1);
for r = 1:repeats
    t = tic;
    [z, cost, exitflag, output] = quadprog( ...
        spec.H, spec.f, spec.A, spec.b, [], [], ...
        spec.lb, spec.ub, spec.x0, options);
    times(r) = toc(t);
    if r == 1
        result.z = z;
        result.cost = cost;
        result.exitflag = exitflag;
        result.iterations = NaN;
        if isfield(output, 'iterations')
            result.iterations = output.iterations;
        end
        result.message = string(output.message);
    end
end
result.timeSamples = times;
result.solverTime = median(times);
if isempty(result.z)
    result.maxCommandDifference = inf;
else
    result.maxCommandDifference = max(abs( ...
        result.z(1:spec.commandCount) - referenceU));
end
result.matchesReference = result.exitflag == 1 && ...
    result.maxCommandDifference <= 1e-7;
end

function row = emptyRow()
row.case_name = "";
row.time_s = NaN;
names = ["fullRate", "commandAll", "commandRate"];
for name = names
    row.(name + "_exitflag") = NaN;
    row.(name + "_iterations") = NaN;
    row.(name + "_time_s") = NaN;
    row.(name + "_max_u_diff_rad") = NaN;
    row.(name + "_matches_reference") = false;
end
end

function row = makeRow(rec, variants)
row = emptyRow();
row.case_name = string(rec.caseName);
row.time_s = rec.time;
names = ["fullRate", "commandAll", "commandRate"];
for name = names
    v = variants.(name);
    row.(name + "_exitflag") = v.exitflag;
    row.(name + "_iterations") = v.iterations;
    row.(name + "_time_s") = v.solverTime;
    row.(name + "_max_u_diff_rad") = v.maxCommandDifference;
    row.(name + "_matches_reference") = v.matchesReference;
end
end

function summary = summarizeVariant(T, name)
summary.converged_count = sum(T.(name + "_exitflag") == 1);
summary.matches_reference_count = sum(T.(name + "_matches_reference"));
summary.iterations = distribution(T.(name + "_iterations"));
summary.time = distribution(T.(name + "_time_s"));
summary.max_command_difference = max(T.(name + "_max_u_diff_rad"));
end

function stats = distribution(x)
x = x(isfinite(x));
stats.n = numel(x);
stats.median = median(x);
stats.p95 = prctile(x, 95);
stats.max = max(x);
end

function writeSummary(path, sourceMat, replayMat, summary)
fid = fopen(path, 'w');
if fid < 0
    error('PFCS:G08Ablation:SummaryOpen', ...
        'Cannot open ablation summary path.');
end
cleanupObject = onCleanup(@() fclose(fid));
fprintf(fid, 'Status: DIAGNOSTIC_ONLY\n');
fprintf(fid, 'Controller modified: 0\n');
fprintf(fid, 'Source MAT: %s\n', sourceMat);
fprintf(fid, 'Replay MAT: %s\n', replayMat);
fprintf(fid, 'Original failed QPs: %d\n', summary.failure_count);
names = ["fullRate", "commandAll", "commandRate"];
for name = names
    s = summary.(name);
    fprintf(fid, ['\n%s: converged=%d/%d matches_reference=%d/%d ' ...
        'max_u_diff_rad=%.9g\n'], ...
        name, s.converged_count, summary.failure_count, ...
        s.matches_reference_count, summary.failure_count, ...
        s.max_command_difference);
    fprintf(fid, '  iterations median=%.9g p95=%.9g max=%.9g\n', ...
        s.iterations.median, s.iterations.p95, s.iterations.max);
    fprintf(fid, '  seconds median=%.9g p95=%.9g max=%.9g\n', ...
        s.time.median, s.time.p95, s.time.max);
end
fprintf(fid, ['\nInterpretation: these reduced variants are structural ' ...
    'diagnostics only. They are not proposed controller QPs and do not ' ...
    'authorize removal, hardening or subsampling of soft constraints.\n']);
delete(cleanupObject);
end
