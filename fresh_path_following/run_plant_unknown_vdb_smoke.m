function report = run_plant_unknown_vdb_smoke()
%RUN_PLANT_UNKNOWN_VDB_SMOKE Short open-loop smoke + causal measurement
%   acceptance for the built Plant-Unknown VDB 14DOF harvester model.
%
%   report = RUN_PLANT_UNKNOWN_VDB_SMOKE()
%
% Scope (approved work package): confirm the runtime behaviour of the VDB
% tire S-function in the dual vectorized wheel configuration, run two
% predeclared short open-loop scenarios, and repeat the causal measurement
% acceptance of the independent PU measurement chain against VDB-derived
% truth. NOT in scope: the eight-class open-loop acceptance matrix, closed
% loop, controller connection, tuning, scenario friction scaling, official
% conclusions.
%
% Predeclared scenarios (SENS-DELAYED hardware profile, seed 2026072901):
%   S1 straight  : vx_ref = 1.0 m/s, delta_cmd = 0, 5 s
%   S2 steer step: vx_ref = 1.0 m/s, delta_cmd = +5 deg step at 1 s, 5 s
%
% Checks (all predeclared):
%   SMOKE-01 model simulates both scenarios without error, all logged
%             signals finite (no NaN/Inf);
%   SMOKE-02 S1: no spontaneous yaw (max |r| < 0.02 rad/s), speed loop
%             converges (final vx in [0.85, 1.15] m/s), mean front wheel
%             load near the static reference (+/-25%);
%   SMOKE-03 S2: steady yaw direction follows the sign convention
%             (positive rear angle -> negative yaw rate), Ackermann inner
%             wheel magnitude larger, actuator rate limit (16 deg/s)
%             respected by the rate-limited signal;
%   CAUSAL-01..04 + roundtrip on the PU measurement chain fed with
%             VDB-derived truth (same semantics as the U3 integration
%             audit);
%   Anti-checks (deliberate breaks must fail closed): future event,
%             duplicate sampleId, scrambled sample times.
%
% Declared limitations: ax/ay use the PU-chain kinematic form; validity is
% pinned to 1 and cgFromRear to the empty-load station (validity/latch and
% load schedule wiring into the VDB model are later work); ScaleFctrs
% stays nominal (ones). This smoke does NOT constitute dynamics
% acceptance.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
modelsDir = fullfile(rootDir, 'models');
resultsRoot = fullfile(rootDir, 'results', 'plant_unknown_vdb_smoke');
addpath(rootDir, srcDir);

PU = plant_unknown_params();
scfg = sensor_config("SENS-DELAYED");
seed = 2026072901;
mdl = 'PlantUnknownVDB14DOF';
modelFile = fullfile(modelsDir, [mdl '.slx']);

status = "EXPLORATORY_NOT_OFFICIAL";
studyPurpose = "PLANT_UNKNOWN_VDB_SMOKE";

% Predeclared scenarios.
scen(1) = struct('tag', 'S1_straight', 'duration', 5.0, 'vxRef', 1.0, ...
    'steerAmp', 0.0, 'steerTime', 1.0);
scen(2) = struct('tag', 'S2_steer_step', 'duration', 5.0, 'vxRef', 1.0, ...
    'steerAmp', deg2rad(5.0), 'steerTime', 1.0);

% ------------------------------------------------------------------ %
% Run the two scenarios.                                              %
% ------------------------------------------------------------------ %
simResults = cell(1, 2);
checks = struct();
simOk = true;
simErr = strings(1, 2);
for i = 1:2
    [ok, logs, errMsg] = runScenario(mdl, modelFile, scen(i));
    simResults{i} = logs;
    simOk = simOk && ok;
    if strlength(string(errMsg)) > 0
        simErr(i) = errMsg;
    end
end
checks.SMOKE01.ok = simOk;
checks.SMOKE01.errors = simErr;
for i = 1:2
    if strlength(simErr(i)) > 0
        fprintf('Scenario %d sim error: %s\n', i, simErr(i));
    end
end

% Finite check across both scenarios (part of SMOKE-01).
finiteOk = true;
for i = 1:2
    L = simResults{i};
    if isempty(L)
        finiteOk = false;
        continue;
    end
    fns = fieldnames(L);
    for f = 1:numel(fns)
        v = L.(fns{f});
        if ~isnumeric(v)
            continue;
        end
        if any(~isfinite(v(:)))
            finiteOk = false;
        end
    end
end
checks.SMOKE01.finite = finiteOk;
checks.SMOKE01.pass = checks.SMOKE01.ok && finiteOk;

% ------------------------------------------------------------------ %
% SMOKE-02: straight-line sanity.                                     %
% ------------------------------------------------------------------ %
L1 = simResults{1};
if isempty(L1) || ~isfield(L1, 'pqr')
    checks.SMOKE02.pass = false;
    checks.SMOKE02.details = "S1 missing";
else
    r = L1.pqr(:, 3);
    vx = L1.vb(:, 1);
    fzF = L1.fz_wheels(:, 1:2);
    checks.SMOKE02.max_abs_r = max(abs(r));
    checks.SMOKE02.final_vx = vx(end);
    checks.SMOKE02.mean_front_fz = mean(fzF(:));
    checks.SMOKE02.fz0_front = PU.reference_load.fz0_front_n;
    checks.SMOKE02.no_spontaneous_yaw = ...
        checks.SMOKE02.max_abs_r < 0.02;
    checks.SMOKE02.speed_converged = ...
        abs(checks.SMOKE02.final_vx - 1.0) <= 0.15;
    checks.SMOKE02.load_sane = ...
        abs(checks.SMOKE02.mean_front_fz - PU.reference_load.fz0_front_n) ...
        <= 0.25 * PU.reference_load.fz0_front_n;
    checks.SMOKE02.pass = checks.SMOKE02.no_spontaneous_yaw && ...
        checks.SMOKE02.speed_converged && checks.SMOKE02.load_sane;
end

% ------------------------------------------------------------------ %
% SMOKE-03: rear steer step sign / Ackermann / rate limit.            %
% ------------------------------------------------------------------ %
L2 = simResults{2};
if isempty(L2) || ~isfield(L2, 'pqr')
    checks.SMOKE03.pass = false;
    checks.SMOKE03.details = "S2 missing";
else
    t = L2.t;
    settle = t > 3.0;
    r = L2.pqr(:, 3);
    dL = L2.delta_rl;
    dR = L2.delta_rr;
    dv = L2.delta_virtual;
    checks.SMOKE03.steady_r_mean = mean(r(settle));
    checks.SMOKE03.steady_dL = mean(dL(settle));
    checks.SMOKE03.steady_dR = mean(dR(settle));
    checks.SMOKE03.yaw_sign_ok = checks.SMOKE03.steady_r_mean < 0;
    checks.SMOKE03.ackermann_ok = ...
        abs(checks.SMOKE03.steady_dR) > abs(checks.SMOKE03.steady_dL) && ...
        sign(checks.SMOKE03.steady_dR) == sign(checks.SMOKE03.steady_dL);
    dt = diff(t);
    ddv = diff(dv) ./ max(dt, 1e-9);
    checks.SMOKE03.max_virtual_rate = max(abs(ddv));
    checks.SMOKE03.rate_limit_ok = ...
        checks.SMOKE03.max_virtual_rate <= PU.steering.rate_limit_rad_s * ...
        (1 + 1e-3) + 1e-6;
    checks.SMOKE03.pass = checks.SMOKE03.yaw_sign_ok && ...
        checks.SMOKE03.ackermann_ok && checks.SMOKE03.rate_limit_ok;
end

% ------------------------------------------------------------------ %
% Causal measurement acceptance on VDB truth (scenario S2).           %
% ------------------------------------------------------------------ %
causalOk = false;
streams = [];
reconstructed = [];
provMeta = [];
if simOk
    L = simResults{2};
    loadState = plant_unknown_load_schedule(0, PU);
    body = plant_unknown_body_mass_properties(loadState, PU);
    L.state_reference_point = "BODY_CG";
    L.state_reference_x_from_rear_m = body.cg_from_rear_m;
    L.state_reference_height_m = body.cg_height_m;
    truthFcnVDB = @(t) plant_unknown_causal_truth_sample( ...
        L, t, loadState, PU);
    streams = plant_unknown_stream_generate(truthFcnVDB, ...
        scen(2).duration, scfg, seed);
    provLog = buildProvenanceLog(streams, scfg, scen(2).duration);
    [reconstructed, provMeta] = sensor_provenance_reconstruct(provLog, scfg);
    checks.CAUSAL01 = checkCausal01(reconstructed, scfg);
    checks.CAUSAL02 = checkCausal02(reconstructed, scfg);
    checks.CAUSAL03 = checkCausal03(reconstructed, scfg, scen(2).duration);
    checks.CAUSAL04 = checkCausal04(reconstructed, scfg, scen(2).duration);
    checks.ROUNDTRIP.lossless = streamsEqual(streams, reconstructed);
    checks.ROUNDTRIP.sample_counts = provMeta.sample_counts;
    causalOk = checks.CAUSAL01.pass && checks.CAUSAL02.pass && ...
        checks.CAUSAL03.pass && checks.CAUSAL04.pass && ...
        checks.ROUNDTRIP.lossless;
else
    checks.CAUSAL01 = struct('pass', false, 'details', 'S2 unavailable');
    checks.CAUSAL02 = struct('pass', false, 'details', 'S2 unavailable');
    checks.CAUSAL03 = struct('pass', false, 'details', 'S2 unavailable');
    checks.CAUSAL04 = struct('pass', false, 'details', 'S2 unavailable');
    checks.ROUNDTRIP = struct('lossless', false, 'sample_counts', nan(1, 4));
end

% ------------------------------------------------------------------ %
% Anti-checks (deliberate breaks must fail closed).                   %
% ------------------------------------------------------------------ %
antiTable = buildAntiTable(streams, scfg, scen(2).duration);

% ------------------------------------------------------------------ %
% Results lifecycle.                                                  %
% ------------------------------------------------------------------ %
if ~isfolder(resultsRoot)
    mkdir(resultsRoot);
end
outputDir = uniqueRunDirectory(resultsRoot);
identity = struct('schema_version', 'PFCS_PLANT_UNKNOWN_VDB_SMOKE_ID_V1', ...
    'driver_id', 'RUN_PLANT_UNKNOWN_VDB_SMOKE', 'status', status, ...
    'study_purpose', studyPurpose, 'conclusion_allowed', false);
[~, lifecycleLease] = pfcs_result_lifecycle("create", resultsRoot, ...
    outputDir, identity);
lifecycleCleanup = onCleanup(@() safeReleaseLifecycle(resultsRoot, ...
    outputDir, lifecycleLease));
writeGuard.allowed_root = resultsRoot;
writeGuard.run_directory = outputDir;
writeGuard.lease = lifecycleLease;

predeclared = [ ...
    "Plant-Unknown VDB short open-loop smoke predeclaration"; ...
    "schema_version=PFCS_PLANT_UNKNOWN_VDB_SMOKE_V1"; ...
    "status=" + status; ...
    "study_purpose=" + studyPurpose; ...
    "conclusion_allowed=false"; ...
    "sensor_profile=SENS-DELAYED"; ...
    "seed=" + string(seed); ...
    "S1=vx_ref 1.0 m/s, delta_cmd 0, 5 s"; ...
    "S2=vx_ref 1.0 m/s, delta_cmd +5 deg step at 1 s, 5 s"; ...
    "declared_limitations=kinematic ax/ay, valid pinned 1, empty-load CG, nominal friction"];
writeText(fullfile(outputDir, 'predeclared_smoke.txt'), predeclared, ...
    writeGuard);

checkIds = ["SMOKE-01"; "SMOKE-02"; "SMOKE-03"; "CAUSAL-01"; ...
    "CAUSAL-02"; "CAUSAL-03"; "CAUSAL-04"; "ROUNDTRIP"];
checkDesc = [ ...
    "model simulates both scenarios, all signals finite"; ...
    "straight line: no spontaneous yaw, speed converges, loads sane"; ...
    "steer step: yaw sign, Ackermann inner larger, rate limit respected"; ...
    "per-channel sampleId/tSample strictly increasing, dims match"; ...
    "tSample <= tAvail and declared arrival delays"; ...
    "per-tick sync uses only available events, enable mapping consistent"; ...
    "causal window sample identities strictly increasing"; ...
    "provenance roundtrip lossless"];
checkPass = [checks.SMOKE01.pass; checks.SMOKE02.pass; ...
    checks.SMOKE03.pass; checks.CAUSAL01.pass; checks.CAUSAL02.pass; ...
    checks.CAUSAL03.pass; checks.CAUSAL04.pass; checks.ROUNDTRIP.lossless];
checkTable = table(checkIds, checkDesc, checkPass, ...
    'VariableNames', {'check_id', 'description', 'passed'});
guardedWriteTable(checkTable, fullfile(outputDir, 'smoke_checks.csv'), ...
    writeGuard);
guardedWriteTable(antiTable, fullfile(outputDir, 'smoke_anti_checks.csv'), ...
    writeGuard);

dataStruct = struct('meta', buildMeta(status, studyPurpose, outputDir), ...
    'checks', checks, 'checkTable', checkTable, 'antiTable', antiTable, ...
    'scen', scen, 'simResults', {simResults}, 'streams', streams, ...
    'reconstructed', reconstructed, 'provMeta', provMeta, ...
    'PU', PU);
guardedSaveStruct(fullfile(outputDir, 'vdb_smoke_data.mat'), dataStruct, ...
    writeGuard);

lines = buildReportLines(checkTable, antiTable, checks, status, outputDir);
writeText(fullfile(outputDir, 'vdb_smoke_report.txt'), lines, writeGuard);

overallPass = all(checkPass) && all(antiTable.rejected_deliberate_break);
report = struct('status', status, 'conclusion_allowed', false, ...
    'overall_pass', overallPass, 'result_dir', string(outputDir), ...
    'checks_passed', sum(checkPass), 'checks_total', numel(checkPass), ...
    'anti_checks_rejected', sum(antiTable.rejected_deliberate_break));

if ~overallPass
    error('PFCS:PlantUnknownVdbSmoke:CheckFailure', ...
        ['The OPEN artifacts were retained, but at least one smoke or ' ...
         'anti-check failed. See %s'], outputDir);
end
sealed = pfcs_result_lifecycle("seal", resultsRoot, outputDir, ...
    lifecycleLease);
clear lifecycleCleanup;
report.result_lifecycle_state = sealed.state;
report.result_tree_sha256 = sealed.content_tree_sha256;

fprintf('\nPlant-Unknown VDB smoke complete.\n');
fprintf('Checks %d/%d passed; anti-checks rejected %d/%d.\n', ...
    sum(checkPass), numel(checkPass), ...
    sum(antiTable.rejected_deliberate_break), height(antiTable));
fprintf('Results: %s\n', outputDir);
end

% --------------------------------------------------------------------- %
function [ok, logs, errMsg] = runScenario(mdl, modelFile, scen)
ok = false;
logs = struct();
errMsg = "";
if bdIsLoaded(mdl)
    try, close_system(mdl, 0); catch, try, close_system(mdl, 1); catch, end, end
end
load_system(modelFile);
cleanupModel = onCleanup(@() safeClose(mdl));
try
    % Runtime-only input dimension normalization (not saved): the
    % matrix-form ExternalInput counts the vector inports as width 1
    % when they carry '[3 1]'; the plain '[3]' form is counted as 3.
    set_param([mdl '/ext_force_b'], 'PortDimensions', '[3]');
    set_param([mdl '/ext_moment_b'], 'PortDimensions', '[3]');
    set_param([mdl '/wind_xyz'], 'PortDimensions', '[3]');
    t = linspace(0, scen.duration, round(scen.duration / 0.05) + 1).';
    n = numel(t);
    delta_cmd = zeros(n, 1);
    delta_cmd(t >= scen.steerTime) = scen.steerAmp;
    extIn = [t, delta_cmd, scen.vxRef * ones(n, 1), ...
        zeros(n, 3), zeros(n, 3), zeros(n, 3)];
    assignin('base', 'vdbSmokeIn', extIn);
    set_param(mdl, 'LoadExternalInput', 'on');
    set_param(mdl, 'ExternalInput', 'vdbSmokeIn');
    set_param(mdl, 'StopTime', num2str(scen.duration));
    set_param(mdl, 'SaveOutput', 'on');
    set_param(mdl, 'SaveFormat', 'Dataset');
    set_param(mdl, 'SaveTime', 'on');
    set_param(mdl, 'OutputOption', 'SpecifiedOutputTimes');
    set_param(mdl, 'OutputTimes', '0:0.01:5');
    so = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
    yout = so.yout;
    logs.t = yout{1}.Values.Time;
    logs.xe = signalRows(yout{1}.Values, logs.t);
    logs.euler = signalRows(yout{2}.Values, logs.t);
    logs.vb = signalRows(yout{3}.Values, logs.t);
    logs.pqr = signalRows(yout{4}.Values, logs.t);
    logs.delta_virtual = signalRows(yout{5}.Values, logs.t);
    logs.delta_rl = signalRows(yout{6}.Values, logs.t);
    logs.delta_rr = signalRows(yout{7}.Values, logs.t);
    logs.omega_wheels = signalRows(yout{8}.Values, logs.t);
    logs.fx_wheels = signalRows(yout{9}.Values, logs.t);
    logs.fy_wheels = signalRows(yout{10}.Values, logs.t);
    logs.fz_wheels = signalRows(yout{11}.Values, logs.t);
    logs.axl_trq_front = signalRows(yout{12}.Values, logs.t);
    ok = true;
catch e
    errMsg = e.message(1:min(400, end));
    logs = struct('errMsg', errMsg);
end
end

function rows = signalRows(values, targetTime)
t = values.Time(:);
d = values.Data;
nt = numel(t);
nTarget = numel(targetTime);
if nt == 1
    rows = repmat(reshape(d, 1, []), nTarget, 1);
    return;
end
if ndims(d) <= 2 && size(d, 1) == nt
    rows = reshape(d, nt, []);
elseif size(d, ndims(d)) == nt
    order = [ndims(d), 1:ndims(d) - 1];
    rows = reshape(permute(d, order), nt, []);
else
    error('PFCS:PlantUnknownVdbSmoke:DatasetShape', ...
        'Cannot identify the Dataset time dimension.');
end
if ~isequal(t, targetTime(:))
    error('PFCS:PlantUnknownVdbSmoke:DatasetTime', ...
        'Output time bases do not match.');
end
end

% --------------------------------------------------------------------- %
function provLog = buildProvenanceLog(streams, scfg, duration)
baseTs = 1 / max([scfg.channels.rate]);
ticks = (0:baseTs:duration).';
schema = sensor_provenance_schema(scfg);
n = numel(ticks);
provLog.t = ticks;
provLog.values = nan(n, schema.width);
for k = 1:n
    tb = ticks(k);
    records = repmat(struct('name', "", 'sampleId', 0, 'tSample', nan, ...
        'tAvail', nan, 'values', []), 4, 1);
    for c = 1:4
        s = streams(c);
        period = 1 / s.rate;
        records(c).name = s.name;
        if abs(mod(round(tb / baseTs), round(period / baseTs))) < 1e-9
            idx = round(tb / period) + 1;
            if idx >= 1 && idx <= numel(s.tSample)
                records(c).sampleId = idx;
                records(c).tSample = s.tSample(idx);
                records(c).tAvail = s.tAvail(idx);
                records(c).values = s.values(:, idx);
            end
        end
    end
    provLog.values(k, :) = sensor_provenance_build(scfg, records);
end
end

function check = checkCausal01(streams, scfg)
check.pass = false;
check.strictly_increasing = true;
check.length_matches_dimension = true;
for c = 1:4
    s = streams(c);
    ch = scfg.channels(c);
    if numel(s.sampleId) ~= numel(s.tSample) || ...
            numel(s.tSample) ~= numel(s.tAvail) || ...
            size(s.values, 1) ~= ch.dim || ...
            size(s.values, 2) ~= numel(s.tSample)
        check.length_matches_dimension = false;
    end
    if ~all(diff(s.sampleId) > 0) || ~all(diff(s.tSample) > 0)
        check.strictly_increasing = false;
    end
end
check.pass = check.strictly_increasing && check.length_matches_dimension;
end

function check = checkCausal02(streams, scfg)
check.pass = false;
check.arrival_delay_matches_config = true;
check.no_future_event = true;
for c = 1:4
    s = streams(c);
    ch = scfg.channels(c);
    if any(s.tAvail < s.tSample)
        check.no_future_event = false;
    end
    if max(abs(s.tAvail - s.tSample - ch.delay)) > 1e-9 * max(1, ch.delay)
        check.arrival_delay_matches_config = false;
    end
end
check.pass = check.arrival_delay_matches_config && check.no_future_event;
end

function check = checkCausal03(streams, scfg, duration)
check.pass = false;
check.ticks = 0;
check.all_selected_available = true;
check.enable_mapping_consistent = true;
ticks = (0:scfg.Tsync:duration).';
check.ticks = numel(ticks);
for k = 1:numel(ticks)
    snap = sensor_synchronizer(streams, ticks(k), scfg);
    for c = 1:4
        if snap.valid(c)
            if snap.selectedTime(c) + streams(c).delay > ticks(k) + 1e-9
                check.all_selected_available = false;
            end
        end
    end
    expectedEnable = double(snap.enable && ...
        all(isfinite([snap.Xc, snap.Yc, snap.psi, snap.vx, snap.vy, ...
        snap.r, snap.deltaCal])));
    if expectedEnable ~= double(snap.enable)
        check.enable_mapping_consistent = false;
    end
end
check.pass = check.all_selected_available && ...
    check.enable_mapping_consistent;
end

function check = checkCausal04(streams, scfg, duration)
check.pass = false;
check.window_sample_ids_strictly_increasing = true;
window = 1.0;
ticks = (0:scfg.Tsync:duration).';
for k = 1:numel(ticks)
    for c = 1:4
        s = streams(c);
        keep = s.tAvail <= ticks(k) + 1e-12 & ...
            s.tSample >= ticks(k) - window - 1e-12;
        ids = s.sampleId(keep);
        if numel(ids) > 1 && any(diff(ids) <= 0)
            check.window_sample_ids_strictly_increasing = false;
        end
        if ~issorted(ids) || numel(unique(ids)) ~= numel(ids)
            check.window_sample_ids_strictly_increasing = false;
        end
    end
end
check.pass = check.window_sample_ids_strictly_increasing;
end

function tf = streamsEqual(a, b)
tf = true;
for c = 1:numel(a)
    if ~isequaln(a(c).tSample(:), b(c).tSample(:)) || ...
            ~isequaln(a(c).tAvail(:), b(c).tAvail(:)) || ...
            ~isequaln(a(c).values, b(c).values)
        tf = false;
        return;
    end
end
end

function antiTable = buildAntiTable(streams, scfg, duration)
ids = ["ANTI-01"; "ANTI-02"; "ANTI-03"];
description = [ ...
    "future event (tAvail < tSample) fails closed"; ...
    "duplicate raw sample (sampleId repeats) fails closed"; ...
    "scrambled sample times fail closed"];
rejected = false(3, 1);
if isempty(streams)
    antiTable = table(ids, description, rejected, ...
        'VariableNames', {'anti_check_id', 'deliberate_break', ...
        'rejected_deliberate_break'});
    return;
end
baseTs = 1 / max([scfg.channels.rate]);
ticks = (0:baseTs:duration).';
good = buildProvenanceLog(streams, scfg, duration);

bad1 = good;
gnssRow = find(abs(ticks - 0.1) < 1e-12, 1);
bad1.values(gnssRow, 4) = bad1.values(gnssRow, 3) - 0.01;
rejected(1) = rejectsReconstruct(bad1, scfg);

bad2 = good;
bad2.values(gnssRow, 2) = bad2.values(1, 2);
rejected(2) = rejectsReconstruct(bad2, scfg);

bad3 = good;
nextGnssRow = gnssRow + round(0.1 / baseTs);
bad3.values(nextGnssRow, 3) = bad3.values(gnssRow, 3);
rejected(3) = rejectsReconstruct(bad3, scfg);

antiTable = table(ids, description, rejected, ...
    'VariableNames', {'anti_check_id', 'deliberate_break', ...
    'rejected_deliberate_break'});
end

function tf = rejectsReconstruct(provLog, scfg)
tf = false;
try
    sensor_provenance_reconstruct(provLog, scfg);
catch
    tf = true;
end
end

% --------------------------------------------------------------------- %
function lines = buildReportLines(checkTable, antiTable, checks, status, ...
    outputDir)
lines = [ ...
    "Plant-Unknown VDB short open-loop smoke report"; ...
    "status=" + status; ...
    "conclusion_allowed=false"; ...
    "output_directory=" + string(outputDir); ...
    ""; ...
    "Scenarios (SENS-DELAYED, seed 2026072901):"; ...
    "  S1 straight: vx_ref 1.0 m/s, delta_cmd 0, 5 s"; ...
    "  S2 steer step: vx_ref 1.0 m/s, delta_cmd +5 deg at 1 s, 5 s"; ...
    ""; ...
    "Checks:"];
for i = 1:height(checkTable)
    lines(end+1) = sprintf('  %s %s : %s', checkTable.check_id{i}, ...
        checkTable.description{i}, string(checkTable.passed(i))); %#ok<AGROW>
end
lines(end+1) = "";
lines(end+1) = "Anti-checks (deliberate breaks rejected):";
for i = 1:height(antiTable)
    lines(end+1) = sprintf('  %s %s : %s', antiTable.anti_check_id{i}, ...
        antiTable.deliberate_break{i}, ...
        string(antiTable.rejected_deliberate_break(i))); %#ok<AGROW>
end
if isfield(checks, 'SMOKE02') && isfield(checks.SMOKE02, 'max_abs_r')
    lines(end+1) = "";
    lines(end+1) = sprintf('S1 max|r| = %.6g rad/s, final vx = %.6g m/s,', ...
        checks.SMOKE02.max_abs_r, checks.SMOKE02.final_vx);
    lines(end+1) = sprintf('mean front Fz = %.6g N (static ref %.6g N)', ...
        checks.SMOKE02.mean_front_fz, checks.SMOKE02.fz0_front);
end
if isfield(checks, 'SMOKE03') && isfield(checks.SMOKE03, 'steady_r_mean')
    lines(end+1) = "";
    lines(end+1) = sprintf('S2 steady r = %.6g rad/s, dL = %.6g rad, dR = %.6g rad,', ...
        checks.SMOKE03.steady_r_mean, checks.SMOKE03.steady_dL, ...
        checks.SMOKE03.steady_dR);
    lines(end+1) = sprintf('max virtual rate = %.6g rad/s (limit %.6g)', ...
        checks.SMOKE03.max_virtual_rate, deg2rad(16.0));
end
lines(end+1) = "";
lines(end+1) = "Declared limitations: kinematic ax/ay in the PU chain, validity";
lines(end+1) = "pinned to 1, empty-load cgFromRear, nominal friction ScaleFctrs.";
lines(end+1) = "";
lines(end+1) = "Current outcome is defined only by the check and anti-check tables";
lines(end+1) = "above. Legacy failure signatures are not carried into a new run.";
lines(end+1) = "Any failed check keeps this exploratory result OPEN and ineligible";
lines(end+1) = "for dynamics acceptance or a formal conclusion.";
lines(end+1) = "This smoke does NOT constitute dynamics acceptance, closed-loop";
lines(end+1) = "evidence or an official conclusion.";
end

% --------------------------------------------------------------------- %
function meta = buildMeta(status, studyPurpose, outputDir)
meta.schema_version = "PFCS_PLANT_UNKNOWN_VDB_SMOKE_V1";
meta.status = status;
meta.study_purpose = studyPurpose;
meta.conclusion_allowed = false;
meta.output_directory = string(outputDir);
meta.created_at = string(datetime('now', 'TimeZone', 'local', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss.SSSXXX'));
end

function outputDir = uniqueRunDirectory(root)
if ~isfolder(root)
    mkdir(root);
end
stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
outputDir = fullfile(root, ['run_' stamp]);
suffix = 0;
while isfolder(outputDir)
    suffix = suffix + 1;
    outputDir = fullfile(root, sprintf('run_%s_%02d', stamp, suffix));
end
end

function safeClose(mdl)
try
    close_system(mdl, 0);
catch
    try
        close_system(mdl, 1);
    catch
    end
end
end

function safeReleaseLifecycle(allowedRoot, runDirectory, lease)
try
    pfcs_result_lifecycle("release", allowedRoot, runDirectory, lease);
catch
end
end

function writeText(path, lines, writeGuard)
assertGuardedWrite(path, writeGuard);
fid = fopen(path, 'w', 'n', 'UTF-8');
if fid < 0
    error('PFCS:PlantUnknownVdbSmoke:WriteText', ...
        'Cannot open %s for writing.', path);
end
cleanup = onCleanup(@() fclose(fid));
for i = 1:numel(lines)
    fprintf(fid, '%s\n', lines(i));
end
clear cleanup;
end

function guardedWriteTable(value, path, writeGuard)
assertGuardedWrite(path, writeGuard);
try
    writetable(value, path);
catch cause
    wrapped = MException('PFCS:PlantUnknownVdbSmoke:ResultPersistence', ...
        'Cannot write result table %s.', path);
    wrapped = addCause(wrapped, cause);
    throw(wrapped);
end
end

function guardedSaveStruct(path, values, writeGuard)
assertGuardedWrite(path, writeGuard);
try
    save(path, '-struct', 'values', '-v7.3');
catch cause
    wrapped = MException('PFCS:PlantUnknownVdbSmoke:ResultPersistence', ...
        'Cannot write result MAT %s.', path);
    wrapped = addCause(wrapped, cause);
    throw(wrapped);
end
end

function assertGuardedWrite(targetPath, writeGuard)
pfcs_result_lifecycle("assert_writable", writeGuard.allowed_root, ...
    writeGuard.run_directory, writeGuard.lease, targetPath);
end
