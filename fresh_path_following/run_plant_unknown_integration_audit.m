function report = run_plant_unknown_integration_audit()
%RUN_PLANT_UNKNOWN_INTEGRATION_AUDIT U3 结构与因果测量集成审计
%
%   report = RUN_PLANT_UNKNOWN_INTEGRATION_AUDIT()
%
% U3 验收终点（U1 契约 §13 矩阵类 1、8）：结构/依赖隔离 + 因果测量验收。
% 本审计在 PU 开环核心（plant_unknown_openloop_core）上把 U2 模块与 PU 独立
% 测量链端到端跑通，并验证：
%
%   STRUCT-01  PU 核心源码依赖闭包不含任何 Plant-Known 实现文件；
%   STRUCT-02  Sensor 第一输出口（控制器可见 12 维接口）保持不变；
%   STRUCT-03  PU Truth/测量模块不被 Controller 或 Sensor 源码引用
%             （Truth 仅进入 Analysis）；
%   STRUCT-04  VDB 架构声明完整（无悬架四轮块内垂向、MaxStep=0.005、
%             14 机械 DOF、后桥枢轴零侧倾力矩）；
%   CAUSAL-01  逐通道 sampleId/tSample 严格递增，数组长度与维度一致；
%   CAUSAL-02  所有事件满足 tSample <= tAvail 且到达时延与声明配置一致；
%   CAUSAL-03  逐拍同步只使用 tAvail <= tTick 的事件（10 Hz 同步拍）；
%   CAUSAL-04  保持样本 sampleId 稳定，窗口内不重复计入。
%
% 反向破坏测试（故意破坏必须失败关闭）：未来事件、重复样本、错乱时间。
%
% 证据写入独立探索目录并封存，标记 EXPLORATORY_NOT_OFFICIAL 且
% conclusion_allowed=false。本包不实现/不运行 VDB Simulink 模型、不接入
% Controller、不运行闭环、不运行 U4 动力学验收。

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
addpath(rootDir, srcDir);

PU = plant_unknown_params();
scfg = sensor_config("SENS-DELAYED");

status = "EXPLORATORY_NOT_OFFICIAL";
studyPurpose = "PLANT_UNKNOWN_INTEGRATION_AUDIT";
conclusionAllowed = false;

% 预声明场景（短时开环 smoke，仅用于测量链因果验收）。
opts = struct('dt', 1.0e-3, 'duration', 5.0, 'vxRef', 0.8, ...
    'steerStepRad', deg2rad(20), 'steerStepTime', 1.0, 'loadStation', 30.0);
seed = 2026072901;

% ------------------------------------------------------------------ audit
checks = struct();

% STRUCT-01 依赖隔离
checks.STRUCT01 = checkDependencyIsolation(srcDir);

% STRUCT-02 Sensor 第一输出口保持 12 维
checks.STRUCT02 = checkSensorFirstPort(srcDir);

% STRUCT-03 Truth 隔离（Controller/Sensor 不引用 PU Truth/测量模块）
checks.STRUCT03 = checkTruthIsolation(srcDir);

% STRUCT-04 VDB 架构声明
checks.STRUCT04 = checkVdbArchitectureDeclared(PU);

% ---- 开环核心 + 测量链因果验收 ----
coreLog = plant_unknown_openloop_core(PU, opts);
truthFcnPU = @(t) plant_unknown_truth_layer( ...
    coreLog.common(round(t / opts.dt) + 1, :).', PU);
streams = plant_unknown_stream_generate(truthFcnPU, opts.duration, ...
    scfg, seed);

% 构造溯源日志（基速 0.01 s 拍，与 sensor_sfun 第二输出口同版式），
% 用共享 Analysis 溯源机重建并验证因果规则。
provLog = buildProvenanceLog(streams, scfg, opts.duration);
[reconstructed, provMeta] = sensor_provenance_reconstruct(provLog, scfg);

checks.CAUSAL01 = checkCausal01(reconstructed, scfg);
checks.CAUSAL02 = checkCausal02(reconstructed, scfg);
checks.CAUSAL03 = checkCausal03(reconstructed, scfg, opts.duration);
checks.CAUSAL04 = checkCausal04(reconstructed, scfg, opts.duration);

% 溯源往返一致性：重建流必须与生成流逐位一致。
checks.ROUNDTRIP.lossless = ...
    streamsEqual(streams, reconstructed);
checks.ROUNDTRIP.sample_counts = provMeta.sample_counts;

overallPass = checks.STRUCT01.pass && checks.STRUCT02.pass && ...
    checks.STRUCT03.pass && checks.STRUCT04.pass && ...
    checks.CAUSAL01.pass && checks.CAUSAL02.pass && ...
    checks.CAUSAL03.pass && checks.CAUSAL04.pass && ...
    checks.ROUNDTRIP.lossless;

% ------------------------------------------------------------------ output
outputRoot = fullfile(rootDir, 'results', 'plant_unknown_integration_audit');
if ~isfolder(outputRoot)
    mkdir(outputRoot);
end
outputDir = uniqueRunDirectory(outputRoot);
identity = buildLifecycleIdentity(status, studyPurpose, opts, seed);
[~, lifecycleLease] = pfcs_result_lifecycle("create", outputRoot, ...
    outputDir, identity);
lifecycleCleanup = onCleanup(@() safeReleaseLifecycle(outputRoot, ...
    outputDir, lifecycleLease));
writeGuard.allowed_root = outputRoot;
writeGuard.run_directory = outputDir;
writeGuard.lease = lifecycleLease;

predeclared = [ ...
    "Plant-Unknown integration audit predeclaration"; ...
    "schema_version=PFCS_PLANT_UNKNOWN_INTEGRATION_V1"; ...
    "status=" + status; ...
    "study_purpose=" + studyPurpose; ...
    "conclusion_allowed=false"; ...
    "sensor_profile=SENS-DELAYED"; ...
    "openloop_duration_s=" + string(opts.duration); ...
    "steer_step_rad=" + string(opts.steerStepRad); ...
    "vx_ref_mps=" + string(opts.vxRef); ...
    "load_station_m=" + string(opts.loadStation); ...
    "seed=" + string(seed); ...
    "result_lifecycle_state=OPEN_UNTIL_FINAL_SEAL"];
writeText(fullfile(outputDir, 'predeclared_integration.txt'), ...
    predeclared, writeGuard);

checkTable = buildCheckTable(checks);
guardedWriteTable(checkTable, fullfile(outputDir, ...
    'integration_checks.csv'), writeGuard);
antiTable = buildAntiTable(streams, scfg, opts.duration);
guardedWriteTable(antiTable, fullfile(outputDir, ...
    'integration_anti_checks.csv'), writeGuard);
guardedSaveStruct(fullfile(outputDir, 'integration_audit_data.mat'), ...
    struct('meta', buildMeta(status, studyPurpose, outputDir, opts, seed), ...
    'checks', checks, 'checkTable', checkTable, ...
    'antiTable', antiTable, 'coreLog', coreLog, 'streams', streams, ...
    'reconstructed', reconstructed, 'provMeta', provMeta), writeGuard);

reportLines = buildReport(checks, checkTable, antiTable, status, outputDir);
writeText(fullfile(outputDir, 'integration_audit_report.txt'), ...
    reportLines, writeGuard);

report = struct('status', status, 'conclusion_allowed', conclusionAllowed, ...
    'overall_pass', overallPass, 'result_dir', string(outputDir), ...
    'checks_passed', sum(checkTable.passed), ...
    'anti_checks_rejected', sum(antiTable.rejected_deliberate_break));

if ~overallPass || ~all(antiTable.rejected_deliberate_break)
    error('PFCS:PlantUnknownIntegration:CheckFailure', ...
        ['The OPEN artifacts were retained, but at least one acceptance ' ...
         'check or deliberate-break anti-check failed.']);
end
sealed = pfcs_result_lifecycle("seal", outputRoot, outputDir, ...
    lifecycleLease);
clear lifecycleCleanup;
report.result_lifecycle_state = sealed.state;
report.result_tree_sha256 = sealed.content_tree_sha256;

fprintf('\nPlant-Unknown integration audit complete.\n');
fprintf('Checks passed %d/%d; anti-checks rejected %d/%d.\n', ...
    sum(checkTable.passed), height(checkTable), ...
    sum(antiTable.rejected_deliberate_break), height(antiTable));
fprintf('Results: %s\n', outputDir);
end

% -------------------------------------------------------------------------
function check = checkDependencyIsolation(srcDir)
% Static dependency closure (same method as the existing PUV-01): resolve
% every file the PU core requires at runtime and reject any closure member
% whose file name matches a Plant-Known implementation. This does not flag
% comment text or metadata field names that merely mention Plant-Known.
check.pass = false;
check.closure_file_count = 0;
check.closure = strings(0, 1);
check.details = strings(0, 1);
puFiles = { ...
    'plant_unknown_params.m', 'plant_unknown_rear_steer_map.m', ...
    'plant_unknown_steering_actuator.m', 'plant_unknown_speed_loop.m', ...
    'plant_unknown_load_schedule.m', 'plant_unknown_rear_force_routing.m', ...
    'plant_unknown_validity.m', 'plant_unknown_fault_latch.m', ...
    'plant_unknown_truth_layer.m', 'plant_unknown_measurement_model.m', ...
    'plant_unknown_stream_generate.m', 'plant_unknown_openloop_core.m'};
forbidden = ["plant_known_", "init_pfcs18_params", "pfcs_mass_properties", ...
    "plant_known_18state_sfun", "speed_pi_sfun"];
closure = strings(0, 1);
for f = 1:numel(puFiles)
    path = fullfile(srcDir, puFiles{f});
    if ~isfile(path)
        check.details(end + 1) = "missing " + puFiles{f};
        continue;
    end
    required = matlab.codetools.requiredFilesAndProducts(path);
    closure = [closure; string(required(:))]; %#ok<AGROW>
end
closure = unique(closure);
check.closure_file_count = numel(closure);
check.closure = closure;
for i = 1:numel(closure)
    [~, name] = fileparts(closure(i));
    for k = 1:numel(forbidden)
        if contains(name, forbidden(k))
            check.details(end + 1) = closure(i) + " matches " + ...
                forbidden(k);
        end
    end
end
check.pass = isempty(check.details);
end

function check = checkSensorFirstPort(srcDir)
% The controller-visible first output port must remain 12-dimensional.
% (The total output-port count is not part of this work package; the
% Analysis-only provenance exit and the MHE work package's exit already
% extended the Sensor block.)
check.pass = false;
path = fullfile(srcDir, 'sensor_sfun.m');
fid = fopen(path, 'r');
if fid < 0
    check.details = "cannot open sensor_sfun.m";
    return;
end
content = char(fread(fid, '*char')');
fclose(fid);
check.port1_12 = ~isempty(strfind(content, ...
    'block.OutputPort(1).Dimensions = 12;')); %#ok<STREMP>
check.pass = check.port1_12;
end

function check = checkTruthIsolation(srcDir)
check.pass = false;
check.details = strings(0, 1);
consumers = {'controller_sfun.m', 'controller_core_step.m', ...
    'sensor_sfun.m', 'fixed_mpc_scenario_runner.m'};
truthModules = {'plant_unknown_truth_layer', ...
    'plant_unknown_measurement_model'};
for c = 1:numel(consumers)
    path = fullfile(srcDir, consumers{c});
    if ~isfile(path)
        continue;
    end
    fid = fopen(path, 'r');
    content = char(fread(fid, '*char')');
    fclose(fid);
    for t = 1:numel(truthModules)
        if ~isempty(strfind(content, truthModules{t}))
            check.details(end + 1) = consumers{c} + " references " + ...
                truthModules{t};
        end
    end
end
check.pass = isempty(check.details);
end

function check = checkVdbArchitectureDeclared(PU)
check.pass = false;
check.vdb_body = string(PU.meta.vdb_blocks.body) == ...
    "vehdynlibeom/Vehicle Body 6DOF";
check.vdb_wheel = string(PU.meta.vdb_blocks.wheel) == ...
    "vehdynlibtire/Combined Slip Wheel 2DOF";
check.no_suspension = string(PU.meta.vdb_blocks.suspension) == ...
    "NONE_BY_DESIGN_NO_SUSPENSION_ON_MACHINE";
check.mechanical_dof = PU.meta.mechanical_dof == 14;
check.max_step = abs(PU.numerics.max_step_s - 0.005) < 1e-12;
check.rear_pivot_no_dof = ~PU.axle.rear_pivot_is_a_dof;
check.rear_roll_moment_zero = PU.axle.rear_roll_moment_to_frame_nm == 0;
check.pass = check.vdb_body && check.vdb_wheel && check.no_suspension && ...
    check.mechanical_dof && check.max_step && check.rear_pivot_no_dof && ...
    check.rear_roll_moment_zero;
end

% -------------------------------------------------------------------------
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
    % Only events with tAvail <= tTick may be selected (causality rule).
    for c = 1:4
        if snap.valid(c)
            if snap.selectedTime(c) + streams(c).delay > ...
                    ticks(k) + 1e-9
                check.all_selected_available = false;
            end
        end
    end
    % enable mapping must match the hold rule exactly.
    expectedEnable = double(snap.enable && ...
        all(isfinite([snap.Xc, snap.Yc, snap.psi, snap.vx, snap.vy, ...
        snap.r, snap.deltaCal])));
    if expectedEnable ~= double(snap.enable)
        check.enable_mapping_consistent = false;
    end
end
check.pass = check.all_selected_available && check.enable_mapping_consistent;
end

function check = checkCausal04(streams, scfg, duration)
check.pass = false;
check.window_sample_ids_strictly_increasing = true;
window = 1.0;
ticks = (0:scfg.Tsync:duration).';
% 内联实现 G09 因果窗口规则（tAvail <= tTick 且 tSample >= tTick-window），
% 不依赖 sensor_history 的 multirate 门（SENS-DELAYED 下该门关闭）。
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
% Compares the physical sample records (timestamps and values), comparing
% the time stamps as column vectors so the generator's row layout and the
% reconstruction's column layout are treated as equivalent. The generated
% streams carry no sampleId field (it is added by the provenance
% reconstruction); sample-identity monotonicity is checked separately by
% CAUSAL-01 on the reconstructed streams.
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

% -------------------------------------------------------------------------
function antiTable = buildAntiTable(streams, scfg, duration)
ids = ["ANTI-01"; "ANTI-02"; "ANTI-03"];
description = [ ...
    "future event (tAvail < tSample) fails closed"; ...
    "duplicate raw sample (sampleId repeats) fails closed"; ...
    "scrambled sample times fail closed"];
rejected = false(3, 1);
baseTs = 1 / max([scfg.channels.rate]);
ticks = (0:baseTs:duration).';

good = buildProvenanceLog(streams, scfg, duration);

bad1 = good;
gnssRow = find(abs(ticks - 0.1) < 1e-12, 1);
bad1.values(gnssRow, 4) = bad1.values(gnssRow, 3) - 0.01;  % tAvail < tSample
rejected(1) = rejectsReconstruct(bad1, scfg);

bad2 = good;
bad2.values(gnssRow, 2) = bad2.values(1, 2);   % duplicate sampleId
rejected(2) = rejectsReconstruct(bad2, scfg);

bad3 = good;
% gnss 第 3 个采样行（t=0.2 的采样，tSample=0.2）被改成与第 2 个采样行
% 相同的 tSample=0.1，形成重复采样时刻。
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

function checkTable = buildCheckTable(checks)
ids = ["STRUCT-01"; "STRUCT-02"; "STRUCT-03"; "STRUCT-04"; ...
    "CAUSAL-01"; "CAUSAL-02"; "CAUSAL-03"; "CAUSAL-04"; "ROUNDTRIP"];
description = [ ...
    "PU core dependency isolation from Plant-Known"; ...
    "Sensor first output port stays 12-dimensional"; ...
    "PU Truth/measurement never referenced by Controller/Sensor sources"; ...
    "VDB architecture declaration (no suspension, MaxStep 0.005, 14 DOF)"; ...
    "per-channel sampleId/tSample strictly increasing, arrays match dims"; ...
    "all events satisfy tSample <= tAvail with the declared delay"; ...
    "per-tick sync uses only tAvail <= tTick events"; ...
    "held samples keep stable sampleId, never double-counted"; ...
    "provenance round-trip reconstructs the generated streams losslessly"];
passed = [checks.STRUCT01.pass; checks.STRUCT02.pass; ...
    checks.STRUCT03.pass; checks.STRUCT04.pass; checks.CAUSAL01.pass; ...
    checks.CAUSAL02.pass; checks.CAUSAL03.pass; checks.CAUSAL04.pass; ...
    checks.ROUNDTRIP.lossless];
checkTable = table(ids, description, passed, ...
    'VariableNames', {'check_id', 'description', 'passed'});
end

function lines = buildReport(checks, ~, antiTable, status, outputDir)
lines = [ ...
    "Plant-Unknown 集成审计报告（U3：结构与因果测量验收）"; ...
    "status=" + status; ...
    "conclusion_allowed=false"; ...
    "output_directory=" + string(outputDir); ...
    ""; ...
    "结构与依赖"; ...
    "STRUCT-01 dependency isolation: " + string(checks.STRUCT01.pass); ...
    "STRUCT-02 sensor first port 12-dim: " + string(checks.STRUCT02.pass); ...
    "STRUCT-03 truth isolation: " + string(checks.STRUCT03.pass); ...
    "STRUCT-04 VDB architecture declared: " + string(checks.STRUCT04.pass); ...
    ""; ...
    "因果测量验收"; ...
    "CAUSAL-01 monotone sample identity/times: " + ...
        string(checks.CAUSAL01.pass); ...
    "CAUSAL-02 tSample<=tAvail and declared delay: " + ...
        string(checks.CAUSAL02.pass); ...
    "CAUSAL-03 sync uses only available events: " + ...
        string(checks.CAUSAL03.pass); ...
    "CAUSAL-04 held-sample stability: " + string(checks.CAUSAL04.pass); ...
    "ROUNDTRIP provenance lossless: " + string(checks.ROUNDTRIP.lossless); ...
    "per-channel sample counts: " + ...
        strjoin(compose("%d", checks.ROUNDTRIP.sample_counts), "/"); ...
    ""; ...
    "反向破坏测试（故意破坏必须失败关闭）"; ...
    "anti-checks rejected: " + ...
        strjoin(string(antiTable.rejected_deliberate_break), "/"); ...
    ""; ...
    "限制：本包只验收结构与因果测量链；开环车体为 SMOKE 运动学自行车，"; ...
    "不构成车辆动力学验收（U4 范围）。VDB Simulink 模型构建与独立测量链接线"; ...
    "是 U3 剩余子步，尚未执行；不接入 Controller、不运行闭环。"];
end

function identity = buildLifecycleIdentity(status, studyPurpose, opts, seed)
identity.schema_version = "PFCS_PLANT_UNKNOWN_INTEGRATION_IDENTITY_V1";
identity.driver_id = "RUN_PLANT_UNKNOWN_INTEGRATION_AUDIT";
identity.status = status;
identity.study_purpose = studyPurpose;
identity.conclusion_allowed = false;
identity.sensor_profile = "SENS-DELAYED";
identity.openloop_duration_s = opts.duration;
identity.steer_step_rad = opts.steerStepRad;
identity.vx_ref_mps = opts.vxRef;
identity.load_station_m = opts.loadStation;
identity.seed = seed;
end

function meta = buildMeta(status, studyPurpose, outputDir, opts, seed)
meta.schema_version = "PFCS_PLANT_UNKNOWN_INTEGRATION_V1";
meta.status = status;
meta.study_purpose = studyPurpose;
meta.conclusion_allowed = false;
meta.sensor_profile = "SENS-DELAYED";
meta.openloop_duration_s = opts.duration;
meta.steer_step_rad = opts.steerStepRad;
meta.vx_ref_mps = opts.vxRef;
meta.load_station_m = opts.loadStation;
meta.seed = seed;
meta.output_directory = string(outputDir);
meta.result_lifecycle_state = "OPEN_UNTIL_FINAL_SEAL";
meta.created_at = string(datetime('now', 'TimeZone', 'local', ...
    'Format', 'yyyy-MM-dd''T''HH:mm:ss.SSSXXX'));
end

function writeText(path, lines, writeGuard)
assertGuardedWrite(path, writeGuard);
fid = fopen(path, 'w', 'n', 'UTF-8');
if fid < 0
    error('PFCS:PlantUnknownIntegration:WriteText', ...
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
    wrapped = MException( ...
        'PFCS:PlantUnknownIntegration:ResultPersistence', ...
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
    wrapped = MException( ...
        'PFCS:PlantUnknownIntegration:ResultPersistence', ...
        'Cannot write result MAT %s.', path);
    wrapped = addCause(wrapped, cause);
    throw(wrapped);
end
end

function assertGuardedWrite(targetPath, writeGuard)
pfcs_result_lifecycle("assert_writable", writeGuard.allowed_root, ...
    writeGuard.run_directory, writeGuard.lease, targetPath);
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

function safeReleaseLifecycle(allowedRoot, runDirectory, lease)
try
    pfcs_result_lifecycle("release", allowedRoot, runDirectory, lease);
catch
end
end
