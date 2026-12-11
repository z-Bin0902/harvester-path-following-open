function report = verify_sensor_chain_and_synchronizer()
%VERIFY_SENSOR_CHAIN_AND_SYNCHRONIZER Read-only Sensor module audit.
%
% Expectations were declared in the G07 theory submission BEFORE this
% program and the sensor_* sources were written. It exercises the sensor
% functions against an analytic rigid-body truth and compares with those
% declarations. It modifies no existing model, source file or result.
% Scope: Sensor semantics only (no Plant run, no controller).
%
% Declared G07 checks:
%   SV1 hardware facts + channel equations: the user-supplied numbers are
%       asserted directly (steer quantization 0.01 deg per the 2026-07-27
%       correction, GNSS 10 Hz, antenna at 3.2 m on the centreline, vy
%       station 1.40 m, identified steer gain 1.09), so a silent edit of
%       sensor_config cannot pass unnoticed. Then, under SENS-IDEAL-SYNC,
%       every sample equals an
%       independently reconstructed physical measurement (antenna lever
%       arm, dual-antenna heading, inertial ground velocity, gyro, steer,
%       motor), and the synchronized Fixed vector reproduces the truth
%       (control-point pose, vx/vy at xRef, r, delta) to machine
%       precision, for both an empty and a loaded true CG station.
%   SV2 noise/quantization/reproducibility: the same seed reproduces the
%       identical realization bit for bit (paired C0/C1), a different seed
%       does not; per-channel sample deviations match the declared sigmas
%       (steer includes the declared quantization variance); steer samples
%       sit on the declared quantization grid; the raw steer slope vs true
%       angle recovers the identified 1.09 gain and the calibrated
%       snapshot removes it.
%   SV3 delay/multirate: tAvail-tSample equals the declared delay; the
%       snapshot takes the latest available sample (content equals the
%       truth at that sample time, not at the tick); the MHE history
%       window is causal, complete and monotone with the expected sample
%       counts; only SENS-MULTIRATE sets multirateAllowed.
%   SV4 startup/dropout: enable is 0 before every critical channel has an
%       available sample, 1 afterwards, and falls back to 0 when a channel
%       goes stale beyond its declared age limit.
%   SV5 interface isolation: the declared SensorBus and Truth-only field
%       lists are disjoint, Truth-only fields all carry the true_ prefix,
%       and no SensorBus field does. The wiring-level leakage audit runs
%       on the closed-loop model at G08/G12A, not here.
%
% Status: UNVALIDATED_SMOKE_TEST_ONLY. Passing confirms only that the
% implementation obeys the declared G07 semantics; noise, delay and the
% non-GNSS rates remain UNVALIDATED typical values.

rootDir = fileparts(mfilename('fullpath'));
srcDir = fullfile(rootDir, 'src');
addpath(rootDir, srcDir);

required = {'sensor_config', 'sensor_measurement_model', ...
    'sensor_stream_generate', 'sensor_synchronizer', ...
    'sensor_history', 'sensor_bus_definition', 'reference_config'};
for i = 1:numel(required)
    if exist(required{i}, 'file') ~= 2
        error('PFCS:G07SensorAudit:MissingSource', ...
            'src/%s.m is required.', required{i});
    end
end

runId = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS'));
resultDir = fullfile(rootDir, 'results', 'g07_sensor_audit', ...
    ['run_' runId]);
if ~exist(resultDir, 'dir')
    mkdir(resultDir);
end

meta = auditMeta();

checks.SV1 = assessChannelEquations();
[checks.SV2, sv2Data] = assessNoiseReproducibility();
checks.SV3 = assessDelayMultirate();
[checks.SV4, sv4Data] = assessStartupDropout();
checks.SV5 = assessInterfaceIsolation();
checks.overall_pass = checks.SV1.pass && checks.SV2.pass && ...
    checks.SV3.pass && checks.SV4.pass && checks.SV5.pass;

plotAudit(sv2Data, sv4Data, meta, ...
    fullfile(resultDir, 'G07_sensor_audit.png'));

summaryPath = fullfile(resultDir, 'g07_sensor_audit_summary.txt');
writeSummary(summaryPath, meta, checks);

matPath = fullfile(resultDir, 'g07_sensor_audit_results.mat');
save(matPath, 'meta', 'checks', 'sv2Data', 'sv4Data');

report.status = meta.status;
report.conclusion_allowed = meta.conclusion_allowed;
report.overall_pass = checks.overall_pass;
report.result_dir = string(resultDir);
report.summary_file = string(summaryPath);
report.results_file = string(matPath);
report.checks = checks;

fprintf('\nG07 sensor audit: pass=%d\n', checks.overall_pass);
fprintf('Status: %s; conclusion_allowed=false\n', meta.status);
fprintf('Results: %s\n\n', resultDir);
end

function meta = auditMeta()
meta.status = "UNVALIDATED_SMOKE_TEST_ONLY";
meta.conclusion_allowed = false;
meta.gate = "G07";
meta.scope = "Sensor semantics only (no Plant run, no controller)";
meta.parameter_source = ...
    "USER_CONFIRMED_G07_2026_07_24;TYPICAL_UNVALIDATED_NOISE_DELAY_RATES";
meta.predictions_declared_before_run = true;
meta.wiring_leakage_audit = "deferred to the closed-loop model (G08/G12A)";
meta.created = string(datetime('now', 'TimeZone', 'local'));
end

function P = truthParams(lr)
P.X0 = 12.0;
P.Y0 = -3.0;
P.psi0 = 0.30;
P.vx = 1.25;
P.vy = 0.08;
P.r = 0.12;
P.lr = lr;
end

function truth = analyticTruth(t, P)
% Constant body-velocity planar motion: closed-form pose, so every
% reconstruction below is exact.
psi = P.psi0 + P.r * t;
truth.psi = psi;
truth.X = P.X0 + (P.vx * (sin(psi) - sin(P.psi0)) + ...
    P.vy * (cos(psi) - cos(P.psi0))) / P.r;
truth.Y = P.Y0 + (-P.vx * (cos(psi) - cos(P.psi0)) + ...
    P.vy * (sin(psi) - sin(P.psi0))) / P.r;
truth.vx = P.vx;
truth.vy = P.vy;
truth.r = P.r;
truth.ax = -P.r * P.vy;
truth.ay = P.r * P.vx;
truth.delta = deg2rad(-12) + deg2rad(5) * sin(0.8 * t);
truth.omegaMot = 83.0 + 1.5 * sin(0.5 * t);
truth.cgFromRear = P.lr;
end

function metrics = assessChannelEquations()
scfg = sensor_config("SENS-IDEAL-SYNC");
refCfg = reference_config();
tEnd = 10.0;

% Hard assertions on the user-supplied hardware facts. A declared value that
% only lives in the configuration file is not audited: if someone edits it,
% every other check still passes. These lock the numbers themselves, in the
% same way RV1 locks the G06 control point.
scfgBaseline = sensor_config("SENS-NOISY-SYNC");
iSteerCfg = find([scfgBaseline.channels.name] == "steer", 1);
metrics.steer_quantization_deg = ...
    rad2deg(scfgBaseline.channels(iSteerCfg).quant(1));
metrics.gnss_rate_hz = scfgBaseline.channels(1).rate;
metrics.antenna_x_m = scfgBaseline.antennaX;
metrics.vy_station_x_m = scfgBaseline.xRef;
metrics.steer_gain_declared = scfgBaseline.steerGainTrue;
metrics.hardware_facts_match_user = ...
    abs(metrics.steer_quantization_deg - 0.01) < 1e-12 && ...
    scfgBaseline.channels(1).rate == 10.0 && ...
    scfgBaseline.antennaX == 3.2 && ...
    scfgBaseline.antennaY == 0.0 && ...
    scfgBaseline.xRef == 1.40 && ...
    abs(scfgBaseline.steerGainTrue - 1.09) < 0.001;

maxChanErr = 0;
maxSnapErr = 0;
for lr = [1.40, 1.28]
    P = truthParams(lr);
    truthFcn = @(t) analyticTruth(t, P);
    streams = sensor_stream_generate(truthFcn, tEnd, scfg, 1);

    % Independent per-sample reconstruction (audit-side formulas).
    for i = 1:numel(streams)
        s = streams(i);
        for k = 1:numel(s.tSample)
            tr = analyticTruth(s.tSample(k), P);
            switch s.name
                case "gnss"
                    dxA = scfg.antennaX - tr.cgFromRear;
                    Xa = tr.X + dxA * cos(tr.psi);
                    Ya = tr.Y + dxA * sin(tr.psi);
                    vxA = tr.vx;
                    vyA = tr.vy + tr.r * dxA;
                    expected = [Xa; Ya; tr.psi; ...
                        vxA * cos(tr.psi) - vyA * sin(tr.psi); ...
                        vxA * sin(tr.psi) + vyA * cos(tr.psi)];
                case "imu"
                    expected = [tr.r; tr.ax; tr.ay];
                case "steer"
                    expected = tr.delta;   % IDEAL: unit gain
                case "motor"
                    expected = tr.omegaMot;
                otherwise
                    error('PFCS:G07SensorAudit:Channel', ...
                        'Unexpected channel "%s".', s.name);
            end
            maxChanErr = max(maxChanErr, ...
                max(abs(s.values(:, k) - expected)));
        end
    end

    % Synchronized Fixed vector against the truth. Ticks are taken from
    % the GNSS sample grid itself so the float values match exactly; the
    % steering expectation is evaluated at the sample the declared
    % latest-valid rule selects (the timing rule itself is SV3's check).
    iSteer = find([streams.name] == "steer", 1);
    for tTick = streams(1).tSample(2:end)
        snap = sensor_synchronizer(streams, tTick, scfg);
        tr = analyticTruth(tTick, P);
        kS = find(streams(iSteer).tAvail <= tTick + 1e-12, 1, 'last');
        trS = analyticTruth(streams(iSteer).tSample(kS), P);
        XcTrue = tr.X + (refCfg.controlPointX - tr.cgFromRear) * ...
            cos(tr.psi);
        YcTrue = tr.Y + (refCfg.controlPointX - tr.cgFromRear) * ...
            sin(tr.psi);
        vyRefTrue = tr.vy + tr.r * (scfg.xRef - tr.cgFromRear);
        expected = [XcTrue; YcTrue; tr.psi; tr.vx; vyRefTrue; ...
            tr.r; trS.delta];
        maxSnapErr = max(maxSnapErr, ...
            max(abs(snap.fixedVector - expected)));
        if ~snap.enable
            maxSnapErr = inf;
        end
    end
end

metrics.max_channel_reconstruction_error = maxChanErr;
metrics.max_fixed_vector_error = maxSnapErr;
metrics.pass = maxChanErr <= 1e-12 && maxSnapErr <= 1e-10 && ...
    metrics.hardware_facts_match_user;
end

function [metrics, data] = assessNoiseReproducibility()
scfg = sensor_config("SENS-NOISY-SYNC");
P = truthParams(1.40);
truthFcn = @(t) analyticTruth(t, P);
tEnd = 200.0;
seed = 1234;

streams = sensor_stream_generate(truthFcn, tEnd, scfg, seed);
streamsSame = sensor_stream_generate(truthFcn, tEnd, scfg, seed);
streamsOther = sensor_stream_generate(truthFcn, tEnd, scfg, 99);

metrics.same_seed_identical = isequaln(streams, streamsSame);
differs = false;
for i = 1:numel(streams)
    differs = differs || ~isequaln(streams(i).values, ...
        streamsOther(i).values);
end
metrics.different_seed_differs = differs;

% Exact reference on the same grid/gain: noise and quantization off.
scfgExact = scfg;
scfgExact.applyNoise = false;
scfgExact.applyQuant = false;
exact = sensor_stream_generate(truthFcn, tEnd, scfgExact, seed);

stdRelErrMax = 0;
for i = 1:numel(streams)
    ch = scfg.channels(i);
    resid = streams(i).values - exact(i).values;
    for d = 1:ch.dim
        sigmaExp = ch.sigma(d);
        if ch.quant(d) > 0
            sigmaExp = sqrt(sigmaExp^2 + ch.quant(d)^2 / 12);
        end
        stdRelErrMax = max(stdRelErrMax, ...
            abs(std(resid(d, :)) - sigmaExp) / sigmaExp);
    end
end
metrics.max_sigma_relative_error = stdRelErrMax;

% Steering quantization grid and identified gain.
iSteer = find([streams.name] == "steer", 1);
q = scfg.channels(iSteer).quant(1);
gridErr = max(abs(streams(iSteer).values - ...
    q * round(streams(iSteer).values / q)));
metrics.steer_quantization_grid_error = gridErr;

deltaTrue = arrayfun(@(t) analyticTruth(t, P).delta, ...
    streams(iSteer).tSample);
slope = (deltaTrue * streams(iSteer).values.') / (deltaTrue * deltaTrue.');
metrics.steer_gain_slope = slope;

% Paired C0/C1 consumers of the same physical streams see the identical
% snapshot, and the calibrated angle removes the gain.
snapC0 = sensor_synchronizer(streams, 5.0, scfg);
snapC1 = sensor_synchronizer(streams, 5.0, scfg);
metrics.paired_snapshot_identical = isequaln(snapC0, snapC1);

maxCalErr = 0;
for tTick = 1.0:0.5:tEnd - 1
    snap = sensor_synchronizer(streams, tTick, scfg);
    kLast = find(streams(iSteer).tAvail <= tTick + 1e-12, 1, 'last');
    tSteer = streams(iSteer).tSample(kLast);
    maxCalErr = max(maxCalErr, ...
        abs(snap.deltaCal - analyticTruth(tSteer, P).delta));
end
metrics.max_calibrated_steer_error = maxCalErr;

data.streams = streams;
data.exact = exact;
data.steerIndex = iSteer;
data.truthParams = P;

metrics.pass = metrics.same_seed_identical && ...
    metrics.different_seed_differs && ...
    stdRelErrMax <= 0.10 && ...
    gridErr <= 1e-9 && ...
    abs(slope - scfg.steerGainTrue) <= 0.01 && ...
    metrics.paired_snapshot_identical && ...
    maxCalErr <= deg2rad(0.6);
end

function metrics = assessDelayMultirate()
scfg = sensor_config("SENS-DELAYED");
for i = 1:numel(scfg.channels)
    scfg.channels(i).sigma(:) = 0;
    scfg.channels(i).quant(:) = 0;
end
scfg.applyNoise = false;
scfg.applyQuant = false;

P = truthParams(1.40);
truthFcn = @(t) analyticTruth(t, P);
streams = sensor_stream_generate(truthFcn, 10.0, scfg, 1);

delayErr = 0;
for i = 1:numel(streams)
    delayErr = max(delayErr, max(abs(streams(i).tAvail - ...
        streams(i).tSample - scfg.channels(i).delay)));
end
metrics.max_delay_stamp_error = delayErr;

% Snapshot at a tick: the GNSS sample must be the one taken 0.1 s before
% the tick (latest with tSample <= tick - 0.08), so the pose equals the
% truth at that sample time, not at the tick.
tTick = 7.0;
snap = sensor_synchronizer(streams, tTick, scfg);
trAt69 = analyticTruth(6.9, P);
trAt70 = analyticTruth(7.0, P);
metrics.gnss_content_at_sample_time = abs(snap.psi - trAt69.psi);
metrics.gnss_content_not_at_tick = abs(snap.psi - trAt70.psi);
trSteer = analyticTruth(6.98, P);   % 50 Hz grid, 10 ms delay
metrics.steer_content_at_sample_time = ...
    abs(snap.deltaCal - trSteer.delta);

% Causal MHE window [t-1, t]: expected sample counts on the exact grids.
histWin = sensor_history(streams, tTick, 1.0, scfg);
counts = zeros(1, numel(histWin.channels));
causal = true;
monotone = true;
for i = 1:numel(histWin.channels)
    hc = histWin.channels(i);
    counts(i) = numel(hc.tSample);
    iStream = find([streams.name] == hc.name, 1);
    avail = hc.tSample + scfg.channels(iStream).delay;
    causal = causal && all(avail <= tTick + 1e-9);
    monotone = monotone && all(diff(hc.tSample) > 0);
end
metrics.window_counts = counts;
metrics.window_counts_expected = counts(1) == 10 && ...
    counts(2) == 100 && counts(3) == 50 && counts(4) == 50;
metrics.window_causal = causal;
metrics.window_monotone = monotone;

metrics.multirate_flag_delayed = ~histWin.multirateAllowed;
scfgMr = sensor_config("SENS-MULTIRATE");
histMr = sensor_history(streams, tTick, 1.0, scfgMr);
metrics.multirate_flag_multirate = histMr.multirateAllowed;

metrics.pass = delayErr <= 1e-12 && ...
    metrics.gnss_content_at_sample_time <= 1e-12 && ...
    metrics.gnss_content_not_at_tick > 1e-3 && ...
    metrics.steer_content_at_sample_time <= 1e-12 && ...
    metrics.window_counts_expected && causal && monotone && ...
    metrics.multirate_flag_delayed && metrics.multirate_flag_multirate;
end

function [metrics, data] = assessStartupDropout()
scfg = sensor_config("SENS-DELAYED");
for i = 1:numel(scfg.channels)
    scfg.channels(i).sigma(:) = 0;
    scfg.channels(i).quant(:) = 0;
end
scfg.applyNoise = false;
scfg.applyQuant = false;

P = truthParams(1.40);
truthFcn = @(t) analyticTruth(t, P);
streams = sensor_stream_generate(truthFcn, 10.0, scfg, 1);

snap0 = sensor_synchronizer(streams, 0.0, scfg);
snap1 = sensor_synchronizer(streams, 0.1, scfg);
metrics.enable_at_t0 = snap0.enable;
metrics.enable_at_first_tick = snap1.enable;

% GNSS dropout after 5 s: enable must fall once the last sample exceeds
% its declared age limit (0.2 s + 0.08 s), i.e. by the 5.3 s tick.
iGnss = find([streams.name] == "gnss", 1);
cut = streams;
keep = cut(iGnss).tSample <= 5.0 + 1e-12;
cut(iGnss).tSample = cut(iGnss).tSample(keep);
cut(iGnss).tAvail = cut(iGnss).tAvail(keep);
cut(iGnss).values = cut(iGnss).values(:, keep);

ticks = 0.1:0.1:8.0;
enableTrace = zeros(1, numel(ticks));
for k = 1:numel(ticks)
    s = sensor_synchronizer(cut, ticks(k), scfg);
    enableTrace(k) = s.enable;
end
data.dropoutTicks = ticks;
data.dropoutEnable = enableTrace;
atTick = @(t) enableTrace(abs(ticks - t) < 1e-9);
metrics.enable_at_5p2 = atTick(5.2);
metrics.enable_at_5p3 = atTick(5.3);
metrics.enable_stays_down = all(enableTrace(ticks > 5.3 - 1e-9) == 0);

metrics.pass = ~metrics.enable_at_t0 && metrics.enable_at_first_tick ...
    && metrics.enable_at_5p2 == 1 && metrics.enable_at_5p3 == 0 && ...
    metrics.enable_stays_down;
end

function metrics = assessInterfaceIsolation()
def = sensor_bus_definition();
metrics.field_lists_disjoint = ...
    isempty(intersect(def.sensorBusFields, def.truthOnlyFields));
metrics.truth_fields_prefixed = ...
    all(startsWith(def.truthOnlyFields, 'true_'));
metrics.sensor_fields_unprefixed = ...
    ~any(startsWith(def.sensorBusFields, 'true_'));
metrics.fixed_vector_length = 7;
metrics.pass = metrics.field_lists_disjoint && ...
    metrics.truth_fields_prefixed && metrics.sensor_fields_unprefixed;
end

function plotAudit(sv2Data, sv4Data, meta, filePath)
figure('Visible', 'off', 'Position', [100 100 1200 720]);

iSteer = sv2Data.steerIndex;
tS = sv2Data.streams(iSteer).tSample;
P = sv2Data.truthParams;
deltaTrue = arrayfun(@(t) analyticTruth(t, P).delta, tS);

subplot(2, 2, 1);
plot(tS(1:500), rad2deg(sv2Data.streams(iSteer).values(1:500)), '.');
hold on;
plot(tS(1:500), rad2deg(deltaTrue(1:500)), 'LineWidth', 1.2);
grid on; xlabel('t [s]'); ylabel('[deg]');
title('SV2 steer sensor (+9% gain, declared quantization) vs truth');
legend({'\delta_m raw', '\delta true'}, 'Location', 'best');

subplot(2, 2, 2);
resid = sv2Data.streams(1).values - sv2Data.exact(1).values;
histogram(resid(2, :), 40);
grid on; xlabel('Y_a noise [m]');
title('SV2 GNSS position noise (declared \sigma = 0.015 m)');

subplot(2, 2, 3);
plot(rad2deg(sv2Data.streams(iSteer).values(1:250) - ...
    1.09 * deltaTrue(1:250)), '.');
grid on; xlabel('sample'); ylabel('[deg]');
title('SV2 steer residual after removing the identified gain');

subplot(2, 2, 4);
stairs(sv4Data.dropoutTicks, sv4Data.dropoutEnable, 'LineWidth', 1.4);
grid on; ylim([-0.1 1.1]);
xlabel('t [s]'); ylabel('enable');
title('SV4 startup fill and GNSS dropout (stale at 5.3 s)');

sgtitle(sprintf('G07 sensor audit (%s, conclusion_allowed=false)', ...
    meta.status), 'Interpreter', 'none');
exportgraphics(gcf, filePath, 'Resolution', 300);
close(gcf);
end

function writeSummary(path, meta, checks)
fid = fopen(path, 'w');
if fid < 0
    error('PFCS:G07SensorAudit:SummaryOpen', ...
        'Cannot open the audit summary path.');
end
cleaner = onCleanup(@() fclose(fid));

fprintf(fid, 'Gate: %s\n', meta.gate);
fprintf(fid, 'Scope: %s\n', meta.scope);
fprintf(fid, 'Status: %s\n', meta.status);
fprintf(fid, 'Conclusion allowed: %d\n', meta.conclusion_allowed);
fprintf(fid, 'Parameter source: %s\n', meta.parameter_source);
fprintf(fid, 'Wiring leakage audit: %s\n', meta.wiring_leakage_audit);
fprintf(fid, 'Predictions declared before run: %d\n', ...
    meta.predictions_declared_before_run);
fprintf(fid, 'Overall pass: %d\n\n', checks.overall_pass);

writeBlock(fid, 'SV1 channel equations', checks.SV1);
writeBlock(fid, 'SV2 noise/quantization/reproducibility', checks.SV2);
writeBlock(fid, 'SV3 delay/multirate', checks.SV3);
writeBlock(fid, 'SV4 startup/dropout', checks.SV4);
writeBlock(fid, 'SV5 interface isolation', checks.SV5);

fprintf(fid, ['\nInterpretation: this audit confirms only that the ' ...
    'Sensor implementation obeys the G07 semantics declared before ' ...
    'the run. Noise, delay and the non-GNSS rates remain UNVALIDATED ' ...
    'typical values; the wiring-level Truth-leakage audit runs on the ' ...
    'closed-loop model at G08/G12A.\n']);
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
