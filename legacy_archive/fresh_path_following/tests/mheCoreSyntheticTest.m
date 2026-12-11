classdef mheCoreSyntheticTest < matlab.unittest.TestCase
    %MHECORESYNTHETICTEST Independent analytic MHE recovery/fallback tests.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function noiselessStraightMotionRecoversAnalyticState(testCase)
            [mcfg, scfg] = idealConfigurations();
            win = analyticStraightWindow(scfg, mcfg, false, false);

            [estimate, next] = mhe_core_solve(win, [], [], mcfg, scfg, "M0");

            % 解析场景位置随窗长推进（5 Hz 窗长 2.0 s → 窗末 X=2 m）。
            expected = [mcfg.runtime.windowLength; 0; 0; 1; 0; 0];
            testCase.verifyTrue(estimate.valid, estimate.solverMessage);
            testCase.verifyEqual(estimate.publishedMode, "M0");
            testCase.verifyEqual(estimate.theta, mcfg.theta0, AbsTol=0);
            testCase.verifyEqual(estimate.xHat, expected, AbsTol=2e-5);
            testCase.verifyEqual(estimate.d, zeros(3, 1), AbsTol=2e-5);
            testCase.verifyTrue(next.arrival.initialized);
            testCase.verifyTrue(next.warm.valid);
        end

        function delayedNoisyMeasurementsRemainBounded(testCase)
            [mcfg, scfg] = delayedConfigurations();
            win = analyticStraightWindow(scfg, mcfg, true, true);

            [estimate, ~] = mhe_core_solve(win, [], [], mcfg, scfg, "M0");

            expected = [mcfg.runtime.windowLength; 0; 0; 1; 0; 0];
            testCase.verifyTrue(estimate.valid, estimate.solverMessage);
            testCase.verifyLessThan(norm(estimate.xHat(1:2)-expected(1:2)), 0.08);
            testCase.verifyLessThan(abs(estimate.xHat(3)-expected(3)), 0.03);
            testCase.verifyEqual(estimate.theta, mcfg.theta0, AbsTol=0);
        end

        function equivalentHeadingRepresentationsGiveSameEstimate(testCase)
            [mcfg, scfg] = idealConfigurations();
            [principal, shifted, arrival] = headingWrapWindows(scfg, mcfg);

            [estimatePrincipal, ~] = mhe_core_solve(principal, arrival, [], ...
                mcfg, scfg, "M0");
            [estimateShifted, ~] = mhe_core_solve(shifted, arrival, [], ...
                mcfg, scfg, "M0");

            testCase.verifyTrue(estimatePrincipal.valid, ...
                estimatePrincipal.solverMessage);
            testCase.verifyTrue(estimateShifted.valid, ...
                estimateShifted.solverMessage);
            testCase.verifyEqual(estimateShifted.xHat, ...
                estimatePrincipal.xHat, AbsTol=1e-8);
            testCase.verifyEqual(estimateShifted.objective, ...
                estimatePrincipal.objective, AbsTol=1e-8);
        end

        function insufficientRowsFailClosedWithNominalParameters(testCase)
            [mcfg, scfg] = idealConfigurations();
            win = shortAnalyticWindow(scfg, mcfg);

            [estimate, next] = mhe_core_solve(win, [], [], mcfg, scfg, "M0");

            testCase.verifyFalse(estimate.valid);
            testCase.verifyEqual(estimate.solverStatus, "INSUFFICIENT_ROWS");
            testCase.verifyTrue(estimate.fallbackUsed);
            testCase.verifyEqual(estimate.theta, mcfg.theta0, AbsTol=0);
            testCase.verifyFalse(next.warm.valid);
        end

        function missingEvidenceDoesNotBlockNumericallyValidEstimate(testCase)
            [mcfg, scfg] = idealConfigurations();
            win = analyticStraightWindow(scfg, mcfg, false, false);

            [estimate, ~] = mhe_core_solve(win, [], [], mcfg, scfg, "M1");

            testCase.verifyTrue(estimate.valid, estimate.solverMessage);
            testCase.verifyEqual(estimate.requestedMode, "M1");
            testCase.verifyEqual(estimate.publishedMode, "M1");
            testCase.verifyFalse(estimate.fallbackUsed);
            testCase.verifyTrue(all(isfinite(estimate.theta)));
            testCase.verifyEqual(estimate.parameterGate.reason, ...
                "MASS_CG_EVIDENCE_MISSING");
        end
    end
end

function [mcfg, scfg] = idealConfigurations()
mcfg = mhe_config(init_pfcs18_params());
scfg = sensor_config("SENS-IDEAL-SYNC");
end

function [mcfg, scfg] = delayedConfigurations()
mcfg = mhe_config(init_pfcs18_params());
scfg = sensor_config("SENS-DELAYED");
scfg.applyQuant = false;
for channelIndex = 1:4
    scfg.channels(channelIndex).quant(:) = 0;
end
end

function win = analyticStraightWindow(scfg, mcfg, addNoise, addDelay)
% 采样网格与窗长由配置推导（2026-08-22 5 Hz 重定范围后 Tsync=0.2 s、
% 窗长 2.0 s），不再硬编码 0.1 s/1.0 s。
ts = mcfg.Tsync;
sampleTimes = 0:ts:mcfg.runtime.windowLength;
events = analyticEvents(sampleTimes, scfg, addNoise, addDelay);
win = commonWindow(events, 0, mcfg.runtime.windowLength, mcfg);
end

function win = shortAnalyticWindow(scfg, mcfg)
% 行数不足的失败关闭夹具：仅单个采样拍，跨度恰为一个同步拍。
events = analyticEvents(0, scfg, false, false);
win = commonWindow(events, 0, mcfg.Tsync, mcfg);
end

function win = commonWindow(events, tStart, tTick, mcfg)
win.tStart = tStart;
win.tTick = tTick;
win.tWindow = tTick-tStart;
win.events = events;
win.totalComponents = sum(arrayfun(@(event) ...
    numel(event.components), events));
win.dtIntegrate = min(0.01, mcfg.Tsync/10);
win.steerHistory = struct('t', [tStart; tTick], 'u', [0; 0], ...
    'sourceId', "DECLARED_SYNTHETIC_PROFILE");
win.assumptions.massCgQuasiStatic = true;
win.assumptions.evidenceRequiredFrom = "IV1d";
win.assumptions.deltaEMeasured = NaN;
win.assumptions.eDotMeasured = NaN;
end

function events = analyticEvents(sampleTimes, scfg, addNoise, addDelay)
events = struct('name', {}, 't', {}, 'tAvail', {}, 'sampleId', {}, ...
    'components', {}, 'value', {});
noisePattern = [1; -1; 0.5; -0.5; 0.25];
for sampleIndex = 1:numel(sampleTimes)
    t = sampleTimes(sampleIndex);
    gnss = [t + (scfg.antennaX-scfg.xRef); 0; 0; 1; 0];
    imu = 0;
    if addNoise
        gnss = gnss + 0.2 * scfg.channels(1).sigma .* ...
            noisePattern * sin(0.7*sampleIndex);
        imu = imu + 0.2 * scfg.channels(2).sigma(1) * ...
            cos(0.5*sampleIndex);
    end
    delay = zeros(1, 3);
    if addDelay
        delay = [scfg.channels(1:3).delay];
    end
    events(end + 1) = makeEvent("gnss", t, t+delay(1), ...
        sampleIndex, 1:5, gnss); %#ok<AGROW>
    events(end + 1) = makeEvent("imu", t, t+delay(2), ...
        sampleIndex, 1, imu); %#ok<AGROW>
    % Under the measured-steer input model the steering channel is a causal
    % input carried by win.steerHistory, not a measurement event.
end
arrived = [events.tAvail] <= sampleTimes(end) + 1e-12;
events = events(arrived);
end

function event = makeEvent(name, tSample, tAvail, sampleId, components, value)
event = struct('name', name, 't', tSample, 'tAvail', tAvail, ...
    'sampleId', sampleId, 'components', components, 'value', value);
end

function [principal, shifted, arrival] = headingWrapWindows(scfg, mcfg)
psi = pi - 0.01;
times = 0:mcfg.Tsync:mcfg.runtime.windowLength;
events = struct('name', {}, 't', {}, 'tAvail', {}, 'sampleId', {}, ...
    'components', {}, 'value', {});
for sampleIndex = 1:numel(times)
    t = times(sampleIndex);
    X = t*cos(psi);
    Y = t*sin(psi);
    lever = scfg.antennaX-scfg.xRef;
    gnss = [X+lever*cos(psi); Y+lever*sin(psi); psi; ...
        cos(psi); sin(psi)];
    events(end+1) = makeEvent("gnss", t, t, sampleIndex, 1:5, ...
        gnss); %#ok<AGROW>
    events(end+1) = makeEvent("imu", t, t, sampleIndex, 1, 0); %#ok<AGROW>
end
principal = commonWindow(events, 0, mcfg.runtime.windowLength, mcfg);
shifted = principal;
gnssMask = string({shifted.events.name}) == "gnss";
for eventIndex = find(gnssMask)
    shifted.events(eventIndex).value(3) = ...
        shifted.events(eventIndex).value(3)-2*pi;
end
arrival = arrivalAtState([0; 0; psi; 1; 0; 0], mcfg);
end

function arrival = arrivalAtState(x, mcfg)
r = mcfg.runtime;
arrival.initialized = true;
arrival.t = 0;
arrival.x = x;
arrival.xVariance = r.arrivalSigmaX(:).^2;
arrival.rho = zeros(4, 1);
arrival.rhoVariance = r.arrivalSigmaParameter(:).^2;
arrival.d = zeros(3, 1);
arrival.dVariance = r.arrivalSigmaDisturbance(:).^2;
arrival.parameterGateStreak = 0;
end
