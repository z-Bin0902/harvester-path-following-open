classdef mheSensitiveJacobianTest < matlab.unittest.TestCase
    %MHESENSITIVEJACOBIANTEST Measured-steer input model and sensitivity Jacobian.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function inputModelSlipAnglesUseMeasuredSteerInput(testCase)
            mcfg = mhe_config(init_pfcs18_params());
            x = [0; 0; 0; 0.8; 0.1; 0.05];
            theta = mcfg.theta0;
            d = [0.01; 0.02; 0.03];

            dxA = mhe_model_rhs(x, 0.05, theta, d, mcfg);
            dxB = mhe_model_rhs(x, -0.05, theta, d, mcfg);

            testCase.verifyEqual(numel(dxA), 6);
            testCase.verifyEqual(dxA(1:4), dxB(1:4), AbsTol=0);
            testCase.verifyNotEqual(dxA(5), dxB(5));
            testCase.verifyNotEqual(dxA(6), dxB(6));
        end

        function smoothingModelIgnoresAppliedCommand(testCase)
            mcfg = mhe_config(init_pfcs18_params(), "MEASUREMENT_SMOOTHED");
            x = [0; 0; 0; 0.8; 0.1; 0.05; 0.02; 0.01];
            theta = mcfg.theta0;
            d = [0.01; 0.02; 0.03];

            dxA = mhe_model_rhs(x, 0.3, theta, d, mcfg);
            dxB = mhe_model_rhs(x, -0.3, theta, d, mcfg);

            testCase.verifyEqual(dxA, dxB, AbsTol=0);
            testCase.verifyEqual(dxA(7), x(8), AbsTol=0);
            testCase.verifyEqual(dxA(8), 0, AbsTol=0);
        end

        function sensitivityJacobianMatchesCentralDifferences(testCase)
            [mcfg, scfg] = configurations();
            win = curvedWindow(scfg, mcfg);
            arrival = mhe_arrival_init(win, mcfg, scfg);
            map = mhe_decision_map("M0", mcfg, arrival, []);
            rows = mhe_measurement_rows(win, scfg, mcfg);
            w0 = map.initial;

            [~, Js] = mhe_sensitive_objective(w0, map, win, arrival, rows, ...
                mcfg, scfg);
            r0 = mhe_sensitive_objective(w0, map, win, arrival, rows, ...
                mcfg, scfg);
            step = 1e-6;
            Jfd = zeros(size(Js));
            for j = 1:numel(w0)
                wp = w0; wm = w0;
                wp(j) = wp(j) + step;
                wm(j) = wm(j) - step;
                rp = mhe_sensitive_objective(wp, map, win, arrival, rows, ...
                    mcfg, scfg);
                rm = mhe_sensitive_objective(wm, map, win, arrival, rows, ...
                    mcfg, scfg);
                Jfd(:, j) = (rp - rm) / (2*step);
            end

            testCase.verifySize(Js, [numel(r0), map.decisionLength]);
            scale = max(1, abs(Jfd));
            relative = max(abs(Js - Jfd) ./ scale, [], 'all');
            testCase.verifyLessThan(relative, 1e-4);
        end

        function rolloutOnlyMatchesSensitivityTrajectory(testCase)
            [mcfg, scfg] = configurations();
            win = curvedWindow(scfg, mcfg);
            arrival = mhe_arrival_init(win, mcfg, scfg);
            map = mhe_decision_map("M0", mcfg, arrival, []);
            rows = mhe_measurement_rows(win, scfg, mcfg);

            [~, ~, withJacobian] = mhe_sensitive_objective(map.initial, ...
                map, win, arrival, rows, mcfg, scfg);
            [~, withoutJacobian, rolloutOnly] = mhe_sensitive_objective( ...
                map.initial, map, win, arrival, rows, mcfg, scfg, false);

            testCase.verifyEmpty(withoutJacobian);
            testCase.verifyEqual(rolloutOnly.eventTimes, ...
                withJacobian.eventTimes, AbsTol=0);
            testCase.verifyEqual(rolloutOnly.eventStates, ...
                withJacobian.eventStates, AbsTol=0);
            testCase.verifyEqual(rolloutOnly.xTick, withJacobian.xTick, ...
                AbsTol=0);
            testCase.verifyEqual(rolloutOnly.theta, withJacobian.theta, ...
                AbsTol=0);
            testCase.verifyEqual(rolloutOnly.disturbance, ...
                withJacobian.disturbance, AbsTol=0);
        end

        function sensitiveObjectiveRejectsLegacyModelDeclaration(testCase)
            % The declaration check fires before any window data is touched,
            % so a structural map and empty payload are sufficient.
            mcfg = mhe_config(init_pfcs18_params(), "ACTUATOR_CMDLINE");
            scfg = sensor_config("SENS-IDEAL-SYNC");
            map = struct('xIndex', (1:8).', 'etaIndex', zeros(0, 1), ...
                'dIndex', (9:11).', 'decisionLength', 11, ...
                'T', zeros(4, 0));
            w = zeros(11, 1);
            arrival = struct('initialized', false);
            rows = struct('value', zeros(0, 1));

            testCase.verifyError(@() mhe_sensitive_objective(w, map, ...
                struct(), arrival, rows, mcfg, scfg), ...
                'PFCS:MHESensitive:Declaration');
        end

        function sensitiveObjectiveRejectsSteerMeasurementRows(testCase)
            [mcfg, scfg] = configurations();
            win = curvedWindow(scfg, mcfg);
            win.events(end + 1) = struct('name', "steer", 't', 0.5, ...
                'tAvail', 0.5, 'sampleId', 99, 'components', 1, ...
                'value', 0.05);
            win.totalComponents = win.totalComponents + 1;
            arrival = mhe_arrival_init(win, mcfg, scfg);
            map = mhe_decision_map("M0", mcfg, arrival, []);
            rows = mhe_measurement_rows(win, scfg, mcfg);

            testCase.verifyError(@() mhe_sensitive_objective(map.initial, ...
                map, win, arrival, rows, mcfg, scfg), ...
                'PFCS:MHESensitive:SteerRow');
        end

        function smoothingPropagationHasNoStepProjection(testCase)
            mcfg = mhe_config(init_pfcs18_params(), "MEASUREMENT_SMOOTHED");
            x = [0; 0; 0; 0.8; 0; 0; 0; 0];
            x(7) = 2 * mcfg.deltaMax;
            x(8) = 2 * mcfg.deltaRateMax;
            history = struct('t', [0; 1], 'u', [0; 0], ...
                'sourceId', "DECLARED_SYNTHETIC_PROFILE");

            [actual, trace] = mhe_state_propagate(x, 0, 0.1, history, ...
                mcfg.theta0, zeros(3, 1), mcfg, 0.01);

            % The smoothing model carries no hard-state projection: the
            % double integrator keeps integrating, and bounds are enforced
            % only by the final trajectory check in the solve core.
            testCase.verifyGreaterThan(actual(7), mcfg.deltaMax);
            testCase.verifyEqual(max(trace.x(8, :)), x(8), AbsTol=0);

            % The legacy pinned model still projects at every step.
            legacy = mhe_config(init_pfcs18_params(), "ACTUATOR_CMDLINE");
            legacyX = x;
            [legacyActual, ~] = mhe_state_propagate(legacyX, 0, 0.1, ...
                history, legacy.theta0, zeros(3, 1), legacy, 0.01);
            testCase.verifyLessThanOrEqual(abs(legacyActual(7)), ...
                legacy.deltaMax + 1e-12);
            testCase.verifyLessThanOrEqual(abs(legacyActual(8)), ...
                legacy.deltaRateMax + 1e-12);
        end
    end
end

function [mcfg, scfg] = configurations()
mcfg = mhe_config(init_pfcs18_params());
scfg = sensor_config("SENS-IDEAL-SYNC");
end

function win = curvedWindow(scfg, mcfg)
% Constant yaw-rate motion with a constant nonzero steering angle carried as
% the measured-input history, so every derivative entry of the six-state
% model Jacobian is exercised.
omega = 0.1;
V = 0.8;
delta = 0.05;
sampleTimes = 0.1:0.1:1.0;
events = struct('name', {}, 't', {}, 'tAvail', {}, 'sampleId', {}, ...
    'components', {}, 'value', {});
for sampleIndex = 1:numel(sampleTimes)
    t = sampleTimes(sampleIndex);
    truth.X = (V / omega) * sin(omega * t);
    truth.Y = (V / omega) * (1 - cos(omega * t));
    truth.psi = omega * t;
    truth.vx = V;
    truth.vy = 0;
    truth.r = omega;
    truth.ax = 0;
    truth.ay = V * omega;
    truth.delta = delta;
    truth.omegaMot = 0;
    truth.cgFromRear = mcfg.xRef;
    events(end + 1) = makeEvent("gnss", t, t, sampleIndex, 1:5, ...
        sensor_measurement_model(truth, scfg, "gnss")); %#ok<AGROW>
    events(end + 1) = makeEvent("imu", t, t, sampleIndex, 1, ...
        truth.r); %#ok<AGROW>
end
win.tStart = 0;
win.tTick = 1.0;
win.tWindow = 1.0;
win.events = events;
win.totalComponents = sum(arrayfun(@(event) ...
    numel(event.components), events));
win.dtIntegrate = min(0.01, mcfg.Tsync / 10);
win.steerHistory = struct('t', [0; 1], 'u', [delta; delta], ...
    'sourceId', "DECLARED_SYNTHETIC_PROFILE");
win.assumptions.massCgQuasiStatic = true;
win.assumptions.evidenceRequiredFrom = "IV1d";
win.assumptions.deltaEMeasured = NaN;
win.assumptions.eDotMeasured = NaN;
end

function event = makeEvent(name, tSample, tAvail, sampleId, components, value)
event = struct('name', name, 't', tSample, 'tAvail', tAvail, ...
    'sampleId', sampleId, 'components', components, 'value', value);
end
