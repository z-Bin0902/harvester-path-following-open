classdef mheDecisionAndGateTest < matlab.unittest.TestCase
    %MHEDECISIONANDGATETEST Runtime decision maps and fail-closed gate.

    properties (TestParameter)
        modeCase = struct( ...
            'fixedStateOnly', struct('name', "M0", 'dimension', 0), ...
            'commonScale', struct('name', "M1", 'dimension', 1), ...
            'perAxleScale', struct('name', "M2", 'dimension', 2), ...
            'fourCoefficient', struct('name', "M4", 'dimension', 4));
    end

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function decisionDimensionMatchesDeclaredMode(testCase, modeCase)
            [mcfg, ~] = configurations();
            arrival = arrivalFixture(mcfg);

            map = mhe_decision_map(modeCase.name, mcfg, arrival, []);

            testCase.verifyEqual(map.mode, modeCase.name);
            testCase.verifyEqual(map.parameterDimension, modeCase.dimension);
            testCase.verifyEqual(map.decisionLength, ...
                mcfg.stateCount + 3 + modeCase.dimension);
            testCase.verifySize(map.T, [4, modeCase.dimension]);
            testCase.verifyEqual(numel(map.initial), map.decisionLength);
            testCase.verifyTrue(all(map.initial >= map.lower));
            testCase.verifyTrue(all(map.initial <= map.upper));
        end

        function m0ContainsNoParameterDecision(testCase)
            [mcfg, ~] = configurations();
            arrival = arrivalFixture(mcfg);

            map = mhe_decision_map("M0", mcfg, arrival, []);

            testCase.verifyEmpty(map.etaIndex);
            testCase.verifyEqual(map.T, zeros(4, 0));
            testCase.verifyEqual(map.initial, [arrival.x; arrival.d], ...
                AbsTol=0);
        end

        function compatibleWarmStartIsUsed(testCase)
            [mcfg, ~] = configurations();
            arrival = arrivalFixture(mcfg);
            cold = mhe_decision_map("M2", mcfg, arrival, []);
            requested = cold.initial + 0.01;
            warm = struct('valid', true, 'mode', "M2", 'w', requested);

            map = mhe_decision_map("M2", mcfg, arrival, warm);

            testCase.verifyEqual(map.initial, requested, AbsTol=0);
        end

        function measurementRowsMarkOnlyHeadingAsAngle(testCase)
            [mcfg, scfg] = configurations();
            win = measurementWindow();

            rows = mhe_measurement_rows(win, scfg, mcfg);

            testCase.verifyEqual(rows.value, [1; 2; pi-0.01; 3; 4; 0.2; 0.1], ...
                AbsTol=0);
            testCase.verifyEqual(find(rows.isAngle), 3);
            testCase.verifyTrue(all(rows.sigma > 0));
            testCase.verifyEqual(rows.channel, ...
                [repmat("gnss", 5, 1); "imu"; "steer"]);
        end

        function m0GateIsAlwaysFixedAndParameterFree(testCase)
            [mcfg, ~] = configurations();
            arrival = arrivalFixture(mcfg);
            map = mhe_decision_map("M0", mcfg, arrival, []);
            J = zeros(20, map.decisionLength);

            gate = mhe_parameter_gate("M0", map, J, map.initial, ...
                struct(), arrival, mcfg);

            testCase.verifyTrue(gate.passed);
            testCase.verifyEqual(gate.reason, "M0_FIXED");
            testCase.verifyEqual(gate.informationRank, 0);
            testCase.verifyEmpty(gate.marginalStd);
        end

        function adaptiveGateRejectsMissingMassCgEvidence(testCase)
            [mcfg, ~] = configurations();
            arrival = arrivalFixture(mcfg);
            map = mhe_decision_map("M1", mcfg, arrival, []);
            J = informativeJacobian(map);

            gate = mhe_parameter_gate("M1", map, J, map.initial, ...
                struct(), arrival, mcfg);

            testCase.verifyFalse(gate.passed);
            testCase.verifyEqual(gate.reason, "MASS_CG_EVIDENCE_MISSING");
            testCase.verifyFalse(gate.evidencePassed);
        end

        function adaptiveGateRequiresConsecutiveInformativeWindows(testCase)
            [mcfg, ~] = configurations();
            arrival = arrivalFixture(mcfg);
            map = mhe_decision_map("M1", mcfg, arrival, []);
            J = informativeJacobian(map);
            win = quasiStaticEvidenceWindow();

            gate = mhe_parameter_gate("M1", map, J, map.initial, ...
                win, arrival, mcfg);

            testCase.verifyFalse(gate.passed);
            testCase.verifyEqual(gate.reason, "CONSECUTIVE_WINDOWS");
            testCase.verifyEqual(gate.streak, 1);
            testCase.verifyTrue(gate.evidencePassed);
        end

        function adaptiveGatePassesOnlyAfterDeclaredStreak(testCase)
            [mcfg, ~] = configurations();
            arrival = arrivalFixture(mcfg);
            arrival.parameterGateStreak = ...
                mcfg.runtime.parameterGate.requiredConsecutiveWindows - 1;
            map = mhe_decision_map("M1", mcfg, arrival, []);
            J = informativeJacobian(map);
            win = quasiStaticEvidenceWindow();

            gate = mhe_parameter_gate("M1", map, J, map.initial, ...
                win, arrival, mcfg);

            testCase.verifyTrue(gate.passed);
            testCase.verifyEqual(gate.reason, "PASSED");
            testCase.verifyEqual(gate.streak, ...
                mcfg.runtime.parameterGate.requiredConsecutiveWindows);
        end
    end
end

function [mcfg, scfg] = configurations()
mcfg = mhe_config(init_pfcs18_params());
scfg = sensor_config("SENS-IDEAL-SYNC");
end

function arrival = arrivalFixture(mcfg)
r = mcfg.runtime;
arrival.initialized = true;
arrival.t = 0;
arrival.x = [0; 0; 0; 1; 0; 0];
arrival.xVariance = r.arrivalSigmaX(:).^2;
arrival.rho = zeros(4, 1);
arrival.rhoVariance = r.arrivalSigmaParameter(:).^2;
arrival.d = zeros(3, 1);
arrival.dVariance = r.arrivalSigmaDisturbance(:).^2;
arrival.parameterGateStreak = 0;
end

function win = measurementWindow()
win.events = [ ...
    struct('name', "gnss", 't', 0, 'tAvail', 0, 'sampleId', 1, ...
        'components', 1:5, 'value', [1; 2; pi-0.01; 3; 4]); ...
    struct('name', "imu", 't', 0, 'tAvail', 0, 'sampleId', 1, ...
        'components', 1, 'value', 0.2); ...
    struct('name', "steer", 't', 0, 'tAvail', 0, 'sampleId', 1, ...
        'components', 1, 'value', 0.1)];
win.totalComponents = 7;
end

function J = informativeJacobian(map)
nNuisance = numel([map.xIndex; map.dIndex]);
J = zeros(nNuisance + map.parameterDimension + 4, map.decisionLength);
J(1:nNuisance, [map.xIndex; map.dIndex]) = eye(nNuisance);
J(nNuisance + (1:map.parameterDimension), map.etaIndex) = ...
    10 * eye(map.parameterDimension);
end

function win = quasiStaticEvidenceWindow()
win.assumptions.deltaEMeasured = 0;
win.assumptions.eDotMeasured = 0;
end
