classdef mheActuatorBoundaryTest < matlab.unittest.TestCase
    %MHEACTUATORBOUNDARYTEST Known steering hard-state contract in MHE.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function upperRateBoundaryBlocksOutwardAcceleration(testCase)
            % The known actuator hard-state contract belongs to the legacy
            % G09-A command-line steering model, so pin it explicitly via
            % the declared constructor argument.
            mcfg = mhe_config(init_pfcs18_params(), "ACTUATOR_CMDLINE");
            x = nominalState(mcfg);
            x(8) = mcfg.deltaRateMax;

            dx = mhe_model_rhs(x, mcfg.deltaMax, mcfg.theta0, ...
                zeros(3, 1), mcfg);

            testCase.verifyEqual(dx(8), 0, AbsTol=0);
        end

        function upperAngleBoundaryBlocksOutwardMotion(testCase)
            mcfg = mhe_config(init_pfcs18_params(), "ACTUATOR_CMDLINE");
            x = nominalState(mcfg);
            x(7) = mcfg.deltaMax;
            x(8) = 0.5*mcfg.deltaRateMax;

            dx = mhe_model_rhs(x, mcfg.deltaMax, mcfg.theta0, ...
                zeros(3, 1), mcfg);

            expectedAcceleration = -2*mcfg.steerZeta*mcfg.steerWn*x(8);

            testCase.verifyEqual(dx(7), 0, AbsTol=0);
            testCase.verifyEqual(dx(8), expectedAcceleration, ...
                AbsTol=1e-15);
        end

        function finiteBoundedSolveIgnoresLegacyOptimalityGate(testCase)
            mcfg = mhe_config(init_pfcs18_params());
            scfg = sensor_config("SENS-IDEAL-SYNC");
            streams = sensor_stream_generate(@straightTruth, 1, scfg, 17);
            history = struct('t', [0; 1], 'u', [0; 0], ...
                'sourceId', "DECLARED_SYNTHETIC_PROFILE");
            win = mhe_window_build(streams, 1, 1, history, mcfg, scfg);
            mcfg.runtime.acceptFirstOrderOptimality = -1;

            [estimate, ~] = mhe_core_solve(win, [], [], mcfg, scfg, "M0");

            testCase.verifyTrue(estimate.valid);
            testCase.verifyEqual(estimate.solverStatus, "ACCEPTED");
            testCase.verifyEqual(estimate.fallbackReason, "NONE");
            testCase.verifyFalse(estimate.fallbackUsed);
        end

        function rk4PropagationProjectsRateAtEveryStep(testCase)
            % Per-step hard-state projection is an invariant of the legacy
            % command-line actuator model only; pin it via the constructor.
            mcfg = mhe_config(init_pfcs18_params(), "ACTUATOR_CMDLINE");
            x = nominalState(mcfg);
            history = struct('t', 0, 'u', mcfg.deltaMax, ...
                'sourceId', "DECLARED_SYNTHETIC_PROFILE");

            [actual, trace] = mhe_state_propagate(x, 0, 1, history, ...
                mcfg.theta0, zeros(3, 1), mcfg, 0.01);

            testCase.verifyLessThanOrEqual(max(abs(trace.x(7, :))), ...
                mcfg.deltaMax + 1e-12);
            testCase.verifyLessThanOrEqual(max(abs(trace.x(8, :))), ...
                mcfg.deltaRateMax + 1e-12);
            testCase.verifyLessThanOrEqual(abs(actual(8)), ...
                mcfg.deltaRateMax + 1e-12);
        end
    end
end

function truth = straightTruth(t)
truth.X = 0.8*t;
truth.Y = 0;
truth.psi = 0;
truth.vx = 0.8;
truth.vy = 0;
truth.r = 0;
truth.ax = 0;
truth.ay = 0;
truth.delta = 0;
truth.omegaMot = 0;
truth.cgFromRear = 1.4;
end

function x = nominalState(mcfg)
x = [0; 0; 0; 0.8; 0; 0; 0; 0];
x = max(mcfg.runtime.xLower(:), min(mcfg.runtime.xUpper(:), x));
end
