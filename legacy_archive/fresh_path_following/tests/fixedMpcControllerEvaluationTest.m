classdef fixedMpcControllerEvaluationTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addProjectPaths(testCase)
            rootDir = fileparts(fileparts(mfilename('fullpath')));
            addpath(rootDir);
            addpath(fullfile(rootDir, 'src'));
            testCase.addTeardown(@() rmpath(rootDir));
            testCase.addTeardown(@() rmpath(fullfile(rootDir, 'src')));
        end
    end

    methods (Test)
        function planDeclaresFixedMpcOnly(testCase)
            plan = run_fixed_mpc_controller_evaluation("plan");
            testCase.verifyEqual(plan.controller_classification, "fixed-MPC");
            testCase.verifyEqual(plan.status, "EXPLORATORY_NOT_OFFICIAL");
            testCase.verifyFalse(plan.conclusion_allowed);
        end

        function planDeclaresRepresentativeSingleScenario(testCase)
            plan = run_fixed_mpc_controller_evaluation("plan");
            testCase.verifyEqual(plan.path_name, "s_bend");
            testCase.verifyEqual(plan.path_options.radius, 5.2, 'AbsTol', 0);
            testCase.verifyEqual(plan.path_options.insert, 10.0, 'AbsTol', 0);
            testCase.verifyEqual(plan.speed_m_s, 1.25, 'AbsTol', 0);
            testCase.verifyEqual(plan.load_id, "empty");
            testCase.verifyEqual(plan.sensor_profile, "SENS-IDEAL-SYNC");
        end

        function invalidActionFailsClosed(testCase)
            testCase.verifyError(@() run_fixed_mpc_controller_evaluation("bad"), ...
                'PFCS:FixedMpcEvaluation:Action');
        end
    end
end
