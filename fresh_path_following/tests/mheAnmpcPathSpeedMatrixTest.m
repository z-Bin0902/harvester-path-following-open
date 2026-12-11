classdef mheAnmpcPathSpeedMatrixTest < matlab.unittest.TestCase
    %MHEANMPCPATHSPEEDMATRIXTEST Predeclared exploratory matrix contract.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function planDeclaresExploratoryMheAnmpcOnly(testCase)
            plan = run_mhe_anmpc_path_speed_matrix("plan");

            testCase.verifyEqual(plan.controller_classification, ...
                "MHE-ANMPC");
            testCase.verifyEqual(plan.status, ...
                "EXPLORATORY_NOT_OFFICIAL");
            testCase.verifyEqual(plan.dataset_role, "DIAGNOSTIC_ONLY");
            testCase.verifyFalse(plan.conclusion_allowed);
            testCase.verifyFalse(plan.formal_matrix_run);
            testCase.verifyFalse(plan.controller_comparison);
            testCase.verifyTrue(plan.failure_retention);
        end

        function planContainsTwelveUniquePathSpeedCases(testCase)
            plan = run_mhe_anmpc_path_speed_matrix("plan");
            actual = sort(plan.scenarios.path_id + "|" + ...
                compose('%.2f', plan.scenarios.speed_mps));
            paths = ["straight_L60"; "turn_left_R52"; ...
                "turn_right_R52"; "compound_omega_L60_S3_R52"];
            speeds = compose('%.2f', [0.8; 1.25; 2.0]);
            expected = sort(repelem(paths, 3) + "|" + repmat(speeds, 4, 1));

            testCase.verifyEqual(height(plan.scenarios), 12);
            testCase.verifyEqual(actual, expected);
            testCase.verifyEqual(numel(unique(plan.scenarios.scenario_id)), 12);
            testCase.verifyTrue(all(plan.scenarios.path_validation_pass));
        end

        function compoundPathFreezesThreeMetreRowsAndOmegaTurns(testCase)
            plan = run_mhe_anmpc_path_speed_matrix("plan");
            omega = plan.scenarios( ...
                plan.scenarios.path_id == "compound_omega_L60_S3_R52", :);

            testCase.verifyEqual(unique(omega.path_total_length_m), ...
                256.809336357563, AbsTol=1e-9);
            testCase.verifyEqual(unique(omega.path_segment_count), 17);
        end

        function planDeclaresPlantT0CopyThenMheOnlyUpdates(testCase)
            plan = run_mhe_anmpc_path_speed_matrix("plan");

            testCase.verifyEqual(plan.initial_parameter_policy, ...
                "COPY_PLANT_T0_THEN_MHE_UPDATE");
            testCase.verifyEqual(plan.controller_runtime_dependency, ...
                "INDEPENDENT_ANMPC_STACK");
            testCase.verifyFalse(plan.fixed_mpc_core_shared);
            testCase.verifyTrue( ...
                plan.mpc_numerical_structure_equal_to_fixed);
            testCase.verifyFalse( ...
                plan.runtime_plant_parameter_reads_allowed);
            testCase.verifyFalse(plan.runtime_truth_reads_allowed);
            testCase.verifyTrue(plan.runtime_parameter_updates_allowed);
            testCase.verifyEqual(plan.runtime_parameter_update_source, ...
                "MHE_OUTPUT_ONLY");
        end

        function planFreezesApprovedScenarioAttributes(testCase)
            plan = run_mhe_anmpc_path_speed_matrix("plan");
            scenarios = plan.scenarios;

            testCase.verifyEqual(unique(scenarios.load_id), "empty");
            testCase.verifyEqual(unique(scenarios.sensor_profile_id), ...
                "SENS-IDEAL-SYNC");
            testCase.verifyEqual(unique(scenarios.mhe_mode), "M4");
            testCase.verifyEqual(unique(scenarios.random_seed), ...
                2026082501, AbsTol=0);
            testCase.verifyEqual(unique(scenarios.rho_calpha), 1.10, ...
                AbsTol=0);
            testCase.verifyEqual(unique(scenarios.initial_ey_m), 0.4, ...
                AbsTol=0);
            testCase.verifyEqual(unique(scenarios.initial_epsi_rad), 0.0, ...
                AbsTol=0);
            testCase.verifyFalse(any(scenarios.conclusion_allowed));
        end

        function durationUsesTraversalTimePlusThirtySeconds(testCase)
            plan = run_mhe_anmpc_path_speed_matrix("plan");
            expected = plan.scenarios.path_total_length_m ./ ...
                plan.scenarios.speed_mps + 30.0;

            testCase.verifyEqual(plan.scenarios.requested_duration_s, ...
                expected, AbsTol=1e-12);
        end

        function invalidActionFailsClosed(testCase)
            testCase.verifyError( ...
                @() run_mhe_anmpc_path_speed_matrix("invalid"), ...
                'PFCS:MheAnmpcMatrix:Action');
        end
    end
end
