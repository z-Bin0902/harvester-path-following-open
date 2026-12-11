classdef rlTd3PathSpeedMatrixTest < matlab.unittest.TestCase
    %RLTD3PATHSPEEDMATRIXTEST Exploratory independent RL-TD3 matrix plan.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function planDeclaresIndependentExploratoryRlOnly(testCase)
            plan = run_rl_td3_path_speed_matrix("plan");

            testCase.verifyEqual(plan.controller_classification, "RL-TD3");
            testCase.verifyEqual(plan.status, "EXPLORATORY_NOT_OFFICIAL");
            testCase.verifyEqual(plan.dataset_role, "DIAGNOSTIC_ONLY");
            testCase.verifyFalse(plan.conclusion_allowed);
            testCase.verifyFalse(plan.formal_matrix_run);
            testCase.verifyFalse(plan.controller_comparison);
            testCase.verifyTrue(plan.failure_retention);
            testCase.verifyEqual(plan.controller_runtime_dependency, ...
                "INDEPENDENT_RL_TD3_STACK");
        end

        function planContainsTwelveUniquePathSpeedCases(testCase)
            plan = run_rl_td3_path_speed_matrix("plan");
            actual = sort(plan.scenarios.path_id + "|" + ...
                compose('%.2f', plan.scenarios.speed_mps));
            paths = ["straight_L60"; "turn_left_R52"; ...
                "turn_right_R52"; "compound_omega_L60_S3_R52"];
            speeds = compose('%.2f', [0.8; 1.25; 2.0]);
            expected = sort(repelem(paths, 3) + "|" + ...
                repmat(speeds, 4, 1));

            testCase.verifyEqual(height(plan.scenarios), 12);
            testCase.verifyEqual(actual, expected);
            testCase.verifyEqual(numel(unique(plan.scenarios.scenario_id)), 12);
            testCase.verifyTrue(all(plan.scenarios.path_validation_pass));
        end

        function compoundPathFreezesThreeMetreRowsAndOmegaTurns(testCase)
            plan = run_rl_td3_path_speed_matrix("plan");
            omega = plan.scenarios( ...
                plan.scenarios.path_id == "compound_omega_L60_S3_R52", :);

            testCase.verifyEqual(unique(omega.path_total_length_m), ...
                256.809336357563, AbsTol=1e-9);
            testCase.verifyEqual(unique(omega.path_segment_count), 17);
        end

        function planFreezesCommonPlantSensorAndInitialConditions(testCase)
            plan = run_rl_td3_path_speed_matrix("plan");
            scenarios = plan.scenarios;

            testCase.verifyEqual(unique(scenarios.load_id), "empty");
            testCase.verifyEqual(unique(scenarios.sensor_profile_id), ...
                "SENS-IDEAL-SYNC");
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
            plan = run_rl_td3_path_speed_matrix("plan");
            expected = plan.scenarios.path_total_length_m ./ ...
                plan.scenarios.speed_mps + 30.0;

            testCase.verifyEqual(plan.scenarios.requested_duration_s, ...
                expected, AbsTol=1e-12);
        end

        function wallClockLimitsUseSealedFixedRuntimeReference(testCase)
            plan = run_rl_td3_path_speed_matrix("plan");

            testCase.verifyGreaterThanOrEqual( ...
                plan.scenarios.wall_clock_limit_s, 300);
            testCase.verifyEqual(plan.wall_clock_limit_rule, ...
                "MAX_300_SECONDS_OR_2P5_TIMES_FIXED_MPC_WALL_CLOCK");
            testCase.verifyEqual(strlength( ...
                plan.wall_clock_reference_content_tree_sha256), 64);
        end

        function planMatchesFixedMatrixEnvironmentDeclaration(testCase)
            rlPlan = run_rl_td3_path_speed_matrix("plan");
            fixedPlan = run_fixed_mpc_path_speed_matrix("plan");
            names = {'path_id','path_library_name','path_total_length_m', ...
                'path_segment_count','path_validation_pass','speed_mps', ...
                'load_id','sensor_profile_id','random_seed','rho_calpha', ...
                'initial_ey_m','initial_epsi_rad','requested_duration_s', ...
                'status','dataset_role','conclusion_allowed'};

            testCase.verifyEqual(rlPlan.scenarios(:, names), ...
                fixedPlan.scenarios(:, names));
        end

        function planRequiresFrozenSealedPolicyWithoutOnlineUpdates(testCase)
            plan = run_rl_td3_path_speed_matrix("plan");

            testCase.verifyEqual(plan.policy_source_rule, ...
                "LATEST_SEALED_MATCH_MATRIX_ELIGIBLE_" + ...
                "RESULTS_RL_TD3_TRAINING");
            testCase.verifyFalse(plan.policy_updates_during_evaluation_allowed);
            testCase.verifyEqual(plan.policy_inference_timing_semantics, ...
                "RL_POLICY_INFERENCE_SECONDS_DIAGNOSTIC_FIELD_8");
            testCase.verifyEqual(plan.policy_action_rate_limit_rad_s, ...
                deg2rad(16.0), AbsTol=1e-12);
            testCase.verifyFalse(plan.runtime_plant_parameter_reads_allowed);
            testCase.verifyFalse(plan.runtime_truth_reads_allowed);
        end

        function invalidActionFailsClosed(testCase)
            testCase.verifyError( ...
                @() run_rl_td3_path_speed_matrix("invalid"), ...
                'PFCS:RLTD3Matrix:Action');
        end

        function runnerStopsOnlyAfterLoggedFailureEvents(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            source = fileread(fullfile(root, 'src', ...
                'rl_td3_scenario_runner.m'));

            testCase.verifyTrue(contains(source, ...
                'STOP_AFTER_PLANT_CONTROLLER_OR_REFERENCE_FAILURE'));
            testCase.verifyTrue(contains(source, ...
                "[model '/Stop On Failure']"));
            testCase.verifyTrue(contains(source, ...
                "'Failure Truth Demux/31'"));
            testCase.verifyTrue(contains(source, ...
                "'Failure Controller Demux/5'"));
            testCase.verifyTrue(contains(source, ...
                "'Failure Controller Demux/10'"));
            testCase.verifyTrue(contains(source, ...
                "'Failure Controller Demux/11'"));
            testCase.verifyFalse(contains(source, ...
                "'Path End/1', 'Stop On Failure/1'"));
        end
    end
end
