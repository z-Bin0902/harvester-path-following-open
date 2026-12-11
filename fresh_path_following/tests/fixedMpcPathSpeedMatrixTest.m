classdef fixedMpcPathSpeedMatrixTest < matlab.unittest.TestCase
    %FIXEDMPCPATHSPEEDMATRIXTEST Exploratory fixed-MPC matrix contract.

    properties (SetAccess = private)
        ResultPlan
    end

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
            testCase.ResultPlan = ...
                plot_fixed_mpc_path_speed_matrix("", "plan");
        end
    end

    methods (Test)
        function planDeclaresExploratoryFixedMpcOnly(testCase)
            plan = run_fixed_mpc_path_speed_matrix("plan");

            testCase.verifyEqual(plan.controller_classification, ...
                "fixed-MPC");
            testCase.verifyEqual(plan.status, ...
                "EXPLORATORY_NOT_OFFICIAL");
            testCase.verifyEqual(plan.dataset_role, "DIAGNOSTIC_ONLY");
            testCase.verifyFalse(plan.conclusion_allowed);
            testCase.verifyFalse(plan.formal_matrix_run);
            testCase.verifyFalse(plan.controller_comparison);
            testCase.verifyTrue(plan.failure_retention);
        end

        function planContainsTwelveUniquePathSpeedCases(testCase)
            plan = run_fixed_mpc_path_speed_matrix("plan");
            actual = sort(plan.scenarios.path_id + "|" + ...
                compose('%.2f', plan.scenarios.speed_mps));
            paths = ["straight_L60"; "turn_left_R52"; ...
                "turn_right_R52"; "compound_omega_L60_S3_R52"];
            speeds = compose('%.2f', [0.8; 1.25; 2.0]);
            expected = sort(repelem(paths, 3) + "|" + ...
                repmat(speeds, 4, 1));

            testCase.verifyEqual(height(plan.scenarios), 12);
            testCase.verifyEqual(actual, expected);
            testCase.verifyEqual( ...
                numel(unique(plan.scenarios.scenario_id)), 12);
            testCase.verifyTrue(all(plan.scenarios.path_validation_pass));
        end

        function compoundPathFreezesThreeMetreRowsAndOmegaTurns(testCase)
            plan = run_fixed_mpc_path_speed_matrix("plan");
            omega = plan.scenarios( ...
                plan.scenarios.path_id == "compound_omega_L60_S3_R52", :);

            testCase.verifyEqual(unique(omega.path_total_length_m), ...
                256.809336357563, AbsTol=1e-9);
            testCase.verifyEqual(unique(omega.path_segment_count), 17);
        end

        function planFreezesApprovedScenarioAttributes(testCase)
            plan = run_fixed_mpc_path_speed_matrix("plan");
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

        function planDeclaresPlantT0CopyThenFreeze(testCase)
            plan = run_fixed_mpc_path_speed_matrix("plan");

            testCase.verifyEqual(plan.initial_parameter_policy, ...
                "COPY_PLANT_T0_THEN_FREEZE");
            testCase.verifyEqual(plan.controller_runtime_dependency, ...
                "INDEPENDENT_FIXED_MPC_STACK");
            testCase.verifyFalse(plan.mhe_outputs_declared);
            testCase.verifyFalse( ...
                plan.runtime_plant_parameter_reads_allowed);
            testCase.verifyFalse(plan.runtime_truth_reads_allowed);
            testCase.verifyFalse(plan.runtime_parameter_updates_allowed);
        end

        function durationUsesTraversalTimePlusThirtySeconds(testCase)
            plan = run_fixed_mpc_path_speed_matrix("plan");
            expected = plan.scenarios.path_total_length_m ./ ...
                plan.scenarios.speed_mps + 30.0;

            testCase.verifyEqual(plan.scenarios.requested_duration_s, ...
                expected, AbsTol=1e-12);
        end

        function invalidActionFailsClosed(testCase)
            testCase.verifyError( ...
                @() run_fixed_mpc_path_speed_matrix("invalid"), ...
                'PFCS:FixedMpcMatrix:Action');
        end

        function sealedResultHasTwelveCompleteRows(testCase)
            plan = testCase.ResultPlan;
            summary = plan.source_summary;
            checks = readtable(fullfile(plan.source_directory, ...
                'matrix_checks.csv'), 'TextType', 'string');

            testCase.verifyEqual(plan.source_lifecycle.state, "SEALED");
            testCase.verifyEqual(plan.source_lifecycle.integrity_status, ...
                "MATCH");
            testCase.verifyEqual(height(summary), 12);
            testCase.verifyTrue(all(summary.ledger_status == "COMPLETED"));
            outcomes = string(summary.outcome_status);
            failed = outcomes == "FAILURE";
            testCase.verifyEqual(sum(outcomes == "SUCCESS"), 11);
            testCase.verifyEqual(sum(failed), 1);
            testCase.verifyEqual(string(summary.path_id(failed)), ...
                "compound_omega_L60_S3_R52");
            testCase.verifyEqual(summary.speed_mps(failed), 2.0, ...
                'AbsTol', 1e-12);
            testCase.verifyEqual(string(summary.termination_reason(failed)), ...
                "REFERENCE_INVALID");
            testCase.verifyTrue(all(checks.passed));
        end

        function sealedResultContainsEveryScenarioArtifact(testCase)
            plan = testCase.ResultPlan;
            scenarioDir = fullfile(plan.source_directory, 'scenarios', ...
                plan.source_summary.scenario_id);

            testCase.verifyTrue(all(isfile(fullfile(scenarioDir, ...
                'raw_scenario_record.mat'))));
            testCase.verifyTrue(all(isfile(fullfile(scenarioDir, ...
                'controller_timeseries.csv'))));
            testCase.verifyTrue(all(isfile(fullfile(scenarioDir, ...
                'fixed_initial_parameter_snapshot.csv'))));
            testCase.verifyTrue(all(isfile(fullfile(scenarioDir, ...
                'termination.csv'))));
            testCase.verifyTrue(all(isfile(fullfile(scenarioDir, ...
                'scenario_summary.csv'))));
            testCase.verifyTrue(all(isfile(fullfile(scenarioDir, ...
                'README_zh.txt'))));
            testCase.verifyFalse(any(isfile(fullfile(scenarioDir, ...
                'mhe_parameter_estimates.csv'))));
            testCase.verifyFalse(any(isfile(fullfile(scenarioDir, ...
                'mhe_diagnostics.csv'))));
        end

        function sealedResultProvesInitialCopyAndRuntimeFreeze(testCase)
            summary = testCase.ResultPlan.source_summary;

            testCase.verifyTrue(all( ...
                summary.fixed_initial_matches_plant_t0));
            testCase.verifyTrue(all(strlength(summary. ...
                fixed_initial_parameter_snapshot_sha256) == 64));
            testCase.verifyFalse(any(summary. ...
                fixed_runtime_plant_parameter_reads_allowed));
            testCase.verifyFalse(any(summary. ...
                fixed_runtime_truth_reads_allowed));
            testCase.verifyFalse(any(summary. ...
                fixed_runtime_parameter_updates_allowed));
            reused = logical(summary.simulation_reused);
            if any(reused)
                testCase.verifyTrue(all(strlength(string( ...
                    summary.reuse_source_raw_mat(reused))) > 0));
            else
                testCase.verifyEqual(nnz(reused), 0);
            end
        end

        function sealedResultUsesOnlyFixedControllerProvenance(testCase)
            provenance = readtable(fullfile( ...
                testCase.ResultPlan.source_directory, ...
                'code_provenance.csv'), 'TextType', 'string');
            paths = lower(replace(provenance.relative_path, '\\', '/'));

            testCase.verifyFalse(any(contains(paths, 'mhe')));
            testCase.verifyFalse(any(contains(paths, 'anmpc')));
            testCase.verifyTrue(any(paths == ...
                "src/fixed_mpc_scenario_runner.m"));
            testCase.verifyTrue(any(paths == "src/controller_core_step.m"));
        end
    end
end
