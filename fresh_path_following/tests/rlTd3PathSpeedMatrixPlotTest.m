classdef rlTd3PathSpeedMatrixPlotTest < matlab.unittest.TestCase
    %RLTD3PATHSPEEDMATRIXPLOTTEST Plan-only RL-TD3 plot contract tests.

    properties (SetAccess = private)
        Plan
        SourceRoot
        SealedSource
        OpenSource
    end

    methods (TestClassSetup)
        function createLifecycleFixtures(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
            testCase.SourceRoot = fullfile(root, 'results', ...
                'rl_td3_path_speed_matrix');
            if ~isfolder(testCase.SourceRoot)
                mkdir(testCase.SourceRoot);
            end
            token = replace(string(java.util.UUID.randomUUID), '-', '_');
            testCase.SealedSource = fullfile(testCase.SourceRoot, ...
                "test_fixture_sealed_" + token);
            testCase.OpenSource = fullfile(testCase.SourceRoot, ...
                "test_fixture_open_" + token);
            testCase.addTeardown(@() rlTd3PathSpeedMatrixPlotTest. ...
                safeRemove(testCase.SealedSource));
            testCase.addTeardown(@() rlTd3PathSpeedMatrixPlotTest. ...
                safeRemove(testCase.OpenSource));
            summary = rlTd3PathSpeedMatrixPlotTest.syntheticSummary();
            rlTd3PathSpeedMatrixPlotTest.createSealedSource( ...
                testCase.SourceRoot, testCase.SealedSource, summary);
            rlTd3PathSpeedMatrixPlotTest.createOpenSource( ...
                testCase.SourceRoot, testCase.OpenSource);
            testCase.Plan = plot_rl_td3_path_speed_matrix( ...
                testCase.SealedSource, "plan");
        end
    end

    methods (Test)
        function planAcceptsOnlySealedMatchedExploratorySource(testCase)
            plan = testCase.Plan;

            testCase.verifyEqual(plan.source_lifecycle.state, "SEALED");
            testCase.verifyEqual(plan.source_lifecycle.integrity_status, ...
                "MATCH");
            testCase.verifyTrue(plan.source_lifecycle.manifest_verified);
            testCase.verifyEqual(plan.status, "EXPLORATORY_NOT_OFFICIAL");
            testCase.verifyEqual(plan.dataset_role, "DIAGNOSTIC_ONLY");
            testCase.verifyFalse(plan.conclusion_allowed);
            testCase.verifyFalse(plan.source_simulations_rerun);
        end

        function planDeclaresExactlyTwentyUniqueFigures(testCase)
            figures = testCase.Plan.figure_plan;

            testCase.verifyEqual(height(figures), 20);
            testCase.verifyEqual(numel(unique(figures.figure_id)), 20);
            testCase.verifyEqual(numel(unique(figures.filename)), 20);
            testCase.verifyTrue(all(figures.status == ...
                "EXPLORATORY_NOT_OFFICIAL"));
            testCase.verifyTrue(all(figures.dataset_role == ...
                "DIAGNOSTIC_ONLY"));
            testCase.verifyFalse(any(figures.conclusion_allowed));
        end

        function planContainsEveryRequiredFigureClass(testCase)
            figures = testCase.Plan.figure_plan;

            testCase.verifyEqual(sum(figures.figure_type == ...
                "SCENARIO_DASHBOARD"), 12);
            testCase.verifyEqual(sum(figures.figure_type == ...
                "PATH_SPEED_COMPARISON"), 4);
            testCase.verifyEqual(sum(figures.figure_type == ...
                "MATRIX_SUMMARY"), 3);
            testCase.verifyEqual(sum(figures.figure_type == ...
                "TERMINATION_CONSTRAINT_DIAGNOSTIC"), 1);
        end

        function sourceSummaryRetainsFullGridAndPolicySemantics(testCase)
            summary = testCase.Plan.source_summary;
            keys = summary.path_id + "|" + compose('%.2f', ...
                summary.speed_mps);

            testCase.verifyEqual(height(summary), 12);
            testCase.verifyEqual(numel(unique(keys)), 12);
            testCase.verifyTrue(all(summary.policy_source_sealed_match));
            testCase.verifyTrue(all(strlength( ...
                summary.policy_content_tree_sha256) == 64));
            testCase.verifyTrue(all(contains( ...
                summary.policy_inference_timing_semantics, ...
                "RL_POLICY_INFERENCE")));
            testCase.verifyFalse(any( ...
                summary.runtime_plant_parameter_reads_allowed));
            testCase.verifyFalse(any(summary.runtime_truth_reads_allowed));
            testCase.verifyEqual(testCase.Plan.runtime_semantics, ...
                "RL_POLICY_INFERENCE");
        end

        function openSourceFailsClosed(testCase)
            testCase.verifyError(@() plot_rl_td3_path_speed_matrix( ...
                testCase.OpenSource, "plan"), ...
                'PFCS:RLTD3Plots:SourceNotSealed');
        end

        function invalidActionFailsClosed(testCase)
            testCase.verifyError(@() plot_rl_td3_path_speed_matrix( ...
                testCase.SealedSource, "invalid"), ...
                'PFCS:RLTD3Plots:Action');
        end

        function plotDriverIsIndependentAndUsesRlRuntimeLanguage(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            source = fileread(fullfile(root, ...
                'plot_rl_td3_path_speed_matrix.m'));
            forbidden = regexp(lower(source), ...
                'fixed_mpc_|mhe_anmpc_|anmpc_|plot_fixed|plot_mhe', ...
                'once');

            testCase.verifyEmpty(forbidden);
            testCase.verifyTrue(contains(source, 'RL policy inference'));
            testCase.verifyTrue(contains(source, ...
                'policy_inference_timing_available'));
            testCase.verifyTrue(contains(source, 'pfcs_metrics(record.run)'));
            testCase.verifyTrue(contains(source, ...
                'pfcs_result_lifecycle("seal"'));
        end
    end

    methods (Static, Access = private)
        function summary = syntheticSummary()
            matrixPlan = run_rl_td3_path_speed_matrix("plan");
            scenarios = matrixPlan.scenarios;
            n = height(scenarios);
            summary = scenarios(:, {'scenario_order','scenario_id', ...
                'path_id','speed_mps','requested_duration_s','random_seed', ...
                'rho_calpha','initial_ey_m','initial_epsi_rad'});
            summary.status = repmat("EXPLORATORY_NOT_OFFICIAL", n, 1);
            summary.dataset_role = repmat("DIAGNOSTIC_ONLY", n, 1);
            summary.study_purpose = repmat( ...
                "RL_TD3_PATH_SPEED_COVERAGE", n, 1);
            summary.conclusion_allowed = false(n, 1);
            summary.controller_classification = repmat("RL-TD3", n, 1);
            summary.ledger_status = repmat("COMPLETED", n, 1);
            summary.execution_status = repmat("COMPLETED", n, 1);
            summary.termination_reason = repmat("PATH_END_REACHED", n, 1);
            summary.failure_identifier = strings(n, 1);
            summary.failure_note = strings(n, 1);
            summary.truth_isolation_verified = true(n, 1);
            summary.result_saved = true(n, 1);
            summary.raw_mat_relative_path = "scenarios" + filesep + ...
                summary.scenario_id + filesep + "raw_scenario_record.mat";
            summary.outcome_status = repmat("SUCCESS", n, 1);
            summary.path_completion_percent = 100*ones(n, 1);
            summary.truth_ey_rmse_m = 0.1*ones(n, 1);
            summary.truth_ey_peak_abs_m = 0.2*ones(n, 1);
            summary.truth_epsi_rmse_rad = 0.01*ones(n, 1);
            summary.command_peak_abs_rad = deg2rad(5)*ones(n, 1);
            summary.command_rate_peak_abs_rad_s = deg2rad(8)*ones(n, 1);
            summary.policy_training_run = repmat("run_fixture", n, 1);
            hash = string(repmat('a', 1, 64));
            summary.policy_content_tree_sha256 = repmat(hash, n, 1);
            summary.policy_training_config_sha256 = repmat(hash, n, 1);
            summary.policy_source_sealed_match = true(n, 1);
            summary.policy_total_sample_count = 100*ones(n, 1);
            summary.policy_inference_timing_available = true(n, 1);
            summary.policy_inference_timing_semantics = repmat( ...
                "RL_POLICY_INFERENCE_SECONDS_DIAGNOSTIC_FIELD_8", n, 1);
            summary.policy_inference_time_p95_ms = 0.5*ones(n, 1);
            summary.policy_inference_time_max_ms = 0.8*ones(n, 1);
            summary.policy_action_bound_verified = true(n, 1);
            summary.policy_action_rate_bound_verified = true(n, 1);
            summary.policy_max_abs_action_rad = deg2rad(5)*ones(n, 1);
            summary.policy_command_rate_peak_abs_rad_s = ...
                deg2rad(8)*ones(n, 1);
            summary.policy_controller_enabled_fraction = ones(n, 1);
            summary.runtime_plant_parameter_reads_allowed = false(n, 1);
            summary.runtime_truth_reads_allowed = false(n, 1);
            summary.indicative_wall_clock_s = 10*ones(n, 1);
        end

        function createSealedSource(root, directory, summary)
            identity = struct('schema_version', ...
                "PFCS_RL_TD3_PLOT_TEST_SOURCE_V1", ...
                'status', "EXPLORATORY_NOT_OFFICIAL", ...
                'dataset_role', "DIAGNOSTIC_ONLY", ...
                'conclusion_allowed', false);
            [~, lease] = pfcs_result_lifecycle( ...
                "create", root, directory, identity);
            file = fullfile(directory, 'scenario_summary.csv');
            pfcs_result_lifecycle("assert_writable", ...
                root, directory, lease, file);
            writetable(summary, file);
            pfcs_result_lifecycle("seal", root, directory, lease);
        end

        function createOpenSource(root, directory)
            identity = struct('schema_version', ...
                "PFCS_RL_TD3_PLOT_TEST_OPEN_V1", ...
                'status', "EXPLORATORY_NOT_OFFICIAL", ...
                'dataset_role', "DIAGNOSTIC_ONLY", ...
                'conclusion_allowed', false);
            [~, lease] = pfcs_result_lifecycle( ...
                "create", root, directory, identity);
            pfcs_result_lifecycle("release", root, directory, lease);
        end

        function safeRemove(directory)
            if isfolder(directory)
                rmdir(directory, 's');
            end
        end
    end
end
