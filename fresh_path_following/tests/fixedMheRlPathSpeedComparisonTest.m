classdef fixedMheRlPathSpeedComparisonTest < matlab.unittest.TestCase
    %FIXEDMHERLPATHSPEEDCOMPARISONTEST Plan-only three-source contract tests.

    properties (SetAccess = private)
        Plan
    end

    methods (TestClassSetup)
        function loadPlan(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
            testCase.Plan = compare_fixed_mhe_rl_path_speed_matrix("plan");
        end
    end

    methods (Test)
        function planIsReadOnlyExploratoryAndSourceIndependent(testCase)
            plan = testCase.Plan;

            testCase.verifyFalse(plan.sources_resolved);
            testCase.verifyTrue(plan.analysis_only);
            testCase.verifyTrue(plan.source_trees_read_only);
            testCase.verifyTrue(plan.control_implementations_independent);
            testCase.verifyFalse(plan.simulations_rerun);
            testCase.verifyEqual(plan.status, "EXPLORATORY_NOT_OFFICIAL");
            testCase.verifyEqual(plan.dataset_role, "DIAGNOSTIC_ONLY");
            testCase.verifyFalse(plan.conclusion_allowed);
            testCase.verifyEqual(plan.fixed_source_directory, "");
            testCase.verifyEqual(plan.mhe_source_directory, "");
            testCase.verifyEqual(plan.rl_source_directory, "");
        end

        function planDeclaresExactlyTwentyRequiredFigures(testCase)
            figures = testCase.Plan.figure_plan;

            testCase.verifyEqual(height(figures), 20);
            testCase.verifyEqual(numel(unique(figures.figure_id)), 20);
            testCase.verifyEqual(numel(unique(figures.filename)), 20);
            testCase.verifyEqual(sum(figures.figure_type == ...
                "THREE_CONTROLLER_SCENARIO"), 12);
            testCase.verifyEqual(sum(figures.figure_type == ...
                "THREE_CONTROLLER_PATH_SPEED"), 4);
            testCase.verifyEqual(sum(figures.figure_type == ...
                "THREE_CONTROLLER_OVERVIEW"), 4);
            testCase.verifyTrue(all(figures.minimum_width_px >= 1000));
            testCase.verifyTrue(all(figures.minimum_height_px >= 700));
            testCase.verifyTrue(all(figures.status == ...
                "EXPLORATORY_NOT_OFFICIAL"));
            testCase.verifyFalse(any(figures.conclusion_allowed));
        end

        function planDeclaresThreeSealedMatchedReadOnlySources(testCase)
            gates = testCase.Plan.source_gates;

            testCase.verifyEqual(gates.sourceId, ...
                ["Fixed-MPC"; "MHE-ANMPC"; "RL-TD3"]);
            testCase.verifyEqual(gates.expectedClassification, ...
                ["fixed-MPC"; "MHE-ANMPC"; "RL-TD3"]);
            testCase.verifyTrue(all(gates.requiredState == "SEALED"));
            testCase.verifyTrue(all(gates.requiredIntegrity == "MATCH"));
            testCase.verifyTrue(all(gates.manifestVerifiedRequired));
            testCase.verifyTrue(all(gates.readOnly));
        end

        function pairingAndRuntimeSemanticsAreStrictAndSeparate(testCase)
            pairing = testCase.Plan.pairing_gates;
            independence = testCase.Plan.independence_gates;
            runtime = testCase.Plan.runtime_semantics;
            expectedFields = ["path_id"; "path_library_name"; ...
                "path_total_length_m"; "path_segment_count"; ...
                "speed_mps"; "requested_duration_s"; "rho_calpha"; ...
                "initial_ey_m"; "initial_epsi_rad"; "load_id"; ...
                "sensor_profile_id"; "random_seed"];

            testCase.verifyEqual(pairing.field, expectedFields);
            testCase.verifyTrue(all(pairing.rule == ...
                "EXACT_EQUAL_ACROSS_THREE_SOURCES"));
            testCase.verifyTrue(all(independence.required));
            testCase.verifyTrue(any(independence.gate == ...
                "FIXED_MHE_T0_SNAPSHOT_HASH_EQUAL"));
            testCase.verifyTrue(any(independence.gate == ...
                "RL_SINGLE_SEALED_POLICY_HASH_FOR_ALL_SCENARIOS"));
            testCase.verifyTrue(any(independence.gate == ...
                "SOURCE_RESULT_TREES_READ_ONLY"));
            testCase.verifyEqual(runtime.displayLabel, ...
                ["Fixed MPC core"; "MHE ANMPC MPC core"; ...
                "MHE solve"; "RL policy inference"]);
            testCase.verifyTrue(all(runtime.unavailablePolicy == ...
                "NaN_NOT_ZERO"));
        end
    end
end
