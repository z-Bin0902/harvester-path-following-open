classdef mheAnmpcPathSpeedMatrixPlotTest < matlab.unittest.TestCase
    %MHEANMPCPATHSPEEDMATRIXPLOTTEST Read-only plot declaration tests.

    properties (SetAccess = private)
        Plan
    end

    methods (TestClassSetup)
        function loadPlan(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
            testCase.Plan = ...
                plot_mhe_anmpc_path_speed_matrix("", "plan");
        end
    end

    methods (Test)
        function planUsesSealedSourceWithoutSimulation(testCase)
            plan = testCase.Plan;

            testCase.verifyEqual(plan.source_lifecycle.state, "SEALED");
            testCase.verifyEqual(plan.source_lifecycle.integrity_status, ...
                "MATCH");
            testCase.verifyFalse(plan.source_simulations_rerun);
            testCase.verifyEqual(plan.status, ...
                "EXPLORATORY_NOT_OFFICIAL");
            testCase.verifyFalse(plan.conclusion_allowed);
        end

        function planDeclaresTwentyUniqueFigures(testCase)
            figures = testCase.Plan.figure_plan;

            testCase.verifyEqual(height(figures), 20);
            testCase.verifyEqual(numel(unique(figures.figure_id)), 20);
            testCase.verifyEqual(numel(unique(figures.filename)), 20);
            testCase.verifyFalse(any(figures.conclusion_allowed));
        end

        function planContainsEveryApprovedFigureClass(testCase)
            figures = testCase.Plan.figure_plan;

            testCase.verifyEqual(sum(figures.figure_type == ...
                "SCENARIO_DASHBOARD"), 12);
            testCase.verifyEqual(sum(figures.figure_type == ...
                "PATH_SPEED_COMPARISON"), 4);
            testCase.verifyEqual(sum(figures.figure_type == ...
                "MATRIX_SUMMARY"), 3);
            testCase.verifyEqual(sum(figures.figure_type == ...
                "OUTCOME_CONSTRAINT_DIAGNOSTIC"), 1);
        end

        function sourceSummaryRetainsFullGridAndInitialization(testCase)
            summary = testCase.Plan.source_summary;
            keys = summary.path_id + "|" + compose('%.2f', ...
                summary.speed_mps);

            testCase.verifyEqual(height(summary), 12);
            testCase.verifyEqual(numel(unique(keys)), 12);
            testCase.verifyTrue(all(summary.anmpc_initial_matches_plant_t0));
            testCase.verifyTrue(all(strlength(summary. ...
                anmpc_initial_parameter_snapshot_sha256) == 64));
            testCase.verifyFalse(any(summary. ...
                anmpc_runtime_plant_parameter_reads_allowed));
            testCase.verifyFalse(any(summary. ...
                anmpc_runtime_truth_reads_allowed));
            testCase.verifyTrue(all(summary. ...
                anmpc_runtime_parameter_updates_allowed));
            testCase.verifyEqual(unique(summary. ...
                anmpc_runtime_parameter_update_source), "MHE_OUTPUT_ONLY");
        end

        function invalidActionFailsClosed(testCase)
            testCase.verifyError( ...
                @() plot_mhe_anmpc_path_speed_matrix("", "invalid"), ...
                'PFCS:MheAnmpcPlots:Action');
        end
    end
end
