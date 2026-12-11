classdef fixedMpcPathSpeedMatrixPlotTest < matlab.unittest.TestCase
    %FIXEDMPCPATHSPEEDMATRIXPLOTTEST Sealed fixed-MPC plot declaration.

    properties (SetAccess = private)
        Plan
        PlotDirectory
        PlotLifecycle
        Manifest
        PlotChecks
    end

    methods (TestClassSetup)
        function loadPlan(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
            testCase.Plan = ...
                plot_fixed_mpc_path_speed_matrix("", "plan");
            plotRoot = fullfile(root, 'results', ...
                'fixed_mpc_path_speed_matrix_plots');
            entries = dir(fullfile(plotRoot, 'run_*'));
            entries = entries([entries.isdir]);
            [~, order] = sort([entries.datenum], 'descend');
            testCase.PlotDirectory = string(fullfile( ...
                entries(order(1)).folder, entries(order(1)).name));
            testCase.PlotLifecycle = pfcs_result_lifecycle( ...
                "inspect", plotRoot, testCase.PlotDirectory);
            testCase.Manifest = readtable(fullfile( ...
                testCase.PlotDirectory, 'figure_manifest.csv'), ...
                'TextType', 'string');
            testCase.PlotChecks = readtable(fullfile( ...
                testCase.PlotDirectory, 'plot_checks.csv'), ...
                'TextType', 'string');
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
        end

        function invalidActionFailsClosed(testCase)
            testCase.verifyError( ...
                @() plot_fixed_mpc_path_speed_matrix("", "invalid"), ...
                'PFCS:FixedMpcPlots:Action');
        end

        function plotArtifactIsSealedAndIntegrityMatched(testCase)
            testCase.verifyEqual(testCase.PlotLifecycle.state, "SEALED");
            testCase.verifyEqual( ...
                testCase.PlotLifecycle.integrity_status, "MATCH");
            testCase.verifyTrue( ...
                testCase.PlotLifecycle.manifest_verified);
            testCase.verifyTrue(all(testCase.PlotChecks.passed));
        end

        function plotArtifactContainsTwentyUsableImages(testCase)
            manifest = testCase.Manifest;
            files = fullfile(testCase.PlotDirectory, 'figures', ...
                manifest.filename);

            testCase.verifyEqual(height(manifest), 20);
            testCase.verifyTrue(all(manifest.generated));
            testCase.verifyTrue(all(manifest.bytes > 0));
            testCase.verifyTrue(all(manifest.width_px >= 1000));
            testCase.verifyTrue(all(manifest.height_px >= 700));
            testCase.verifyTrue(all(isfile(files)));
        end
    end
end
