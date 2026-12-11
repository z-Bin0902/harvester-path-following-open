classdef fixedMheRlJournalTrackingTest < matlab.unittest.TestCase
    %FIXEDMHERLJOURNALTRACKINGTEST Journal tracking figure contract tests.

    properties (SetAccess = private)
        Plan
        OutputRoot
        OutputDirectory
        Lifecycle
        FigureManifest
        AxisManifest
        CurveManifest
        PairingChecks
        SourceIdentity
        JournalChecks
    end

    methods (TestClassSetup)
        function loadPlanAndArtifact(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
            testCase.Plan = plot_fixed_mhe_rl_journal_tracking("plan");
            testCase.OutputRoot = fullfile(root, 'results', ...
                'fixed_vs_mhe_vs_rl_journal_tracking');
            testCase.OutputDirectory = ...
                fixedMheRlJournalTrackingTest.latestArtifact( ...
                testCase.OutputRoot);
            testCase.Lifecycle = pfcs_result_lifecycle("inspect", ...
                testCase.OutputRoot, testCase.OutputDirectory);
            testCase.FigureManifest = readtable(fullfile( ...
                testCase.OutputDirectory, 'figure_manifest.csv'), ...
                'TextType', 'string');
            testCase.AxisManifest = readtable(fullfile( ...
                testCase.OutputDirectory, 'axis_manifest.csv'), ...
                'TextType', 'string');
            testCase.CurveManifest = readtable(fullfile( ...
                testCase.OutputDirectory, 'curve_manifest.csv'), ...
                'TextType', 'string');
            testCase.PairingChecks = readtable(fullfile( ...
                testCase.OutputDirectory, 'strict_pairing_checks.csv'), ...
                'TextType', 'string');
            testCase.SourceIdentity = readtable(fullfile( ...
                testCase.OutputDirectory, ...
                'source_identity_and_integrity.csv'), ...
                'Delimiter', ',', 'ReadVariableNames', true, ...
                'TextType', 'string', 'VariableNamingRule', 'preserve');
            testCase.JournalChecks = readtable(fullfile( ...
                testCase.OutputDirectory, ...
                'journal_tracking_checks.csv'), 'TextType', 'string');
        end
    end

    methods (Test)
        function planIsReadOnlyTrackingOnlyJournalPackage(testCase)
            plan = testCase.Plan;
            figures = plan.figure_plan;

            testCase.verifyTrue(plan.analysis_only);
            testCase.verifyTrue(plan.tracking_only);
            testCase.verifyTrue(plan.source_trees_read_only);
            testCase.verifyFalse(plan.simulations_rerun);
            testCase.verifyFalse(plan.controller_or_training_code_invoked);
            testCase.verifyEqual(plan.status, "EXPLORATORY_NOT_OFFICIAL");
            testCase.verifyEqual(plan.dataset_role, "DIAGNOSTIC_ONLY");
            testCase.verifyFalse(plan.conclusion_allowed);
            testCase.verifyEqual(height(figures), 8);
            testCase.verifyEqual(sum(figures.figureType == ...
                "PATH_TRACKING"), 4);
            testCase.verifyEqual(sum(figures.figureType == ...
                "TRACKING_RESPONSE"), 4);
        end

        function sourcesAreSealedStrictlyPairedAndReadOnly(testCase)
            gates = testCase.Plan.source_gates;
            pairing = testCase.PairingChecks;

            testCase.verifyEqual(gates.sourceId, ...
                ["Fixed-MPC"; "MHE-ANMPC"; "RL-TD3"]);
            testCase.verifyTrue(all(gates.requiredState == "SEALED"));
            testCase.verifyTrue(all(gates.requiredIntegrity == "MATCH"));
            testCase.verifyTrue(all(gates.manifestVerifiedRequired));
            testCase.verifyTrue(all(gates.readOnly));
            testCase.verifyEqual(height(pairing), 12);
            testCase.verifyEqual(numel(unique(pairing.scenario_key)), 12);
            testCase.verifyTrue(all(pairing.passed));
        end

        function artifactContainsEightPngAndEightVectorPdf(testCase)
            figures = testCase.FigureManifest;
            pngFiles = fullfile(testCase.OutputDirectory, 'figures', ...
                figures.pngFilename);
            pdfFiles = fullfile(testCase.OutputDirectory, 'figures', ...
                figures.pdfFilename);

            testCase.verifyEqual(testCase.Lifecycle.state, "SEALED");
            testCase.verifyEqual(testCase.Lifecycle.integrity_status, ...
                "MATCH");
            testCase.verifyTrue(testCase.Lifecycle.manifest_verified);
            testCase.verifyEqual(height(figures), 8);
            testCase.verifyEqual(numel(unique(figures.figureId)), 8);
            testCase.verifyTrue(all(figures.png_generated));
            testCase.verifyTrue(all(figures.pdf_generated));
            testCase.verifyTrue(all(figures.pdf_header_valid));
            testCase.verifyTrue(all(figures.pdf_content_type == "vector"));
            testCase.verifyTrue(all(figures.png_bytes > 0));
            testCase.verifyTrue(all(figures.pdf_bytes > 0));
            testCase.verifyTrue(all(isfile(pngFiles)));
            testCase.verifyTrue(all(isfile(pdfFiles)));
        end

        function figuresMeetJournalGeometryAndExportContract(testCase)
            figures = testCase.FigureManifest;

            testCase.verifyEqual(figures.widthMm, 180*ones(8, 1));
            testCase.verifyEqual(figures.exportResolutionDpi, ...
                600*ones(8, 1));
            testCase.verifyGreaterThanOrEqual(figures.png_width_px, ...
                4200*ones(8, 1));
            testCase.verifyEqual(figures.png_x_resolution_dpi, ...
                600*ones(8, 1), AbsTol=2);
            testCase.verifyEqual(figures.png_y_resolution_dpi, ...
                600*ones(8, 1), AbsTol=2);
            testCase.verifyTrue(all(figures.fontName == ...
                "Times New Roman"));
            testCase.verifyEqual(testCase.Plan.axes_font_size_pt, 8);
            testCase.verifyEqual(testCase.Plan.label_font_size_pt, 8);
            testCase.verifyEqual(testCase.Plan.legend_font_size_pt, 8);
            testCase.verifyGreaterThanOrEqual( ...
                testCase.Plan.controller_line_width_pt, 1.2);
            testCase.verifyLessThanOrEqual( ...
                testCase.Plan.controller_line_width_pt, 1.5);
        end

        function axisLabelsAreEnglishAndSignalsAreTrackingOnly(testCase)
            axesManifest = testCase.AxisManifest;
            allowed = [ ...
                "REFERENCE_PATH_AND_TRUTH_CONTROL_POINT_TRAJECTORY"; ...
                "PREDECLARED_MAX_ABS_EY_LOCATION_ENLARGEMENT"; ...
                "TRUTH_EY"; "TRUTH_EPSI"; "REAR_STEERING_COMMAND"];
            combined = lower(strjoin(axesManifest.x_label + " " + ...
                axesManifest.y_label + " " + ...
                axesManifest.title_text, " "));
            forbidden = ["runtime", "wall clock", "solver", ...
                "reward", "training", "lifecycle"];

            testCase.verifyEqual(height(axesManifest), 60);
            testCase.verifyTrue(all(axesManifest.english_labels));
            testCase.verifyTrue(all(axesManifest.tracking_only));
            testCase.verifyTrue(all(ismember( ...
                axesManifest.signal_semantics, allowed)));
            testCase.verifyFalse(any(contains(combined, forbidden)));
        end

        function curveRolesAreConsistentAndPrintDistinguishable(testCase)
            styles = testCase.Plan.style_plan;

            testCase.verifyEqual(styles.role, ...
                ["Reference"; "Fixed-MPC"; "MHE-ANMPC"; "RL-TD3"]);
            testCase.verifyEqual(numel(unique(styles.hexColor)), 4);
            testCase.verifyEqual(numel(unique(styles.lineStyle)), 4);
            testCase.verifyGreaterThanOrEqual(styles.lineWidthPt, ...
                1.2*ones(4, 1));
            testCase.verifyLessThanOrEqual(styles.lineWidthPt, ...
                1.5*ones(4, 1));
        end

        function failedControllerCurvesStopAtRecordedEndpoint(testCase)
            curves = testCase.CurveManifest;
            failed = curves(curves.failed ~= 0, :);
            response = curves.signal_id ~= "TRAJECTORY";
            trajectory = curves.signal_id == "TRAJECTORY";

            testCase.verifyNotEmpty(failed);
            testCase.verifyTrue(all(failed.terminal_marker_drawn));
            testCase.verifyTrue(all(failed.endpoint_retained));
            testCase.verifyEqual(failed.plot_last_time_s, ...
                failed.source_last_time_s, AbsTol=1e-12);
            testCase.verifyEqual(curves.plotted_sample_count(response), ...
                curves.source_sample_count(response));
            testCase.verifyLessThanOrEqual( ...
                curves.plotted_sample_count(trajectory), ...
                curves.source_sample_count(trajectory));
            testCase.verifyEqual(curves.extension_samples, ...
                zeros(height(curves), 1));
            testCase.verifyEqual(curves.zero_padding_samples, ...
                zeros(height(curves), 1));
        end

        function sourceHashesAreUnchangedBeforeAndAfterRendering(testCase)
            source = testCase.SourceIdentity;

            testCase.verifyEqual(height(source), 3);
            testCase.verifyTrue(all(source.beforeState == "SEALED"));
            testCase.verifyTrue(all(source.beforeIntegrity == "MATCH"));
            testCase.verifyTrue(all(source.afterState == "SEALED"));
            testCase.verifyTrue(all(source.afterIntegrity == "MATCH"));
            testCase.verifyTrue(all(source.contentTreeUnchanged));
            testCase.verifyEqual(source.beforeContentTreeSha256, ...
                source.afterContentTreeSha256);
            testCase.verifyTrue(all(strlength( ...
                source.beforeContentTreeSha256) == 64));
            testCase.verifyTrue(all(source.readOnly));
        end

        function artifactChecksAllPass(testCase)
            checks = testCase.JournalChecks;

            testCase.verifyEqual(height(checks), 12);
            testCase.verifyTrue(all(checks.passed));
        end
    end

    methods (Static, Access = private)
        function directory = latestArtifact(root)
            entries = dir(fullfile(root, 'run_*'));
            entries = entries([entries.isdir]);
            [~, order] = sort([entries.datenum], 'descend');
            directory = "";
            for entryIndex = order
                candidate = fullfile(entries(entryIndex).folder, ...
                    entries(entryIndex).name);
                try
                    info = pfcs_result_lifecycle("inspect", root, candidate);
                    complete = string(info.state) == "SEALED" && ...
                        string(info.integrity_status) == "MATCH" && ...
                        logical(info.manifest_verified) && ...
                        isfile(fullfile(candidate, 'figure_manifest.csv'));
                    if complete
                        directory = string(candidate);
                        break;
                    end
                catch
                end
            end
            if strlength(directory) == 0
                error('PFCS:JournalTrackingTest:MissingArtifact', ...
                    'No sealed journal tracking artifact is available.');
            end
            directory = char(directory);
        end
    end
end
