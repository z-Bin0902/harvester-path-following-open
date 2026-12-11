classdef runMheModuleAcceptanceContractTest < matlab.unittest.TestCase
    %RUNMHEMODULEACCEPTANCECONTRACTTEST Static public contract checks.

    methods (Test)
        function predeclaresOpenFailureAndRescopeLifecycle(testCase)
            text = acceptanceSource();

            testCase.verifySubstring(text, ...
                'thresholds.failure_lifecycle = "OPEN"');
            testCase.verifySubstring(text, ...
                'thresholds.rescope_lifecycle = "OPEN"');
            testCase.verifySubstring(text, ...
                'acceptanceStatus = "RESCOPE_REALTIME_BUDGET"');
            testCase.verifySubstring(text, ...
                'acceptanceStatus = "RESCOPE_MODEL_AND_REALTIME"');
            testCase.verifySubstring(text, ...
                'checks.category == "MODEL_VALIDITY"');
            testCase.verifySubstring(text, ...
                'pfcs_result_lifecycle("release"');
        end

        function neverAllowsScientificConclusion(testCase)
            text = acceptanceSource();

            testCase.verifySubstring(text, 'report.conclusion_allowed = false');
            testCase.verifySubstring(text, ...
                'meta.formal_experiment_authorized = false');
            testCase.verifySubstring(text, ...
                'meta.anmpc_implemented_by_this_run = false');
        end

        function declaresMheCoreAndShadowIsolationChecks(testCase)
            text = acceptanceSource();

            testCase.verifySubstring(text, 'mhe_offline_replay(');
            testCase.verifySubstring(text, 'mhe_shadow_isolation_audit(');
            testCase.verifySubstring(text, ...
                'fixed.command_bit_identical');
            testCase.verifySubstring(text, ...
                'thresholds.deadline_ms = 80.0');
        end

        function scopeExcludesUnknownPlantFormalMatrixAndAnmpc(testCase)
            text = acceptanceSource();

            testCase.verifySubstring(text, '"FORMAL_EXPERIMENT_MATRIX"');
            testCase.verifySubstring(text, '"PLANT_UNKNOWN"');
            testCase.verifySubstring(text, '"ANMPC"');
            testCase.verifySubstring(text, 'plan.plant = "PLANT_KNOWN"');
        end
    end
end

function text = acceptanceSource()
root = fileparts(fileparts(mfilename('fullpath')));
path = fullfile(root, 'run_mhe_module_acceptance.m');
text = string(fileread(path));
end
