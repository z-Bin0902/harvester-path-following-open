classdef rlTd3TrainingTest < matlab.unittest.TestCase
    %RLTD3TRAININGTEST Public-contract tests for independent TD3 training.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function trainingConfigurationCoversCurrentMatrix(testCase)
            cfg = rl_td3_training_config();
            ccfg = controller_config();

            testCase.verifyEqual(cfg.observation_dimension, 7);
            testCase.verifyEqual(cfg.observation_names, ...
                ["e_y"; "e_psi"; "v_x"; "v_y"; "yaw_rate"; ...
                "delta_cal"; "kappa_ref"]);
            testCase.verifyEqual(cfg.action_rate_limit_rad_s, ...
                ccfg.rateMax, AbsTol=1e-15);
            testCase.verifyEqual(height(cfg.scenarios), 12);
            testCase.verifyEqual(sort(unique( ...
                cfg.scenarios.path_library_name)), ...
                ["compound_omega"; "straight"; "turn_left"; "turn_right"]);
            testCase.verifyEqual(sort(unique(cfg.scenarios.speed_mps)), ...
                [0.8; 1.25; 2.0], AbsTol=1e-15);
            testCase.verifyFalse(cfg.conclusion_allowed);
        end

        function planReportsBoundedIndependentController(testCase)
            plan = run_rl_td3_training("plan");

            testCase.verifyEqual(plan.controller_classification, "RL-TD3");
            testCase.verifyEqual(plan.environment, ...
                "FAST_REAR_STEER_PATH_ERROR_MODEL");
            testCase.verifyEqual(plan.observation_dimension, 7);
            testCase.verifyEqual(plan.scenario_count, 12);
            testCase.verifyEqual(strlength(plan.training_config_sha256), 64);
            testCase.verifyEqual(plan.training_config_sha256, ...
                lower(plan.training_config_sha256));
            testCase.verifyTrue(all(ismember( ...
                char(plan.training_config_sha256), '0123456789abcdef')));
            testCase.verifyFalse(plan.truth_available_to_agent);
            testCase.verifyFalse(plan.conclusion_allowed);
        end

        function fastEnvironmentResetStepUsesHardRateLimit(testCase)
            cfg = rl_td3_training_config();
            env = rl_td3_fast_training_env(cfg);

            initialObservation = reset(env);
            [nextObservation, reward, isDone, info] = ...
                step(env, cfg.action_upper_rad);

            testCase.verifySize(initialObservation, [7, 1]);
            testCase.verifySize(nextObservation, [7, 1]);
            testCase.verifyTrue(all(isfinite(initialObservation)));
            testCase.verifyTrue(all(isfinite(nextObservation)));
            testCase.verifyTrue(isfinite(reward));
            testCase.verifyFalse(isDone);
            testCase.verifyEqual(info.scenario_id, ...
                cfg.scenarios.scenario_id(1));
            testCase.verifyEqual(info.applied_action_rad, ...
                cfg.action_rate_limit_rad_s * cfg.Ts, AbsTol=1e-12);
            testCase.verifyTrue(info.action_was_limited);
        end

        function fastEnvironmentRejectsInvalidAction(testCase)
            cfg = rl_td3_training_config();
            env = rl_td3_fast_training_env(cfg);
            reset(env);

            testCase.verifyError(@() step(env, NaN), ...
                'PFCS:RLTD3FastEnv:Action');
        end
    end
end
