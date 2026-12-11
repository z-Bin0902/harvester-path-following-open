classdef rlTd3StagedTrainingTest < matlab.unittest.TestCase
    %RLTD3STAGEDTRAININGTEST Fixed-teacher and Plant-Known stage contracts.

    properties (SetAccess = private)
        TeacherDataset
    end

    methods (TestClassSetup)
        function addProjectPathsAndLoadTeacher(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
            cfg = rl_td3_staged_training_config();
            testCase.TeacherDataset = ...
                rl_td3_fixed_teacher_dataset(cfg);
        end
    end

    methods (Test)
        function stagedConfigDeclaresBoundedSeparatedPhases(testCase)
            cfg = rl_td3_staged_training_config();

            testCase.verifyEqual(cfg.observation_dimension, 7);
            testCase.verifyEqual(height(cfg.high_fidelity.scenarios), 12);
            testCase.verifyEqual(cfg.high_fidelity.training_episode_count, 12);
            testCase.verifyEqual(cfg.high_fidelity.training_episode_duration_s, 10);
            testCase.verifyGreaterThan( ...
                cfg.high_fidelity.training_wall_clock_limit_s, 0);
            testCase.verifyEqual( ...
                cfg.high_fidelity.validation_episode_duration_s, 15);
            testCase.verifyGreaterThan( ...
                cfg.high_fidelity.online_behavior_cloning_weight, 0);
            testCase.verifyNotEqual(cfg.high_fidelity.training_seed, ...
                cfg.high_fidelity.test_seed);
            testCase.verifyFalse( ...
                cfg.training.reset_experience_buffer_before_training);
            testCase.verifyFalse(cfg.conclusion_allowed);
        end

        function planPinsSealedTeacherAndAllRuns(testCase)
            plan = run_rl_td3_staged_training("plan");

            testCase.verifyEqual(plan.teacher_source_lifecycle_state, "SEALED");
            testCase.verifyEqual(plan.teacher_source_integrity_status, "MATCH");
            testCase.verifyEqual(height(plan.high_fidelity_training_episodes), 12);
            testCase.verifyEqual(height(plan.high_fidelity_validation_runs), 12);
            testCase.verifyEqual(strlength(plan.training_config_sha256), 64);
            testCase.verifyFalse(plan.truth_available_to_policy);
            testCase.verifyFalse(plan.runtime_fixed_mpc_dependency);
        end

        function teacherDatasetUsesTruthFreeWhitelist(testCase)
            dataset = testCase.TeacherDataset;
            names = string(dataset.samples.Properties.VariableNames);

            testCase.verifyFalse(dataset.truth_fields_included);
            testCase.verifyFalse(dataset.plant_parameters_included);
            testCase.verifyFalse(any(contains(lower(names), "truth")));
            testCase.verifyFalse(any(contains(lower(names), "plant")));
            testCase.verifyEqual(size(dataset.training.observations, 2), 7);
            testCase.verifyTrue(all(dataset.checks.passed));
        end

        function teacherTrainValidationUseDisjointScenarios(testCase)
            dataset = testCase.TeacherDataset;
            overlap = intersect(dataset.training.scenario_id, ...
                dataset.validation.scenario_id);

            testCase.verifyEmpty(overlap);
            testCase.verifyGreaterThan(dataset.training.count, 0);
            testCase.verifyGreaterThan(dataset.validation.count, 0);
            testCase.verifyTrue(all(dataset.samples.trajectory_role( ...
                dataset.samples.split ~= "DIAGNOSTIC_ONLY") == ...
                "SUCCESS_EXPERT"));
        end

        function failedOmegaTeacherIsDiagnosticOnly(testCase)
            dataset = testCase.TeacherDataset;
            failureMask = dataset.samples.trajectory_role == ...
                "FAILED_TRAJECTORY_DIAGNOSTIC";

            testCase.verifyEqual(sum(failureMask), 185);
            testCase.verifyTrue(all(dataset.samples.split(failureMask) == ...
                "DIAGNOSTIC_ONLY"));
            testCase.verifyTrue(any(dataset.samples.terminal_reason( ...
                failureMask) == "REFERENCE_INVALID"));
        end

        function stagedAgentRetainsReplayAndUsesSmallExploration(testCase)
            cfg = rl_td3_staged_training_config();
            [agent, ~, ~] = rl_td3_create_agent(cfg);

            testCase.verifyFalse( ...
                agent.AgentOptions.ResetExperienceBufferBeforeTraining);
            testCase.verifyEqual( ...
                agent.AgentOptions.ExplorationModel.StandardDeviation, ...
                cfg.training.exploration_standard_deviation_rad, ...
                AbsTol=1e-15);
            testCase.verifyEqual( ...
                agent.AgentOptions.ExplorationModel.UpperLimit, ...
                cfg.action_rate_limit_rad_s * cfg.Ts, AbsTol=1e-15);
        end

        function pretrainingRetainsTeacherAnchorForOnlineStage(testCase)
            cfg = rl_td3_staged_training_config();
            [agent, ~, ~] = rl_td3_create_agent(cfg);
            [agent, report] = rl_td3_pretrain_from_teacher( ...
                agent, testCase.TeacherDataset, cfg);

            regularizer = ...
                agent.AgentOptions.BatchDataRegularizerOptions;
            testCase.verifyNotEmpty(regularizer);
            testCase.verifyEqual( ...
                regularizer.BehaviorCloningRegularizerWeight, ...
                cfg.high_fidelity.online_behavior_cloning_weight, ...
                AbsTol=1e-15);
            testCase.verifyTrue(all(report.checks.passed));
        end

        function rewardPenalizesOneFullAllowedActionStep(testCase)
            cfg = rl_td3_staged_training_config();
            observation = zeros(7, 1);
            refOut = struct('refValid', 1, 'pathEnd', false);
            action = cfg.action_rate_limit_rad_s * cfg.Ts;
            expected = cfg.reward.alive - cfg.reward.action * ...
                (action / cfg.action_upper_rad)^2 - cfg.reward.action_rate;

            reward = rl_td3_reward(observation, refOut, true, action, 0, cfg);

            testCase.verifyEqual(reward, expected, AbsTol=1e-12);
        end

        function declaredPathBuilderIncludesThreeMetreOmega(testCase)
            path = rl_td3_build_path("compound_omega", ...
                "compound_omega_L60_S3_R52");
            validation = reference_path_validate(path, reference_config());

            testCase.verifyTrue(validation.pass);
            testCase.verifyEqual(path.characterizationId, ...
                "compound_omega_L60_S3_R52");
            testCase.verifyGreaterThan(path.totalLength, 60);
            testCase.verifyGreaterThan(path.nSegments, 1);
        end

        function policyFailuresDoNotTripInfrastructureGuard(testCase)
            row = struct('execution_status', "COMPLETED", ...
                'termination_reason', "REFERENCE_INVALID", ...
                'wall_clock_timeout', false);
            testCase.verifyFalse( ...
                rl_td3_is_training_infrastructure_failure(row));

            row.termination_reason = "PLANT_INVALID";
            testCase.verifyFalse( ...
                rl_td3_is_training_infrastructure_failure(row));

            row.termination_reason = "WALL_CLOCK_TIMEOUT";
            row.wall_clock_timeout = true;
            testCase.verifyTrue( ...
                rl_td3_is_training_infrastructure_failure(row));
        end
    end
end
