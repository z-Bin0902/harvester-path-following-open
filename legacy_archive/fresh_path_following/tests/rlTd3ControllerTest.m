classdef rlTd3ControllerTest < matlab.unittest.TestCase
    %RLTD3CONTROLLERTEST TD3 I/O, observation and reward unit tests.

    methods (TestClassSetup)
        function addSourcePath(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function configSharesControllerSampleAndActionBounds(testCase)
            cfg = rl_td3_config();
            ccfg = controller_config();
            refCfg = reference_config();

            testCase.verifyEqual(cfg.Ts, refCfg.Ts, AbsTol=0);
            testCase.verifyEqual(cfg.action_lower_rad, -ccfg.uMax, AbsTol=0);
            testCase.verifyEqual(cfg.action_upper_rad, ccfg.uMax, AbsTol=0);
            testCase.verifyEqual(cfg.action_lower_rad, -deg2rad(32), ...
                AbsTol=1e-15);
            testCase.verifyEqual(cfg.action_upper_rad, deg2rad(32), ...
                AbsTol=1e-15);
            testCase.verifyEqual(cfg.action_rate_limit_rad_s, deg2rad(16), ...
                AbsTol=1e-15);
            testCase.verifyEqual(cfg.Ts, 0.2, AbsTol=1e-15);
            testCase.verifyEqual(cfg.observation_dimension, 7);
        end

        function actionLimiterEnforcesPositiveSlewRate(testCase)
            cfg = rl_td3_config();
            expected = deg2rad(16) * 0.2;

            [applied, limited] = rl_td3_limit_action( ...
                cfg.action_upper_rad, 0, cfg);

            testCase.verifyEqual(applied, expected, AbsTol=1e-15);
            testCase.verifyTrue(limited);
        end

        function actionLimiterEnforcesNegativeSlewRate(testCase)
            cfg = rl_td3_config();
            expected = -deg2rad(16) * 0.2;

            [applied, limited] = rl_td3_limit_action( ...
                cfg.action_lower_rad, 0, cfg);

            testCase.verifyEqual(applied, expected, AbsTol=1e-15);
            testCase.verifyTrue(limited);
        end

        function actionLimiterEnforcesAmplitudeBound(testCase)
            cfg = rl_td3_config();
            previous = cfg.action_upper_rad - ...
                0.5 * cfg.action_rate_limit_rad_s * cfg.Ts;

            [applied, limited] = rl_td3_limit_action( ...
                2 * cfg.action_upper_rad, previous, cfg);

            testCase.verifyEqual(applied, cfg.action_upper_rad, AbsTol=1e-15);
            testCase.verifyTrue(limited);
        end

        function actionLimiterIsIdempotentWithinOneTick(testCase)
            cfg = rl_td3_config();
            requested = cfg.action_upper_rad;
            committed = 0.0;

            first = rl_td3_limit_action(requested, committed, cfg);
            repeated = rl_td3_limit_action(requested, committed, cfg);

            testCase.verifyEqual(repeated, first, AbsTol=0);
        end

        function actionLimiterLeavesSafeRequestUnchanged(testCase)
            cfg = rl_td3_config();
            requested = deg2rad(1.0);

            [applied, limited] = rl_td3_limit_action(requested, 0, cfg);

            testCase.verifyEqual(applied, requested, AbsTol=1e-15);
            testCase.verifyFalse(limited);
        end

        function deploymentAndTrainingShareLimiter(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            controllerSource = fileread(fullfile(root, 'src', ...
                'rl_td3_controller_sfun.m'));
            environmentSource = fileread(fullfile(root, 'src', ...
                'rl_td3_plant_known_env.m'));

            testCase.verifyTrue(contains(controllerSource, ...
                'rl_td3_limit_action(requestedAction'));
            testCase.verifyTrue(contains(environmentSource, ...
                'rl_td3_limit_action(action'));
            testCase.verifyTrue(contains(controllerSource, ...
                "block.Dwork(3).Name = 'action_committed'"));
            testCase.verifyTrue(contains(controllerSource, ...
                "block.Dwork(4).Name = 'action_pending'"));
        end

        function observationUsesControlPointReferenceSemantics(testCase)
            cfg = rl_td3_config();
            refCfg = reference_config();
            path = reference_path_library("straight", struct('length', 60));
            sensor = [1; 2; 0.4; 0; 1.25; 0; 0; 0; 1.25; 0; 0; 0];

            [observation, refOut, ~, enabled] = rl_td3_observation( ...
                sensor, path, [], refCfg, cfg);

            testCase.verifyTrue(enabled);
            testCase.verifyEqual(refOut.ey, 0.4, AbsTol=1e-12);
            testCase.verifyEqual(observation(1), 0.4 / refCfg.eyMax, ...
                AbsTol=1e-12);
            testCase.verifyEqual(observation(2), 0, AbsTol=1e-12);
        end

        function rewardTerminatesOnReferenceInvalid(testCase)
            cfg = rl_td3_config();
            observation = zeros(cfg.observation_dimension, 1);
            refOut = struct('refValid', 0, 'pathEnd', false);

            [reward, done, reason] = rl_td3_reward( ...
                observation, refOut, true, 0, 0, cfg);

            testCase.verifyEqual(reward, -cfg.reward.reference_invalid_penalty, ...
                AbsTol=0);
            testCase.verifyTrue(done);
            testCase.verifyEqual(reason, "REFERENCE_INVALID");
        end

        function td3AgentMatchesDeclaredContinuousSpaces(testCase)
            cfg = rl_td3_config();
            [agent, observationInfo, actionInfo] = rl_td3_create_agent(cfg);

            testCase.verifyClass(agent, 'rl.agent.rlTD3Agent');
            testCase.verifyEqual(observationInfo.Dimension, [7, 1]);
            testCase.verifyEqual(actionInfo.LowerLimit, cfg.action_lower_rad, ...
                AbsTol=0);
            testCase.verifyEqual(actionInfo.UpperLimit, cfg.action_upper_rad, ...
                AbsTol=0);
        end

    end
end
