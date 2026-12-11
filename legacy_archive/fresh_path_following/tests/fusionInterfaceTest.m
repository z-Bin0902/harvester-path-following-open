classdef fusionInterfaceTest < matlab.unittest.TestCase
    % Tests use synthetic parameters, never path-validation data or a policy.
    methods (TestClassSetup)
        function sourcePath(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end
    methods (Test)
        function explicitConfiguration(testCase)
            cfg = fusion_config(syntheticSpec());
            testCase.verifyEqual(cfg.Ts,0.2,'AbsTol',1e-14);
            testCase.verifyEqual(rad2deg(cfg.command_max_rad),32,'AbsTol',1e-12);
            testCase.verifyEqual(rad2deg(cfg.command_increment_max_rad),3.2,'AbsTol',1e-12);
            testCase.verifyEqual(rad2deg(cfg.physical_angle_max_rad),33,'AbsTol',1e-12);
            testCase.verifyEqual(rad2deg(cfg.physical_rate_max_rad_s),16,'AbsTol',1e-12);
            testCase.verifyEqual(rad2deg(cfg.base_command_max_rad),31.2,'AbsTol',1e-12);
            testCase.verifyFalse(cfg.conclusion_allowed);
        end
        function missingParameterRejected(testCase)
            spec = rmfield(syntheticSpec(),'trust_eta');
            testCase.verifyError(@() fusion_config(spec),'PFCS:Fusion:MissingParameter');
        end
        function hiddenPhysicalOverrideRejected(testCase)
            spec = syntheticSpec();
            spec.Ts = 0.1;
            testCase.verifyError(@() fusion_config(spec),'PFCS:Fusion:UnknownParameter');
        end
        function exhaustedMarginRejected(testCase)
            spec = syntheticSpec();
            spec.residual_max_rad = 1;
            testCase.verifyError(@() fusion_config(spec),'PFCS:Fusion:Configuration');
        end
        function observationUnitsAndOrder(testCase)
            cfg = fusion_config(syntheticSpec());
            xi = [0.2;0.1;0.3;0.2];
            theta = 2*cfg.theta_center;
            [obs,filter,detail] = fusion_observation(xi,theta,deg2rad([8;-4]),[],cfg);
            testCase.verifySize(obs,[10,1]);
            testCase.verifyEqual(obs,[0.1;0.2;0.1;0.2;-ones(4,1);0.25;-0.125],'AbsTol',1e-12);
            testCase.verifyEqual(filter,-ones(4,1),'AbsTol',1e-12);
            testCase.verifyEqual(detail.state_for_mpc,xi,'AbsTol',1e-12);
            testCase.verifyEqual(detail.theta_for_mpc,theta,'AbsTol',1e-12);
        end
        function lowpassCannotAlterMpcParameters(testCase)
            cfg = fusion_config(syntheticSpec());
            theta = 2*cfg.theta_center;
            [obs,filter,detail] = fusion_observation(zeros(4,1),theta,zeros(2,1),zeros(4,1),cfg);
            testCase.verifyEqual(filter,-0.5*ones(4,1),'AbsTol',1e-12);
            testCase.verifyEqual(obs(5:8),filter,'AbsTol',1e-12);
            testCase.verifyEqual(detail.theta_for_mpc,theta,'AbsTol',1e-12);
            testCase.verifyEqual(detail.theta_normalized_unfiltered,-ones(4,1),'AbsTol',1e-12);
        end
        function zeroTauUsesCurrentEstimate(testCase)
            spec = syntheticSpec(); spec.theta_filter_tau_s = 0;
            cfg = fusion_config(spec);
            [~,filter] = fusion_observation(zeros(4,1),2*cfg.theta_center,zeros(2,1),ones(4,1),cfg);
            testCase.verifyEqual(filter,-ones(4,1),'AbsTol',1e-12);
        end
        function normalizationNeverClipsLargeState(testCase)
            cfg = fusion_config(syntheticSpec());
            obs = fusion_observation([8;0;0;0],cfg.theta_center,zeros(2,1),[],cfg);
            testCase.verifyEqual(obs(1),4,'AbsTol',1e-12);
        end
        function warmupUsesNoInventedHistory(testCase)
            cfg = fusion_config(syntheticSpec());
            [next,detail] = fusion_trust_step([3;2],[],cfg);
            testCase.verifyFalse(detail.window_ready);
            testCase.verifyEqual(detail.window_count,1);
            testCase.verifyEqual(detail.weighted_rms,5,'AbsTol',1e-12);
            testCase.verifyEqual(next.alpha,cfg.alpha_initial,'AbsTol',1e-12);
            testCase.verifyEqual(next.errors,[3,2],'AbsTol',1e-12);
        end
        function goodTrackingRaisesNextTrust(testCase)
            cfg = fusion_config(syntheticSpec());
            memory = struct('alpha',0.2,'errors',zeros(2,2));
            [next,detail] = fusion_trust_step([0;0],memory,cfg);
            expected = 0.2+0.1*(1/(1+exp(-0.5))-0.5);
            testCase.verifyEqual(detail.alpha_current,0.2,'AbsTol',1e-12);
            testCase.verifyEqual(next.alpha,expected,'AbsTol',1e-12);
            testCase.verifyGreaterThan(next.alpha,detail.alpha_current);
        end
        function thresholdIsNeutral(testCase)
            cfg = fusion_config(syntheticSpec());
            memory = struct('alpha',0.2,'errors',[0.5,0;0.5,0]);
            next = fusion_trust_step([0.5;0],memory,cfg);
            testCase.verifyEqual(next.alpha,0.2,'AbsTol',1e-12);
        end
        function poorTrackingLowersTrustWithoutUnderflow(testCase)
            cfg = fusion_config(syntheticSpec());
            memory = struct('alpha',0.02,'errors',[100,0;100,0]);
            next = fusion_trust_step([100;0],memory,cfg);
            testCase.verifyEqual(next.alpha,0,'AbsTol',1e-12);
        end
        function trustUpperProjection(testCase)
            spec = syntheticSpec(); spec.trust_threshold = 100;
            cfg = fusion_config(spec);
            memory = struct('alpha',0.79,'errors',zeros(2,2));
            next = fusion_trust_step([0;0],memory,cfg);
            testCase.verifyEqual(next.alpha,0.8,'AbsTol',1e-12);
        end
        function causalWindowDropsOldestOnly(testCase)
            cfg = fusion_config(syntheticSpec());
            memory = struct('alpha',0.2,'errors',[3,0;0,0;4,0]);
            [next,detail] = fusion_trust_step([0;0],memory,cfg);
            testCase.verifyEqual(next.errors,[0,0;4,0;0,0],'AbsTol',1e-12);
            testCase.verifyEqual(detail.weighted_rms,4/sqrt(3),'AbsTol',1e-12);
        end
        function zeroResidualPreservesSuppliedMpcCommand(testCase)
            cfg = fusion_config(syntheticSpec());
            command = fusion_residual_action(0,0.8,0.04,0.02,cfg);
            testCase.verifyEqual(command,0.04,'AbsTol',1e-12);
        end
        function zeroTrustPreservesBaseAndPreTrustAction(testCase)
            cfg = fusion_config(syntheticSpec());
            [command,detail] = fusion_residual_action(1,0,0.04,0.02,cfg);
            testCase.verifyEqual(command,0.04,'AbsTol',1e-12);
            testCase.verifyEqual(detail.admissible_residual_rad,cfg.residual_max_rad,'AbsTol',1e-12);
            testCase.verifyEqual(detail.weighted_correction_rad,0,'AbsTol',1e-12);
        end
        function actorRangeAndAmplitudeReservation(testCase)
            cfg = fusion_config(syntheticSpec());
            [command,detail] = fusion_residual_action(2,0.8,cfg.base_command_max_rad,deg2rad(30),cfg);
            testCase.verifyEqual(command,cfg.command_max_rad,'AbsTol',1e-12);
            testCase.verifyTrue(detail.normalized_action_clipped);
            testCase.verifyEqual(detail.requested_residual_rad,deg2rad(1),'AbsTol',1e-12);
        end
        function incrementProjectionUsesAppliedHistory(testCase)
            cfg = fusion_config(syntheticSpec());
            [command,detail] = fusion_residual_action(1,0.8,deg2rad(3),0,cfg);
            testCase.verifyEqual(rad2deg(command),3.2,'AbsTol',1e-12);
            testCase.verifyEqual(rad2deg(detail.admissible_residual_rad),0.25,'AbsTol',1e-12);
            testCase.verifyTrue(detail.residual_projected);
        end
        function negativeIncrementProjection(testCase)
            cfg = fusion_config(syntheticSpec());
            [command,detail] = fusion_residual_action(-1,0.8,deg2rad(-3),0,cfg);
            testCase.verifyEqual(rad2deg(command),-3.2,'AbsTol',1e-12);
            testCase.verifyEqual(rad2deg(detail.admissible_residual_rad),-0.25,'AbsTol',1e-12);
        end
        function unsafeBaseIsNotHiddenByResidual(testCase)
            cfg = fusion_config(syntheticSpec());
            testCase.verifyError(@() fusion_residual_action(-1,0.8,deg2rad(4),0,cfg), ...
                'PFCS:Fusion:UnsafeBaseCommand');
        end
        function unreservedBaseIsRejected(testCase)
            cfg = fusion_config(syntheticSpec());
            testCase.verifyError(@() fusion_residual_action(-1,0.8,deg2rad(32),deg2rad(31),cfg), ...
                'PFCS:Fusion:UnsafeBaseCommand');
        end
        function nonfiniteActorClosesResidualOnly(testCase)
            cfg = fusion_config(syntheticSpec());
            [command,detail] = fusion_residual_action(NaN,0.8,0.02,0,cfg);
            testCase.verifyEqual(command,0.02,'AbsTol',1e-12);
            testCase.verifyFalse(detail.actor_valid);
            testCase.verifyEqual(detail.alpha_used,0,'AbsTol',1e-12);
        end
        function boundedGridRespectsAllCommandIdentities(testCase)
            stats = exerciseConstraintGrid(fusion_config(syntheticSpec()));
            testCase.verifyEqual(stats.count,765);
            testCase.verifyLessThanOrEqual(stats.max_angle_excess,1e-12);
            testCase.verifyLessThanOrEqual(stats.max_increment_excess,1e-12);
            testCase.verifyLessThanOrEqual(stats.max_residual_excess,1e-12);
            testCase.verifyLessThanOrEqual(stats.max_identity_error,1e-12);
        end
        function rewardMatchesPaperTerms(testCase)
            cfg = fusion_config(syntheticSpec());
            [reward,terms] = fusion_reward(0.2,0.1,0.3,2,0.1,0.01,true,cfg);
            expected = [-0.08;-0.03;-0.05;-0.0007;-11];
            testCase.verifyEqual(struct2array(terms).',expected,'AbsTol',1e-12);
            testCase.verifyEqual(reward,sum(expected),'AbsTol',1e-12);
        end
        function yawReferenceIsSpeedTimesCurvature(testCase)
            cfg = fusion_config(syntheticSpec());
            [reward,terms] = fusion_reward(0,0,0.2,2,0.1,0,false,cfg);
            testCase.verifyEqual(terms.yaw_tracking,0,'AbsTol',1e-12);
            testCase.verifyEqual(reward,0,'AbsTol',1e-12);
        end
        function boundaryFlagMustBeExplicit(testCase)
            cfg = fusion_config(syntheticSpec());
            testCase.verifyError(@() fusion_reward(0,0,0,1,0,0,0.2,cfg),'PFCS:Fusion:Reward');
        end
        function stepUsesCurrentAlphaAndCommitsNext(testCase)
            spec = syntheticSpec(); spec.trust_window = 1;
            cfg = fusion_config(spec);
            [out,next] = fusion_step(syntheticInput(cfg),@(~) 1,[],cfg);
            testCase.verifyEqual(rad2deg(out.command_rad),0.2,'AbsTol',1e-12);
            testCase.verifyEqual(out.alpha_used,0.2,'AbsTol',1e-12);
            testCase.verifyGreaterThan(next.trust.alpha,out.alpha_used);
            testCase.verifyEqual(next.history,[out.command_rad;0],'AbsTol',1e-12);
            testCase.verifyFalse(out.conclusion_allowed);
        end
        function nextObservationUsesActualCommandHistory(testCase)
            cfg = fusion_config(syntheticSpec());
            input = syntheticInput(cfg);
            [first,state] = fusion_step(input,@(~) 1,[],cfg);
            input.tick = 1;
            [second,next] = fusion_step(input,@(~) 0,state,cfg);
            testCase.verifyEqual(second.observation(9:10),[first.command_rad/cfg.history_scale_rad;0],'AbsTol',1e-12);
            testCase.verifyEqual(next.history,[second.command_rad;first.command_rad],'AbsTol',1e-12);
        end
        function repeatedEvaluationDoesNotAdvanceHistory(testCase)
            cfg = fusion_config(syntheticSpec()); input = syntheticInput(cfg);
            [first,state1] = fusion_step(input,@(~) 1,[],cfg);
            [second,state2] = fusion_step(input,@(~) 1,[],cfg);
            testCase.verifyEqual(second.command_rad,first.command_rad,'AbsTol',1e-12);
            testCase.verifyEqual(state2.history,state1.history,'AbsTol',1e-12);
            testCase.verifyEqual(state2.trust.errors,state1.trust.errors,'AbsTol',1e-12);
            testCase.verifyError(@() fusion_step(input,@(~) 1,state1,cfg),'PFCS:Fusion:Tick');
        end
        function disableDoesNotCallPolicyOrResetTheta(testCase)
            cfg = fusion_config(syntheticSpec()); input = syntheticInput(cfg);
            input.residual_enabled = false;
            [out,next] = fusion_step(input,@(~) error('PFCS:Test:UnexpectedPolicy','Unexpected call'),[],cfg);
            testCase.verifyEqual(out.alpha_used,0,'AbsTol',1e-12);
            testCase.verifyEqual(next.trust.alpha,0,'AbsTol',1e-12);
            testCase.verifyEqual(out.feedback.theta_for_mpc,input.theta,'AbsTol',1e-12);
        end
        function actorFaultDoesNotResetMheFeedback(testCase)
            cfg = fusion_config(syntheticSpec()); input = syntheticInput(cfg);
            [out,next] = fusion_step(input,@(~) Inf,[],cfg);
            testCase.verifyFalse(out.action.actor_valid);
            testCase.verifyEqual(next.trust.alpha,0,'AbsTol',1e-12);
            testCase.verifyEqual(out.feedback.theta_for_mpc,input.theta,'AbsTol',1e-12);
            testCase.verifyEqual(out.feedback.state_for_mpc,input.xi,'AbsTol',1e-12);
        end
        function undeclaredTruthFieldRejected(testCase)
            cfg = fusion_config(syntheticSpec()); input = syntheticInput(cfg);
            input.truth = 1;
            testCase.verifyError(@() fusion_step(input,@(~) 0,[],cfg),'PFCS:Fusion:Input');
        end
    end
end

function spec = syntheticSpec()
spec = struct('parameter_source',"SYNTHETIC_INTERFACE_TEST_NOT_EXPERIMENT", ...
    'residual_max_rad',deg2rad(1),'alpha_max',0.8,'alpha_initial',0.2, ...
    'trust_window',3,'trust_weights',[1;4],'trust_threshold',0.5,'trust_eta',0.1, ...
    'theta_center',[-10;-20;-30;-40],'theta_scale',[10;20;30;40], ...
    'theta_filter_tau_s',0.2/log(2),'state_scale',[2;0.5;3;1], ...
    'history_scale_rad',deg2rad(32),'initial_history_rad',[0;0], ...
    'reward_weights',[2;3;5;7],'violation_penalty',11);
end

function input = syntheticInput(cfg)
input = struct('tick',0,'xi',zeros(4,1),'theta',cfg.theta_center, ...
    'tracking_error',[0;0],'base_command_rad',0,'residual_enabled',true);
end

function stats = exerciseConstraintGrid(cfg)
% A finite boundary grid, not a claim of exhaustive floating-point proof.
stats = struct('count',0,'max_angle_excess',-inf,'max_increment_excess',-inf, ...
    'max_residual_excess',-inf,'max_identity_error',0);
for previous = deg2rad(-32:4:32)
    for offset = deg2rad([-3.2,0,3.2])
        base = min(cfg.base_command_max_rad,max(-cfg.base_command_max_rad,previous+offset));
        for actor = [-2,-1,0,1,2]
            for alpha = [0,0.4,0.8]
                [u,d] = fusion_residual_action(actor,alpha,base,previous,cfg);
                stats.count = stats.count+1;
                stats.max_angle_excess = max(stats.max_angle_excess,abs(u)-cfg.command_max_rad);
                stats.max_increment_excess = max(stats.max_increment_excess, ...
                    abs(u-previous)-cfg.command_increment_max_rad);
                stats.max_residual_excess = max(stats.max_residual_excess, ...
                    abs(d.admissible_residual_rad)-cfg.residual_max_rad);
                stats.max_identity_error = max(stats.max_identity_error, ...
                    abs(u-(base+d.alpha_used*d.admissible_residual_rad)));
            end
        end
    end
end
end
