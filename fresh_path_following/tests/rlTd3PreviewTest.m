classdef rlTd3PreviewTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function pathSetup(t)
            root = fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end
    methods (Test)
        function jointInitializationSynchronizesTargetsAndResetsState(t)
            [s,d]=boundedFixture(); s.step=300; s.actor_step=7; s.actor_m=1; s.critic1_v=1;
            after=rl_td3_preview_learner('joint_init',s,d);
            t.verifyEqual(after.actor,s.actor); t.verifyEqual(after.critic1,s.critic1);
            t.verifyEqual(after.target_actor,after.actor); t.verifyEqual(after.target_critic1,after.critic1);
            t.verifyEqual(after.target_critic2,after.critic2); t.verifyEqual(after.cfg,s.cfg);
            t.verifyEqual([after.step,after.actor_step],[0,0]);
            t.verifyEmpty(after.actor_m); t.verifyEmpty(after.critic1_v); t.verifyEmpty(after.replay.action);
            t.verifyEqual(after.joint_training.calibration_data,d);
        end
        function jointInitializationRejectsValidation(t)
            [s,d]=boundedFixture(); d.role="VALIDATION";
            t.verifyError(@()rl_td3_preview_learner('joint_init',s,d),'PFCS:RLPreview:PairSplit');
        end
        function jointAppendRejectsValidationAndTruth(t)
            [s,b]=jointFixture(); b.Truth=1;
            t.verifyError(@()rl_td3_preview_learner('joint_append',s,b,"TRAIN"),'PFCS:RLPreview:JointReplay');
            t.verifyError(@()rl_td3_preview_learner('joint_append',s,rmfield(b,'Truth'),"VALIDATION"), ...
                'PFCS:RLPreview:JointSplit');
        end
        function jointAppendRejectsTruncatedTrajectory(t)
            [s,b]=jointFixture(); b.done(:)=false;
            t.verifyError(@()rl_td3_preview_learner('joint_append',s,b,"TRAIN"),'PFCS:RLPreview:JointReplay');
        end
        function jointAppendEnforcesTrajectoryBudget(t)
            [s,b]=jointFixture(); s.joint_training.training_batches=12;
            t.verifyError(@()rl_td3_preview_learner('joint_append',s,b,"TRAIN"),'PFCS:RLPreview:JointTrajectoryBudget');
        end
        function jointUpdateTwinsBeforeDelayedActor(t)
            [s,~]=jointFixture();
            [first,r1]=rl_td3_preview_learner('joint_step',s);
            [second,r2]=rl_td3_preview_learner('joint_step',first);
            t.verifyEqual(first.actor,s.actor); t.verifyFalse(r1.actor_attempted);
            t.verifyNotEqual(first.critic1.Learnables.Value,s.critic1.Learnables.Value);
            t.verifyNotEqual(first.critic2.Learnables.Value,s.critic2.Learnables.Value);
            t.verifyEqual(first.target_critic1,s.target_critic1);
            t.verifyTrue(r2.actor_attempted); t.verifyTrue(r2.actor_accepted);
            t.verifyEqual([second.step,second.actor_step],[2,1]);
            t.verifyNotEqual(second.actor.Learnables.Value,s.actor.Learnables.Value);
            t.verifyNotEqual(second.target_critic1.Learnables.Value,s.target_critic1.Learnables.Value);
            t.verifyEqual(second.cfg,s.cfg); t.verifyEqual(second.replay,s.replay);
            t.verifyEqual(second.joint_training.calibration_data,s.joint_training.calibration_data);
            t.verifyLessThanOrEqual(r2.command_drift_deg,.08);
        end
        function jointCriticLossMatchesIndependentArithmetic(t)
            [s,~]=jointFixture(); [~,r]=rl_td3_preview_learner('joint_step',s);
            d=s.joint_training.calibration_data; scale=s.joint_training.scales;
            q=double(extractdata(predict(s.critic1,dlarray([s.replay.obs(:,r.replay_indices); ...
                s.replay.action(r.replay_indices)],'CB'))));
            expectedTd=mean(((q-double(r.td_targets))/scale.return_scale).^2);
            detail=struct('absolute_indices',r.calibration_indices,'scales',scale);
            expectedPair=pairedExpectedLoss(s.critic1,d,detail);
            t.verifyEqual(r.critic_parts(1,:),[expectedTd,expectedPair(2:3)],'AbsTol',2e-5);
            t.verifyEqual(r.critic_loss(1),expectedTd+expectedPair(1),'AbsTol',2e-5);
        end
        function jointUpdateEnforcesBudget(t)
            [s,~]=jointFixture(); s.step=60;
            t.verifyError(@()rl_td3_preview_learner('joint_step',s),'PFCS:RLPreview:JointBudget');
        end
        function jointRejectsExcessiveActorDriftWithoutChangingActor(t)
            [s,~]=jointFixture(); s.step=1;
            ix=s.actor.Learnables.Layer=="output" & s.actor.Learnables.Parameter=="Bias";
            s.actor.Learnables.Value{ix}=dlarray(single(7));
            [after,r]=rl_td3_preview_learner('joint_step',s);
            t.verifyFalse(r.actor_accepted); t.verifyTrue(after.joint_training.stopped);
            t.verifyEqual(after.actor,s.actor); t.verifyEqual(after.actor_m,s.actor_m);
            t.verifyEqual(after.actor_step,0); t.verifyEqual(r.stop_reason,"COMMAND_DRIFT_LIMIT");
        end
        function boundedInitPreservesAllOriginalFields(t)
            [s,d]=boundedFixture();
            after=rl_td3_preview_learner('bounded_actor_init',s,d);
            t.verifyEqual(rmfield(after,'bounded_actor_optimizer'),s);
            t.verifyEqual(after.bounded_actor_optimizer.start_indices,1);
            t.verifyEqual(after.bounded_actor_optimizer.learning_rate,2e-5,'AbsTol',1e-12);
        end
        function boundedUpdateChangesOnlyActorAndDedicatedOptimizer(t)
            [s,d]=boundedFixture(); s=rl_td3_preview_learner('bounded_actor_init',s,d);
            [after,r]=rl_td3_preview_learner('bounded_actor_step',s);
            t.verifyTrue(r.accepted);
            t.verifyNotEqual(after.actor.Learnables.Value,s.actor.Learnables.Value);
            t.verifyEqual(rmfield(after,{'actor','bounded_actor_optimizer'}), ...
                rmfield(s,{'actor','bounded_actor_optimizer'}));
            t.verifyLessThanOrEqual(r.candidate_command_drift_deg,.08);
        end
        function boundedInitRejectsValidation(t)
            [s,d]=boundedFixture(); d.role="VALIDATION";
            t.verifyError(@()rl_td3_preview_learner('bounded_actor_init',s,d),'PFCS:RLPreview:PairSplit');
        end
        function boundedUpdateEnforcesBudget(t)
            [s,d]=boundedFixture(); s=rl_td3_preview_learner('bounded_actor_init',s,d);
            s.bounded_actor_optimizer.attempts=30;
            t.verifyError(@()rl_td3_preview_learner('bounded_actor_step',s),'PFCS:RLPreview:BoundedBudget');
        end
        function boundedLossMatchesInitialArithmetic(t)
            [s,d]=boundedFixture(); s=rl_td3_preview_learner('bounded_actor_init',s,d);
            a=double(extractdata(predict(s.actor,dlarray(d.obs(:,1),'CB'))));
            [~,r]=rl_td3_preview_learner('bounded_actor_step',s);
            t.verifyEqual(r.loss_before,-(2+a)/s.bounded_actor_optimizer.return_scale,'AbsTol',2e-6);
            t.verifyEqual(r.loss_parts(2),0,'AbsTol',1e-12);
        end
        function actorDirectionRejectsValidation(t)
            [s,d]=pairedFixture(); d.role="VALIDATION";
            t.verifyError(@()rl_td3_preview_learner('actor_direction_check',s,d), ...
                'PFCS:RLPreview:PairSplit');
        end
        function actorDirectionRejectsChangedBehavior(t)
            [s,d]=pairedFixture(); d.action(2)=d.action(2)+single(.1);
            t.verifyError(@()rl_td3_preview_learner('actor_direction_check',s,d), ...
                'PFCS:RLPreview:DirectionPolicy');
        end
        function actorDirectionRejectsUnresolvedPairs(t)
            [s,d]=pairedFixture(); d.returns(3)=d.returns(1);
            t.verifyError(@()rl_td3_preview_learner('actor_direction_check',s,d), ...
                'PFCS:RLPreview:DirectionResolved');
        end
        function actorDirectionProbeSchemaAndNoUpdates(t)
            [s,d]=pairedFixture(); before=s;
            r=rl_td3_preview_learner('actor_direction_check',s,d);
            t.verifyEqual(s,before);
            t.verifyEqual(r.optimizer_updates,0);
            t.verifyEqual(r.probe_offsets,[-.025,0,.025],'AbsTol',1e-12);
            t.verifyEqual(height(r.rows),12);
            t.verifyTrue(all(isfinite(r.rows.dq_da)));
            t.verifyEqual(r.pass,all(r.rows.direction_aligned));
        end
        function pairedCalibrationChangesOnlyOnlineCritics(t)
            [s,d]=pairedFixture();
            [after,losses,detail]=rl_td3_preview_learner('calibrate_action_pairs',s,d,2);
            t.verifyEqual(rmfield(after,{'critic1','critic2','pair_calibration_optimizer'}), ...
                rmfield(s,{'critic1','critic2'}));
            t.verifyNotEqual(after.critic1.Learnables.Value,s.critic1.Learnables.Value);
            t.verifyNotEqual(after.critic2.Learnables.Value,s.critic2.Learnables.Value);
            t.verifyEqual(after.pair_calibration_optimizer.step,2);
            t.verifySize(detail.absolute_indices,[2,8]);
            t.verifyTrue(all(isfinite(losses),'all'));
        end
        function pairedScalesUseOnlyTrainingTargets(t)
            [~,d]=pairedFixture();
            scale=rl_td3_preview_learner('pair_calibration_scales',d);
            t.verifyEqual(scale.return_scale,sqrt(mean(d.returns.^2)),'AbsTol',1e-12);
            t.verifyEqual(scale.difference_scale,2,'AbsTol',1e-12);
            t.verifyEqual([scale.absolute_weight,scale.difference_weight],[1,1]);
        end
        function pairedCalibrationRejectsValidation(t)
            [s,d]=pairedFixture(); d.role="VALIDATION";
            t.verifyError(@()rl_td3_preview_learner('calibrate_action_pairs',s,d,1), ...
                'PFCS:RLPreview:PairSplit');
        end
        function pairedScaleRejectsValidation(t)
            [~,d]=pairedFixture(); d.role="VALIDATION";
            t.verifyError(@()rl_td3_preview_learner('pair_calibration_scales',d), ...
                'PFCS:RLPreview:PairSplit');
        end
        function pairedCalibrationRejectsDifferentInitialObservation(t)
            [s,d]=pairedFixture(); d.obs(1,3)=.1;
            t.verifyError(@()rl_td3_preview_learner('calibrate_action_pairs',s,d,1), ...
                'PFCS:RLPreview:PairIdentity');
        end
        function pairedCalibrationRejectsLaterActionReplacement(t)
            [s,d]=pairedFixture(); d.action(2)=d.action(2)+single(.1);
            t.verifyError(@()rl_td3_preview_learner('calibrate_action_pairs',s,d,1), ...
                'PFCS:RLPreview:PairPolicy');
        end
        function pairedCalibrationRejectsChangedData(t)
            [s,d]=pairedFixture();
            [s,~]=rl_td3_preview_learner('calibrate_action_pairs',s,d,1);
            d.returns(1)=d.returns(1)+1;
            t.verifyError(@()rl_td3_preview_learner('calibrate_action_pairs',s,d,1), ...
                'PFCS:RLPreview:PairDataChanged');
        end
        function pairedCalibrationEnforcesCumulativeBudget(t)
            [s,d]=pairedFixture();
            [s,~]=rl_td3_preview_learner('calibrate_action_pairs',s,d,1);
            s.pair_calibration_optimizer.step=3000;
            t.verifyError(@()rl_td3_preview_learner('calibrate_action_pairs',s,d,1), ...
                'PFCS:RLPreview:PairBudget');
        end
        function pairedLossMatchesIndependentArithmetic(t)
            [s,d]=pairedFixture();
            [~,loss,detail]=rl_td3_preview_learner('calibrate_action_pairs',s,d,1);
            expected=pairedExpectedLoss(s.critic1,d,detail);
            t.verifyEqual(loss(1,[1,3,4]),expected,'AbsTol',2e-5);
        end
        function microInitializationSynchronizesTargetsAndResetsAdam(t)
            [before,data,~]=microFixture();
            after=rl_td3_preview_learner('micro_init',before,data,"TRAIN");
            t.verifyEqual(after.actor,before.actor);
            t.verifyEqual(after.critic1,before.critic1);
            t.verifyEqual(after.target_critic1,after.critic1);
            t.verifyEqual(after.target_critic2,after.critic2);
            t.verifyEqual(after.target_actor,after.actor);
            t.verifyEqual([after.step,after.actor_step],[0,0]);
            t.verifyEmpty(after.actor_m); t.verifyEmpty(after.critic1_v);
            t.verifyEqual(after.replay,data);
            t.verifyEqual(after.cfg.reward,before.cfg.reward);
        end
        function microInitializationRejectsValidation(t)
            [s,d,~]=microFixture();
            t.verifyError(@()rl_td3_preview_learner('micro_init',s,d,"VALIDATION"), ...
                'PFCS:RLPreview:MicroSplit');
        end
        function recoverySamplerBalancesMagnitudeAndSigns(t)
            [s,d,~]=microFixture();
            id=rl_td3_preview_learner('sample_recovery',d,128,s.cfg,0.2);
            ey=double(d.obs(1,id))*s.cfg.scale.ey_m;
            t.verifyEqual([sum(abs(ey)<=0.2),sum(ey>0.2),sum(ey< -0.2)],[64,32,32]);
        end
        function recoverySamplerHandlesMissingRecovery(t)
            [s,d,~]=microFixture(); d.obs(1,:)=0;
            id=rl_td3_preview_learner('sample_recovery',d,128,s.cfg,0.2);
            t.verifySize(id,[1,128]);
            t.verifyTrue(all(id>=1 & id<=size(d.obs,2)));
        end
        function qBalanceIsBoundedAndDetached(t)
            o=struct('q_cap',0.1,'q_scale',1,'q_floor',1);
            small=rl_td3_preview_learner('q_balance',dlarray(single([0,0])),o);
            large=rl_td3_preview_learner('q_balance',dlarray(single([100,-100])),o);
            t.verifyClass(small,'double');
            t.verifyEqual(small,0.1,'AbsTol',1e-12);
            t.verifyEqual(large,0.01,'AbsTol',1e-12);
        end
        function microUpdateDelaysActorAndRecordsSamples(t)
            [s,d,expert]=microFixture();
            s=rl_td3_preview_learner('micro_init',s,d,"TRAIN");
            [warm,~,~]=rl_td3_preview_learner('micro_update',s,expert,4,true);
            [after,loss,detail]=rl_td3_preview_learner('micro_update',warm,expert,4,false);
            t.verifyEqual(warm.actor,s.actor);
            t.verifyEqual([after.step,after.actor_step],[8,1]);
            t.verifyTrue(all(isfinite(loss(:,1:2)),'all'));
            t.verifySize(detail.replay_indices,[4,8]);
            t.verifyLessThanOrEqual(detail.q_coefficient(4),0.1);
            t.verifyGreaterThan(detail.q_coefficient(4),0);
            t.verifyNotEqual(after.actor.Learnables.Value,s.actor.Learnables.Value);
        end
        function microUpdateRejectsSelfCloning(t)
            [s,d,~]=microFixture(); s=rl_td3_preview_learner('micro_init',s,d,"TRAIN");
            t.verifyError(@()rl_td3_preview_learner('micro_update',s,d,4,false), ...
                'PFCS:RLPreview:ExpertOnly');
        end
        function microUpdateEnforcesBudget(t)
            [s,d,expert]=microFixture(); s=rl_td3_preview_learner('micro_init',s,d,"TRAIN");
            s.step=1800;
            t.verifyError(@()rl_td3_preview_learner('micro_update',s,expert,1,true), ...
                'PFCS:RLPreview:MicroBudget');
        end
        function completeReturnsMatchFiniteSum(t)
            b=struct('reward',single([1,2,3]),'done',[false,false,true]);
            actual=rl_td3_preview_learner('complete_returns',b,0.5);
            t.verifyEqual(actual,[2.75,3.5,3],'AbsTol',1e-12);
        end
        function completeReturnsRejectTruncatedTail(t)
            b=struct('reward',single([1,2,3]),'done',[false,false,false]);
            t.verifyError(@()rl_td3_preview_learner('complete_returns',b,0.99), ...
                'PFCS:RLPreview:CompleteReturn');
        end
        function completeReturnsRejectJoinedEpisodes(t)
            b=struct('reward',single([1,2,3]),'done',[false,true,true]);
            t.verifyError(@()rl_td3_preview_learner('complete_returns',b,0.99), ...
                'PFCS:RLPreview:CompleteReturn');
        end
        function calibrationChangesOnlyOnlineCritics(t)
            [s,d]=calibrationFixture();
            [after,losses]=rl_td3_preview_learner('calibrate_critics',s,d,2);
            beforeProtected=rmfield(s,{'critic1','critic2'});
            afterProtected=rmfield(after,{'critic1','critic2','calibration_optimizer'});
            t.verifyEqual(afterProtected,beforeProtected);
            t.verifyNotEqual(after.critic1.Learnables.Value,s.critic1.Learnables.Value);
            t.verifyNotEqual(after.critic2.Learnables.Value,s.critic2.Learnables.Value);
            t.verifyEqual(after.calibration_optimizer.step,2);
            t.verifyTrue(all(isfinite(losses),'all'));
        end
        function calibrationRejectsValidationData(t)
            [s,d]=calibrationFixture(); d.role="VALIDATION";
            t.verifyError(@()rl_td3_preview_learner('calibrate_critics',s,d,1), ...
                'PFCS:RLPreview:CalibrationSplit');
        end
        function calibrationRejectsDifferentBehaviorPolicy(t)
            [s,d]=calibrationFixture(); d.action=d.action+single(0.1);
            t.verifyError(@()rl_td3_preview_learner('calibrate_critics',s,d,1), ...
                'PFCS:RLPreview:CalibrationPolicy');
        end
        function calibrationEnforcesCumulativeBudget(t)
            [s,d]=calibrationFixture();
            [s,~]=rl_td3_preview_learner('calibrate_critics',s,d,1);
            s.calibration_optimizer.step=3000;
            t.verifyError(@()rl_td3_preview_learner('calibrate_critics',s,d,1), ...
                'PFCS:RLPreview:CalibrationBudget');
        end
        function expertIgnoresPostEndResetButPreservesBoundary(t)
            cfg=rl_td3_preview_config();
            run=teacherFixture();
            [batch,audit]=rl_td3_preview_transitions(run,cfg,true);
            t.verifyEqual(size(batch.obs),[12,2]);
            t.verifyEqual(audit.raw_ticks-audit.retained_ticks,1);
            t.verifyEqual(audit.last_retained_time_s,0.4,'AbsTol',1e-12);
            t.verifyEqual(double(batch.action),repmat(0.04/cfg.action_step_rad,1,2),'AbsTol',1e-6);
            t.verifyEqual(batch.done,[false,true]);
        end
        function expertRejectsRateViolationBeforePathEnd(t)
            cfg=rl_td3_preview_config();
            run=teacherFixture();
            run.logs.applied.values(2)=0.20;
            t.verifyError(@()rl_td3_preview_transitions(run,cfg,true), ...
                'PFCS:RLPreview:TeacherRate');
        end
        function expertObservationsDoNotDependOnTruthOrMheStates(t)
            cfg=rl_td3_preview_config();
            run=teacherFixture();
            expected=rl_td3_preview_transitions(run,cfg,true);
            run.logs.truth=NaN; run.logs.mhe=Inf;
            actual=rl_td3_preview_transitions(run,cfg,true);
            t.verifyEqual(actual,expected);
        end
        function incrementAndSaturationKeepRequestedAction(t)
            c = rl_td3_preview_config();
            [u,a] = rl_td3_preview_action(1,0,c);
            t.verifyEqual(u,deg2rad(3.2),'AbsTol',1e-12);
            t.verifyEqual(a,1);
            [u,a] = rl_td3_preview_action(1,c.action_upper_rad,c);
            t.verifyEqual(u,c.action_upper_rad);
            t.verifyEqual(a,1); % Saturation does not rewrite replay action.
        end
        function previewSeesUpcomingTurnWithoutTruth(t)
            c = rl_td3_preview_config();
            p = rl_td3_build_path('turn_left');
            sensor = [1;18;0;0;1;0;0;0;0;0;0;0];
            [o,~,~,enabled] = rl_td3_preview_observation(sensor,p,[], ...
                reference_config(),c,0,0,false);
            t.verifyTrue(enabled);
            t.verifySize(o,[12,1]);
            t.verifyEqual(o(7),0,'AbsTol',1e-12);
            t.verifyGreaterThan(o(12),0);
        end
        function historyUsesOnlyPreviousMeasurement(t)
            c = rl_td3_preview_config();
            p = rl_td3_build_path('straight');
            sensor = [1;2;0;0;1;0;0;0.03;0;0;0;0];
            [o,~,~,~] = rl_td3_preview_observation(sensor,p,[], ...
                reference_config(),c,0.10,0.01,true);
            t.verifyEqual(o(8),0.10/c.action_upper_rad,'AbsTol',1e-12);
            t.verifyEqual(o(9),0.02/c.action_step_rad,'AbsTol',1e-12);
        end
        function rewardDoesNotTerminateTruncationOrPenalizeTurningItself(t)
            c = rl_td3_preview_config();
            o = zeros(12,1); o(3)=1/c.scale.vx_m_s;
            [r,d] = rl_td3_preview_reward(o,0.2,0,0,false,false,c);
            t.verifyFalse(d); t.verifyEqual(r,1,'AbsTol',1e-12);
            o(5)=0.1/c.scale.yaw_rate_rad_s;
            o(4)=-c.velocity_to_control_point_m*0.1/c.scale.vy_m_s;
            [r,d] = rl_td3_preview_reward(o,0.2,0,0,false,false,c);
            t.verifyFalse(d); t.verifyEqual(r,1,'AbsTol',1e-12);
            [r,d] = rl_td3_preview_reward(o,0.2,0,0,false,true,c);
            t.verifyTrue(d); t.verifyEqual(r,-39,'AbsTol',1e-12);
        end
        function td3UpdatesTwinsAndSavesResumableState(t)
            c = rl_td3_preview_config();
            c.learn.batch_size = 8;
            s = rl_td3_preview_learner('create',c);
            d = struct('obs',randn(12,16,'single')/10, ...
                'next',randn(12,16,'single')/10,'action',zeros(1,16,'single'), ...
                'reward',ones(1,16,'single'),'done',false(1,16), ...
                'applied',zeros(1,16,'single'),'expert',true(1,16));
            s = rl_td3_preview_learner('append',s,d);
            before = s.actor.Learnables.Value;
            [s,loss] = rl_td3_preview_learner('update',s,d,2);
            t.verifyEqual(s.step,2); t.verifyEqual(s.actor_step,1);
            t.verifyTrue(all(isfinite(loss(:,1:2)),'all'));
            t.verifyNotEmpty(s.actor_m); t.verifyNotEmpty(s.critic1_v);
            t.verifyNotEqual(s.actor.Learnables.Value,before);
            t.verifyEqual(size(s.replay.obs,2),16);
            d.expert(:)=false;
            t.verifyError(@()rl_td3_preview_learner('sample_expert',d,8), ...
                'PFCS:RLPreview:ExpertOnly');
        end
        function replayTimeLimitIsNotTerminalAndHasNoTruthInput(t)
            cfg=rl_td3_preview_config();
            path=rl_td3_build_path('straight');
            time=[0;0.2;0.4];
            command=[0.01;0.02;0.03];
            obs=zeros(3,12);
            obs(:,3)=0.5;
            obs(:,8)=[0;0.01;0.02]/cfg.action_upper_rad;
            c=zeros(3,30);c(:,3)=[2;2.2;2.4];c(:,5)=1;c(:,11)=1;c(:,13)=command;
            sensor=zeros(3,12);sensor(:,1)=1;sensor(:,5)=1;
            log=@(values)struct('t',time,'values',values);
            run=struct('path',path,'refCfg',reference_config(), ...
                'logs',struct('controller',log(c),'sensor',log(sensor), ...
                'applied',log(command),'policy_trace', ...
                log([obs,repmat(0.01/cfg.action_step_rad,3,1),command])), ...
                'termination',struct('logical_time_s',0.4, ...
                'logical_reason',"TIME_HORIZON_REACHED"));
            batch=rl_td3_preview_transitions(run,cfg,false);
            t.verifyEqual(size(batch.obs,2),2);
            t.verifyFalse(any(batch.done));
            t.verifyEqual(batch.action,repmat(single(0.01/cfg.action_step_rad),1,2));
            run.termination.logical_reason="REFERENCE_INVALID";
            run.logs.controller.values(end,5)=0;
            batch=rl_td3_preview_transitions(run,cfg,false);
            t.verifyEqual(batch.done,[false,true]);
            t.verifyLessThan(batch.reward(end),-30);
        end
    end
end

function [s,b]=jointFixture()
[s,d]=boundedFixture(); s=rl_td3_preview_learner('joint_init',s,d);
b=struct('obs',d.obs,'next',d.obs,'action',d.action,'reward',ones(1,6,'single'), ...
    'done',[false(1,5),true],'applied',zeros(1,6,'single'),'expert',false(1,6));
s=rl_td3_preview_learner('joint_append',s,b,"TRAIN");
end

function [s,d]=boundedFixture()
[s,d]=pairedFixture();
for name=["critic1","critic2"]
    net=s.(name); t=net.Learnables;
    for k=1:height(t)
        v=zeros(size(extractdata(t.Value{k})),'single');
        if t.Layer(k)=="hidden1" && t.Parameter(k)=="Weights",v(1,end)=1;end
        if t.Layer(k)=="hidden1" && t.Parameter(k)=="Bias",v(1)=2;end
        if t.Layer(k)=="hidden2" && t.Parameter(k)=="Weights",v(1,1)=1;end
        if t.Layer(k)=="output" && t.Parameter(k)=="Weights",v(1)=1;end
        net.Learnables.Value{k}=dlarray(v);
    end
    s.(name)=net;
end
d.returns(3)=9; d.returns(5)=11;
end

function [s,d]=pairedFixture()
old=rng; cleanup=onCleanup(@()rng(old)); %#ok<NASGU>
rng(2026091901,'twister');
c=rl_td3_preview_config(); c.learn.batch_size=8;
s=rl_td3_preview_learner('create',c);
obs=zeros(12,6,'single'); obs(3,:)=.4;
a=extractdata(predict(s.actor,dlarray(obs,'CB')));
a(3)=a(3)-single(.05); a(5)=a(5)+single(.05);
d=struct('role',"TRAIN",'obs',obs,'action',a,'returns',[10,8,12,9,8,7], ...
    'time',[0,.2,0,.2,0,.2],'intervened',[false,false,true,false,true,false], ...
    'pairs',struct('base_index',[1,1],'alt_index',[3,5]));
end

function expected=pairedExpectedLoss(net,d,detail)
q=double(extractdata(predict(net,dlarray([d.obs;d.action],'CB'))));
i=double(detail.absolute_indices(1,:)); p=d.pairs; scale=detail.scales;
absolute=mean(((q(i)-d.returns(i))/scale.return_scale).^2);
relative=mean(((q(p.alt_index)-q(p.base_index)- ...
    (d.returns(p.alt_index)-d.returns(p.base_index)))/scale.difference_scale).^2);
expected=[absolute+relative,absolute,relative];
end


function [s,d,expert]=microFixture()
cfg=rl_td3_preview_config(); cfg.learn.batch_size=8;
s=rl_td3_preview_learner('create',cfg);
obs=zeros(12,16,'single'); obs(1,1:4)=0.3; obs(1,5:8)=-0.3; obs(3,:)=0.4;
d=struct('obs',obs,'next',obs,'action',zeros(1,16,'single'), ...
    'reward',ones(1,16,'single'),'done',false(1,16), ...
    'applied',zeros(1,16,'single'),'expert',false(1,16));
expert=d; expert.expert(:)=true;
s.step=300; s.actor_step=50; s.actor_m=1; s.critic1_v=1;
end

function [s,d]=calibrationFixture()
c=rl_td3_preview_config(); c.learn.batch_size=8;
s=rl_td3_preview_learner('create',c);
obs=zeros(12,16,'single'); obs(3,:)=0.4;
actions=extractdata(predict(s.actor,dlarray(obs,'CB')));
d=struct('obs',obs,'action',actions,'returns',10*ones(1,16), 'role',"TRAIN");
end

function run=teacherFixture()
time=[0;0.2;0.4;0.6]; command=[0.04;0.08;0.12;0];
path=rl_td3_build_path('straight'); refCfg=reference_config();
progress=[58;59;60;60];
c=zeros(4,30); c(:,3)=progress; c(:,5)=1; c(:,11)=1; c(:,13)=command;
sensor=zeros(4,12); sensor(:,1)=1; sensor(:,2)=progress; sensor(:,5)=1;
log=@(values)struct('t',time,'values',values);
run=struct('path',path,'refCfg',refCfg, ...
    'logs',struct('controller',log(c),'sensor',log(sensor),'applied',log(command)), ...
    'termination',struct('logical_time_s',0.4,'logical_reason',"PATH_END_REACHED"));
end
