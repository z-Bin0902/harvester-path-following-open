classdef sharedRlRedesignTest < matlab.unittest.TestCase
    % Synthetic sensor sequences only. No Plant, checkpoint load or rollout.
    properties
        c
        s
        ctx
    end
    properties (TestParameter)
        previous={-deg2rad(32),-deg2rad(31),0,deg2rad(31),deg2rad(32)}
        request={-2,-1,0,1,2}
    end
    methods (TestMethodSetup)
        function fixture(t)
            old=rng; t.addTeardown(@()rng(old)); rng(101,'twister');
            t.c=shared_rl.config(); t.c.network.memory=4; t.c.network.hidden=8;
            t.c.learn.capacity=8; t.c.learn.batch_size=2;
            t.s=shared_rl.learner("init",t.c); t.s.origin="SYNTHETIC";
            t.ctx=struct('cfg',t.c,'policy',shared_rl.policy("create",t.s), ...
                'purpose',"SYNTHETIC_TEST",'reference',reference_config(), ...
                'path',rl_td3_build_path("straight"),'vref',1.25, ...
                'arbiter',shared_rl.arbitration("empty"));
        end
    end
    methods (Test)
        function physicalActionBounds(t,previous,request)
            [u,a]=shared_rl.action(request,previous,t.c);
            t.verifyLessThanOrEqual(abs(u),t.c.command_max+1e-12);
            t.verifyLessThanOrEqual(abs(u-previous),t.c.step+1e-12);
            t.verifyEqual(a,(u-previous)/t.c.step,'AbsTol',1e-12);
        end
        function historyCausalAndZeroPadded(t)
            [m,o]=t.firstOutput();
            t.verifyEqual(o.observation.mask,[zeros(1,10,'single'),single(1)]);
            t.verifyEqual(o.observation.history(:,1:10),zeros(13,10,'single'));
            t.verifyEqual(m.previous,0,'AbsTol',1e-12);
            t.verifyNotEmpty(m.pending);
        end
        function observationRejectsExtraInformation(t)
            [~,o]=t.firstOutput(); x=o.observation; x.truth=1;
            t.verifyError(@()shared_rl.validate_observation(x,t.c),'SharedRL:Observation');
        end
        function committedActualCommandEntersNextObservation(t)
            [m,o]=t.fusedOutput(); m=shared_rl.runtime("commit",t.ctx,m,0);
            input=t.input(1); [~,next]=shared_rl.runtime("outputs",t.ctx,m,input);
            t.verifyEqual(m.previous,o.command,'AbsTol',1e-12);
            t.verifyEqual(double(next.observation.previous),o.command,'AbsTol',1e-7);
            t.verifyEqual(double(next.observation.history(9,end))*t.c.command_max,o.command,'AbsTol',1e-7);
        end
        function sameActorSameHistorySameCandidate(t)
            [~,one]=t.firstOutput(); [~,two]=t.fusedOutput();
            t.verifyEqual(one.observation,two.observation);
            t.verifyEqual(one.request,two.request,'AbsTol',1e-12);
            t.verifyEqual(one.rl_command,two.rl_command,'AbsTol',1e-12);
            t.verifyEqual(one.policy_id,two.policy_id);
            t.verifyNotEqual(one.command,two.command);
        end
        function inferenceLeavesParametersFrozen(t)
            before=t.ctx.policy.identity; t.firstOutput();
            after=shared_rl.fingerprint(struct('actor',t.ctx.policy.actor,'cfg',t.ctx.cfg));
            t.verifyEqual(before,after);
            t.verifyEqual(t.s.actor_updates,0);
        end
        function independentRunsDoNotShareMemory(t)
            [one,~]=t.firstOutput(); one=shared_rl.runtime("commit",t.ctx,one,0);
            other=shared_rl.runtime("init",t.ctx);
            t.verifyEqual(other.next_tick,0); t.verifyEqual(one.next_tick,1);
            t.verifyEqual(other.mask,zeros(1,11));
        end
        function repeatedOutputsAndCommitAreIdempotent(t)
            [m,o]=t.firstOutput(); bad=t.input(0); bad.sensor(:)=NaN;
            [again,copy]=shared_rl.runtime("outputs",t.ctx,m,bad);
            committed=shared_rl.runtime("commit",t.ctx,again,0);
            twice=shared_rl.runtime("commit",t.ctx,committed,0);
            t.verifyEqual(copy,o); t.verifyEqual(again,m); t.verifyEqual(twice,committed);
        end
        function rejectsSkippedTick(t)
            m=shared_rl.runtime("init",t.ctx); input=t.input(1);
            t.verifyError(@()shared_rl.runtime("outputs",t.ctx,m,input),'SharedRL:Tick');
        end
        function rejectsMpcPredecessorMismatch(t)
            m=shared_rl.runtime("init",t.ctx); input=t.fusionInput(); input.mpc_previous=.1;
            t.verifyError(@()shared_rl.runtime("outputs",t.ctx,m,input),'SharedRL:History');
        end
        function rejectsInadmissibleMpcCandidate(t)
            m=shared_rl.runtime("init",t.ctx); input=t.fusionInput(); input.mpc_command=1;
            t.verifyError(@()shared_rl.runtime("outputs",t.ctx,m,input),'SharedRL:MPCCandidate');
        end
        function disabledReturnStillRespectsRate(t)
            m=shared_rl.runtime("init",t.ctx); m.previous=deg2rad(30);
            input=t.input(0); input.sensor(1)=0;
            [~,o]=shared_rl.runtime("outputs",t.ctx,m,input);
            t.verifyEqual(o.command,deg2rad(26.8),'AbsTol',1e-12);
            t.verifyFalse(o.enabled);
        end
        function packedCommittedStateRoundtrip(t)
            [m,~]=t.firstOutput(); m=shared_rl.runtime("commit",t.ctx,m,0);
            v=shared_rl.runtime("pack",t.ctx,m); n=shared_rl.runtime("unpack",t.ctx,v);
            t.verifyEqual(shared_rl.runtime("pack",t.ctx,n),v,'AbsTol',1e-12);
        end
        function newTraceIsSelfIdentifying(t)
            [~,o]=t.firstOutput(); [d,v]=shared_rl.trace(o,t.c); schema=shared_rl.schema(t.c);
            t.verifyEqual(v(1),schema.code); t.verifyNumElements(v,schema.width);
            t.verifyEqual(v(schema.observation),double(o.observation.history(:)),'AbsTol',1e-12);
            t.verifyEqual(d(13),o.command,'AbsTol',1e-12);
        end
        function fusionExperienceUsesActualAction(t)
            tr=t.transition("FUSION"); b=shared_rl.replay("batch",{tr},t.c);
            t.verifyEqual(double(b.action),tr.applied_command,'AbsTol',1e-7);
            t.verifyGreaterThan(abs(tr.applied_command-tr.rl_command),1e-4);
        end
        function rejectsCounterfactualActionLabel(t)
            tr=t.transition("FUSION"); tr.applied_command=tr.rl_command;
            t.verifyError(@()shared_rl.replay("validate",tr,t.c),'SharedRL:ActionLabel');
        end
        function rejectsValidationData(t)
            tr=t.transition("STANDALONE"); tr.role="VALIDATION";
            t.verifyError(@()shared_rl.learner("update",t.s,{tr}),'SharedRL:Split');
        end
        function rejectsExtraReplayFields(t)
            tr=t.transition("STANDALONE"); tr.truth=0;
            t.verifyError(@()shared_rl.replay("validate",tr,t.c),'SharedRL:Transition');
        end
        function rejectsUnknownTruncationSuccessor(t)
            tr=t.transition("STANDALONE"); tr.truncated=true; tr.next_valid=false;
            t.verifyError(@()shared_rl.replay("validate",tr,t.c),'SharedRL:Truncation');
        end
        function rejectsCrossEpisodeHistory(t)
            tr=t.transition("STANDALONE"); tr.next.history(1,10)=2;
            t.verifyError(@()shared_rl.replay("validate",tr,t.c),'SharedRL:History');
        end
        function rejectsDuplicateTransition(t)
            tr=t.transition("STANDALONE"); p=shared_rl.replay("init",t.c);
            p=shared_rl.replay("append",p,tr,t.c);
            t.verifyError(@()shared_rl.replay("append",p,tr,t.c),'SharedRL:Duplicate');
        end
        function terminalTargetHasNoBootstrap(t)
            tr=t.transition("STANDALONE"); tr.terminated=true; tr.reward=-4;
            [~,d]=shared_rl.learner("update",t.fixedTargets(),{tr});
            t.verifyEqual(d.target,-4,'AbsTol',1e-7);
        end
        function validTruncationStillBootstraps(t)
            tr=t.transition("STANDALONE"); tr.truncated=true; tr.reward=-4;
            [~,d]=shared_rl.learner("update",t.fixedTargets(),{tr});
            t.verifyEqual(d.target,-4+2*t.c.learn.gamma,'AbsTol',1e-6);
        end
        function delayedActorUpdateAndTargetInterpolation(t)
            tr=t.transition("STANDALONE"); before=t.s;
            [one,d1]=shared_rl.learner("update",before,{tr});
            [two,d2]=shared_rl.learner("update",one,{tr});
            t.verifyFalse(d1.actor_updated); t.verifyTrue(d2.actor_updated);
            t.verifyEqual(shared_rl.fingerprint(one.actor),shared_rl.fingerprint(before.actor));
            t.verifyNotEqual(shared_rl.fingerprint(two.actor),shared_rl.fingerprint(before.actor));
            expected=(1-t.c.learn.tau)*extractdata(before.target_actor.out)+t.c.learn.tau*extractdata(two.actor.out);
            t.verifyEqual(extractdata(two.target_actor.out),expected,'AbsTol',1e-7);
            t.verifyEqual(two.actor_updates,1); t.verifyEqual(two.critic_updates,2);
        end
        function actorGradientMatchesFiniteDifference(t)
            tr=t.transition("STANDALONE"); [g,loss]=shared_rl.learner("gradients",t.s,{tr});
            a=t.s; b=t.s; h=single(.001); a.actor.bo=a.actor.bo+h; b.actor.bo=b.actor.bo-h;
            [~,plus]=shared_rl.learner("gradients",a,{tr}); [~,minus]=shared_rl.learner("gradients",b,{tr});
            t.verifyTrue(isfinite(loss));
            t.verifyEqual(double(extractdata(g.bo)),(plus-minus)/(2*double(h)),'AbsTol',2e-4);
        end
        function syntheticUpdatesNeverQualifyForEvaluation(t)
            tr=t.transition("STANDALONE"); s=shared_rl.learner("update",t.s,{tr});
            s=shared_rl.learner("update",s,{tr}); p=shared_rl.policy("create",s);
            t.verifyEqual(p.status,"SYNTHETIC_FIXTURE");
            t.verifyError(@()shared_rl.policy("validate",p,"EVALUATION"),'SharedRL:PolicyStatus');
        end
        function actorParameterTamperIsRejected(t)
            p=t.ctx.policy; p.actor.bo=p.actor.bo+1;
            t.verifyError(@()shared_rl.policy("validate",p,"SYNTHETIC_TEST"),'SharedRL:PolicyIdentity');
        end
        function rewardPenalizesReversalAndBias(t)
            [smooth,~]=shared_rl.reward(0,0,.02,0,.02,false,false,t.c);
            [reverse,~]=shared_rl.reward(0,0,-.02,0,.02,false,false,t.c);
            [biased,~]=shared_rl.reward(.1,0,.02,0,.02,false,false,t.c);
            t.verifyGreaterThan(smooth,reverse); t.verifyGreaterThan(smooth,biased);
        end
        function untrainedArbiterUsesMpc(t)
            [~,o]=t.fusedOutput();
            t.verifyEqual(o.alpha,0,'AbsTol',1e-12); t.verifyEqual(o.reason,"UNTRAINED");
            t.verifyEqual(o.command,o.mpc_command,'AbsTol',1e-12);
        end
        function gainEvaluatorSelectsOnlyResolvedGain(t)
            d=t.gainData(-1); model=shared_rl.arbitration("fit",d,t.c);
            [a,detail]=shared_rl.arbitration("select",model,zeros(22,1),0, ...
                t.ctx.policy.identity,t.c,"SYNTHETIC_TEST");
            t.verifyEqual(a,.2,'AbsTol',1e-12); t.verifyEqual(detail.reason,"ESTIMATED_GAIN");
        end
        function negativeContributionReturnsToMpc(t)
            d=t.gainData(1); model=shared_rl.arbitration("fit",d,t.c);
            [a,detail]=shared_rl.arbitration("select",model,zeros(22,1),.8, ...
                t.ctx.policy.identity,t.c,"SYNTHETIC_TEST");
            t.verifyEqual(a,0,'AbsTol',1e-12); t.verifyEqual(detail.reason,"NO_RESOLVED_GAIN");
        end
        function unsupportedContextReturnsToMpc(t)
            model=shared_rl.arbitration("fit",t.gainData(-1),t.c);
            [a,detail]=shared_rl.arbitration("select",model,ones(22,1),.2, ...
                t.ctx.policy.identity,t.c,"SYNTHETIC_TEST");
            t.verifyEqual(a,0,'AbsTol',1e-12); t.verifyEqual(detail.reason,"OUTSIDE_TRAIN_SUPPORT");
        end
        function gainCalibrationCannotUseValidation(t)
            d=t.gainData(-1); d.role="VALIDATION";
            t.verifyError(@()shared_rl.arbitration("fit",d,t.c),'SharedRL:Split');
        end
        function gainFitAndCalibrationGroupsMustBeDisjoint(t)
            d=t.gainData(-1); d.group(:)="same";
            t.verifyError(@()shared_rl.arbitration("fit",d,t.c),'SharedRL:Calibration');
        end
        function gainModelMustMatchSharedActor(t)
            model=shared_rl.arbitration("fit",t.gainData(-1),t.c);
            t.verifyError(@()shared_rl.arbitration("select",model,zeros(22,1),0, ...
                "other",t.c,"SYNTHETIC_TEST"),'SharedRL:ArbitrationIdentity');
        end
        function trainingEntryIsInactiveByDefault(t)
            draft=run_shared_rl_training();
            t.verifyFalse(draft.approved); t.verifyEqual(draft.max_environment_steps,0);
            t.verifyEmpty(draft.scenarios); t.verifyFalse(draft.conclusion_allowed);
        end
        function unapprovedTrainingCannotCallCollector(t)
            draft=run_shared_rl_training();
            t.verifyError(@()run_shared_rl_training("train",draft,@sharedRlRedesignTest.forbiddenCollector), ...
                'SharedRL:NotApproved');
        end
        function productionNetworkHasDeclaredMemoryWindow(t)
            c=shared_rl.config(); [a,~,~]=shared_rl.networks("initialize",c);
            [~,o]=t.firstOutput(); result=shared_rl.networks("actor",a,o.observation,c);
            t.verifySize(a.Uz,[64,64]); t.verifyEqual(c.history_length,11);
            t.verifyTrue(all(isfinite(extractdata(result))));
        end
        function adaptersResolveWithoutLoadingSimulink(t)
            t.verifyNotEmpty(which('shared_rl_controller_sfun'));
            t.verifyNotEmpty(which('shared_rl_fusion_controller_sfun'));
            t.verifyNotEmpty(which('shared_rl.fusion_runtime'));
            t.verifyFalse(bdIsLoaded('shared_rl_verification_model_never_created'));
        end
    end
    methods (Access=private)
        function input=input(~,tick)
            input=struct('tick',double(tick),'sensor',[1;2+.25*tick;.4;0;1.25;0;0;0;1.25;0;0;0], ...
                'mode',"STANDALONE");
        end
        function input=fusionInput(t)
            input=t.input(0); input.mode="FUSION"; input.mpc_command=.02;
            input.mpc_previous=0; input.healthy=true; input.force_mpc_only=false;
        end
        function [m,o]=firstOutput(t)
            m=shared_rl.runtime("init",t.ctx); [m,o]=shared_rl.runtime("outputs",t.ctx,m,t.input(0));
        end
        function [m,o]=fusedOutput(t)
            m=shared_rl.runtime("init",t.ctx); [m,o]=shared_rl.runtime("outputs",t.ctx,m,t.fusionInput());
        end
        function tr=transition(t,mode)
            if mode=="FUSION", [m,o]=t.fusedOutput(); else, [m,o]=t.firstOutput(); end
            m=shared_rl.runtime("commit",t.ctx,m,0);
            [~,n]=shared_rl.runtime("outputs",t.ctx,m,t.input(1));
            tr=struct('role',"TRAIN",'origin',"SYNTHETIC",'episode_id',"fixture",'tick',0, ...
                'obs',o.observation,'next',n.observation,'requested_action',o.request, ...
                'rl_command',o.rl_command,'mpc_command',o.mpc_command,'alpha',o.alpha, ...
                'applied_command',o.command,'reward',-.1,'terminated',false,'truncated',false, ...
                'next_valid',true,'mode',mode,'policy_id',o.policy_id);
        end
        function s=fixedTargets(t)
            s=t.s; s.cfg.learn.target_noise=0;
            s.target_q1.out=s.target_q1.out*0; s.target_q1.bo=dlarray(single(2));
            s.target_q2.out=s.target_q2.out*0; s.target_q2.bo=dlarray(single(3));
        end
        function d=gainData(t,signValue)
            a=[.2,.4,.6,.8,1]; a=[a,a];
            d=struct('role',"TRAIN",'origin',"SYNTHETIC",'actor_id',t.ctx.policy.identity, ...
                'reward_id',shared_rl.fingerprint(t.c.reward),'continuation',t.c.arbitration.continuation, ...
                'horizon_steps',t.c.arbitration.horizon_steps,'context',zeros(22,10), ...
                'alpha',a,'delta_cost',signValue*a, ...
                'group',[repmat("fit",1,5),repmat("cal",1,5)], ...
                'partition',[repmat("FIT",1,5),repmat("CALIBRATION",1,5)]);
        end
    end
    methods (Static)
        function result=forbiddenCollector(varargin) %#ok<STOUT,INUSD>
            error('SharedRL:CollectorCalled','An unapproved collector must never execute.');
        end
    end
end
