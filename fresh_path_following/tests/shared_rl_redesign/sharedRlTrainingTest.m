classdef sharedRlTrainingTest < matlab.unittest.TestCase
    % Synthetic fixtures only. No Plant and no production checkpoint updates.
    properties
        cfg
        state
        ctx
        measured
        transition
    end
    methods (TestMethodSetup)
        function fixture(t)
            old=rng; t.addTeardown(@()rng(old));
            t.cfg=shared_rl.config(); t.cfg.network.memory=4; t.cfg.network.hidden=8;
            t.state=shared_rl.learner("init",t.cfg);
            t.ctx=struct('cfg',t.cfg,'policy',shared_rl.policy("create",t.state), ...
                'purpose',"INTEGRATION_DIAGNOSTIC",'mode',"STANDALONE", ...
                'reference',reference_config(),'path',rl_td3_build_path("straight"), ...
                'vref',1.25,'arbiter',shared_rl.arbitration("empty"));
            t.measured=sharedRlCollectorTest.records(t.ctx);
            items=shared_rl.transitions(t.measured,t.ctx,"synthetic_fixture","TIME_LIMIT");
            tr=items{1}; tr.role="TRAIN"; tr.origin="SYNTHETIC"; t.transition=tr;
        end
    end
    methods (Test)
        function equalSampleAndChannelCountPreservesTimeRows(t)
            time=(0:29)'*.2; values=zeros(30,30);
            values(:,1)=.45-time/100; values(:,7)=1; values(:,13)=time/100;
            raw=struct('time',time,'signals',struct('values',values,'dimensions',30));
            decoded=shared_rl.collect("decode_log",raw,30);
            t.verifyEqual(decoded.values(:,13),time/100,'AbsTol',1e-12);
            t.verifyEqual(decoded.values(:,1),.45-time/100,'AbsTol',1e-12);
            t.verifyEqual(decoded.values(:,7),ones(30,1));
            t.verifyEqual(decoded.values(:,10),zeros(30,1));
        end
        function pilotIsInactiveByDefault(t)
            p=run_shared_rl_training_pilot();
            t.verifyFalse(p.approved); t.verifyFalse(p.conclusion_allowed);
            t.verifyError(@()shared_rl.protocol("pilot_validate",p),'SharedRL:NotApproved');
        end
        function budgetCannotBeExtended(t)
            p=sharedRlTrainingTest.approvedFixture(); p.td_critic_updates=1201;
            t.verifyError(@()shared_rl.protocol("pilot_validate",p),'SharedRL:Budget');
        end
        function fixedScheduleHasOnlyDeclaredCases(t)
            p=sharedRlTrainingTest.approvedFixture(); shared_rl.protocol("pilot_validate",p);
            t.verifyNumElements(p.cases,20); t.verifyEqual(sum([p.cases.duration]),840);
            t.verifyEqual(sum(string({p.cases.phase})=="TEACHER"),4);
            t.verifyEqual(sum(string({p.cases.phase})=="TD3"),8);
            t.verifyEqual(sum(string({p.cases.role})=="EVALUATION"),8);
            t.verifyEqual([p.cases(13:16).seed],repmat(2026101341,1,4));
            t.verifyEqual([p.cases(17:20).seed],repmat(2026101342,1,4));
            t.verifyFalse(any([p.cases.ey]==.4));
        end
        function warmstartHasItsOwnCounter(t)
            s=shared_rl.learner("warmstart",t.state,{t.transition});
            p=shared_rl.policy("create",s);
            t.verifyEqual(s.warmstart_updates,1); t.verifyEqual(s.actor_updates,0);
            t.verifyEqual(s.actor_optimizer_steps,1); t.verifyEqual(s.critic_updates,0);
            t.verifyEqual(p.status,"SYNTHETIC_FIXTURE");
            t.verifyError(@()shared_rl.policy("validate",p,"EVALUATION"),'SharedRL:PolicyStatus');
        end
        function pretrainedMetadataIsNotInitialization(t)
            s=t.state; s.origin="TRAIN_ROLLOUT"; s.warmstart_updates=1; s.actor_optimizer_steps=1;
            p=shared_rl.policy("create",s);
            t.verifyEqual(p.status,"PRETRAINED_EXPLORATORY");
            shared_rl.policy("validate",p,"EVALUATION");
            t.verifyError(@()shared_rl.policy("validate",p,"INTEGRATION_DIAGNOSTIC"),'SharedRL:PolicyStatus');
        end
        function criticPreheatFreezesActorAndTracksTargets(t)
            before=shared_rl.learner("warmstart",t.state,{t.transition});
            [after,d]=shared_rl.learner("critic_preheat",before,{t.transition});
            t.verifyEqual(after.actor,before.actor); t.verifyEqual(after.target_actor,before.target_actor);
            t.verifyEqual(after.critic_preheat_updates,1); t.verifyEqual(after.critic_updates,1);
            t.verifyEqual(after.actor_updates,0); t.verifyFalse(d.actor_updated);
            expected=(1-t.cfg.learn.tau)*extractdata(before.target_q1.out)+t.cfg.learn.tau*extractdata(after.q1.out);
            t.verifyEqual(extractdata(after.target_q1.out),expected,'AbsTol',1e-7);
        end
        function tdDelayExcludesPreheatSteps(t)
            a=shared_rl.learner("critic_preheat",t.state,{t.transition});
            [b,one]=shared_rl.learner("update",a,{t.transition});
            [c,two]=shared_rl.learner("update",b,{t.transition});
            t.verifyFalse(one.actor_updated); t.verifyTrue(two.actor_updated);
            t.verifyEqual(c.actor_updates,1); t.verifyEqual(c.critic_updates,3);
            t.verifyEqual(c.critic_preheat_updates,1);
        end
        function unknownTerminalDoesNotEvaluateSuccessor(t)
            tr=t.transition; tr.terminated=true; tr.truncated=false; tr.next_valid=false; tr.next=[];
            [a,d]=shared_rl.learner("update",t.state,{tr});
            [b,e]=shared_rl.learner("update",a,{tr});
            t.verifyEqual(d.target,double(single(tr.reward)),'AbsTol',1e-7);
            t.verifyEqual(e.target,double(single(tr.reward)),'AbsTol',1e-7);
            t.verifyTrue(isfinite(e.actor_loss)); t.verifyEqual(b.actor_updates,1);
        end
        function unknownTerminalCannotCarryInventedNext(t)
            tr=t.transition; tr.terminated=true; tr.next_valid=false;
            t.verifyError(@()shared_rl.replay("validate",tr,t.cfg),'SharedRL:Termination');
        end
        function mixedBatchOnlyContainsKnownNonterminalSuccessors(t)
            tr=t.transition; tr.terminated=true; tr.next_valid=false; tr.next=[];
            b=shared_rl.replay("batch",{tr,t.transition},t.cfg);
            t.verifyEqual(b.next_indices,2); t.verifyEqual(size(b.next.history,3),1);
            t.verifyNumElements(b.reward,2);
        end
        function trainingFailureRetainsLastActionWithoutNext(t)
            ctx=t.ctx; ctx.purpose="TRAIN"; measured=t.measured; measured.trace.values(end,4)=0;
            [items,r]=shared_rl.transitions(measured,ctx,"synthetic_builder_fixture","REFERENCE_FAILURE");
            t.verifyNumElements(items,2); t.verifyTrue(items{end}.terminated);
            t.verifyFalse(items{end}.next_valid); t.verifyEmpty(items{end}.next);
            t.verifyFalse(r.terminal_transition_missing); t.verifyEqual(r.unknown_successors_fabricated,0);
            t.verifyLessThanOrEqual(items{end}.reward,-t.cfg.reward.failure);
        end
        function failureBetweenTicksBelongsToLastExecutedCommand(t)
            ctx=t.ctx; ctx.purpose="TRAIN";
            items=shared_rl.transitions(t.measured,ctx,"synthetic_late_fixture","PLANT_INVALID",.45);
            t.verifyNumElements(items,3); t.verifyEqual(items{3}.tick,2);
            t.verifyFalse(items{2}.terminated); t.verifyFalse(items{2}.truncated);
            t.verifyTrue(items{3}.terminated); t.verifyEmpty(items{3}.next);
        end
        function evaluationCannotReachLearner(t)
            ctx=t.ctx; ctx.purpose="EVALUATION";
            items=shared_rl.transitions(t.measured,ctx,"synthetic_evaluation_fixture","TIME_LIMIT");
            t.verifyError(@()shared_rl.learner("warmstart",t.state,items),'SharedRL:Split');
        end
        function evaluationOriginSurvivesRoleRelabelling(t)
            ctx=t.ctx; ctx.purpose="EVALUATION";
            items=shared_rl.transitions(t.measured,ctx,"synthetic_evaluation_fixture","TIME_LIMIT");
            tr=items{1}; tr.role="TRAIN";
            t.verifyError(@()shared_rl.replay("validate",tr,t.cfg),'SharedRL:Origin');
        end
        function explorationIsIndependentOfGlobalRandomState(t)
            ctx=t.ctx; ctx.purpose="TRAIN"; ctx.exploration_std=.15; ctx.exploration_seed=2026101321;
            rng(1); one=sharedRlCollectorTest.records(ctx); rng(999);
            before=rng; two=sharedRlCollectorTest.records(ctx); after=rng;
            t.verifyEqual(one,two); t.verifyEqual(before,after);
            t.verifyGreaterThan(max(abs(one.trace.values(:,6)-t.measured.trace.values(:,6))),.001);
        end
        function scenarioUsesDeclaredControlPointInitialState(t)
            s=shared_rl.learner("init",shared_rl.config()); p=shared_rl.policy("create",s);
            declaration=shared_rl.protocol("pilot_draft"); spec=declaration.cases(3);
            [ctx,v,source]=shared_rl.scenario("FUSION",p,spec);
            x=v.plant.x0;
            t.verifyEqual(x(1)+2.6*cos(x(3)),2,'AbsTol',1e-12);
            t.verifyEqual(x(2)+2.6*sin(x(3)),.6,'AbsTol',1e-12);
            t.verifyEqual(x(3),deg2rad(3),'AbsTol',1e-12);
            t.verifyTrue(source.physical_parameters_unchanged); t.verifyFalse(isfield(ctx,'plant'));
            t.verifyEqual(v.role,"TRAIN"); t.verifyTrue(ctx.force_mpc_only);
        end
        function unlistedScenarioRejectedBeforeLoadingConfiguration(t)
            p=shared_rl.protocol("pilot_draft"); spec=p.cases(1); spec.seed=1;
            t.verifyError(@()shared_rl.scenario("FUSION",t.ctx.policy,spec),'SharedRL:Scope');
        end
    end
    methods (Static)
        function p=approvedFixture()
            p=shared_rl.protocol("pilot_draft"); p.approved=true; p.approval_record="synthetic protocol test only";
        end
    end
end
