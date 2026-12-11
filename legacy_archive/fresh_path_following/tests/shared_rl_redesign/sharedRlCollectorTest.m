classdef sharedRlCollectorTest < matlab.unittest.TestCase
    % No Plant simulation here. Only the approved entry runs two trajectories.
    properties
        ctx
        state
        measured
    end
    methods (TestMethodSetup)
        function fixture(t)
            cfg=shared_rl.config(); t.state=shared_rl.learner("init",cfg);
            t.ctx=struct('cfg',cfg,'policy',shared_rl.policy("create",t.state), ...
                'purpose',"INTEGRATION_DIAGNOSTIC",'mode',"STANDALONE", ...
                'reference',reference_config(),'path',rl_td3_build_path("straight"), ...
                'vref',1.25,'arbiter',shared_rl.arbitration("empty"));
            t.measured=sharedRlCollectorTest.records(t.ctx);
        end
    end
    methods (Test)
        function initializedPolicyCanRunDiagnosticOnly(t)
            shared_rl.policy("validate",t.ctx.policy,t.ctx.purpose);
            t.verifyError(@()shared_rl.policy("validate",t.ctx.policy,"EVALUATION"),'SharedRL:PolicyStatus');
        end
        function syntheticPolicyCannotRunPlantDiagnostic(t)
            state=t.state; state.origin="SYNTHETIC"; p=shared_rl.policy("create",state);
            t.verifyError(@()shared_rl.policy("validate",p,t.ctx.purpose),'SharedRL:PolicyStatus');
        end
        function learnedPolicyCannotMasqueradeAsInitialization(t)
            p=t.ctx.policy; p.status="TRAINED_EXPLORATORY"; p.actor_updates=1;
            t.verifyError(@()shared_rl.policy("validate",p,t.ctx.purpose),'SharedRL:PolicyStatus');
        end
        function diagnosticTransitionsCannotEnterLearner(t)
            items=shared_rl.transitions(t.measured,t.ctx,"fixture","TIME_LIMIT");
            t.verifyError(@()shared_rl.learner("update",t.state,items),'SharedRL:Split');
        end
        function roleRelabellingStillRejectsDiagnosticOrigin(t)
            items=shared_rl.transitions(t.measured,t.ctx,"fixture","TIME_LIMIT");
            item=items{1}; item.role="TRAIN";
            t.verifyError(@()shared_rl.replay("validate",item,t.ctx.cfg),'SharedRL:Origin');
        end
        function finalSampleIsSuccessorNotAnExtraTransition(t)
            [items,r]=shared_rl.transitions(t.measured,t.ctx,"fixture","TIME_LIMIT");
            t.verifyNumElements(items,2); t.verifyTrue(items{2}.truncated);
            t.verifyFalse(items{2}.terminated); t.verifyFalse(items{1}.truncated);
            t.verifyTrue(r.last_command_has_no_successor);
        end
        function successorContainsExecutedAction(t)
            items=shared_rl.transitions(t.measured,t.ctx,"fixture","TIME_LIMIT");
            t.verifyEqual(double(items{1}.next.previous),items{1}.applied_command,'AbsTol',1e-7);
            t.verifyEqual(items{1}.applied_command,t.measured.trace.values(1,10),'AbsTol',1e-12);
            t.verifyEqual(items{1}.tick,0);
        end
        function rewardUsesSuccessorMeasurementAndCurrentCommand(t)
            items=shared_rl.transitions(t.measured,t.ctx,"fixture","TIME_LIMIT"); item=items{1};
            ey=double(item.next.history(1,end))*t.ctx.cfg.scale.ey;
            course=atan2(double(item.next.history(12,end)),double(item.next.history(13,end)));
            expected=shared_rl.reward(ey,course,item.applied_command, ...
                t.measured.trace.values(1,11),t.measured.trace.values(1,13),false,false,t.ctx.cfg);
            t.verifyEqual(item.reward,expected,'AbsTol',1e-12);
        end
        function completedPathTerminatesWithoutTruncation(t)
            items=shared_rl.transitions(t.measured,t.ctx,"fixture","PATH_END");
            t.verifyTrue(items{end}.terminated); t.verifyFalse(items{end}.truncated);
        end
        function missingSampleIsRejected(t)
            measured=t.measured; measured.sensor.t(2)=.21;
            t.verifyError(@()shared_rl.transitions(measured,t.ctx,"fixture","TIME_LIMIT"),'SharedRL:Alignment');
        end
        function truthChannelIsRejected(t)
            measured=t.measured; measured.truth=measured.sensor;
            t.verifyError(@()shared_rl.transitions(measured,t.ctx,"fixture","TIME_LIMIT"),'SharedRL:MeasurementOnly');
        end
        function unknownSuccessorIsNeverFabricated(t)
            measured=t.measured; measured.trace.values(end,4)=0;
            [items,r]=shared_rl.transitions(measured,t.ctx,"fixture","REFERENCE_FAILURE");
            t.verifyNumElements(items,1); t.verifyFalse(items{end}.terminated);
            t.verifyTrue(r.terminal_transition_missing); t.verifyEqual(r.unknown_successors_fabricated,0);
        end
        function fusionRecordsActualMpcCommandWithZeroWeight(t)
            ctx=t.ctx; ctx.mode="FUSION"; measured=sharedRlCollectorTest.records(ctx);
            items=shared_rl.transitions(measured,ctx,"fusion_fixture","TIME_LIMIT");
            t.verifyEqual(items{1}.alpha,0,'AbsTol',1e-12);
            t.verifyEqual(items{1}.applied_command,.02,'AbsTol',1e-12);
            t.verifyGreaterThan(abs(items{1}.applied_command-items{1}.rl_command),1e-4);
        end
        function frozenScenesSharePolicyAndEntireInitialState(t)
            [one,v1,s1]=shared_rl.scenario("STANDALONE",t.ctx.policy);
            [two,v2,s2]=shared_rl.scenario("FUSION",t.ctx.policy);
            t.verifyEqual(one.policy.identity,two.policy.identity);
            t.verifyEqual(v1.plant,v2.plant); t.verifyEqual(s1.initial_state_18,s2.initial_state_18,'AbsTol',1e-12);
            t.verifyEqual(v1.seed,2026101304); t.verifyEqual(v2.seed,v1.seed);
            t.verifyFalse(isfield(one,'plant')); t.verifyFalse(isfield(two,'plant'));
            t.verifyFalse(two.arbiter.trained);
        end
        function unapprovedCollectorBudgetRejectedBeforeModelBuild(t)
            [ctx,v]=shared_rl.scenario("STANDALONE",t.ctx.policy); v.tEnd=11;
            t.verifyError(@()shared_rl.collect(ctx,v,'never_created.slx'),'SharedRL:Scope');
            t.verifyFalse(bdIsLoaded('never_created'));
        end
        function sharedAdapterDefaultTrainingStillInactive(t)
            declaration=run_shared_rl_training();
            t.verifyFalse(declaration.approved); t.verifyEqual(declaration.max_environment_steps,0);
        end
    end
    methods (Static)
        function measured=records(ctx)
            m=shared_rl.runtime("init",ctx); time=(0:2)'*.2;
            schema=shared_rl.schema(ctx.cfg); trace=zeros(3,schema.width);
            sensor=zeros(3,12); controller=zeros(3,30);
            for k=1:3
                sync=[1;2+.25*(k-1);.4-.01*(k-1);0;1.25;0;0;0;1.25;0;0;0];
                input=struct('tick',k-1,'sensor',sync,'mode',ctx.mode);
                if ctx.mode=="FUSION"
                    input.mpc_command=.02; input.mpc_previous=m.previous;
                    input.healthy=true; input.force_mpc_only=false;
                end
                [m,o]=shared_rl.runtime("outputs",ctx,m,input);
                m=shared_rl.runtime("commit",ctx,m,k-1);
                [d,a]=shared_rl.trace(o,ctx.cfg); sensor(k,:)=sync.';
                controller(k,:)=d.'; trace(k,:)=a.';
            end
            measured=struct('sensor',struct('t',time,'values',sensor), ...
                'controller',struct('t',time,'values',controller),'trace',struct('t',time,'values',trace));
        end
    end
end
