classdef rlTd3CurrentPolicyDirectionTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addPaths(t)
            root=fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end
    methods (TestMethodSetup)
        function preserveRandomState(t)
            original=rng; t.addTeardown(@()rng(original)); rng(2026091699,'twister');
        end
    end
    methods (Test)
        function declaredPlanHasExactly28UniqueAttempts(t)
            p=run_rl_td3_current_policy_direction('plan');
            t.verifyEqual(height(p),28); t.verifyEqual(p.trajectory_id,(1:28).');
            t.verifyEqual(sum(p.role=="TRAIN"),10);
            t.verifyEqual(sum(p.role=="VALIDATION"),18);
            t.verifyEqual(sum(p.action_offset==0),4);
            t.verifyEqual(unique(p.baseline_id).',[1,6,11,20]);
        end
        function declaredValidationTimesAndAmplitudesAreFixed(t)
            p=run_rl_td3_current_policy_direction('plan'); v=p(p.role=="VALIDATION" & p.action_offset~=0,:);
            t.verifyEqual(unique(v.probe_time_s).',[0,18]);
            t.verifyEqual(unique(v.action_offset).',[-.025,-.0125,.0125,.025]);
            t.verifyEqual(unique(p.seed).',2026091601:2026091604);
        end
        function currentTimedPairsInitializeWithoutChangingSource(t)
            [s,d]=fixture(); original=s;
            p=rl_td3_preview_learner('current_policy_critic_init',s,d);
            t.verifyEqual(s,original); t.verifyEqual(p.data.time,[0,.2,.4,.6,.4,.6]);
            t.verifyEqual(p.actor,s.actor); t.verifyEqual(p.target_actor,s.actor);
            t.verifyEqual(p.critic1.Layers(1).InputSize,14);
            t.verifyFalse(isfield(p,'joint_training')); t.verifyEmpty(p.optimizer.critic1_m);
        end
        function zeroDistanceWeightsPreserveBothOriginalOutputs(t)
            [s,d]=fixture(); p=rl_td3_preview_learner('current_policy_critic_init',s,d);
            proof=audit_rl_td3_current_policy_direction('initial',s,p,d);
            t.verifyTrue(proof.pass); t.verifyLessThanOrEqual(max(proof.relative_output_error),1e-6);
        end
        function onlyTrainingDeterminesScales(t)
            [s,d]=fixture(); p=rl_td3_preview_learner('current_policy_critic_init',s,d);
            t.verifyEqual(p.scales.return_scale,max(1,sqrt(mean(d.returns.^2))));
            t.verifyEqual(p.scales.difference_scale,max(1,abs(d.returns(5)-d.returns(3))));
        end
        function validationIsRejected(t)
            [s,d]=fixture(); d.role="VALIDATION";
            t.verifyError(@()rl_td3_preview_learner('current_policy_critic_init',s,d),'PFCS:CurrentPolicy:Split');
        end
        function truthFieldsAreRejected(t)
            [s,d]=fixture(); d.Truth=0;
            t.verifyError(@()rl_td3_preview_learner('current_policy_critic_init',s,d),'PFCS:CurrentPolicy:Whitelist');
        end
        function futureInterventionPrefixIsRejected(t)
            [s,d]=fixture(); d.intervened(5)=false;d.intervened(6)=true;d.pairs.alt_index=6;
            t.verifyError(@()rl_td3_preview_learner('current_policy_critic_init',s,d),'PFCS:CurrentPolicy:Prefix');
        end
        function unmatchedAbsoluteTimeIsRejected(t)
            [s,d]=fixture(); d.time(5:6)=d.time(5:6)+.2;
            t.verifyError(@()rl_td3_preview_learner('current_policy_critic_init',s,d),'PFCS:CurrentPolicy:Pairs');
        end
        function changedProbeObservationIsRejected(t)
            [s,d]=fixture(); d.obs(1,5)=single(.01);
            t.verifyError(@()rl_td3_preview_learner('current_policy_critic_init',s,d),'PFCS:CurrentPolicy:Pairs');
        end
        function incorrectContinuationIsRejected(t)
            [s,d]=fixture(); d.action(6)=d.action(6)+single(.01);
            t.verifyError(@()rl_td3_preview_learner('current_policy_critic_init',s,d),'PFCS:CurrentPolicy:Policy');
        end
        function incompleteSuffixIsRejected(t)
            [s,d]=fixture();d.done(6)=false;
            t.verifyError(@()rl_td3_preview_learner('current_policy_critic_init',s,d),'PFCS:CurrentPolicy:Terminal');
        end
        function incorrectReturnIsRejected(t)
            [s,d]=fixture();d.returns(5)=d.returns(5)+1;
            t.verifyError(@()rl_td3_preview_learner('current_policy_critic_init',s,d),'PFCS:CurrentPolicy:Return');
        end
        function nonconsecutiveTimeIsRejected(t)
            [s,d]=fixture();d.time(6)=1;
            t.verifyError(@()rl_td3_preview_learner('current_policy_critic_init',s,d),'PFCS:CurrentPolicy:Time');
        end
        function negativeDistanceIsRejected(t)
            [s,d]=fixture();d.remaining(1)=-1;
            t.verifyError(@()rl_td3_preview_learner('current_policy_critic_init',s,d),'PFCS:CurrentPolicy:Context');
        end
        function suffixDropsAllPreInterventionTargets(t)
            [s,d]=fixture(); b=struct('obs',d.obs(:,1:4),'action',d.action(1:4), ...
                'next',d.next(:,1:4),'reward',single([1000,2000,3,4]),'done',d.done(1:4));
            c=struct('time',d.time(1:4),'remaining',d.remaining(1:4),'next_remaining',d.next_remaining(1:4));
            item=table("TRAIN",2,.4,.025,'VariableNames',{'role','trajectory_id','probe_time_s','action_offset'});
            out=run_rl_td3_current_policy_direction('suffix',b,c,item,s.cfg);
            t.verifyEqual(out.time,[.4,.6]);t.verifyEqual(out.returns,[3+.99*4,4],'AbsTol',1e-12);
            t.verifyEqual(out.intervened,[true,false]);t.verifyEqual(out.trajectory_id,[2,2]);
        end
        function timedProbeOnlyReplacesTheSpecifiedSample(t)
            p=probeFixture();
            before=run_rl_td3_current_policy_direction('probe_action',p,15.8,zeros(12,1),.1);
            at=run_rl_td3_current_policy_direction('probe_action',p,16,zeros(12,1),.1);
            repeated=run_rl_td3_current_policy_direction('probe_action',p,16,zeros(12,1),.1);
            after=run_rl_td3_current_policy_direction('probe_action',p,16.2,zeros(12,1),.1);
            t.verifyEqual([before,at,repeated,after],[.1,.125,.125,.1]);
        end
        function timedProbeRejectsDifferentObservation(t)
            p=probeFixture();
            t.verifyError(@()run_rl_td3_current_policy_direction('probe_action',p,16,ones(12,1),.1), ...
                'PFCS:CurrentPolicy:ProbeState');
        end
        function explorationIsRejected(t)
            p=probeFixture();p.UseExplorationPolicy=true;
            t.verifyError(@()run_rl_td3_current_policy_direction('probe_action',p,16,zeros(12,1),.1), ...
                'PFCS:CurrentPolicy:Exploration');
        end
        function twoCriticStepsPreserveActorAndHaveIndependentArithmetic(t)
            [s,d]=fixture(); p=rl_td3_preview_learner('current_policy_critic_init',s,d);
            [a,first]=rl_td3_preview_learner('frozen_critic_step',p,[1:6,1,2],[1:6,3,4]);
            [b,second]=rl_td3_preview_learner('frozen_critic_step',a,[1:6,2,3],[1:6,4,5]);
            one=audit_rl_td3_frozen_critic('step',p,a,first);
            two=audit_rl_td3_frozen_critic('step',a,b,second);
            t.verifyTrue(one.pass);t.verifyTrue(two.pass);t.verifyEqual(b.actor,s.actor);
            t.verifyEqual(b.actor_updates,0);t.verifyEqual(b.target_noise,0);
            t.verifyNotEqual(b.critic1.Learnables.Value,p.critic1.Learnables.Value);
        end
        function validationInjectionCannotUpdateCritics(t)
            [s,d]=fixture();p=rl_td3_preview_learner('current_policy_critic_init',s,d);p.data.role="VALIDATION";
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_step',p,ones(1,8),ones(1,8)), ...
                'PFCS:FrozenCritic:Split');
        end
        function fixedBudgetCannotBeExtended(t)
            [s,d]=fixture();p=rl_td3_preview_learner('current_policy_critic_init',s,d);p.step=3000;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_step',p,ones(1,8),ones(1,8)), ...
                'PFCS:FrozenCritic:Budget');
        end
        function consistentResolvedDirectionIsAdmitted(t)
            r=audit_rl_td3_current_policy_direction('direction',.2,.1,4);
            t.verifyTrue(r.pass);t.verifyTrue(r.amplitude_consistent);
        end
        function oppositeAmplitudeDirectionsAreNotAdmitted(t)
            r=audit_rl_td3_current_policy_direction('direction',.2,-.1,4);
            t.verifyFalse(r.pass);t.verifyTrue(r.resolved);
        end
        function nearlyFlatDirectionIsUndetermined(t)
            r=audit_rl_td3_current_policy_direction('direction',.2,1e-5,4);
            t.verifyFalse(r.pass);t.verifyFalse(r.resolved);
        end
        function wrongOrNonfiniteCriticDirectionIsRejected(t)
            a=audit_rl_td3_current_policy_direction('direction',.2,.1,-4);
            b=audit_rl_td3_current_policy_direction('direction',.2,.1,NaN);
            t.verifyFalse(a.pass);t.verifyFalse(b.pass);
        end
        function copyAndOriginalLearnerGuardsPass(t)
            p=run_rl_td3_current_policy_direction('code_guard');
            t.verifyTrue(p.runner_copy_verified);t.verifyTrue(p.controller_copy_verified);
            t.verifyTrue(p.original_learner_unchanged);
        end
    end
end

function [s,d]=fixture()
c=rl_td3_preview_config();c.learn.batch_size=8;s=rl_td3_preview_learner('create',c);
obs=zeros(12,6,'single');obs(3,:)=.4;
a=extractdata(predict(s.actor,dlarray(obs,'CB')));a(5)=a(5)+single(.025);
reward=single(1:6);
g1=rl_td3_preview_learner('complete_returns',struct('reward',reward(1:4),'done',[false,false,false,true]),c.learn.gamma);
g2=rl_td3_preview_learner('complete_returns',struct('reward',reward(5:6),'done',[false,true]),c.learn.gamma);
d=struct('role',"TRAIN",'obs',obs,'action',a,'returns',[g1,g2], ...
    'time',[0,.2,.4,.6,.4,.6],'intervened',[false,false,false,false,true,false], ...
    'trajectory_id',[1,1,1,1,2,2],'pairs',struct('base_index',3,'alt_index',5), ...
    'next',obs,'reward',reward,'done',[false,false,false,true,false,true], ...
    'remaining',[10,9,8,7,8,7],'next_remaining',[9,8,7,0,7,0]);
end

function p=probeFixture()
p=struct('UseExplorationPolicy',false,'probe_enabled',true,'probe_time_s',16, ...
    'probe_action',.125,'expected_probe_observation',zeros(12,1));
end
