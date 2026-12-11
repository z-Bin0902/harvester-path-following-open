classdef rlTd3NearPairContinuationTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function paths(t)
            root=fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end
    methods (TestMethodSetup)
        function randomState(t)
            old=rng;t.addTeardown(@()rng(old));rng(2026091699,'twister');
        end
    end
    methods (Test)
        function initializationPreservesEverySourceField(t)
            p=sourceFixture();q=rl_td3_preview_learner('frozen_critic_continuation_init',p);
            t.verifyEqual(q.max_steps,6000);q.max_steps=3000;
            t.verifyEqual(rmfield(q,'continuation'),p);
        end
        function incompleteSourceRejected(t)
            p=sourceFixture();p.step=2999;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_continuation_init',p),'PFCS:Continuation:State');
        end
        function repeatedInitializationRejected(t)
            p=continuedFixture();
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_continuation_init',p),'PFCS:Continuation:State');
        end
        function missingAdamMomentsRejected(t)
            p=sourceFixture();p.optimizer.critic1_m=[];
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_continuation_init',p),'PFCS:Continuation:Optimizer');
        end
        function nonfiniteAdamMomentsRejected(t)
            p=sourceFixture();p.optimizer.critic2_v.Value{1}(:)=NaN;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_continuation_init',p),'PFCS:Continuation:Optimizer');
        end
        function validationSourceRejected(t)
            p=sourceFixture();p.data.role="VALIDATION";
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_continuation_init',p),'PFCS:Continuation:Split');
        end
        function changedActorIdentityRejected(t)
            p=sourceFixture();p.target_actor.Learnables.Value{1}=p.target_actor.Learnables.Value{1}+1;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_continuation_init',p),'PFCS:Continuation:Actor');
        end
        function legacyEntryRetainsOriginalCap(t)
            p=sourceFixture();
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_step',p,ones(1,8),ones(1,8)), ...
                'PFCS:FrozenCritic:Budget');
            p=rl_td3_preview_learner('frozen_critic_continuation_init',p);
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_step',p,ones(1,8),ones(1,8)), ...
                'PFCS:FrozenCritic:Budget');
        end
        function explicitInitializationRequired(t)
            p=sourceFixture();
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_continuation_step',p,ones(1,8),ones(1,8)), ...
                'PFCS:Continuation:Budget');
        end
        function cumulativeStepsAndDelayedTargetsRemainContinuous(t)
            p=continuedFixture();id=[1:6,1,2];aid=[1:6,3,4];
            [a,ra]=rl_td3_preview_learner('frozen_critic_continuation_step',p,id,aid);
            [b,rb]=rl_td3_preview_learner('frozen_critic_continuation_step',a,id,aid);
            t.verifyEqual([ra.step,rb.step],[3001,3002]);
            one=run_rl_td3_near_pair_fit('step_check',p,a,ra);
            two=run_rl_td3_near_pair_fit('step_check',a,b,rb);
            t.verifyTrue(one.pass && two.pass);
            t.verifyEqual(b.actor,p.actor);t.verifyEqual(b.target_actor,p.target_actor);
            t.verifyEqual(b.data,p.data);t.verifyEqual(b.pair_targets,p.pair_targets);
            t.verifyEqual(b.actor_updates,0);
        end
        function adamUsesSavedMomentsAndTrueIteration(t)
            p=continuedFixture();id=[1:6,1,2];aid=[1:6,3,4];
            [q,r]=rl_td3_preview_learner('frozen_critic_continuation_step',p,id,aid);
            for c=1:2
                name="critic"+c;mn=name+"_m";vn=name+"_v";
                grad=dlfeval(@lossGradient,p.(name),p,id,aid,r.td_targets);
                [expected,m,v]=adamupdate(p.(name),grad,p.optimizer.(mn),p.optimizer.(vn),3001,p.cfg.learn.critic_rate);
                t.verifyEqual(q.(name),expected);t.verifyEqual(q.optimizer.(mn),m);t.verifyEqual(q.optimizer.(vn),v);
                reset=adamupdate(p.(name),grad,[],[],1,p.cfg.learn.critic_rate);
                wrongIteration=adamupdate(p.(name),grad,p.optimizer.(mn),p.optimizer.(vn),1,p.cfg.learn.critic_rate);
                t.verifyFalse(isequaln(q.(name),reset));t.verifyFalse(isequaln(q.(name),wrongIteration));
            end
        end
        function fixedFinalBoundaryStops(t)
            p=continuedFixture();p.step=5999;
            [q,r]=rl_td3_preview_learner('frozen_critic_continuation_step',p,ones(1,8),ones(1,8));
            t.verifyEqual(r.step,6000);
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_continuation_step',q,ones(1,8),ones(1,8)), ...
                'PFCS:Continuation:Budget');
            q.max_steps=9000;q.continuation.final_step=9000;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_continuation_step',q,ones(1,8),ones(1,8)), ...
                'PFCS:Continuation:Budget');
        end
        function samplingContinuesExactStreamAndRestoresCallerRng(t)
            rng(2026091699,'twister');
            old=struct('indices',randi(2080,3000,128,'uint32'),'anchors',randi(2080,3000,128,'uint32'));
            expected=struct('indices',randi(2080,3000,128,'uint32'),'anchors',randi(2080,3000,128,'uint32'));
            rng(42,'twister');before=rng;
            actual=run_rl_td3_near_pair_continuation('sampling_plan',old);
            t.verifyEqual(actual,expected);t.verifyEqual(rng,before);
            t.verifyFalse(isequal(actual.indices,old.indices));
        end
        function changedOriginalSamplingPlanRejected(t)
            rng(2026091699,'twister');
            old=struct('indices',randi(2080,3000,128,'uint32'),'anchors',randi(2080,3000,128,'uint32'));
            old.indices(1)=mod(old.indices(1),2080)+1;before=rng;
            t.verifyError(@()run_rl_td3_near_pair_continuation('sampling_plan',old),'PFCS:Continuation:Sampling');
            t.verifyEqual(rng,before);
        end
        function sealedProductionSourcePassesReadOnlyAdmission(t)
            p=run_rl_td3_near_pair_continuation('preflight');
            t.verifyTrue(p.source_state_preserved && p.old_sampling_plan_exactly_reproduced);
            t.verifyEqual([p.source_step,p.final_step,p.added_updates_each],[3000,6000,3000]);
            t.verifyEqual([p.train_samples,p.pairs,p.actor_updates],[2080,16,0]);
        end
    end
end

function p=continuedFixture()
p=rl_td3_preview_learner('frozen_critic_continuation_init',sourceFixture());
end
function p=sourceFixture()
[p,n]=fixture();p=rl_td3_preview_learner('frozen_critic_near_pairs',p,n);
[p,~]=rl_td3_preview_learner('frozen_critic_step',p,[1:6,1,2],[1:6,3,4]);
% Synthetic boundary fixture only; production requires the sealed 3000-step source.
p.step=3000;
end
function g=lossGradient(net,p,i,j,targets)
d=p.data;t=p.pair_targets;
x=dlarray(single([d.obs(:,i);d.action(i);d.remaining(i)/50]),'CB');
xa=dlarray(single([d.obs(:,j);d.action(j);d.remaining(j)/50]),'CB');
x0=dlarray(single([t.obs;t.baseline_action;t.remaining/50]),'CB');
x1=dlarray(single([t.obs;t.alternative_action;t.remaining/50]),'CB');
y=dlarray(single(targets),'CB');ya=dlarray(single(d.returns(j)),'CB');
delta=dlarray(single(t.alternative_return-t.baseline_return),'CB');
loss=mean(((forward(net,x)-y)/p.scales.return_scale).^2,'all')+ ...
    mean(((forward(net,xa)-ya)/p.scales.return_scale).^2,'all')+ ...
    mean(((forward(net,x1)-forward(net,x0)-delta)/p.scales.difference_scale).^2,'all');
g=dlgradient(loss,net.Learnables);
end
function [p,n]=fixture()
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
p=rl_td3_preview_learner('current_policy_critic_init',s,d);
n=struct('role',"TRAIN",'usage',"PAIRED_RETURN_DIFFERENCE_ONLY", ...
    'obs',d.obs(:,3),'baseline_action',double(d.action(3)), ...
    'alternative_action',double(d.action(3))+.0125,'baseline_return',d.returns(3), ...
    'alternative_return',d.returns(3)+.5,'remaining',8,'time',.4, ...
    'baseline_trajectory_id',1,'alternative_trajectory_id',3);
end
