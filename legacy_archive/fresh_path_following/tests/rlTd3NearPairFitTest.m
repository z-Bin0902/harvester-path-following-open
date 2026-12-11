classdef rlTd3NearPairFitTest < matlab.unittest.TestCase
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
        function attachmentOnlyAddsSeparatePairPool(t)
            [p,n]=fixture(); original=p;
            q=rl_td3_preview_learner('frozen_critic_near_pairs',p,n);
            t.verifyEqual(rmfield(q,'pair_targets'),original);
            t.verifyEqual(size(q.data.obs,2),6);t.verifyEqual(size(q.pair_targets.obs,2),2);
            t.verifyEqual(q.pair_targets.alternative_trajectory_id,[2,3]);
            t.verifyEqual(q.scales,p.scales);t.verifyEqual(q.optimizer,p.optimizer);
        end
        function validationLabelsRejected(t)
            [p,n]=fixture();n.role="VALIDATION";
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_near_pairs',p,n),'PFCS:NearPair:Split');
        end
        function wrongUsageRejected(t)
            [p,n]=fixture();n.usage="TD_AND_MC";
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_near_pairs',p,n),'PFCS:NearPair:Split');
        end
        function truthFieldRejected(t)
            [p,n]=fixture();n.Truth=0;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_near_pairs',p,n),'PFCS:NearPair:Whitelist');
        end
        function nonfiniteTargetRejected(t)
            [p,n]=fixture();n.alternative_return=NaN;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_near_pairs',p,n),'PFCS:NearPair:Shape');
        end
        function changedBaselineReturnRejected(t)
            [p,n]=fixture();n.baseline_return=n.baseline_return+.01;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_near_pairs',p,n),'PFCS:NearPair:Context');
        end
        function changedObservationRejected(t)
            [p,n]=fixture();n.obs(1)=n.obs(1)+.01;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_near_pairs',p,n),'PFCS:NearPair:Context');
        end
        function wrongAbsoluteTimeRejected(t)
            [p,n]=fixture();n.time=.2;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_near_pairs',p,n),'PFCS:NearPair:Baseline');
        end
        function wrongNearOffsetRejected(t)
            [p,n]=fixture();n.alternative_action=n.baseline_action+.025;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_near_pairs',p,n),'PFCS:NearPair:Offset');
        end
        function reusedTrajectoryRejected(t)
            [p,n]=fixture();n.alternative_trajectory_id=2;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_near_pairs',p,n),'PFCS:NearPair:Identity');
        end
        function usedOptimizerStateRejected(t)
            [p,n]=fixture();p.step=1;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_near_pairs',p,n),'PFCS:NearPair:State');
        end
        function duplicateAttachmentRejected(t)
            [p,n]=fixture();p=rl_td3_preview_learner('frozen_critic_near_pairs',p,n);
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_near_pairs',p,n),'PFCS:NearPair:State');
        end
        function newLabelsChangeOnlyInitialPairedLoss(t)
            [p,n]=fixture();q=rl_td3_preview_learner('frozen_critic_near_pairs',p,n);
            id=[1:6,1,2];aid=[1:6,3,4];
            [~,a]=rl_td3_preview_learner('frozen_critic_step',p,id,aid);
            [~,b]=rl_td3_preview_learner('frozen_critic_step',q,id,aid);
            t.verifyEqual(b.parts(:,1:2),a.parts(:,1:2));
            t.verifyEqual(b.td_targets,a.td_targets);t.verifyEqual(b.target_actions,a.target_actions);
            t.verifyGreaterThan(norm(b.parts(:,3)-a.parts(:,3)),1e-6);
        end
        function oddEvenStepsMatchIndependentArithmeticAndFreezeActor(t)
            [p,n]=fixture();p=rl_td3_preview_learner('frozen_critic_near_pairs',p,n);
            id=[1:6,1,2];aid=[1:6,3,4];
            [a,ra]=rl_td3_preview_learner('frozen_critic_step',p,id,aid);
            [b,rb]=rl_td3_preview_learner('frozen_critic_step',a,id,aid);
            one=run_rl_td3_near_pair_fit('step_check',p,a,ra);
            two=run_rl_td3_near_pair_fit('step_check',a,b,rb);
            t.verifyTrue(one.pass);t.verifyTrue(two.pass);
            t.verifyEqual(b.actor,p.actor);t.verifyEqual(b.target_actor,p.target_actor);
            t.verifyEqual(b.data,p.data);t.verifyEqual(b.pair_targets,p.pair_targets);
            t.verifyEqual(b.actor_updates,0);
        end
        function injectedValidationCannotUpdate(t)
            [p,n]=fixture();p=rl_td3_preview_learner('frozen_critic_near_pairs',p,n);
            p.pair_targets.role="VALIDATION";
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_step',p,ones(1,8),ones(1,8)), ...
                'PFCS:NearPair:Split');
        end
        function fixedBudgetCannotBeExtended(t)
            [p,n]=fixture();p=rl_td3_preview_learner('frozen_critic_near_pairs',p,n);p.step=3000;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_step',p,ones(1,8),ones(1,8)), ...
                'PFCS:FrozenCritic:Budget');
        end
    end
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

