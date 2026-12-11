classdef rlTd3FrozenCriticTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addPaths(t)
            root=fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end
    methods (TestMethodSetup)
        function deterministicFixture(t)
            original=rng; t.addTeardown(@()rng(original)); rng(2026092601,'twister');
        end
    end
    methods (Test)
        function extendedInputPreservesInitialQAndActor(t)
            [s,d]=fixture();
            p=rl_td3_preview_learner('frozen_critic_init',s,d,true);
            old=predict(s.critic1,dlarray([d.obs;d.action],'CB'));
            actual=predict(p.critic1,dlarray([d.obs;d.action;single(d.remaining/50)],'CB'));
            t.verifyEqual(double(extractdata(actual)),double(extractdata(old)),'AbsTol',1e-6);
            t.verifyEqual(p.actor,s.actor); t.verifyEqual(p.target_actor,s.actor);
            t.verifyEqual(p.cfg,s.cfg); t.verifyEqual(p.target_critic1,p.critic1);
            t.verifyEqual(p.critic1.Layers(1).InputSize,14);
            t.verifyEqual(p.actor.Layers(1).InputSize,12);
            t.verifyEmpty(p.optimizer.critic1_m);
        end
        function noDistanceArmPreservesOriginalNetwork(t)
            [s,d]=fixture(); p=rl_td3_preview_learner('frozen_critic_init',s,d,false);
            t.verifyEqual(p.critic1,s.critic1); t.verifyEqual(p.critic2,s.critic2);
            t.verifyEqual(p.critic1.Layers(1).InputSize,13);
        end
        function initializationRejectsValidation(t)
            [s,d]=fixture(); d.role="VALIDATION";
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_init',s,d,true),'PFCS:RLPreview:PairSplit');
        end
        function initializationRejectsTruthField(t)
            [s,d]=fixture(); d.Truth=0;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_init',s,d,true),'PFCS:FrozenCritic:Whitelist');
        end
        function initializationRejectsTruncatedEpisode(t)
            [s,d]=fixture(); d.done(2)=false;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_init',s,d,true),'PFCS:FrozenCritic:Terminal');
        end
        function initializationRejectsNegativeRemainingDistance(t)
            [s,d]=fixture(); d.remaining(1)=-1;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_init',s,d,true),'PFCS:FrozenCritic:Context');
        end
        function initializationRejectsWrongContinuation(t)
            [s,d]=fixture(); d.action(2)=d.action(2)+single(.1);
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_init',s,d,true),'PFCS:FrozenCritic:Policy');
        end
        function updateNeverChangesActorOrSourceOptimizer(t)
            [s,d]=fixture(); p=rl_td3_preview_learner('frozen_critic_init',s,d,true);
            [a,r]=rl_td3_preview_learner('frozen_critic_step',p,[1,2,3,4,5,6,1,2],[2,3,4,5,6,1,2,3]);
            allowed={'critic1','critic2','target_critic1','target_critic2','optimizer','step'};
            t.verifyEqual(rmfield(a,allowed),rmfield(p,allowed));
            t.verifyNotEqual(a.critic1.Learnables.Value,p.critic1.Learnables.Value);
            t.verifyNotEqual(a.critic2.Learnables.Value,p.critic2.Learnables.Value);
            t.verifyEqual(a.target_critic1,p.target_critic1);
            t.verifyEqual(r.actor_updates,0); t.verifyEqual(a.step,1);
        end
        function independentArithmeticChecksTerminalAndDelayedTargets(t)
            [s,d]=fixture(); p=rl_td3_preview_learner('frozen_critic_init',s,d,true);
            [a,r1]=rl_td3_preview_learner('frozen_critic_step',p,[1,2,3,4,5,6,1,2],[2,3,4,5,6,1,2,3]);
            [b,r2]=rl_td3_preview_learner('frozen_critic_step',a,[2,3,4,5,6,1,2,3],[1,2,3,4,5,6,1,2]);
            first=audit_rl_td3_frozen_critic('step',p,a,r1);
            second=audit_rl_td3_frozen_critic('step',a,b,r2);
            t.verifyTrue(first.pass); t.verifyTrue(second.pass);
            t.verifyEqual(r1.td_targets([2,4,6,8]),d.reward([2,4,6,2]),'AbsTol',1e-7);
            t.verifyNotEqual(b.target_critic1.Learnables.Value,a.target_critic1.Learnables.Value);
            t.verifyEqual(b.actor,p.actor);
        end
        function laterValidationInjectionIsRejected(t)
            [s,d]=fixture(); p=rl_td3_preview_learner('frozen_critic_init',s,d,false); p.data.role="VALIDATION";
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_step',p,ones(1,8),ones(1,8)), ...
                'PFCS:FrozenCritic:Split');
        end
        function cumulativeBudgetCannotExtend(t)
            [s,d]=fixture(); p=rl_td3_preview_learner('frozen_critic_init',s,d,false); p.step=3000;
            t.verifyError(@()rl_td3_preview_learner('frozen_critic_step',p,ones(1,8),ones(1,8)), ...
                'PFCS:FrozenCritic:Budget');
        end
        function causalProgressUsesExistingTerminalBoundary(t)
            [run,cfg]=contextFixture();
            [b,c,p]=run_rl_td3_frozen_critic_diagnosis('context',run,cfg);
            t.verifyEqual(c.remaining,[60-cfgTestTolerance(run)-58,60-cfgTestTolerance(run)-59],'AbsTol',1e-9);
            t.verifyEqual(c.next_remaining(end),0,'AbsTol',1e-9);
            t.verifyEqual(b.done,[false,true]); t.verifyFalse(p.truth_used);
            t.verifyLessThan(p.progress_error_m,1e-8);
        end
        function mismatchedProgressIsRejected(t)
            [run,cfg]=contextFixture(); run.logs.controller.values(1,3)=57.5;
            t.verifyError(@()run_rl_td3_frozen_critic_diagnosis('context',run,cfg),'PFCS:FrozenCritic:Causality');
        end
        function truthInContextIsRejected(t)
            [run,cfg]=contextFixture(); run.logs.truth=0;
            t.verifyError(@()run_rl_td3_frozen_critic_diagnosis('context',run,cfg),'PFCS:FrozenCritic:Whitelist');
        end
        function truthDerivedFailureIsNotAdmitted(t)
            [run,cfg]=contextFixture(); run.termination.logical_reason="PLANT_INVALID";
            t.verifyError(@()run_rl_td3_frozen_critic_diagnosis('context',run,cfg),'PFCS:FrozenCritic:Terminal');
        end
        function originalLearnerBranchesRemainIdentical(t)
            proof=run_rl_td3_frozen_critic_diagnosis('code_guard');
            t.verifyTrue(proof.original_learner_unchanged);
        end
    end
end

function [s,d]=fixture()
c=rl_td3_preview_config(); c.learn.batch_size=8;
s=rl_td3_preview_learner('create',c);
obs=zeros(12,6,'single'); obs(3,:)=.4;
a=extractdata(predict(s.actor,dlarray(obs,'CB'))); a(3)=a(3)-single(.05); a(5)=a(5)+single(.05);
d=struct('role',"TRAIN",'obs',obs,'action',a,'returns',[10,8,12,9,8,7], ...
    'time',[0,.2,0,.2,0,.2],'intervened',[false,false,true,false,true,false], ...
    'trajectory_id',[1,1,2,2,3,3],'pairs',struct('base_index',[1,1],'alt_index',[3,5]), ...
    'next',obs,'reward',single([1,2,3,4,5,6]),'done',[false,true,false,true,false,true], ...
    'remaining',[10,5,10,5,10,5],'next_remaining',[5,0,5,0,5,0]);
end

function [run,cfg]=contextFixture()
cfg=rl_td3_preview_config(); path=rl_td3_build_path('straight'); refCfg=reference_config();
t=[0;.2;.4]; progress=[58;59;60]; sensor=zeros(3,12); sensor(:,1)=1;
sensor(:,2)=progress; sensor(:,5)=1; obs=zeros(3,12); c=zeros(3,30); state=[];
for k=1:3
    [o,r,state]=rl_td3_preview_observation(sensor(k,:).',path,state,refCfg,cfg,0,0,k>1);
    obs(k,:)=o.'; c(k,1:5)=[r.ey,r.ePsi,r.sStar,r.kappaRef,r.refValid];
end
c(:,11)=1; log=@(v)struct('t',t,'values',v);
run=struct('path',path,'refCfg',refCfg,'termination',struct('logical_reason',"PATH_END_REACHED", ...
    'logical_time_s',.4),'logs',struct('sensor',log(sensor),'controller',log(c), ...
    'applied',log(zeros(3,1)),'policy_trace',log([obs,zeros(3,2)])));
end

function value=cfgTestTolerance(run)
value=run.refCfg.tolEdge;
end
