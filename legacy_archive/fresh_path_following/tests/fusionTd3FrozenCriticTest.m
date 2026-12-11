classdef fusionTd3FrozenCriticTest < matlab.unittest.TestCase
    properties
        Fusion
        Configuration
        Reference
    end
    methods (TestClassSetup)
        function configure(t)
            root=fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
            source=fullfile(root,'results','fusion_td3_collection_validation', ...
                'checks_20260922_031844_003','configuration.mat');
            a=load(source,'c'); t.Fusion=a.c.fusion;
            t.Configuration=fusion_td3_config(a.c.fusion,"frozen_critic_test");
            t.Reference=struct('path',a.c.path,'config',a.c.reference,'horizon',13);
        end
    end
    methods (Test)
        function phaseFreezesActorAndTargetNoise(t)
            cfg=fusion_td3_config(t.Fusion,"frozen_critic");
            t.verifyTrue(cfg.real_training_authorized); t.verifyFalse(cfg.actor_training_authorized);
            t.verifyEqual([cfg.target_noise_std,cfg.target_noise_clip,cfg.exploration_std],[0,0,0]);
            t.verifyEqual([cfg.environment_step_cap,cfg.critic_update_cap],[5000,2000]);
        end
        function oldConfigurationRetainsItsRestrictions(t)
            cfg=fusion_td3_config(t.Fusion);
            t.verifyEqual(cfg.data_role,"SYNTHETIC_INTERFACE_TEST");
            t.verifyEqual(cfg.target_noise_std,.1); t.verifyFalse(cfg.real_training_authorized);
        end
        function completePathHasTerminalWithoutTruncation(t)
            [logs,id,probe]=fixture(t.Configuration);
            c=fusion_td3_collect(logs,t.Reference,t.Configuration,id,probe);
            t.verifyEqual(c.transition_count,2); t.verifyEqual(c.batch.terminal,[false,true]);
            t.verifyEqual(c.batch.truncated,[false,false]); t.verifyEqual(c.contexts(20,end),0);
        end
        function incompletePathIsRejected(t)
            [logs,id,probe]=fixture(t.Configuration); logs.controller.values(end,3)=59.99;
            t.verifyError(@() fusion_td3_collect(logs,t.Reference,t.Configuration,id,probe), ...
                'PFCS:FusionCollect:Progress');
        end
        function undeclaredProbeRejected(t)
            [logs,id,probe]=fixture(t.Configuration); probe.time_s=5; probe.value=.25;
            t.verifyError(@() fusion_td3_collect(logs,t.Reference,t.Configuration,id,probe), ...
                'PFCS:FusionCollect:Probe');
        end
        function shiftedSamplingIsRejected(t)
            [logs,id,probe]=fixture(t.Configuration); logs.sensor.t=logs.sensor.t+.01;
            t.verifyError(@() fusion_td3_collect(logs,t.Reference,t.Configuration,id,probe), ...
                'PFCS:FusionCollect:Alignment');
        end
        function truthCannotEnterCollector(t)
            [logs,id,probe]=fixture(t.Configuration); logs.truth=0;
            t.verifyError(@() fusion_td3_collect(logs,t.Reference,t.Configuration,id,probe), ...
                'PFCS:FusionCollect:Fields');
        end
        function frozenDataCannotEnterLegacyLearning(t)
            b=batch(t.Configuration,t.Reference); legacy=fusion_td3_config(t.Fusion);
            t.verifyError(@() fusion_td3_transition("validate_batch",b,legacy),'PFCS:FusionTD3:DataRole');
        end
        function syntheticTestCannotMasqueradeAsTrain(t)
            b=batch(t.Configuration,t.Reference); cfg=fusion_td3_config(t.Fusion,"frozen_critic");
            t.verifyError(@() fusion_td3_transition("validate_frozen_batch",b,cfg),'PFCS:FusionTD3:DataRole');
        end
        function validationLabelRejected(t)
            b=batch(t.Configuration,t.Reference); b.data_role(1)="VALIDATION";
            t.verifyError(@() fusion_td3_transition("validate_frozen_batch",b,t.Configuration),'PFCS:FusionTD3:DataRole');
        end
        function modifiedRewardRejected(t)
            b=batch(t.Configuration,t.Reference); b.reward(1)=99;
            t.verifyError(@() fusion_td3_transition("validate_frozen_batch",b,t.Configuration),'PFCS:FusionTD3:Reward');
        end
        function replayKeepsPurposeAndIdentity(t)
            [logs,id,probe]=fixture(t.Configuration);
            c=fusion_td3_collect(logs,t.Reference,t.Configuration,id,probe);
            pool=fusion_td3_replay("init_frozen",t.Configuration);
            pool=fusion_td3_replay("append",pool,c.records,t.Configuration);
            b=fusion_td3_replay("read",pool,[2,1],t.Configuration);
            t.verifyEqual(b.reward,c.batch.reward([2,1]));
            t.verifyError(@() fusion_td3_replay("append",pool,c.records,t.Configuration),'PFCS:FusionReplay:Duplicate');
        end
        function deterministicTargetUsesTwinMinimumAndTerminalMask(t)
            cfg=t.Configuration; b=batch(cfg,t.Reference); s=fusion_td3_networks(cfg,1729);
            s.target_critic1=constantCritic(2); s.target_critic2=constantCritic(-3);
            [y,~,d]=fusion_td3_losses("target",s,b,cfg,100*ones(1,2));
            t.verifyEqual(d.target_noise,[0,0]); t.verifyEqual(d.target_action,[0,0]);
            t.verifyEqual(y,b.reward+cfg.gamma*[-3,0],'AbsTol',1e-12);
        end
        function actorLossIsNotAvailableInFrozenPhase(t)
            b=batch(t.Configuration,t.Reference); s=fusion_td3_networks(t.Configuration,1729);
            t.verifyError(@() fusion_td3_losses("actor",s,b,t.Configuration,[]),'PFCS:FusionTD3:FrozenActor');
        end
        function twoUpdatesMoveOnlyCriticsAndCriticTargets(t)
            cfg=t.Configuration; b=batch(cfg,t.Reference); before=fusion_td3_networks(cfg,1729);
            [s,first]=fusion_td3_update("frozen_step",before,b,cfg,false);
            [s,second]=fusion_td3_update("frozen_step",s,b,cfg,false);
            t.verifyEqual(s.actor.Learnables,before.actor.Learnables);
            t.verifyEqual(s.target_actor.Learnables,before.target_actor.Learnables);
            t.verifyNotEqual(s.critic1.Learnables,before.critic1.Learnables);
            t.verifyNotEqual(s.target_critic1.Learnables,before.target_critic1.Learnables);
            t.verifyFalse(first.target_critics_updated); t.verifyTrue(second.target_critics_updated);
            t.verifyEqual([s.critic_updates,s.target_updates,s.actor_updates],[2,1,0]);
        end
        function actorEnableRequestRejectedBeforeUpdate(t)
            cfg=t.Configuration; b=batch(cfg,t.Reference); s=fusion_td3_networks(cfg,1729);
            t.verifyError(@() fusion_td3_update("frozen_step",s,b,cfg,true),'PFCS:FusionTD3:Authorization');
        end
        function updateCapCannotBeBypassed(t)
            cfg=t.Configuration; b=batch(cfg,t.Reference); s=fusion_td3_networks(cfg,1729);
            s.critic_updates=8;
            t.verifyError(@() fusion_td3_update("frozen_step",s,b,cfg,false),'PFCS:FusionTD3:UpdateBudget');
        end
        function oldCollectionStillRejectsTrainingRole(t)
            cfg=fusion_td3_config(t.Fusion); b=batch(t.Configuration,t.Reference);
            t.verifyError(@() fusion_td3_transition("validate_collection_batch",b,cfg),'PFCS:FusionTD3:DataRole');
        end
    end
end

function b=batch(cfg,reference)
[logs,id,probe]=fixture(cfg); c=fusion_td3_collect(logs,reference,cfg,id,probe); b=c.batch;
end

function [logs,id,probe]=fixture(cfg)
time=(0:.2:.4).'; n=3; u=[0;.001;.002]; previous=[0;0;.001];
sensor=zeros(n,12); sensor(:,1)=1; sensor(:,5)=1.25; sensor(:,8)=[0;.0001;.0003];
control=zeros(n,30); control(:,1)=[.35;.3;.25]; control(:,3)=[59.7;59.9;60.1];
control(:,5)=1; control(:,7)=1; control(:,11)=1; control(:,13)=u;
trace=zeros(n,40); trace(:,1)=5101; trace(:,2)=time; trace(:,3)=(0:2).';
trace(:,4)=u; trace(:,8:9)=.2; trace(:,11)=u; trace(:,12)=previous;
trace(:,13)=u; trace(:,16:17)=1;
trace(:,23:26)=repmat(cfg.fusion.theta_center.',n,1);
trace(:,31)=control(:,1)/cfg.fusion.state_scale(1);
trace(:,39)=previous/cfg.fusion.history_scale_rad;
logs=struct('sensor',struct('t',time,'values',sensor), ...
    'controller',struct('t',time,'values',control),'trace',struct('t',time,'values',trace), ...
    'applied',struct('t',time,'values',u));
id=struct('source_id',"SYNTHETIC_FROZEN_TEST",'episode_id',"one", ...
    'policy_version',"ZERO_ACTOR",'end_reason',"PATH_END");
probe=struct('time_s',-1,'value',0);
end

function net=constantCritic(value)
net=dlnetwork([featureInputLayer(35,'Normalization','none','Name','input'); ...
    fullyConnectedLayer(1,'Name','value','WeightsInitializer','zeros','BiasInitializer',@(sz) value*ones(sz))]);
net=dlupdate(@double,net);
end
