classdef fusionTd3TrainingTest < matlab.unittest.TestCase
    properties
        Configuration
        InitialNetworks
    end
    properties (TestParameter)
        projectionCase=struct( ...
            'interior',[.3,.2,0,0,1], ...
            'positive_rate',[.7,.8,3.2,0,1], ...
            'negative_rate',[-.7,.8,-3.2,0,1], ...
            'positive_angle',[2,.8,31.2,32,1], ...
            'negative_angle',[-2,.8,-31.2,-32,1], ...
            'zero_trust',[.7,0,0,0,1], ...
            'disabled',[.7,0,0,0,0])
        derivativeCase=struct('interior',[.2,0,1], ...
            'saturated',[.4,2.96,0], ...
            'near_inside',[.3-1e-4,2.96,1], ...
            'near_outside',[.3+1e-4,2.96,0])
    end
    methods (TestClassSetup)
        function configure(t)
            root=fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
            source=fullfile(root,'results','fusion_closed_loop_validation', ...
                'checks_20260921_213419_658','configuration.mat');
            loaded=load(source,'c');
            t.Configuration=fusion_td3_config(loaded.c.fusion);
            t.InitialNetworks=fusion_td3_networks(t.Configuration,1729);
        end
    end
    methods (Test)
        function networksStartAtZeroResidualAndIndependentCritics(t)
            s=t.InitialNetworks; cfg=t.Configuration;
            y=forward(s.actor,dlarray(ones(10,3),'CB'));
            t.verifyEqual(double(extractdata(y)),zeros(1,3),'AbsTol',1e-12);
            t.verifyNotEqual(parameters(s.critic1),parameters(s.critic2));
            t.verifyEqual(parameters(s.target_actor),parameters(s.actor),'AbsTol',1e-12);
            t.verifyEqual(cfg.actor_width,10); t.verifyEqual(cfg.context_width,34);
            t.verifyEqual(cfg.critic_input_width,35);
        end
        function contextContainsDeclaredScalesWithoutClipping(t)
            cfg=t.Configuration; input=contextInput(cfg);
            input.vx_measured=2.5; input.remaining_m=15;
            input.kappa_preview=(0:13)'*.01;
            input.theta_control=cfg.fusion.theta_center+.1*cfg.fusion.theta_scale;
            c=fusion_td3_context(input,cfg);
            t.verifyEqual(c(1:10),input.actor_observation,'AbsTol',1e-12);
            t.verifyEqual(c(11:14),.1*ones(4,1),'AbsTol',1e-12);
            t.verifyEqual(c(15),1.25,'AbsTol',1e-12);
            t.verifyEqual(c(20),.25,'AbsTol',1e-12);
            t.verifyEqual(c(21:34),input.kappa_preview*5.2,'AbsTol',1e-12);
        end
        function truthFieldRejected(t)
            cfg=t.Configuration; input=contextInput(cfg); input.truth=0;
            t.verifyError(@() fusion_td3_context(input,cfg),'PFCS:FusionTD3:ContextFields');
        end
        function unsafeBaselineRejected(t)
            cfg=t.Configuration; input=contextInput(cfg); input.base_command=deg2rad(4);
            t.verifyError(@() fusion_td3_context(input,cfg),'PFCS:FusionTD3:UnsafeBase');
        end
        function projectionMatchesExistingRuntime(t,projectionCase)
            cfg=t.Configuration; v=projectionCase; input=contextInput(cfg);
            input.alpha_used=v(2); input.base_command=deg2rad(v(3));
            input.actor_observation(9)=deg2rad(v(4))/cfg.fusion.history_scale_rad;
            input.residual_enabled=logical(v(5)); c=fusion_td3_context(input,cfg);
            [a,u]=fusion_td3_projection(v(1),c,cfg);
            [expected,d]=fusion_residual_action(v(1)*v(5),v(2),deg2rad(v(3)),deg2rad(v(4)),cfg.fusion);
            t.verifyEqual(u,expected,'AbsTol',1e-12);
            t.verifyEqual(a,d.admissible_residual_rad/cfg.fusion.residual_max_rad,'AbsTol',1e-12);
        end
        function projectionGradientMatchesFiniteDifference(t,derivativeCase)
            cfg=t.Configuration; v=derivativeCase; input=contextInput(cfg);
            input.alpha_used=.8; input.base_command=deg2rad(v(2));
            c=fusion_td3_context(input,cfg); h=1e-6;
            g=dlfeval(@projectionGradient,dlarray(v(1),'CB'),c,cfg);
            fd=(fusion_td3_projection(v(1)+h,c,cfg)-fusion_td3_projection(v(1)-h,c,cfg))/(2*h);
            t.verifyEqual(g,v(3),'AbsTol',1e-10); t.verifyEqual(g,fd,'AbsTol',1e-7);
        end
        function exactProjectionKinkHasCorrectOneSidedSlopes(t)
            cfg=t.Configuration; input=contextInput(cfg); input.alpha_used=.8;
            input.base_command=deg2rad(2.96); c=fusion_td3_context(input,cfg); h=1e-6;
            at=fusion_td3_projection(.3,c,cfg);
            left=(at-fusion_td3_projection(.3-h,c,cfg))/h;
            right=(fusion_td3_projection(.3+h,c,cfg)-at)/h;
            t.verifyEqual(left,1,'AbsTol',1e-7); t.verifyEqual(right,0,'AbsTol',1e-7);
        end
        function transitionUsesEndMeasurementsAndExecutedResidual(t)
            cfg=t.Configuration; r=record(cfg,1,.2,true,"CONTINUE");
            terms=r.reward_terms;
            t.verifyEqual(r.reward,sum([terms.lateral,terms.heading,terms.yaw_tracking,terms.residual,terms.boundary]),'AbsTol',1e-12);
            t.verifyEqual(terms.lateral,-cfg.fusion.reward_weights(1)*r.after.measurement.ey^2,'AbsTol',1e-12);
            t.verifyEqual(r.action_normalized,r.action.admissible_residual_rad/cfg.fusion.residual_max_rad,'AbsTol',1e-12);
            t.verifyEqual(r.after.context(9)*cfg.fusion.history_scale_rad,r.action.command_rad,'AbsTol',1e-12);
        end
        function rateProjectedRequestCannotBeStoredAsExecutedAction(t)
            cfg=t.Configuration; r=record(cfg,1,.2,true,"CONTINUE");
            r.action.admissible_residual_rad=cfg.fusion.residual_max_rad;
            t.verifyError(@() fusion_td3_transition("build",r.before,r.after,r.action,r.meta,cfg), ...
                'PFCS:FusionTD3:ExecutedAction');
        end
        function zeroTrustKeepsUnweightedPenalty(t)
            cfg=t.Configuration; r=record(cfg,1,0,true,"CONTINUE");
            t.verifyEqual(r.action.command_rad,0,'AbsTol',1e-12);
            t.verifyGreaterThan(abs(r.action.admissible_residual_rad),0);
            t.verifyLessThan(r.reward_terms.residual,0);
        end
        function disabledResidualProducesZeroAction(t)
            cfg=t.Configuration; r=record(cfg,1,0,false,"CONTINUE");
            t.verifyEqual(r.action_normalized,0,'AbsTol',1e-12);
            t.verifyEqual(r.reward_terms.residual,0,'AbsTol',1e-12);
        end
        function nonFiveHzTransitionRejected(t)
            cfg=t.Configuration; r=record(cfg,1,.2,true,"CONTINUE"); r.after.time_s=.4;
            t.verifyError(@() fusion_td3_transition("build",r.before,r.after,r.action,r.meta,cfg), ...
                'PFCS:FusionTD3:SampleTime');
        end
        function validationRoleRejected(t)
            cfg=t.Configuration; r=record(cfg,1,.2,true,"CONTINUE"); r.meta.data_role="VALIDATION";
            t.verifyError(@() fusion_td3_transition("build",r.before,r.after,r.action,r.meta,cfg), ...
                'PFCS:FusionTD3:DataRole');
        end
        function duplicateTransitionRejected(t)
            cfg=t.Configuration; r=record(cfg,1,.2,true,"CONTINUE");
            t.verifyError(@() fusion_td3_transition("batch",[r,r],cfg),'PFCS:FusionTD3:Duplicate');
        end
        function abnormalTerminationRejected(t)
            cfg=t.Configuration; r=record(cfg,1,.2,true,"CONTINUE"); r.meta.end_reason="PLANT_FAULT";
            t.verifyError(@() fusion_td3_transition("build",r.before,r.after,r.action,r.meta,cfg), ...
                'PFCS:FusionTD3:AbnormalTermination');
        end
        function staleRewardRejected(t)
            cfg=t.Configuration; b=makeBatch(cfg,.2,true); b.reward(1)=b.reward(1)+1;
            t.verifyError(@() fusion_td3_transition("validate_batch",b,cfg),'PFCS:FusionTD3:Reward');
        end
        function nearBoundaryUsesMeasuredRateProxy(t)
            cfg=t.Configuration; r=record(cfg,1,.2,true,"CONTINUE");
            r.after.measurement.delta_rad=cfg.fusion.physical_rate_max_rad_s*cfg.Ts*.96;
            r.after.context(cfg.index.delta)=r.after.measurement.delta_rad/cfg.delta_scale;
            changed=fusion_td3_transition("build",r.before,r.after,r.action,r.meta,cfg);
            t.verifyTrue(changed.near_boundary);
            t.verifyEqual(changed.reward_terms.boundary,-cfg.fusion.violation_penalty,'AbsTol',1e-12);
        end
        function targetUsesNextProjectionMinimumAndSeparateEndMasks(t)
            cfg=t.Configuration; s=t.InitialNetworks;
            s.target_critic1=constantCritic(2); s.target_critic2=constantCritic(-3);
            a=record(cfg,1,.2,true,"PATH_END"); b=record(cfg,2,.2,true,"TIME_LIMIT");
            b.after.context(cfg.index.base)=(b.action.command_rad+cfg.fusion.command_increment_max_rad)/cfg.base_scale;
            b=fusion_td3_transition("build",b.before,b.after,b.action,b.meta,cfg);
            batch=fusion_td3_transition("batch",[a,b],cfg);
            [target,~,d]=fusion_td3_losses("target",s,batch,cfg,[0,5]);
            t.verifyEqual(target,[batch.reward(1),batch.reward(2)-3*cfg.gamma],'AbsTol',1e-12);
            t.verifyEqual(d.target_noise,[0,.2],'AbsTol',1e-12);
            t.verifyEqual(d.target_action(2),0,'AbsTol',1e-12);
            t.verifyEqual(d.bootstrap,[false,true]);
        end
        function criticLossAndBiasGradientMatchAnalyticValues(t)
            cfg=t.Configuration; s=t.InitialNetworks; b=makeBatch(cfg,.2,true);
            s.critic1=constantCritic(2); s.critic2=constantCritic(-3);
            target=1:4;
            [loss,g]=dlfeval(@fusion_td3_losses,"critic",s,b,cfg,target);
            t.verifyEqual(double(extractdata(loss.critic1)),mean((2-target).^2),'AbsTol',1e-12);
            t.verifyEqual(double(extractdata(loss.critic2)),mean((-3-target).^2),'AbsTol',1e-12);
            t.verifyEqual(outputBiasGradient(g.critic1),2*mean(2-target),'AbsTol',1e-12);
            t.verifyEqual(outputBiasGradient(g.critic2),2*mean(-3-target),'AbsTol',1e-12);
        end
        function actorChainGradientMatchesParameterPerturbation(t)
            cfg=t.Configuration; s=t.InitialNetworks; b=makeBatch(cfg,.2,true);
            [~,g]=dlfeval(@fusion_td3_losses,"actor",s,b,cfg,[]);
            normG=norm(tableVector(g)); t.assertGreaterThan(normG,1e-10);
            direction=g; direction.Value=cellfun(@(v) v/normG,g.Value,'UniformOutput',false);
            h=1e-5; plus=s; minus=s;
            plus.actor=dlupdate(@(p,d) p+h*d,s.actor,direction);
            minus.actor=dlupdate(@(p,d) p-h*d,s.actor,direction);
            lp=dlfeval(@fusion_td3_losses,"actor",plus,b,cfg,[]);
            lm=dlfeval(@fusion_td3_losses,"actor",minus,b,cfg,[]);
            fd=double(extractdata((lp-lm)/(2*h)));
            t.verifyEqual(fd,normG,'AbsTol',1e-6);
        end
        function frozenActorAllowsOnlyCriticAndCriticTargetsToMove(t)
            cfg=t.Configuration; s=t.InitialNetworks; b=makeBatch(cfg,.2,true);
            a=fusion_td3_update("step",s,b,cfg,zeros(1,4),false);
            [a,d]=fusion_td3_update("step",a,b,cfg,zeros(1,4),false);
            t.verifyEqual(parameters(a.actor),parameters(s.actor),'AbsTol',1e-12);
            t.verifyEqual(parameters(a.target_actor),parameters(s.target_actor),'AbsTol',1e-12);
            t.verifyNotEqual(parameters(a.target_critic1),parameters(s.target_critic1));
            t.verifyEqual(a.actor_updates,0); t.verifyEqual(a.critic_updates,2);
            t.verifyTrue(d.target_critics_updated); t.verifyFalse(d.actor_updated);
        end
        function delayedActorAndTargetUpdatesHaveSeparateCounts(t)
            cfg=t.Configuration; s=t.InitialNetworks; b=makeBatch(cfg,.2,true);
            [first,d1]=fusion_td3_update("step",s,b,cfg,zeros(1,4),true);
            [second,d2]=fusion_td3_update("step",first,b,cfg,zeros(1,4),true);
            t.verifyFalse(d1.actor_updated); t.verifyTrue(d2.actor_updated);
            t.verifyEqual(second.critic_updates,2); t.verifyEqual(second.actor_updates,1);
            t.verifyEqual(parameters(second.target_actor), ...
                (1-cfg.target_tau)*parameters(s.target_actor)+cfg.target_tau*parameters(second.actor),'AbsTol',1e-12);
            t.verifyEqual(d2.critic_total,d2.critic1_loss+d2.critic2_loss,'AbsTol',1e-12);
        end
        function zeroTrustBatchSkipsActorOptimizer(t)
            cfg=t.Configuration; s=t.InitialNetworks; b=makeBatch(cfg,0,true);
            first=fusion_td3_update("step",s,b,cfg,zeros(1,4),true);
            [second,d]=fusion_td3_update("step",first,b,cfg,zeros(1,4),true);
            t.verifyTrue(d.actor_skipped); t.verifyEqual(second.actor_updates,0);
            t.verifyEqual(second.actor_skips,1); t.verifyTrue(d.target_critics_updated);
            t.verifyEqual(parameters(second.actor),parameters(s.actor),'AbsTol',1e-12);
        end
        function updateRejectsRealTrainingAuthorization(t)
            cfg=t.Configuration; cfg.real_training_authorized=true;
            b=makeBatch(t.Configuration,.2,true);
            t.verifyError(@() fusion_td3_update("step",t.InitialNetworks,b,cfg,zeros(1,4),true), ...
                'PFCS:FusionTD3:Authorization');
        end
        function updateRejectsDevelopmentBatch(t)
            cfg=t.Configuration; b=makeBatch(cfg,.2,true); b.data_role(:)="DEV";
            t.verifyError(@() fusion_td3_update("step",t.InitialNetworks,b,cfg,zeros(1,4),true), ...
                'PFCS:FusionTD3:DataRole');
        end
        function updateBudgetRejectsExtraSteps(t)
            cfg=t.Configuration; s=t.InitialNetworks; s.critic_updates=20;
            b=makeBatch(cfg,.2,true);
            t.verifyError(@() fusion_td3_update("step",s,b,cfg,zeros(1,4),true), ...
                'PFCS:FusionTD3:UpdateBudget');
        end
    end
end

function input=contextInput(cfg)
input=struct('actor_observation',[.1;.01;.02;.03;zeros(6,1)], ...
    'theta_control',cfg.fusion.theta_center,'vx_measured',1.25,'delta_measured',0, ...
    'base_command',0,'alpha_used',.2,'residual_enabled',true, ...
    'remaining_m',40,'path_length_m',60,'kappa_preview',zeros(14,1));
end

function r=record(cfg,id,alpha,enabled,reason)
input=contextInput(cfg); input.alpha_used=alpha; input.residual_enabled=enabled;
before=struct('time_s',(id-1)*cfg.Ts,'context',fusion_td3_context(input,cfg), ...
    'measurement',struct('ey',.2,'ePsi',.01,'yaw_rate',.02,'vx',1.25,'kappa',0,'delta_rad',0));
actor=.25; noise=.15;
if ~enabled, actor=0; noise=0; end
[u,d]=fusion_residual_action(actor+noise,alpha,0,0,cfg.fusion);
action=struct('actor_output',actor,'exploration_noise',noise, ...
    'admissible_residual_rad',d.admissible_residual_rad, ...
    'weighted_residual_rad',d.weighted_correction_rad,'command_rad',u);
next=input; next.actor_observation(9)=u/cfg.fusion.history_scale_rad;
next.delta_measured=.001*id; next.remaining_m=39.75;
if reason=="PATH_END", next.remaining_m=0; end
after=struct('time_s',id*cfg.Ts,'context',fusion_td3_context(next,cfg), ...
    'measurement',struct('ey',.18+.01*id,'ePsi',.008,'yaw_rate',.01, ...
    'vx',1.25,'kappa',0,'delta_rad',next.delta_measured));
meta=struct('data_role',cfg.data_role,'source_id',"SYNTHETIC_UNIT_FIXTURE", ...
    'episode_id',"case_"+id,'policy_version',"UNTRAINED_TEST_CALLBACK",'end_reason',reason);
r=fusion_td3_transition("build",before,after,action,meta,cfg);
end

function b=makeBatch(cfg,alpha,enabled)
records=arrayfun(@(k) record(cfg,k,alpha,enabled,"CONTINUE"),1:4);
b=fusion_td3_transition("batch",records,cfg);
end

function g=projectionGradient(z,c,cfg)
value=fusion_td3_projection(z,c,cfg);
g=double(extractdata(dlgradient(value,z)));
end

function v=parameters(net)
v=tableVector(net.Learnables);
end

function v=tableVector(t)
data=cellfun(@(x) double(extractdata(x(:))),t.Value,'UniformOutput',false);
v=vertcat(data{:});
end

function v=outputBiasGradient(t)
idx=string(t.Layer)=="value" & string(t.Parameter)=="Bias";
v=double(extractdata(t.Value{idx}));
end

function net=constantCritic(value)
net=dlnetwork([featureInputLayer(35,'Normalization','none'); ...
    fullyConnectedLayer(64,'WeightsInitializer','zeros','BiasInitializer','zeros'); reluLayer; ...
    fullyConnectedLayer(64,'WeightsInitializer','zeros','BiasInitializer','zeros'); reluLayer; ...
    fullyConnectedLayer(1,'Weights',zeros(1,64),'Bias',value,'Name','value')]);
net=dlupdate(@double,net);
end
