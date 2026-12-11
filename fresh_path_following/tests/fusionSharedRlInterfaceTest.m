classdef fusionSharedRlInterfaceTest < matlab.unittest.TestCase
    % Frozen real Actor; synthetic Sensor/MPC samples, never Plant trajectories.
    properties
        policy
        cfg
        path
        reference
    end
    methods (TestClassSetup)
        function loadApprovedFixture(t)
            root=fileparts(fileparts(mfilename('fullpath')));
            a=load(fullfile(root,'results','rl_td3_preview_training', ...
                'small_joint_20260914_212745_527','final_state.mat'),'state');
            b=load(fullfile(root,'results','fusion_td3_frozen_critic_training', ...
                'train_20260928_084108_227','configuration.mat'),'c');
            t.assertEqual(a.state.actor_step,30);
            t.policy=struct('cfg',a.state.cfg,'actor',a.state.actor,'UseExplorationPolicy',false);
            t.cfg=b.c.fusion; t.path=b.c.path; t.reference=b.c.reference;
            t.assertEqual(t.cfg.alpha_max,0.8); t.assertEqual(t.cfg.alpha_initial,0.2);
            t.assertEqual(t.cfg.trust_window,3); t.assertEqual(t.policy.cfg.Ts,0.2);
        end
    end
    methods (Test)
        function originalObservationAndActor(t)
            h=zeros(7,1); h(5)=deg2rad(2); sensor=t.sensor();
            before=t.policy.actor.Learnables;
            p=t.proposal(sensor,h);
            [obs,ref]=rl_td3_preview_observation(sensor,t.path,[],t.reference, ...
                t.policy.cfg,h(5),h(6),false);
            a=double(extractdata(predict(t.policy.actor,dlarray(single(obs),'CB'))));
            [u,~]=rl_td3_preview_action(a,h(5),t.policy.cfg);
            t.verifyTrue(p.enabled && p.reference_valid && p.valid);
            t.verifyEqual(p.observation,obs,'AbsTol',1e-12);
            t.verifyEqual(p.reference,ref);
            t.verifyEqual(p.normalized_action,a,'AbsTol',1e-6);
            t.verifyEqual(p.command_rad,u,'AbsTol',1e-12+t.policy.cfg.action_step_rad*1e-6);
            t.verifyEqual(p.observation(8),h(5)/t.policy.cfg.action_upper_rad,'AbsTol',1e-12);
            t.verifyEqual(p.observation(10:12),zeros(3,1),'AbsTol',1e-12);
            t.verifyEqual(t.policy.actor.Learnables,before);
        end
        function measuredDerivativeAndFirstSample(t)
            h=zeros(7,1); sensor=t.sensor(); sensor(8)=deg2rad(1);
            p=t.proposal(sensor,h); t.verifyEqual(p.observation(9),0);
            h=p.provisional_history; h(5)=deg2rad(-2); sensor(8)=deg2rad(1.8);
            p=t.proposal(sensor,h);
            expected=(sensor(8)-h(6))/t.cfg.Ts/t.policy.cfg.action_rate_limit_rad_s;
            t.verifyEqual(p.observation(9),expected,'AbsTol',1e-12);
            t.verifyEqual(p.observation(8),h(5)/t.cfg.command_max_rad,'AbsTol',1e-12);
        end
        function originalActionMapping(t)
            for previous=deg2rad([-32,-30,0,30,32])
                for request=[-2,-1,-.3,0,.7,1,2]
                    [u,a,v]=fusion_shared_rl_policy("decode",request,previous,t.policy.cfg);
                    [expected,originalA]=rl_td3_preview_action(request,previous,t.policy.cfg);
                    t.verifyTrue(v); t.verifyEqual(a,originalA);
                    t.verifyEqual(u,expected,'AbsTol',1e-12);
                end
            end
        end
        function originalDisabledHoldsPrevious(t)
            h=zeros(7,1); h(5)=deg2rad(10); sensor=t.sensor(); sensor(1)=0;
            p=t.proposal(sensor,h);
            t.verifyFalse(p.enabled); t.verifyEqual(p.command_rad,h(5),'AbsTol',1e-12);
            t.verifyEqual(p.observation,zeros(12,1));
        end
        function originalInvalidReferenceHoldsPrevious(t)
            h=[1;0;0;1;deg2rad(5);0;1]; p=t.proposal(t.sensor(),h);
            t.verifyFalse(p.reference_valid);
            t.verifyEqual(p.normalized_action,0); t.verifyEqual(p.command_rad,h(5),'AbsTol',1e-12);
        end
        function convexEndpoints(t)
            c=t.cfg; c.alpha_max=1; % Only a mathematical boundary fixture.
            for alpha=[0,1]
                o=fusion_command_mix(-.02,.03,0,alpha,c);
                expected=-.02; if alpha==1, expected=.03; end
                t.verifyEqual(o.command_rad,expected,'AbsTol',1e-12);
            end
        end
        function opposingCandidatesAndChangingAlpha(t)
            previous=0;
            for alpha=[0,.8,.1,.7,.2,0,.8]
                lo=max(-t.cfg.command_max_rad,previous-t.cfg.command_increment_max_rad);
                hi=min(t.cfg.command_max_rad,previous+t.cfg.command_increment_max_rad);
                o=fusion_command_mix(lo,hi,previous,alpha,t.cfg);
                t.verifyEqual(o.command_rad,(1-alpha)*lo+alpha*hi,'AbsTol',1e-12);
                t.verifyLessThanOrEqual(abs(o.command_rad-previous),t.cfg.command_increment_max_rad+1e-12);
                previous=o.command_rad;
            end
        end
        function positiveAndNegativeAngleBoundaries(t)
            for previous=deg2rad([-32,-31,31,32])
                lo=max(-t.cfg.command_max_rad,previous-t.cfg.command_increment_max_rad);
                hi=min(t.cfg.command_max_rad,previous+t.cfg.command_increment_max_rad);
                for alpha=[0,.2,.8]
                    o=fusion_command_mix(lo,hi,previous,alpha,t.cfg);
                    t.verifyGreaterThanOrEqual(o.command_rad,lo-1e-12);
                    t.verifyLessThanOrEqual(o.command_rad,hi+1e-12);
                    t.verifyLessThanOrEqual(abs(o.command_rad),t.cfg.command_max_rad+1e-12);
                end
            end
        end
        function rejectsInvalidAlpha(t)
            for alpha=[-.1,.9,1.1]
                t.verifyError(@()fusion_command_mix(0,0,0,alpha,t.cfg),'PFCS:SharedRL:Alpha');
            end
            c=t.cfg; c.alpha_max=1.1;
            t.verifyError(@()fusion_shared_rl_step("init",c),'PFCS:SharedRL:Configuration');
        end
        function rejectsInvalidMPCCandidate(t)
            for candidate=[NaN,Inf,deg2rad(4)]
                t.verifyError(@()fusion_command_mix(candidate,0,0,.2,t.cfg),'PFCS:SharedRL:MPCCandidate');
            end
        end
        function invalidActorOutputFallsBack(t)
            requests={NaN,Inf,[0;1],1i};
            for k=1:numel(requests)
                [u,~,valid]=fusion_shared_rl_policy("decode",requests{k},0,t.policy.cfg);
                t.verifyFalse(valid);
                o=fusion_command_mix(.01,u,0,.2,t.cfg);
                t.verifyEqual(o.command_rad,.01,'AbsTol',1e-12);
                t.verifyEqual(o.alpha_used,0); t.verifyFalse(o.rl_valid);
                t.verifyEqual(o.reason,"INVALID_RL_MPC_ONLY");
            end
        end
        function actualMixedCommandIsCommitted(t)
            m=t.initial(); input=t.input(m,0); p=t.proposal(input.sensor,m.history);
            input.mpc_command_rad=-sign(p.command_rad+eps)*t.cfg.command_increment_max_rad;
            [staged,o]=t.outputs(m,input);
            t.verifyEqual(staged.history,m.history); % Outputs is not a commit.
            m=fusion_shared_rl_step("commit",staged,0);
            t.verifyEqual(m.history(5),o.command_rad,'AbsTol',1e-12);
            t.verifyEqual(m.mpc_previous_rad,o.command_rad,'AbsTol',1e-12);
            t.verifyGreaterThan(abs(m.history(5)-p.command_rad),1e-5);
            input=t.input(m,1); [~,next]=t.outputs(m,input);
            t.verifyEqual(next.observation(8),o.command_rad/t.cfg.command_max_rad,'AbsTol',1e-12);
            expected=rl_td3_preview_action(next.normalized_action,o.command_rad,t.policy.cfg);
            t.verifyEqual(next.rl_command_rad,expected,'AbsTol',1e-12);
        end
        function repeatedOutputsAndCommitAreIdempotent(t)
            m=t.initial(); input=t.input(m,0); [m,o]=t.outputs(m,input);
            changed=input; changed.sensor(:)=NaN;
            [again,oo]=t.outputs(m,changed);
            t.verifyEqual(again,m); t.verifyEqual(oo,o);
            m=fusion_shared_rl_step("commit",m,0);
            twice=fusion_shared_rl_step("commit",m,0); t.verifyEqual(twice,m);
            [after,ooo]=t.outputs(m,changed); t.verifyEqual(after,m); t.verifyEqual(ooo,o);
            t.verifyEqual(size(m.trust.errors,1),1);
        end
        function trustUsesCurrentAlphaAndNextTickUpdate(t)
            m=t.initial(); expected=m.trust;
            for tick=0:4
                input=t.input(m,tick); p=t.proposal(input.sensor,m.history);
                current=expected.alpha;
                [expected,d]=fusion_trust_step([p.reference.ey;p.reference.ePsi],expected,t.cfg);
                [m,o]=t.outputs(m,input);
                t.verifyEqual(o.alpha_used,current,'AbsTol',1e-12);
                t.verifyEqual(o.alpha_next,expected.alpha,'AbsTol',1e-12);
                t.verifyEqual(o.trust_diagnostic.window_count,d.window_count);
                m=fusion_shared_rl_step("commit",m,tick);
                t.verifyEqual(m.trust,expected);
            end
        end
        function unavailableMHEGatesRL(t)
            m=t.initial(); input=t.input(m,0); input.mhe_available=false;
            input.mpc_command_rad=.01; [m,o]=t.outputs(m,input);
            t.verifyEqual(o.command_rad,.01,'AbsTol',1e-12); t.verifyEqual(o.alpha_used,0);
            m=fusion_shared_rl_step("commit",m,0);
            t.verifyEqual(m.trust.alpha,0); t.verifyEmpty(m.trust.errors);
        end
        function unhealthyMPCGatesRL(t)
            m=t.initial(); input=t.input(m,0); input.mpc_healthy=false;
            input.mpc_command_rad=-.01; [m,o]=t.outputs(m,input);
            t.verifyEqual(o.command_rad,-.01,'AbsTol',1e-12); t.verifyEqual(o.alpha_used,0);
            t.verifyEqual(m.pending.trust.alpha,0);
        end
        function disabledFusionZeroIsExplicitException(t)
            c=t.cfg; c.initial_history_rad=deg2rad([10;10]);
            m=fusion_shared_rl_step("init",c); input=t.input(m,0); input.sensor(1)=0;
            [m,o]=fusion_shared_rl_step("outputs",m,input,t.policy,t.path,t.reference,c);
            t.verifyTrue(o.disabled_zero_exception); t.verifyEqual(o.command_rad,0);
            t.verifyGreaterThan(abs(o.command_rad-o.previous_command_rad),c.command_increment_max_rad);
            m=fusion_shared_rl_step("commit",m,0);
            t.verifyEqual(m.history(5),0); t.verifyEqual(m.mpc_previous_rad,0);
        end
        function invalidFusionReferenceDisables(t)
            m=t.initial(); input=t.input(m,0); input.reference_valid=false;
            [m,o]=t.outputs(m,input);
            t.verifyTrue(o.disabled_zero_exception); t.verifyEqual(o.command_rad,0);
            t.verifyEqual(m.pending.trust.alpha,0);
        end
        function sequencingAndPredecessorAreEnforced(t)
            m=t.initial(); input=t.input(m,0);
            bad=input; bad.mpc_previous_rad=.01;
            t.verifyError(@()t.outputs(m,bad),'PFCS:SharedRL:HistoryMismatch');
            [m,~]=t.outputs(m,input); input.tick=1;
            t.verifyError(@()t.outputs(m,input),'PFCS:SharedRL:Tick');
            t.verifyError(@()fusion_shared_rl_step("commit",m,1),'PFCS:SharedRL:Commit');
            m=fusion_shared_rl_step("commit",m,0); input.tick=2;
            t.verifyError(@()t.outputs(m,input),'PFCS:SharedRL:Tick');
        end
    end
    methods (Access=private)
        function sensor=sensor(~)
            sensor=[1;0;.4;0;1.25;0;0;0;1.25;0;0;0];
        end
        function m=initial(t)
            m=fusion_shared_rl_step("init",t.cfg);
        end
        function p=proposal(t,sensor,h)
            p=fusion_shared_rl_policy("evaluate",t.policy,sensor,t.path,t.reference,h);
        end
        function input=input(t,m,tick)
            sensor=t.sensor(); sensor(2)=tick*.25;
            input=struct('tick',double(tick),'sensor',sensor, ...
                'mpc_command_rad',m.history(5),'mpc_previous_rad',m.history(5), ...
                'mhe_available',true,'mpc_healthy',true,'reference_valid',true);
        end
        function [m,o]=outputs(t,m,input)
            [m,o]=fusion_shared_rl_step("outputs",m,input,t.policy,t.path,t.reference,t.cfg);
        end
    end
end
