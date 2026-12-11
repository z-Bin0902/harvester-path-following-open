classdef fusionSharedRlStraightComparisonTest < matlab.unittest.TestCase
    properties
        Bundle
        Scene
    end
    methods (TestClassSetup)
        function loadFrozenPair(t)
            [t.Bundle,t.Scene]=fusion_shared_rl_scenario_runner("full_configuration","FUSION");
        end
    end
    methods (Test)
        function normalModeIsExactlyDefault(t)
            cfg=t.Bundle; memory=fusion_shared_rl_step("init",cfg.fusion);
            input=t.sample(memory,0);
            [oldStyle,a]=t.evaluate(memory,input);
            input.force_mpc_only=false; [explicit,b]=t.evaluate(memory,input);
            t.verifyEqual(explicit,oldStyle); t.verifyEqual(b,a);
            expected=(1-cfg.fusion.alpha_initial)*input.mpc_command_rad+cfg.fusion.alpha_initial*a.rl_command_rad;
            t.verifyEqual(a.command_rad,expected,'AbsTol',1e-12);
        end
        function ablationDoesNotDisableMHEGateOrChangeObservation(t)
            cfg=t.Bundle; memory=fusion_shared_rl_step("init",cfg.fusion);
            input=t.sample(memory,0); [normal,a]=t.evaluate(memory,input);
            input.force_mpc_only=true; [only,b]=t.evaluate(memory,input);
            t.verifyTrue(b.learning_gate); t.verifyEqual(b.alpha_used,0);
            t.verifyEqual(b.command_rad,input.mpc_command_rad,'AbsTol',1e-12);
            t.verifyEqual(b.observation,a.observation); t.verifyEqual(b.normalized_action,a.normalized_action);
            t.verifyEqual(b.rl_command_rad,a.rl_command_rad); t.verifyEqual(only.pending.trust,normal.pending.trust);
            t.verifyEqual(b.reason,"MPC_ONLY_ABLATION");
        end
        function ablationCommitsActualMPCAndPreservesTrust(t)
            cfg=t.Bundle; memory=fusion_shared_rl_step("init",cfg.fusion);
            previous=memory.history(5);
            for tick=0:5
                input=t.sample(memory,tick); input.force_mpc_only=true;
                input.mpc_command_rad=.025*sin(tick+1);
                [memory,o]=t.evaluate(memory,input);
                t.verifyEqual(o.observation(8),previous/cfg.fusion.command_max_rad,'AbsTol',1e-12);
                t.verifyEqual(o.alpha_used,0); t.verifyTrue(o.learning_gate);
                memory=fusion_shared_rl_step("commit",memory,double(tick));
                previous=input.mpc_command_rad;
                t.verifyEqual(memory.history(5),previous,'AbsTol',1e-12);
                t.verifyEqual(memory.mpc_previous_rad,previous,'AbsTol',1e-12);
            end
            t.verifyEqual(size(memory.trust.errors,1),cfg.fusion.trust_window);
            t.verifyGreaterThan(memory.trust.alpha,cfg.fusion.alpha_initial);
        end
        function originalSafetyGatesStillTakePrecedence(t)
            cfg=t.Bundle; memory=fusion_shared_rl_step("init",cfg.fusion);
            input=t.sample(memory,0); input.force_mpc_only=true; input.mhe_available=false;
            [memory,o]=t.evaluate(memory,input);
            t.verifyFalse(o.learning_gate); t.verifyEqual(o.reason,"MHE_OR_MPC_GATE_MPC_ONLY");
            t.verifyEqual(memory.pending.trust.alpha,0);
            memory=fusion_shared_rl_step("init",cfg.fusion);
            input=t.sample(memory,0); input.force_mpc_only=true; input.sensor(1)=0;
            [~,o]=t.evaluate(memory,input);
            t.verifyTrue(o.disabled_zero_exception); t.verifyEqual(o.command_rad,0);
        end
        function repeatedAblationOutputsCommitOnce(t)
            cfg=t.Bundle; memory=fusion_shared_rl_step("init",cfg.fusion);
            input=t.sample(memory,0); input.force_mpc_only=true;
            [memory,o]=t.evaluate(memory,input); [again,oo]=t.evaluate(memory,input);
            t.verifyEqual(memory,again); t.verifyEqual(o,oo);
            memory=fusion_shared_rl_step("commit",memory,0);
            again=fusion_shared_rl_step("commit",memory,0);
            t.verifyEqual(memory,again); t.verifyEqual(memory.next_tick,1);
        end
        function pairAndShortConfigurationRemainFrozen(t)
            [other,scene]=fusion_shared_rl_scenario_runner("full_configuration","MPC_ONLY_ABLATION");
            t.verifyEqual(t.configurationValues(other),t.configurationValues(t.Bundle));
            t.verifyEqual(other.policy.cfg,t.Bundle.policy.cfg);
            t.verifyEqual(other.policy.actor.Learnables,t.Bundle.policy.actor.Learnables);
            t.verifyEqual(scene,t.Scene); t.verifyEqual(scene.tEnd,75); t.verifyEqual(scene.wallLimit,600);
            t.verifyTrue(scene.stop_at_path_end);
            [short,shortScene]=fusion_shared_rl_scenario_runner("configuration");
            t.verifyEqual(t.configurationValues(short),t.configurationValues(t.Bundle));
            t.verifyEqual(short.policy.cfg,t.Bundle.policy.cfg);
            t.verifyEqual(shortScene.tEnd,10); t.verifyEqual(shortScene.wallLimit,120);
            t.verifyEqual(shortScene.plant,scene.plant);
        end
        function schemaAddsReasonWithoutChangingLayout(t)
            s=fusion_shared_rl_output_schema();
            t.verifyEqual(s.schema_code,5201); t.verifyEqual(s.width,45);
            t.verifyEqual(s.observation,34:45); t.verifyEqual(s.reason_codes.MPC_ONLY_ABLATION,4);
            t.verifyEqual(s.reason_codes.DISABLED_ZERO_EXCEPTION,3);
        end
        function invalidVariantAndNonlogicalSwitchRejected(t)
            cfg=t.Bundle; cfg.control_variant="UNKNOWN";
            t.verifyError(@()fusion_shared_rl_runtime("init",cfg),'PFCS:SharedRL:Variant');
            memory=fusion_shared_rl_step("init",t.Bundle.fusion);
            input=t.sample(memory,0); input.force_mpc_only=1;
            t.verifyError(@()t.evaluate(memory,input),'PFCS:SharedRL:Ablation');
        end
    end
    methods (Access=private)
        function value=configurationValues(~,cfg)
            value=rmfield(cfg,'policy');
            if isfield(value,'control_variant'), value=rmfield(value,'control_variant'); end
            % Separate MAT loads create distinct option objects. Compare all
            % public option values, not opaque optimizer object identity.
            optionNames=properties(cfg.mpc.solverOptions); options=struct();
            for k=1:numel(optionNames)
                name=optionNames{k}; options.(name)=cfg.mpc.solverOptions.(name);
            end
            value.mpc.solverOptions=struct('class',string(class(cfg.mpc.solverOptions)), ...
                'parameters',options);
        end
        function input=sample(~,memory,tick)
            input=struct('tick',double(tick),'sensor',[1;2+.25*tick;.4;0;1.25;0;0;0;1.25;0;0;0], ...
                'mpc_command_rad',.01,'mpc_previous_rad',memory.history(5), ...
                'mhe_available',true,'mpc_healthy',true,'reference_valid',true);
        end
        function [memory,o]=evaluate(t,memory,input)
            cfg=t.Bundle;
            [memory,o]=fusion_shared_rl_step("outputs",memory,input,cfg.policy,cfg.path,cfg.reference,cfg.fusion);
        end
    end
end
