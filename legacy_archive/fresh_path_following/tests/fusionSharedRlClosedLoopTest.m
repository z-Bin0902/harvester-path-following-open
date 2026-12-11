classdef fusionSharedRlClosedLoopTest < matlab.unittest.TestCase
    properties
        c
        v
        source
    end
    methods (TestClassSetup)
        function frozenConfiguration(t)
            [t.c,t.v,t.source]=fusion_shared_rl_scenario_runner("configuration");
        end
    end
    methods (Test)
        function onlyReservationAndDurationChange(t)
            t.verifyEqual(t.c.mpc.uMax,deg2rad(32),'AbsTol',1e-12);
            t.verifyEqual(t.source.original_mpc.uMax,deg2rad(31.2),'AbsTol',1e-12);
            t.verifyEqual(rmfield(t.c.mpc,{'uMax','meta'}),rmfield(t.source.original_mpc,{'uMax','meta'}));
            t.verifyEqual(t.v.plant,t.source.original_scenario.plant);
            t.verifyEqual(t.v.tEnd,10); t.verifyEqual(t.v.wallLimit,120);
            t.verifyEqual(t.c.policy.cfg.observation_dimension,12);
            t.verifyFalse(t.c.policy.UseExplorationPolicy);
        end
        function populatedStateRoundTrip(t)
            c=t.c; m=fusion_shared_rl_runtime("init",c);
            m.ref=[1;2;0;0]; m.lastDelta=.02; m.hasDelta=true; m.hasTheta=true;
            m.mpc.plan=.04*ones(c.mpc.Np,1); m.mpc.lastU=.03;
            m.mpc.z0=[m.mpc.plan;.001;0;0]; m.mpc.failCount=1;
            m.shared.history=[1;2;0;0;.03;.02;1]; m.shared.applied_history=[.03;.01];
            m.shared.mpc_previous_rad=.03; m.shared.trust.alpha=.21;
            m.shared.trust.errors=[.4,0;.3,.001];
            m.shared.next_tick=2; m.shared.last_committed_tick=1;
            v=fusion_shared_rl_runtime("pack",c,m);
            restored=fusion_shared_rl_runtime("unpack",c,v);
            t.verifyEqual(restored,m);
            t.verifyEqual(fusion_shared_rl_runtime("pack",c,restored),v);
        end
        function disabledZeroPreservesMHEParameters(t)
            c=t.c; c.fusion.initial_history_rad=deg2rad([10;10]);
            m=fusion_shared_rl_runtime("init",c); oldTheta=m.theta;
            [next,u,diag,trace]=fusion_shared_rl_runtime("step",c,m,0,zeros(12,1),nan(15,1));
            t.verifyEqual(u,0); t.verifyEqual(next.theta,oldTheta);
            t.verifyEqual(next.mpc.lastU,0); t.verifyEqual(next.shared.history(5),0);
            t.verifyEqual(next.shared.next_tick,1); t.verifyEqual(trace(20),1);
            t.verifyEqual(diag(13),0); t.verifyEqual(next.shared.trust.alpha,0);
            t.verifyGreaterThan(abs(u-m.mpc.lastU),c.fusion.command_increment_max_rad);
            % Evaluating again from the same committed state is deterministic.
            [again,uu]=fusion_shared_rl_runtime("step",c,m,0,zeros(12,1),nan(15,1));
            t.verifyEqual(fusion_shared_rl_runtime("pack",c,again), ...
                fusion_shared_rl_runtime("pack",c,next)); t.verifyEqual(uu,u);
        end
        function tickAndActualPredecessorGuards(t)
            c=t.c; m=fusion_shared_rl_runtime("init",c);
            t.verifyError(@()fusion_shared_rl_runtime("step",c,m,.1,zeros(12,1),zeros(15,1)), ...
                'PFCS:SharedRL:Tick');
            m.mpc.lastU=.01;
            t.verifyError(@()fusion_shared_rl_runtime("step",c,m,0,zeros(12,1),zeros(15,1)), ...
                'PFCS:SharedRL:HistoryMismatch');
        end
        function newTraceCarriesBothActualHistories(t)
            c=t.c; m=fusion_shared_rl_runtime("init",c);
            [next,~,~,trace]=fusion_shared_rl_runtime("step",c,m,0,zeros(12,1),zeros(15,1));
            s=fusion_shared_rl_output_schema();
            t.verifyEqual(trace(1),5201); t.verifyEqual(numel(trace),s.width);
            t.verifyEqual(numel(s.observation),12);
            t.verifyEqual(trace(s.index.mpc_lastU_next_rad),next.mpc.lastU);
            t.verifyEqual(trace(s.index.rl_lastU_next_rad),next.shared.history(5));
            t.verifyEqual(trace(s.index.reason_code),s.reason_codes.DISABLED_ZERO_EXCEPTION);
        end
        function uncommittedStateCannotBeSerialized(t)
            c=t.c; m=fusion_shared_rl_runtime("init",c);
            m.shared.pending=struct('history',m.shared.history);
            t.verifyError(@()fusion_shared_rl_runtime("pack",c,m),'PFCS:SharedRL:PackedState');
        end
    end
end
