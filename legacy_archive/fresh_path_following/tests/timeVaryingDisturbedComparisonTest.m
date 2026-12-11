classdef timeVaryingDisturbedComparisonTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function paths(t)
            root=fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end
    methods (Test)
        function eventTimeDependsOnlyOnReferenceSpeed(t)
            for v=[.8,1.25,2]
                d=run_time_varying_disturbed_mismatch_comparison('force_schedule',v,100,1000);
                t.verifyEqual(v*d.time_s(1:9),[0;15;17;23;25;35;37;43;45],'AbsTol',1e-12);
                t.verifyEqual(d.lateral_force_n,[0;0;1000;1000;0;0;-1000;-1000;0;0]);
                t.verifyEqual(d.application_height_m,1);
                t.verifyEqual(d.time_s(end),100);t.verifyGreaterThan(min(diff(d.time_s)),0);
            end
        end
        function rampsAndZeroForceOutsideEvents(t)
            d=run_time_varying_disturbed_mismatch_comparison('force_schedule',1.25,100,1000);
            travel=[0,14,16,20,24,30,36,40,44,50];
            observed=interp1(d.time_s,d.lateral_force_n,travel/1.25,'linear');
            t.verifyEqual(observed,[0,0,500,1000,500,0,-500,-1000,-500,0],'AbsTol',1e-10);
            t.verifyEqual(trapz(d.time_s,d.lateral_force_n),0,'AbsTol',1e-10);
        end
        function fullEventsRequiredBeforeHorizon(t)
            t.verifyError(@()run_time_varying_disturbed_mismatch_comparison('force_schedule',2,22.5,1000), ...
                'PFCS:DisturbedComparison:Horizon');
        end
        function amplitudeMustBeExplicit(t)
            t.verifyError(@()run_time_varying_disturbed_mismatch_comparison('run'), ...
                'PFCS:DisturbedComparison:Amplitude');
        end
        function oneExplicitAmplitudeScalesBothDirections(t)
            a=run_time_varying_disturbed_mismatch_comparison('force_schedule',.8,100,1000);
            b=run_time_varying_disturbed_mismatch_comparison('force_schedule',.8,100,500);
            t.verifyEqual(a.time_s,b.time_s);t.verifyEqual(a.lateral_force_n,2*b.lateral_force_n);
        end
        function productionPreflightRetainsAllPriorConditions(t)
            r=run_time_varying_disturbed_mismatch_comparison('preflight',1000);
            t.verifyTrue(r.preflight_pass);t.verifyEqual(r.new_simulations,0);t.verifyEqual(r.training_updates,0);
            d=r.declaration;t.verifyEqual(numel(d.scenarios),12);t.verifyEqual(d.new_simulations,36);
            t.verifyEqual([d.actor_updates,d.critic_updates],[0,0]);t.verifyFalse(d.conclusion_allowed);
            t.verifyEqual(d.peak_lateral_force_n,1000);t.verifyEqual(d.force_height_m,1);
            t.verifyEqual(height(d.force_schedules),120);
            for n=1:12
                v=d.variants{n};s=d.scenarios{n}.row;
                t.verifyEqual(v.payload_kg,min(2300,1200+7*s.speed_mps*v.time_s),'AbsTol',1e-9);
                t.verifyEqual(v.disturbance.lateral_force_n,[0;0;1000;1000;0;0;-1000;-1000;0;0]);
                t.verifyEqual(v.initial_nominal_payload_kg,0);
                t.verifyEqual(d.initializations{n}.reference_station_m,2);
            end
        end
    end
end
