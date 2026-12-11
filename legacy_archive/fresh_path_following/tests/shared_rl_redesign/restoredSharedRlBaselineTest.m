classdef restoredSharedRlBaselineTest < matlab.unittest.TestCase
    properties
        c
        scenes
    end
    methods (TestClassSetup)
        function fixture(t)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            [t.c,~,~]=fusion_shared_rl_scenario_runner("configuration");
            p=restored_shared_rl_baseline_protocol();
            z=load(fullfile(root,p.matrix_source),'report');
            t.scenes=z.report.declaration.scenarios;
        end
    end
    methods (Test)
        function allTwelveObservationsAndActions(t)
            before=t.c.policy.actor.Learnables;
            for j=1:12
                d=t.scenes{j}; sensor=sample(d,t.c.reference);
                h=zeros(7,1); h(5)=deg2rad(2);
                [obs,~,~,~]=rl_td3_preview_observation(sensor,d.path,[],t.c.reference,t.c.policy.cfg,h(5),0,false);
                a=double(extractdata(predict(t.c.policy.actor,dlarray(single(obs),'CB'))));
                [u,a]=rl_td3_preview_action(a,h(5),t.c.policy.cfg);
                r=fusion_shared_rl_policy("evaluate",t.c.policy,sensor,d.path,t.c.reference,h);
                t.verifyEqual(r.observation,obs,'AbsTol',1e-10);
                t.verifyEqual(r.normalized_action,a,'AbsTol',5e-6);
                t.verifyEqual(r.command_rad,u,'AbsTol',1e-9);
            end
            t.verifyEqual(t.c.policy.actor.Learnables,before);
        end
        function repeatedOutputsAndCommit(t)
            d=t.scenes{1}; sensor=sample(d,t.c.reference);
            m=restored_shared_rl_controller_sfun("init"); before=m;
            m=restored_shared_rl_controller_sfun("outputs",m,0,sensor,t.c.policy,d.path,t.c.reference);
            t.verifyEqual(m.history,before.history);
            repeated=restored_shared_rl_controller_sfun("outputs",m,0,nan(12,1),t.c.policy,d.path,t.c.reference);
            t.verifyEqual(repeated,m);
            m=restored_shared_rl_controller_sfun("commit",m);
            t.verifyEqual(m.history(5),m.cached(1),'AbsTol',1e-9);
            t.verifyEqual(restored_shared_rl_controller_sfun("commit",m),m);
            sensor(8)=.01;
            next=restored_shared_rl_controller_sfun("outputs",m,.2,sensor,t.c.policy,d.path,t.c.reference);
            t.verifyEqual(next.cached(39),m.history(5)/t.c.policy.cfg.action_upper_rad,'AbsTol',1e-10);
            t.verifyEqual(next.cached(40),.01/.2/t.c.policy.cfg.action_rate_limit_rad_s,'AbsTol',1e-10);
        end
        function resetAndDisabled(t)
            d=t.scenes{1}; sensor=sample(d,t.c.reference); sensor(1)=0;
            m=restored_shared_rl_controller_sfun("init"); m.history(5)=.1;
            m=restored_shared_rl_controller_sfun("outputs",m,0,sensor,t.c.policy,d.path,t.c.reference);
            t.verifyEqual(m.cached(1),.1,'AbsTol',1e-9);
            t.verifyEqual(m.cached(32:43),zeros(12,1));
            reset=restored_shared_rl_controller_sfun("init");
            t.verifyEqual(reset.history,zeros(7,1)); t.verifyEqual(reset.last_tick,-inf);
        end
        function frozenFusionMatrixAndStates(t)
            [base,~,~]=fusion_shared_rl_scenario_runner("configuration");
            for j=1:12
                d=t.scenes{j};
                [c,v]=fusion_shared_rl_scenario_runner("matrix_configuration",d,"FUSION",900);
                t.verifyEqual(c.policy,base.policy);
                t.verifyEqual(c.mpc,base.mpc); t.verifyEqual(c.mhe,base.mhe);
                t.verifyEqual(c.fusion,base.fusion); t.verifyEqual(c.nom,base.nom);
                t.verifyEqual(v.plant.x0(4),d.row.speed_mps);
                t.verifyEqual(numel(v.plant.x0),18);
                t.verifyEqual(c.path,d.path); t.verifyEqual(v.tEnd,d.row.requested_duration_s);
            end
        end
        function protocolAndNoTraining(t)
            p=restored_shared_rl_baseline_protocol();
            t.verifyEqual([p.max_trajectories,p.max_wall_seconds],[48,7200]);
            t.verifyEqual([p.training_updates,p.actor_updates,p.critic_updates,p.arbiter_updates],zeros(1,4));
            t.verifyFalse(p.approved);
            d=p; d.approved=true; d.approval_record="fixture"; d.actor_tolerance=1;
            t.verifyError(@()restored_shared_rl_baseline_protocol(d),'PFCS:RestoredRL:Protocol');
        end
    end
end
function sensor=sample(d,ref)
q=reference_path_eval(d.path,2);
sensor=[1;q.X-.4*sin(q.psi);q.Y+.4*cos(q.psi);q.psi;d.row.speed_mps;0;0;0;d.row.speed_mps;0;0;0];
% Sensor's pose is CG. Account for the same structural control point.
base=init_pfcs18_params(); props=pfcs_mass_properties(base.plant.massModel,0);
lever=ref.controlPointX-props.lr;
sensor(2:3)=sensor(2:3)-lever*[cos(q.psi);sin(q.psi)];
end
