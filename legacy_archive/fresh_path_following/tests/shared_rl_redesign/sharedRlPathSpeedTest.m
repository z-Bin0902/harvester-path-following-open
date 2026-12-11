classdef sharedRlPathSpeedTest < matlab.unittest.TestCase
    methods(Test)
        function inactiveDefault(t)
            p=run_shared_rl_path_speed_comparison(); t.verifyFalse(p.approved);
            t.verifyEqual(p.training_updates,0); t.verifyEqual(p.critic_updates,0);
        end
        function rejectsUnapproved(t)
            p=shared_rl_path_speed_protocol();
            t.verifyError(@()shared_rl_path_speed_protocol(p),'SharedRL:NotApproved');
        end
        function refusesBudgetChange(t)
            p=shared_rl_path_speed_protocol(); p.approved=true; p.approval_record="test"; p.max_trajectories=37;
            t.verifyError(@()shared_rl_path_speed_protocol(p),'SharedRL:Budget');
        end
        function immutableCheckpoint(t)
            p=shared_rl_path_speed_protocol(); root=projectRoot();
            t.verifyEqual(shared_rl.save_run('hash',fullfile(root,p.policy_source)),p.policy_sha256);
        end
        function correctPolicyIdentity(t)
            p=shared_rl_path_speed_protocol(); z=load(fullfile(projectRoot(),p.policy_source),'policy');
            shared_rl.policy('validate',z.policy,'EVALUATION');
            t.verifyEqual(z.policy.identity,p.policy_identity); t.verifyEqual(z.policy.warmstart_updates,2300);
            t.verifyEqual(z.policy.actor_updates,0);
        end
        function sourceDeclarationFrozen(t)
            p=shared_rl_path_speed_protocol();
            t.verifyEqual(shared_rl.save_run('hash',fullfile(projectRoot(),p.baseline_source)),p.baseline_sha256);
        end
        function completeFactorial(t)
            b=baseline(); p=shared_rl_path_speed_protocol();
            a=vertcat(b.declaration.scenarios{:}); rows=vertcat(a.row);
            t.verifyEqual(height(rows),12); t.verifyEqual(numel(unique(rows.path_id)),4);
            for id=unique(rows.path_id).', t.verifyEqual(sort(rows.speed_mps(rows.path_id==id)),p.speeds.'); end
        end
        function commonInitialConditions(t)
            b=baseline(); p=shared_rl_path_speed_protocol();
            for k=1:12
                a=b.declaration.scenarios{k}.row;
                t.verifyEqual(a.initial_ey_m,p.initial.ey); t.verifyEqual(a.initial_epsi_rad,0);
                t.verifyEqual(a.random_seed,p.seed); t.verifyEqual(a.rho_calpha,p.rho_calpha);
                t.verifyEqual(a.load_id,"empty"); t.verifyEqual(a.sensor_profile_id,"SENS-IDEAL-SYNC");
            end
        end
        function everyPathValid(t)
            b=baseline();
            for k=1:12, v=reference_path_validate(b.declaration.scenarios{k}.path,reference_config()); t.verifyTrue(v.pass); end
        end
        function boundedSimulationBudget(t)
            b=baseline(); p=shared_rl_path_speed_protocol();
            duration=cellfun(@(d)d.row.requested_duration_s,b.declaration.scenarios);
            t.verifyLessThanOrEqual(max(duration),p.single_simulation_seconds);
            t.verifyLessThanOrEqual(3*sum(duration),p.max_simulation_seconds);
        end
        function frozenControllerWeights(t)
            b=baseline(); w=struct('qDelta',.001,'qDeltaDot',.001,'qEpsi',7.5,'qEy',6.25, ...
                'qR',4,'qVy',.5,'rDu',200,'rTerminalInput',50,'slackWeight',100000);
            t.verifyEqual(orderfields(b.declaration.weights),orderfields(w));
        end
        function frozenSamplingAndBoundary(t)
            p=shared_rl_path_speed_protocol(); z=load(fullfile(projectRoot(),p.policy_source),'policy');
            t.verifyEqual(z.policy.cfg.Ts,.2); t.verifyEqual(z.policy.cfg.command_max,deg2rad(32),'AbsTol',1e-12);
            t.verifyEqual(z.policy.cfg.rate_max,deg2rad(16),'AbsTol',1e-12);
            sc=sensor_config('SENS-IDEAL-SYNC'); t.verifyEqual(sc.Tsync,z.policy.cfg.Ts);
        end
    end
end
function root=projectRoot()
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
root=char(java.io.File(root).getCanonicalPath());
end
function b=baseline()
p=shared_rl_path_speed_protocol(); z=load(fullfile(projectRoot(),p.baseline_source),'report'); b=z.report;
end
