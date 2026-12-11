classdef sharedRlStartupRepairTest < matlab.unittest.TestCase
    % Read-only original TRAIN fixtures. Sampling tests never optimize a policy.
    methods (Test)
        function entryIsInactiveAndDeclarationIsBounded(t)
            p=run_shared_rl_startup_repair();
            t.verifyFalse(p.approved); t.verifyFalse(p.conclusion_allowed);
            t.verifyError(@()shared_rl.protocol("startup_repair_validate",p),'SharedRL:NotApproved');
            p.approved=true; p.approval_record="protocol fixture";
            shared_rl.protocol("startup_repair_validate",p);
            t.verifyNumElements(p.cases,24); t.verifyEqual(sum([p.cases.duration]),1440);
            t.verifyEqual(p.additional_updates_per_arm,400); t.verifyEqual(p.critic_updates,0);
            p.additional_updates_per_arm=401;
            t.verifyError(@()shared_rl.protocol("startup_repair_validate",p),'SharedRL:Budget');
        end
        function schedulePreservesRolesAndPairedConditions(t)
            p=shared_rl.protocol("startup_repair_draft");
            for k=1:8
                specs=p.cases((k-1)*3+(1:3));
                t.verifyEqual(numel(unique([specs.seed])),1);
                t.verifyEqual(numel(unique([specs.ey])),1);
                t.verifyEqual(numel(unique([specs.epsi])),1);
                role="TRAIN"; if k>4, role="EVALUATION"; end
                t.verifyEqual(string({specs.role}),repmat(role,1,3));
                for s=specs, shared_rl.protocol("collection_case",s); end
            end
            spec=p.cases(1); spec.duration=61;
            t.verifyError(@()shared_rl.protocol("collection_case",spec),'SharedRL:Scope');
            old=shared_rl.protocol("pilot_draft");
            for s=old.cases, t.verifyEqual(shared_rl.protocol("collection_case",s),s); end
            t.verifyNumElements(old.cases,20); t.verifyEqual(sum([old.cases.duration]),840);
        end
        function balancedBatchesCoverEveryEpisodeAndStratum(t)
            [items,cfg]=sharedRlStartupRepairTest.fixture();
            before=items; index=shared_rl.startup_sampling("prepare",items,cfg);
            stream=RandStream('mt19937ar','Seed',2026101601);
            for k=1:20
                ids=shared_rl.startup_sampling("sample",index,"BALANCED",stream);
                t.verifyNumElements(ids,64); t.verifyEqual(numel(unique(ids)),52);
                for e=1:4
                    for g=1:4
                        t.verifyEqual(sum(index.episode(ids)==e & index.stratum(ids)==g),4);
                    end
                end
            end
            t.verifyEqual(items,before);
        end
        function uniformAndBalancedUseReproducibleIsolatedStreams(t)
            [items,cfg]=sharedRlStartupRepairTest.fixture();
            index=shared_rl.startup_sampling("prepare",items,cfg); before=rng;
            for arm=["UNIFORM","BALANCED"]
                a=RandStream('mt19937ar','Seed',91); b=RandStream('mt19937ar','Seed',91);
                one=shared_rl.startup_sampling("sample",index,arm,a);
                two=shared_rl.startup_sampling("sample",index,arm,b);
                t.verifyEqual(one,two);
                if arm=="UNIFORM", t.verifyEqual(numel(unique(one)),64); end
            end
            t.verifyEqual(rng,before);
        end
        function evaluationAndAdditionalTrajectoriesCannotEnterSampler(t)
            [items,cfg]=sharedRlStartupRepairTest.fixture();
            bad=items; bad{1}.role="EVALUATION";
            t.verifyError(@()shared_rl.startup_sampling("prepare",bad,cfg),'SharedRL:Split');
            bad=items; bad{1}.episode_id="startup_01_mpc_only";
            t.verifyError(@()shared_rl.startup_sampling("prepare",bad,cfg),'SharedRL:TeacherPool');
            bad=items; bad{2}=bad{1};
            t.verifyError(@()shared_rl.startup_sampling("prepare",bad,cfg),'SharedRL:TeacherPool');
        end
    end
    methods (Static)
        function [items,cfg]=fixture()
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            p=shared_rl.protocol("startup_repair_draft"); file=fullfile(root,p.source_checkpoint);
            assert(shared_rl.save_run("hash",file)==p.source_sha256,'SharedRL:Source','Teacher checkpoint changed.');
            s=load(file,'pool','state'); items=s.pool.items(1:s.pool.count); cfg=s.state.cfg;
        end
    end
end
