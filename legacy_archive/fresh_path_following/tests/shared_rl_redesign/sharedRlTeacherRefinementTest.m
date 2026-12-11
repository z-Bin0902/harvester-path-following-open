classdef sharedRlTeacherRefinementTest < matlab.unittest.TestCase
    % Sampler fixtures are never passed to a learner or written as TRAIN data.
    methods (Test)
        function declarationIsInactiveAndBudgetIsExact(t)
            p=run_shared_rl_teacher_refinement();
            t.verifyFalse(p.approved); t.verifyFalse(p.conclusion_allowed);
            t.verifyError(@()shared_rl.teacher_refinement_protocol("validate",p),'SharedRL:NotApproved');
            p.approved=true; p.approval_record="test fixture";
            shared_rl.teacher_refinement_protocol("validate",p);
            t.verifyNumElements(p.cases,56); t.verifyEqual(sum([p.cases.duration]),3120);
            t.verifyEqual(p.additional_updates_per_arm,600); t.verifyEqual(p.source_warmstart_updates,800);
            t.verifyEqual([p.critic_updates,p.td_actor_updates,p.arbitration_updates],[0,0,0]);
            t.verifyEqual(p.acceptance_arm,"COVERAGE_REFINED");
            p.additional_updates_per_arm=601;
            t.verifyError(@()shared_rl.teacher_refinement_protocol("validate",p),'SharedRL:Budget');
        end
        function scheduleIsPairedAndEvaluationIsIsolated(t)
            p=shared_rl.teacher_refinement_protocol("draft");
            t.verifyEqual(string({p.cases(1:8).role}),repmat("TRAIN",1,8));
            t.verifyEqual(string({p.cases(9:end).role}),repmat("EVALUATION",1,48));
            for k=1:12
                s=p.cases(8+(k-1)*4+(1:4));
                t.verifyEqual(numel(unique([s.seed])),1);
                t.verifyEqual(numel(unique([s.ey])),1);
                t.verifyEqual(numel(unique([s.epsi])),1);
            end
            train=[[p.cases(1:8).ey].',[p.cases(1:8).epsi].'];
            evals=p.cases(9:4:end); conditions=[[evals.ey].',[evals.epsi].'];
            t.verifyEmpty(intersect(conditions(9:12,:),[train;conditions(1:8,:)],'rows'));
            for s=p.cases, t.verifyEqual(shared_rl.protocol("collection_case",s),s); end
            s=p.cases(1); s.role="EVALUATION";
            t.verifyError(@()shared_rl.protocol("collection_case",s),'SharedRL:Scope');
        end
        function oldSamplerAndProtocolStayUnchanged(t)
            [items,cfg]=sharedRlStartupRepairTest.fixture();
            index=shared_rl.startup_sampling("prepare",items,cfg);
            ids=shared_rl.startup_sampling("sample",index,"BALANCED",RandStream('mt19937ar','Seed',2));
            for e=1:4
                for g=1:4, t.verifyEqual(sum(index.episode(ids)==e & index.stratum(ids)==g),4); end
            end
            old=shared_rl.protocol("startup_repair_draft");
            for s=old.cases, t.verifyEqual(shared_rl.protocol("collection_case",s),s); end
        end
        function oldPoolHasExactFiveStratumQuotas(t)
            [items,cfg]=sharedRlStartupRepairTest.fixture();
            ix=shared_rl.teacher_refinement_sampling("prepare",items,cfg);
            stream=RandStream('mt19937ar','Seed',19);
            for step=1:9
                ids=shared_rl.teacher_refinement_sampling("sample",ix,stream,step);
                t.verifyNumElements(ids,64);
                for e=1:4
                    counts=arrayfun(@(g)sum(ix.episode(ids)==e & ix.stratum(ids)==g),1:5);
                    t.verifyEqual(counts,[2,4,4,2,4]);
                    for tick=1:2, t.verifyEqual(sum(ix.episode(ids)==e & ix.tick(ids)==tick),2); end
                end
            end
        end
        function expandedPoolBalancesEveryThreeBatches(t)
            [items,cfg]=sharedRlTeacherRefinementTest.expandedFixture();
            ix=shared_rl.teacher_refinement_sampling("prepare",items,cfg);
            stream=RandStream('mt19937ar','Seed',29);
            for cycle=[0,1,199]
                combined=[];
                for step=cycle*3+(1:3)
                    ids=shared_rl.teacher_refinement_sampling("sample",ix,stream,step);
                    t.verifyEqual(arrayfun(@(g)sum(ix.stratum(ids)==g),1:5),[8,16,16,8,16]);
                    combined=[combined,ids]; %#ok<AGROW>
                end
                for e=1:12
                    t.verifyEqual(arrayfun(@(g)sum(ix.episode(combined)==e & ix.stratum(combined)==g),1:5),[2,4,4,2,4]);
                    for tick=1:2, t.verifyEqual(sum(ix.episode(combined)==e & ix.tick(combined)==tick),2); end
                end
            end
        end
        function samplingIsDeterministicAndRecordsAreImmutable(t)
            [items,cfg]=sharedRlTeacherRefinementTest.expandedFixture(); before=items; globalBefore=rng;
            ix=shared_rl.teacher_refinement_sampling("prepare",items,cfg);
            a=RandStream('mt19937ar','Seed',17); b=RandStream('mt19937ar','Seed',17);
            for step=1:4
                t.verifyEqual(shared_rl.teacher_refinement_sampling("sample",ix,a,step), ...
                    shared_rl.teacher_refinement_sampling("sample",ix,b,step));
            end
            t.verifyEqual(items,before); t.verifyEqual(rng,globalBefore);
            t.verifyError(@()shared_rl.teacher_refinement_sampling("sample",ix,a,601),'SharedRL:Sampling');
        end
        function rejectsEvaluationUndeclaredAndDuplicateRecords(t)
            [items,cfg]=sharedRlStartupRepairTest.fixture();
            bad=items; bad{1}.role="EVALUATION";
            t.verifyError(@()shared_rl.teacher_refinement_sampling("prepare",bad,cfg),'SharedRL:Split');
            bad=items; bad{1}.episode_id="refine_eval_09_mpc_only";
            t.verifyError(@()shared_rl.teacher_refinement_sampling("prepare",bad,cfg),'SharedRL:TeacherPool');
            bad=items; bad{2}=bad{1};
            t.verifyError(@()shared_rl.teacher_refinement_sampling("prepare",bad,cfg),'SharedRL:TeacherPool');
        end
        function strataAndAcceptanceBoundariesAreFrozen(t)
            [items,cfg]=sharedRlStartupRepairTest.fixture();
            ix=shared_rl.teacher_refinement_sampling("prepare",items,cfg);
            t.verifyEqual(ix.counts,repmat([1,2,7,50,90],4,1));
            for e=1:4
                t.verifyEqual(ix.tick(ix.groups{e,1}),0);
                t.verifyEqual(ix.tick(ix.groups{e,2}),1:2);
                t.verifyEqual(ix.tick(ix.groups{e,3}),3:9);
                t.verifyEqual(ix.tick(ix.groups{e,4}),10:59);
                t.verifyEqual(ix.tick(ix.groups{e,5}),60:149);
            end
            p=shared_rl.teacher_refinement_protocol("draft"); a=p.acceptance;
            t.verifyEqual([a.first_action_error_deg,a.first_three_action_error_deg,a.early_action_rmse_deg, ...
                a.late_action_rmse_deg,a.first10_teacher_factor,a.first10_teacher_margin_m, ...
                a.after15_ey_rmse_m,a.old_eight_no_regression_factor],[.32,.32,.2,.04,1.25,.01,.04,1.1]);
        end
    end
    methods (Static)
        function [items,cfg]=expandedFixture()
            % Copy indices and episode names ONLY for isolated sampler tests.
            % These stand-ins are not the eight production teacher rollouts.
            [original,cfg]=sharedRlStartupRepairTest.fixture(); items=original;
            for e=1:8
                rows=original((mod(e-1,4))*150+(1:150));
                for k=1:150, rows{k}.episode_id="refine_teacher_"+e; end
                items=[items,rows]; %#ok<AGROW>
            end
        end
    end
end
