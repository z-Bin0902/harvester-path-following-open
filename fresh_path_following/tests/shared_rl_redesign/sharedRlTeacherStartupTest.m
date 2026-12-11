classdef sharedRlTeacherStartupTest < matlab.unittest.TestCase
    % Production data are read-only; optimizer tests use synthetic fixtures.
    properties
        cfg
        state
        transition
    end
    methods (TestMethodSetup)
        function setup(t)
            t.cfg=shared_rl.config(); t.cfg.network.memory=4; t.cfg.network.hidden=8;
            t.state=shared_rl.learner("init",t.cfg);
            c=struct('cfg',t.cfg,'policy',shared_rl.policy("create",t.state), ...
                'purpose',"INTEGRATION_DIAGNOSTIC",'mode',"STANDALONE", ...
                'reference',reference_config(),'path',rl_td3_build_path("straight"), ...
                'vref',1.25,'arbiter',shared_rl.arbitration("empty"));
            measured=sharedRlCollectorTest.records(c);
            items=shared_rl.transitions(measured,c,"synthetic_startup","TIME_LIMIT");
            tr=items{1}; tr.role="TRAIN"; tr.origin="SYNTHETIC"; t.transition=tr;
        end
    end
    methods (Test)
        function exactDeclarationAndInactiveEntry(t)
            p=run_shared_rl_teacher_startup_repair(); t.verifyFalse(p.approved);
            t.verifyError(@()shared_rl.teacher_startup_protocol("validate",p),'SharedRL:NotApproved');
            p.approved=true; p.approval_record="test fixture";
            shared_rl.teacher_startup_protocol("validate",p);
            t.verifyEqual(p.additional_updates_per_arm,900); t.verifyEqual(p.source_warmstart_updates,1400);
            t.verifyEqual(p.acceptance_arm,"FIRST_THREE"); t.verifyEqual(p.new_train_trajectories,0);
            t.verifyEqual([p.critic_updates,p.td_actor_updates,p.arbitration_updates],[0,0,0]);
            p.additional_updates_per_arm=901;
            t.verifyError(@()shared_rl.teacher_startup_protocol("validate",p),'SharedRL:Budget');
        end
        function fixedEvaluationAndReuseAreIsolated(t)
            p=shared_rl.teacher_startup_protocol("draft");
            t.verifyNumElements(p.cases,52); t.verifyEqual(sum([p.cases.duration]),3120);
            t.verifyNumElements(p.reused_teachers,12);
            t.verifyEqual(string({p.cases.role}),repmat("EVALUATION",1,52));
            for k=1:16
                s=p.cases([p.cases.initial_index]==k); expected=3; if k>12,expected=4;end
                t.verifyNumElements(s,expected); t.verifyEqual(numel(unique([s.seed])),1);
                t.verifyEqual(numel(unique([s.ey])),1); t.verifyEqual(numel(unique([s.epsi])),1);
            end
            old=shared_rl.teacher_refinement_protocol("draft");
            oldConditions=[[old.cases.ey].',[old.cases.epsi].'];
            fresh=p.cases([p.cases.initial_index]>12);
            t.verifyEmpty(intersect([[fresh.ey].',[fresh.epsi].'],oldConditions,'rows'));
            for s=p.cases, shared_rl.protocol("collection_case",s); end
        end
        function actorInferenceMatchesSealedOutputs(t)
            [items,cfg,root]=sharedRlTeacherStartupTest.pool();
            p=shared_rl.teacher_startup_protocol("draft"); s=load(fullfile(root,p.source_checkpoint),'policy');
            a=load(fullfile(root,fileparts(p.source_checkpoint),'analysis.mat'),'fit_details');
            ix=shared_rl.teacher_startup_sampling("prepare",items,cfg); ids=[]; expected=[];
            for e=1:12
                ids=[ids,find(ix.episode==e & ix.tick<=2)]; %#ok<AGROW>
                source="SEALED_TRAIN"; initial=e;
                if e>4,source="NEW_TRAIN";initial=e-4;end
                match=find(cellfun(@(d)d.row.arm=="COVERAGE_REFINED" && d.row.source==source && ...
                    d.row.initial_index==initial,a.fit_details));
                t.assertNumElements(match,1); expected=[expected,a.fit_details{match}.actor_delta_deg(1:3)]; %#ok<AGROW>
            end
            b=shared_rl.replay("batch",items(ids),cfg); output=shared_rl.policy("evaluate",s.policy,b.obs);
            t.verifyEqual(rad2deg(double(output.effective)*cfg.step),expected,'AbsTol',1e-6);
            raw=shared_rl.networks("actor_logit",s.policy.actor,b.obs,cfg);
            t.verifyEqual(extractdata(tanh(raw)),extractdata(shared_rl.networks("actor",s.policy.actor,b.obs,cfg)));
        end
        function auxiliaryGradientMatchesFiniteDifferences(t)
            z=[-8,-1.5,-.2,0,.3,1.5,8]; y=[-1,-.4,.2,0,-.3,.7,1]; early=ones(size(z));
            [~,g]=dlfeval(@sharedRlTeacherStartupTest.gradient,dlarray(z),y,early,t.cfg);
            fd=zeros(size(z)); h=1e-5;
            for k=1:numel(z)
                hi=z; lo=z; hi(k)=hi(k)+h; lo(k)=lo(k)-h;
                fd(k)=(shared_rl.startup_objective(hi,tanh(hi),y,early,zeros(size(z)),t.cfg)- ...
                    shared_rl.startup_objective(lo,tanh(lo),y,early,zeros(size(z)),t.cfg))/(2*h);
            end
            t.verifyEqual(extractdata(g),fd,'AbsTol',1e-6,'RelTol',1e-3);
        end
        function extremeLogitsAndBoundaryTargetsAreFinite(t)
            z=dlarray([-1000,1000,-1000,1000,0]); y=[-1,1,1,-1,0];
            [loss,g]=dlfeval(@sharedRlTeacherStartupTest.gradient,z,y,ones(size(y)),t.cfg);
            t.verifyTrue(isfinite(extractdata(loss))); t.verifyTrue(all(isfinite(extractdata(g))));
            t.verifyGreaterThan(extractdata(loss),0);
            t.verifyError(@()shared_rl.startup_objective(0,0,1.01,1,0,t.cfg),'SharedRL:StartupTarget');
        end
        function laterTicksRetainExactMeanSquareObjective(t)
            z=[-.8,0,.6]; y=[-.2,.1,.4]; early=zeros(size(z));
            [loss,g]=dlfeval(@sharedRlTeacherStartupTest.gradient,dlarray(z),y,early,t.cfg);
            t.verifyEqual(extractdata(loss),mean((tanh(z)-y).^2),'AbsTol',1e-14);
            t.verifyEqual(extractdata(g),2*(tanh(z)-y).*(1-tanh(z).^2)/3,'AbsTol',1e-14);
        end
        function absoluteCommandClippingIsRejected(t)
            t.verifyError(@()shared_rl.startup_objective(0,0,0,1,t.cfg.command_max,t.cfg), ...
                'SharedRL:StartupClipping');
            value=shared_rl.startup_objective(0,0,0,0,t.cfg.command_max,t.cfg);
            t.verifyEqual(value,0);
        end
        function startupUpdateLeavesCriticAndConfigurationFrozen(t)
            [s,loss]=shared_rl.learner("warmstart_startup",t.state,{t.transition});
            t.verifyTrue(isfinite(loss)); t.verifyEqual(s.warmstart_updates,1);
            t.verifyEqual(s.actor_optimizer_steps,1); t.verifyEqual(s.actor_updates,0);
            for field=["q1","q2","target_q1","target_q2","q1m","q1v","q2m","q2v","cfg","rng"]
                t.verifyEqual(s.(field),t.state.(field));
            end
            t.verifyEqual(s.critic_updates,0); t.verifyEqual(s.critic_preheat_updates,0);
        end
        function currentSamplerMatchesExistingCyclicSchedule(t)
            [items,cfg]=sharedRlTeacherStartupTest.pool(); ix=shared_rl.teacher_startup_sampling("prepare",items,cfg);
            a=RandStream('mt19937ar','Seed',31); b=RandStream('mt19937ar','Seed',31);
            for step=[1,2,3,600,601,900]
                t.verifyEqual(shared_rl.teacher_startup_sampling("sample",ix,"CURRENT",a,step), ...
                    shared_rl.teacher_refinement_sampling("sample",ix,b,mod(step-1,600)+1));
            end
        end
        function mainBatchesCoverEveryFirstThreeTick(t)
            [items,cfg]=sharedRlTeacherStartupTest.pool(); ix=shared_rl.teacher_startup_sampling("prepare",items,cfg);
            stream=RandStream('mt19937ar','Seed',41);
            for cycle=[0,199,299]
                combined=[];
                for step=3*cycle+(1:3)
                    ids=shared_rl.teacher_startup_sampling("sample",ix,"FIRST_THREE",stream,step);
                    t.verifyNumElements(unique(ids),64);
                    t.verifyEqual([sum(ix.tick(ids)==0),sum(ix.tick(ids)==1),sum(ix.tick(ids)==2), ...
                        sum(ix.stratum(ids)==3),sum(ix.stratum(ids)==4),sum(ix.stratum(ids)==5)],[12,12,12,12,4,12]);
                    for e=1:12
                        for k=0:2,t.verifyEqual(sum(ix.episode(ids)==e & ix.tick(ids)==k),1);end
                    end
                    combined=[combined,ids]; %#ok<AGROW>
                end
                for e=1:12,t.verifyEqual(sum(ix.episode(combined)==e),16);end
            end
        end
        function streamsAndInputRecordsRemainIsolated(t)
            [items,cfg]=sharedRlTeacherStartupTest.pool(); before=items; old=rng;
            ix=shared_rl.teacher_startup_sampling("prepare",items,cfg);
            for strategy=["CURRENT","FIRST_THREE"]
                a=RandStream('mt19937ar','Seed',51); b=RandStream('mt19937ar','Seed',51);
                for step=1:3,t.verifyEqual(shared_rl.teacher_startup_sampling("sample",ix,strategy,a,step), ...
                        shared_rl.teacher_startup_sampling("sample",ix,strategy,b,step));end
            end
            t.verifyEqual(items,before); t.verifyEqual(rng,old);
            t.verifyError(@()shared_rl.teacher_startup_sampling("sample",ix,"CURRENT",a,901),'SharedRL:Sampling');
        end
        function evaluationAndAlteredPoolsCannotTrain(t)
            tr=t.transition; tr.role="EVALUATION";
            t.verifyError(@()shared_rl.learner("warmstart_startup",t.state,{tr}),'SharedRL:Split');
            [items,cfg]=sharedRlTeacherStartupTest.pool(); items{1}.role="EVALUATION";
            t.verifyError(@()shared_rl.teacher_startup_sampling("prepare",items,cfg),'SharedRL:Split');
            [items,cfg]=sharedRlTeacherStartupTest.pool(); items{2}=items{1};
            t.verifyError(@()shared_rl.teacher_startup_sampling("prepare",items,cfg),'SharedRL:TeacherPool');
        end
    end
    methods (Static)
        function [items,cfg,root]=pool()
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            p=shared_rl.teacher_startup_protocol("draft"); file=fullfile(root,p.pool_checkpoint);
            assert(shared_rl.save_run("hash",file)==p.pool_sha256,'SharedRL:Source','Frozen pool changed.');
            s=load(file,'items'); items=s.items; cfg=shared_rl.config();
        end
        function [loss,g]=gradient(z,y,early,c)
            loss=shared_rl.startup_objective(z,tanh(z),y,early,zeros(size(y)),c); g=dlgradient(loss,z);
        end
    end
end
