classdef sharedRlSpeedBranchRepairTest < matlab.unittest.TestCase
 methods(Test)
  function inactiveAndBudget(t)
   p=shared_rl.speed_branch_protocol('draft');t.verifyFalse(p.approved);t.verifyEqual(p.additional_updates,[0,1200,1200,0,0]);
   t.verifyEqual(p.max_trajectories,212);t.verifyEqual(p.learning_rate,3e-5);t.verifyEqual(p.early_gate_updates,400);t.verifyEqual(p.acceptance_arm,"SPEED_BRANCH");
   t.verifyError(@()shared_rl.speed_branch_protocol('validate',p),'SharedRL:NotApproved');
   p.approved=true;p.approval_record="test";p.max_trajectories=213;t.verifyError(@()shared_rl.speed_branch_protocol('validate',p),'SharedRL:Budget');
  end
  function scenariosAndSplits(t)
   p=shared_rl.speed_branch_protocol('draft');ph=string({p.cases.phase});
   t.verifyEqual([sum(ph=="TRAIN_RECOVERY"),sum(ph=="MATRIX"),sum(ph=="REGRESSION"),sum(ph=="HOLDOUT"),sum(ph=="STARTUP")],[16,60,40,64,32]);
   t.verifyLessThanOrEqual(sum([p.cases.duration]),23000);t.verifyLessThanOrEqual(max([p.cases.duration]),600);
   t.verifyEmpty(intersect([p.cases(ph=="TRAIN_RECOVERY").vref],[p.cases(ph=="HOLDOUT").vref]));
   t.verifyEqual(numel(unique(string({p.cases.id}))),212);t.verifyTrue(all(string({p.cases(1:16).policy_stage})=="MAIN_4900"));
  end
  function sourcesAndOptimizer(t)
   p=shared_rl.speed_branch_protocol('draft');z=source();
   t.verifyEqual(shared_rl.save_run('hash',fullfile(root(),p.source_checkpoint)),p.source_sha256);
   t.verifyEqual(shared_rl.save_run('hash',fullfile(root(),p.latest_checkpoint)),p.latest_sha256);
   t.verifyEqual(z.state.actor_optimizer_steps,4500);t.verifyEqual(z.state.warmstart_updates,4500);
   t.verifyEqual(z.state.critic_updates,0);t.verifyEqual(z.state.cfg,shared_rl.config());t.verifyNotEmpty(z.state.am);
  end
  function realSequencesAndJointCoverage(t)
   p=shared_rl.speed_branch_protocol('draft');x=index();a=pool();r=shared_rl.speed_branch_sampling_audit(x,p,24);t.verifyTrue(r.passed);
   t.verifyEqual(r.initial_uniform_counts,4*ones(1,12));stream=RandStream('mt19937ar','Seed',p.sampling_seed);
   [ids,hard]=shared_rl.speed_branch_sampling('sample',x,stream,1,p);t.verifySize(ids,[1,128]);t.verifySize(hard,[1,128]);
   for j=1:4
    ts=a.items(ids((j-1)*10+(1:10)));t.verifyEqual(diff(cellfun(@(s)s.tick,ts)),ones(1,9));
    t.verifyLessThan(max(abs(cellfun(@(s)s.applied_command,ts(1:9))-cellfun(@(s)double(s.obs.previous),ts(2:10)))),1e-6);
   end
  end
  function evaluationCannotEnterReplay(t)
   z=source();a=pool();item=a.items{1};item.role="EVALUATION";
   t.verifyError(@()shared_rl.replay('validate',item,z.state.cfg),'SharedRL:Split');
  end
  function featureExtractionIsIdentical(t)
   z=source();a=pool();o=shared_rl.retention_sampling('observations',a.items([1,2,30,500,1801,5000]));
   h=shared_rl.speed_branch_features(z.state.actor,o,z.state.cfg);w=z.state.actor;
   expected=shared_rl.networks('actor_logit',w,o,z.state.cfg);
   t.verifyEqual(extractdata(w.out*h+w.bo),extractdata(expected));
  end
  function exactEquilibriumPreservesContext(t)
   p=shared_rl.speed_branch_protocol('draft');z=source();o=shared_rl.speed_branch_sampling('probes',p.eval_probe_speeds,p.probe_remaining);
   before=o;a=shared_rl.speed_branch_policy('evaluate',z.policy,o);t.verifyEqual(a.command,zeros(1,462));t.verifyEqual(o,before);
   q=o;q.history(1,end,:)=.1;u=shared_rl.speed_branch_policy('evaluate',z.policy,q);t.verifyGreaterThan(max(abs(u.command)),1e-6);
   q.preview(end,:)=1-q.preview(end,:);v=shared_rl.speed_branch_policy('evaluate',z.policy,q);t.verifyGreaterThan(max(abs(u.command-v.command)),1e-6);
   [~,eq]=shared_rl.speed_branch_actor(z.state.actor,q,z.state.cfg);
   t.verifyEqual(eq.preview(7,:),q.preview(7,:));t.verifyEqual(eq.mask,q.mask);t.verifyEqual(eq.history(4,:,:),q.history(4,:,:));t.verifyEqual(eq.history(11,:,:),q.history(11,:,:));
  end
  function zeroBranchAndContinuousSpeedGate(t)
   z=source();a=pool();o=shared_rl.retention_sampling('observations',a.items([1,2,30,500,1801,5000]));w=z.state.actor;
   expected=shared_rl.speed_branch_actor(w,o,z.state.cfg);w.speed_residual=dlarray(zeros(3,128,'single'));
   actual=shared_rl.speed_branch_actor(w,o,z.state.cfg);t.verifyEqual(extractdata(actual),extractdata(expected));
   w.speed_residual=dlarray(.01*ones(3,128,'single'));changed=shared_rl.speed_branch_actor(w,o,z.state.cfg);t.verifyGreaterThan(max(abs(extractdata(changed-expected))),0);
   probe=shared_rl.speed_branch_sampling('probes',[.8,1.25,2],.4);[~,~,eta]=shared_rl.speed_branch_actor(w,probe,z.state.cfg);
   t.verifyEqual(eta(:,[1,12,23]),single(eye(3)),'AbsTol',single(2e-7));t.verifyEqual(sum(eta,1),ones(1,33,'single'),'AbsTol',single(2e-7));
   probe=shared_rl.speed_branch_sampling('probes',[1.25-1e-5,1.25,1.25+1e-5],.4);[val,~,eta]=shared_rl.speed_branch_actor(w,probe,z.state.cfg);
   t.verifyEqual(extractdata(val),zeros(1,33,'single'));t.verifyLessThan(max(abs(eta(:,1)-eta(:,23))),1e-4);
  end
  function policyIdentityAndOldCompatibility(t)
   z=source();raw=shared_rl.policy('create',z.state);t.verifyNotEqual(raw.identity,z.policy.identity);o=shared_rl.speed_branch_sampling('probes',1.25,.4);
   a=shared_rl.policy('evaluate',raw,o);b=shared_rl.speed_branch_policy('evaluate',raw,o);t.verifyEqual(a,b);
   p=shared_rl.speed_branch_protocol('draft');old=load(fullfile(root(),p.latest_checkpoint),'policy');
   t.verifyEqual(shared_rl.equilibrium_policy('evaluate',old.policy,o),shared_rl.speed_branch_policy('evaluate',old.policy,o));
   shared_rl.speed_branch_policy('validate',z.policy,'TRAIN');q=z.policy;q.transform="tampered";t.verifyError(@()shared_rl.speed_branch_policy('validate',q,'TRAIN'),'SharedRL:PolicyIdentity');
   z.state.actor.speed_residual=dlarray(zeros(3,128,'single'));q=shared_rl.speed_branch_policy('create',z.state);shared_rl.speed_branch_policy('validate',q,'TRAIN');t.verifyNotEqual(q.identity,z.policy.identity);
  end
  function targetBandsAndFiniteGradientsWithoutUpdate(t)
   p=shared_rl.speed_branch_protocol('draft');z=source();a=pool();x=index();ref=targets();
   t.verifyEqual(numel(ref.phase_limits),15);t.verifyEqual(numel(ref.high_speed_reference),4);t.verifyTrue(all(ref.late_limits<=.04));
   stream=RandStream('mt19937ar','Seed',p.sampling_seed);ids=shared_rl.speed_branch_sampling('sample',x,stream,1,p);
   aux=struct('old',ids<=1800,'tick',x.tick(ids),'episode',x.episode_index(ids),'speed',x.speed(ids),'phase',x.phase(ids),'recovery',x.recovery(ids),'reference',ref);
   b=shared_rl.replay('batch',a.items(ids),z.state.cfg);b.action=b.action/z.state.cfg.step;before=z.state;
   for arm=1:2
    w=z.state.actor;if arm==2,w.speed_residual=dlarray(zeros(3,128,'single'));end
    [loss,g,detail]=dlfeval(@shared_rl.speed_branch_objective,w,b,aux,z.state.cfg);
    t.verifyTrue(isfinite(extractdata(loss)));t.verifySize(detail,[1,7]);f=fieldnames(g);
    for k=1:numel(f),t.verifyTrue(all(isfinite(extractdata(g.(f{k}))),'all'));end
    if arm==2,t.verifyGreaterThan(sum(abs(extractdata(g.speed_residual)),'all'),0);end
   end
   t.verifyEqual(z.state,before);
  end
  function handbackLatches(t)
   p=shared_rl.speed_branch_protocol('draft');s=p.cases(1);w=s.recovery_ticks;th=p.recovery_threshold;
   [active,done]=shared_rl.retention_handover(w(1),w,false,.35,0,th);t.verifyTrue(active);t.verifyFalse(done);
   [active,done]=shared_rl.retention_handover(w(1)+2,w,done,.6,0,th);t.verifyFalse(active);t.verifyTrue(done);
   [active,done]=shared_rl.retention_handover(w(1)+3,w,done,0,0,th);t.verifyFalse(active);t.verifyTrue(done);
   [active,done]=shared_rl.retention_handover(w(2)+1,w,false,0,0,th);t.verifyFalse(active);t.verifyTrue(done);
  end
  function teacherAndPackedRecoveryState(t)
   p=shared_rl.speed_branch_protocol('draft');old=load(fullfile(root(),p.latest_checkpoint),'policy');[c,~,src]=shared_rl.speed_branch_scenario(old.policy,p.cases(1));
   teacher=load(src.teacher_configuration,'c');t.verifyEqual(c.mhe,teacher.c.mhe);t.verifyEqual(c.nom,teacher.c.nom);t.verifyEqual(c.sensor,teacher.c.sensor);
   t.verifyEqual(c.policy.identity,old.policy.identity);m=shared_rl.speed_branch_fusion_runtime('init',c);m.recovery_done=true;
   v=shared_rl.speed_branch_fusion_runtime('pack',c,m);again=shared_rl.speed_branch_fusion_runtime('unpack',c,v);t.verifyEqual(m,again);
  end
  function matrixConditions(t)
   p=shared_rl.speed_branch_protocol('draft');z=source();s=p.cases(find(string({p.cases.phase})=="MATRIX",1));[c,v]=shared_rl.speed_branch_scenario(z.policy,s);
   a=load(fullfile(root(),p.matrix_directory,'raw_01_3.mat'),'run');t.verifyEqual(c.path,a.run.path);t.verifyEqual(v.plant.x0,a.run.meta.initial_state18,'AbsTol',1e-12);
   t.verifyEqual(rmfield(v.plant,{'x0','massModel'}),rmfield(a.run.meta.plant_configuration,{'x0','massModel'}));
  end
  function causalHarness(t)
   p=shared_rl.speed_branch_protocol('draft');z=source();
   for n=[1,17]
    [c,v]=shared_rl.speed_branch_scenario(z.policy,p.cases(n));[~,id]=fileparts(tempname);model=['SB_PREFLIGHT_' id];cleanup=onCleanup(@()closeModel(model)); %#ok<NASGU>
    wiring=shared_rl.speed_branch_harness(model,c,v);t.verifyTrue(all(wiring.verified));ports=get_param([model '/Controller'],'PortHandles');t.verifyEqual(numel(ports.Inport),1+double(c.mode=="FUSION"));clear cleanup
   end
  end
 end
end
function r=root(),r=getenv('SHARED_RL_RUNTIME_ROOT');assert(isfolder(r));end
function z=source()
persistent cached
if isempty(cached),p=shared_rl.speed_branch_protocol('draft');cached=load(fullfile(root(),p.source_checkpoint),'state','policy');end
z=cached;z.policy=shared_rl.speed_branch_policy('create',z.state);
end
function z=pool()
persistent cached
if isempty(cached),p=shared_rl.speed_branch_protocol('draft');cached=load(fullfile(root(),p.training_pool),'items','recovery_mask');end
z=cached;
end
function x=index()
persistent cached
if isempty(cached),a=pool();z=source();cached=shared_rl.speed_branch_sampling('prepare',a.items,a.recovery_mask,z.policy);end
x=cached;
end
function r=targets()
persistent cached
if isempty(cached),p=shared_rl.speed_branch_protocol('draft');a=pool();s=load(fullfile(root(),p.source_checkpoint),'policy');q=load(fullfile(root(),p.latest_checkpoint),'policy');cached=shared_rl.speed_branch_targets(a.items,a.recovery_mask,s.policy,q.policy,p);end
r=cached;
end
function closeModel(model),if bdIsLoaded(model),set_param(model,'Dirty','off');close_system(model,0);end,end
