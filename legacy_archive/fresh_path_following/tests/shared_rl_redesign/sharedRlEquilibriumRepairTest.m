classdef sharedRlEquilibriumRepairTest < matlab.unittest.TestCase
 methods(Test)
  function inactiveAndBudget(t)
   p=shared_rl.equilibrium_protocol('draft');t.verifyFalse(p.approved);t.verifyEqual(p.additional_updates,[0,1200,1200,0]);
   t.verifyEqual(p.max_trajectories,200);t.verifyEqual(p.learning_rate,3e-5);t.verifyEqual(p.early_gate_updates,400);
   t.verifyError(@()shared_rl.equilibrium_protocol('validate',p),'SharedRL:NotApproved');
   p.approved=true;p.approval_record="test";p.max_trajectories=201;t.verifyError(@()shared_rl.equilibrium_protocol('validate',p),'SharedRL:Budget');
  end
  function scenariosAndSplits(t)
   p=shared_rl.equilibrium_protocol('draft');ph=string({p.cases.phase});
   t.verifyEqual([sum(ph=="TRAIN_RECOVERY"),sum(ph=="MATRIX"),sum(ph=="REGRESSION"),sum(ph=="HOLDOUT"),sum(ph=="STARTUP")],[32,48,32,56,32]);
   t.verifyLessThanOrEqual(sum([p.cases.duration]),22000);t.verifyLessThanOrEqual(max([p.cases.duration]),600);
   t.verifyEmpty(intersect([p.cases(ph=="TRAIN_RECOVERY").vref],[p.cases(ph=="HOLDOUT").vref]));
   t.verifyEqual(numel(unique(string({p.cases.id}))),200);
  end
  function sourcesAndOptimizer(t)
   p=shared_rl.equilibrium_protocol('draft');z=source();
   t.verifyEqual(shared_rl.save_run('hash',fullfile(root(),p.source_checkpoint)),p.source_sha256);
   t.verifyEqual(z.state.actor_optimizer_steps,4500);t.verifyEqual(z.state.warmstart_updates,4500);
   t.verifyEqual(z.state.critic_updates,0);t.verifyEqual(z.state.cfg,shared_rl.config());t.verifyNotEmpty(z.state.am);
  end
  function realSequencesAndQuotas(t)
   p=shared_rl.equilibrium_protocol('draft');z=source();a=pool();x=shared_rl.equilibrium_sampling('prepare',a.items,a.recovery_mask,z.state.cfg);
   stream=RandStream('mt19937ar','Seed',p.sampling_seed);
   for step=1:12
    [ids,seq]=shared_rl.equilibrium_sampling('sample',x,stream,step,p);
    for k=1:4,t.verifyEqual(sum(ismember(ids,x.groups{k})),p.old_quotas(k));end
    for k=5:8,t.verifyEqual(sum(ismember(ids,x.groups{k})),4);end
    t.verifyEqual(sum(a.recovery_mask(ids)),16);t.verifySize(seq,[10,8]);
    for k=1:8,ts=a.items(seq(:,k));t.verifyEqual(diff(cellfun(@(s)s.tick,ts)),ones(1,9));t.verifyEqual(numel(unique(cellfun(@(s)s.episode_id,ts))),1);end
    aids=ids(ismember(ids,x.groups{9}));t.verifyEqual(sum(x.speed(aids)==2),8);
    for g=5:8,aids=ids(ismember(ids,x.groups{g}));t.verifyEqual(sum(x.speed(aids)==2),2);end
    t.verifyEqual(x.tick(seq(1,1:2)),[0,0]);t.verifyTrue(all(x.tick(seq(1,3:4))>=60));
    t.verifyEqual(x.speed(seq(1,[5,7])),[2,2]);

   end
  end
  function evaluationCannotEnterReplay(t)
   z=source();a=pool();item=a.items{1};item.role="EVALUATION";
   t.verifyError(@()shared_rl.replay('validate',item,z.state.cfg),'SharedRL:Split');
  end
  function anchorProtectsOnlyPassingSegments(t)
   p=shared_rl.equilibrium_protocol('draft');a=pool();z=load(fullfile(root(),p.source_checkpoint),'policy');
   b=shared_rl.equilibrium_fit('anchor',a.items(1:1800),z.policy,p);
   t.verifySize(b.mask,[1,1800]);t.verifyEqual(numel(b.rows),12);
   episodes=cellfun(@(s)s.episode_id,a.items(1:1800));ticks=cellfun(@(s)s.tick,a.items(1:1800));
   for e=1:12
    first=episodes==b.episodes(e) & ticks<=2;
    t.verifyEqual(all(b.mask(first)),b.rows(e).first_passed && b.rows(e).first_three_passed);
   end
  end
  function probeIsSeparateFromReplay(t)
   p=shared_rl.equilibrium_protocol('draft');o=shared_rl.equilibrium_sampling('probes',p.train_probe_speeds,p.probe_remaining);
   t.verifySize(o.history,[13,11,264]);t.verifyEqual(o.previous,zeros(1,264,'single'));
   t.verifyFalse(isfield(o,'role'));t.verifyFalse(isfield(o,'next'));shared_rl.validate_observation(o,shared_rl.config());
  end
  function exactEquilibriumAndInvariance(t)
   p=shared_rl.equilibrium_protocol('draft');z=source();
   o=shared_rl.equilibrium_sampling('probes',p.eval_probe_speeds,p.probe_remaining);
   before=o;a=shared_rl.equilibrium_policy('evaluate',z.policy,o);t.verifyEqual(a.command,zeros(1,462));t.verifyEqual(o,before);
   q=o;q.history(1,end,:)=.1;u=shared_rl.equilibrium_policy('evaluate',z.policy,q);
   t.verifyGreaterThan(max(abs(u.command)),1e-6);q.preview(end,:)=1-q.preview(end,:);
   v=shared_rl.equilibrium_policy('evaluate',z.policy,q);t.verifyEqual(u.command,v.command);
   q.policy_dummy=0;q=rmfield(q,'policy_dummy');
   [~,masked,eq]=shared_rl.equilibrium_actor(z.state.actor,q,z.state.cfg);
   t.verifyEqual(masked.mask,q.mask);t.verifyEqual(eq.mask,q.mask);
   t.verifyEqual(eq.history(4,:,:),q.history(4,:,:));t.verifyEqual(eq.history(11,:,:),q.history(11,:,:));
  end
  function policyIdentityAndOldCompatibility(t)
   z=source();raw=shared_rl.policy('create',z.state);t.verifyNotEqual(raw.identity,z.policy.identity);
   o=shared_rl.equilibrium_sampling('probes',1.25,.4);
   a=shared_rl.policy('evaluate',raw,o);b=shared_rl.equilibrium_policy('evaluate',raw,o);t.verifyEqual(a,b);
   q=z.policy;q.transform="tampered";t.verifyError(@()shared_rl.equilibrium_policy('validate',q,'TRAIN'),'SharedRL:PolicyIdentity');
  end
  function gradientCapAndConflict(t)
   a=struct('w',dlarray(single([1;0])));d=struct('w',dlarray(single([100;0])));zero=struct('w',dlarray(single([0;0])));
   [g,info]=shared_rl.equilibrium_gradient(a,d,{a,zero,zero},.25);
   t.verifyEqual(extractdata(g.w),single([1.25;0]),'AbsTol',single(1e-7));t.verifyLessThanOrEqual(info(8),.25);
   bad=struct('w',-a.w);[g,info]=shared_rl.equilibrium_gradient(a,d,{zero,bad,zero},.25);
   t.verifyEqual(g,a);t.verifyEqual(info(4),1);t.verifyEqual(info(3),0);
  end
  function objectiveHasFiniteProtectedGradients(t)
   p=shared_rl.equilibrium_protocol('draft');z=source();a=pool();
   index=shared_rl.equilibrium_sampling('prepare',a.items,a.recovery_mask,z.state.cfg);
   raw=shared_rl.policy('create',z.state);anchor=shared_rl.equilibrium_fit('anchor',a.items(1:1800),raw,p);
   stream=RandStream('mt19937ar','Seed',p.sampling_seed);[ids,seq]=shared_rl.equilibrium_sampling('sample',index,stream,1,p);
   aux=shared_rl.equilibrium_aux(a.items,ids,seq,index,anchor,z.state.cfg);b=shared_rl.replay('batch',a.items(ids),z.state.cfg);b.action=b.action/z.state.cfg.step;
   early=single(cellfun(@(x)x.tick<=2,a.items(ids)));before=z.state;
   [loss,g,detail]=dlfeval(@shared_rl.equilibrium_objective,z.state.actor,b,early,aux,p,z.state.cfg,"CONTROLLED_DYNAMIC");
   t.verifyTrue(isfinite(extractdata(loss)));t.verifySize(detail,[1,15]);t.verifyEqual(z.state,before);
   f=fieldnames(g);for k=1:numel(f),t.verifyTrue(all(isfinite(extractdata(g.(f{k}))),'all'));end
   t.verifyLessThanOrEqual(double(extractdata(detail(15))),.25*double(extractdata(detail(8)))+1e-10);
  end
  function handbackLatches(t)
   p=shared_rl.equilibrium_protocol('draft');s=p.cases(1);w=s.recovery_ticks;th=p.recovery_threshold;
   [active,done]=shared_rl.retention_handover(w(1),w,false,.35,0,th);t.verifyTrue(active);t.verifyFalse(done);
   [active,done]=shared_rl.retention_handover(w(1)+2,w,done,.6,0,th);t.verifyFalse(active);t.verifyTrue(done);
   [active,done]=shared_rl.retention_handover(w(1)+3,w,done,0,0,th);t.verifyFalse(active);t.verifyTrue(done);
   [active,done]=shared_rl.retention_handover(w(2)+1,w,false,0,0,th);t.verifyFalse(active);t.verifyTrue(done);
   [active,done]=shared_rl.retention_handover(w(1),w,false,0,deg2rad(12),th);t.verifyFalse(active);t.verifyTrue(done);
  end
  function teacherAndPackedRecoveryState(t)
   p=shared_rl.equilibrium_protocol('draft');z=source();[c,~,src]=shared_rl.equilibrium_scenario(z.policy,p.cases(1));
   old=load(src.teacher_configuration,'c');t.verifyEqual(c.mhe,old.c.mhe);t.verifyEqual(c.nom,old.c.nom);t.verifyEqual(c.sensor,old.c.sensor);
   m=shared_rl.equilibrium_fusion_runtime('init',c);m.recovery_done=true;
   v=shared_rl.equilibrium_fusion_runtime('pack',c,m);again=shared_rl.equilibrium_fusion_runtime('unpack',c,v);t.verifyEqual(m,again);
  end
  function matrixConditions(t)
   p=shared_rl.equilibrium_protocol('draft');z=source();s=p.cases(find(string({p.cases.phase})=="MATRIX",1));
   [c,v]=shared_rl.equilibrium_scenario(z.policy,s);a=load(fullfile(root(),p.matrix_directory,'raw_01_3.mat'),'run');
   t.verifyEqual(c.path,a.run.path);t.verifyEqual(v.plant.x0,a.run.meta.initial_state18,'AbsTol',1e-12);
   t.verifyEqual(rmfield(v.plant,{'x0','massModel'}),rmfield(a.run.meta.plant_configuration,{'x0','massModel'}));
  end
  function causalHarness(t)
   p=shared_rl.equilibrium_protocol('draft');z=source();[c,v]=shared_rl.equilibrium_scenario(z.policy,p.cases(1));
   [~,id]=fileparts(tempname);model=['RET_PREFLIGHT_' id];cleanup=onCleanup(@()closeModel(model)); %#ok<NASGU>
   wiring=shared_rl.equilibrium_harness(model,c,v);t.verifyTrue(all(wiring.verified));
   ports=get_param([model '/Controller'],'PortHandles');t.verifyEqual(numel(ports.Inport),2);
  end
 end
end
function r=root(),r=getenv('SHARED_RL_RUNTIME_ROOT');assert(isfolder(r));end
function z=source()
persistent cached
if isempty(cached),p=shared_rl.equilibrium_protocol('draft');cached=load(fullfile(root(),p.source_checkpoint),'state','policy');end
z=cached;z.policy=shared_rl.equilibrium_policy('create',z.state);
end
function z=pool()
persistent cached
if isempty(cached),p=shared_rl.equilibrium_protocol('draft');cached=load(fullfile(root(),p.training_pool),'items','recovery_mask');end
z=cached;
end
function closeModel(model),if bdIsLoaded(model),set_param(model,'Dirty','off');close_system(model,0);end,end
