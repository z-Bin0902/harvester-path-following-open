classdef sharedRlRetentionRepairTest < matlab.unittest.TestCase
 methods(Test)
  function inactiveAndBudget(t)
   p=shared_rl.retention_protocol('draft');t.verifyFalse(p.approved);t.verifyEqual(p.additional_updates,[0,1200,1200]);
   t.verifyEqual(p.max_trajectories,172);t.verifyEqual(p.learning_rate,3e-5);t.verifyEqual(p.early_gate_updates,400);
   t.verifyError(@()shared_rl.retention_protocol('validate',p),'SharedRL:NotApproved');
   p.approved=true;p.approval_record="test";p.max_trajectories=173;t.verifyError(@()shared_rl.retention_protocol('validate',p),'SharedRL:Budget');
  end
  function scenariosAndSplits(t)
   p=shared_rl.retention_protocol('draft');ph=string({p.cases.phase});
   t.verifyEqual([sum(ph=="TRAIN_RECOVERY"),sum(ph=="MATRIX"),sum(ph=="REGRESSION"),sum(ph=="HOLDOUT"),sum(ph=="STARTUP")],[32,36,24,48,32]);
   t.verifyLessThanOrEqual(sum([p.cases.duration]),22000);t.verifyLessThanOrEqual(max([p.cases.duration]),600);
   t.verifyEmpty(intersect([p.cases(ph=="TRAIN_RECOVERY").vref],[p.cases(ph=="HOLDOUT").vref]));
   t.verifyEqual(numel(unique(string({p.cases.id}))),172);
  end
  function sourcesAndOptimizer(t)
   p=shared_rl.retention_protocol('draft');z=source();
   t.verifyEqual(shared_rl.save_run('hash',fullfile(root(),p.source_checkpoint)),p.source_sha256);
   t.verifyEqual(z.state.actor_optimizer_steps,4100);t.verifyEqual(z.state.warmstart_updates,4100);
   t.verifyEqual(z.state.critic_updates,0);t.verifyEqual(z.state.cfg,shared_rl.config());t.verifyNotEmpty(z.state.am);
  end
  function realSequencesAndQuotas(t)
   p=shared_rl.retention_protocol('draft');z=source();a=pool();x=shared_rl.retention_sampling('prepare',a.items,a.recovery_mask,z.state.cfg);
   stream=RandStream('mt19937ar','Seed',p.sampling_seed);
   for step=1:12
    [ids,seq]=shared_rl.retention_sampling('sample',x,stream,step,p);
    for k=1:4,t.verifyEqual(sum(ismember(ids,x.groups{k})),p.old_quotas(k));end
    for k=5:8,t.verifyEqual(sum(ismember(ids,x.groups{k})),4);end
    t.verifyEqual(sum(a.recovery_mask(ids)),16);t.verifySize(seq,[10,8]);
    for k=1:8,ts=a.items(seq(:,k));t.verifyEqual(diff(cellfun(@(s)s.tick,ts)),ones(1,9));t.verifyEqual(numel(unique(cellfun(@(s)s.episode_id,ts))),1);end
   end
  end
  function evaluationCannotEnterReplay(t)
   z=source();a=pool();item=a.items{1};item.role="EVALUATION";
   t.verifyError(@()shared_rl.replay('validate',item,z.state.cfg),'SharedRL:Split');
  end
  function anchorProtectsOnlyPassingSegments(t)
   p=shared_rl.retention_protocol('draft');a=pool();z=load(fullfile(root(),p.anchor_checkpoint),'policy');
   b=shared_rl.retention_fit('anchor',a.items(1:1800),z.policy,p);
   t.verifySize(b.mask,[1,1800]);t.verifyEqual(numel(b.rows),12);
   episodes=cellfun(@(s)s.episode_id,a.items(1:1800));ticks=cellfun(@(s)s.tick,a.items(1:1800));
   for e=1:12
    first=episodes==b.episodes(e) & ticks<=2;
    t.verifyEqual(all(b.mask(first)),b.rows(e).first_passed && b.rows(e).first_three_passed);
   end
  end
  function probeIsSeparateFromReplay(t)
   p=shared_rl.retention_protocol('draft');o=shared_rl.retention_sampling('probes',p.train_probe_speeds,p.probe_remaining);
   t.verifySize(o.history,[13,11,24]);t.verifyEqual(o.previous,zeros(1,24,'single'));
   t.verifyFalse(isfield(o,'role'));t.verifyFalse(isfield(o,'next'));shared_rl.validate_observation(o,shared_rl.config());
  end
  function handbackLatches(t)
   p=shared_rl.retention_protocol('draft');s=p.cases(1);w=s.recovery_ticks;th=p.recovery_threshold;
   [active,done]=shared_rl.retention_handover(w(1),w,false,.35,0,th);t.verifyTrue(active);t.verifyFalse(done);
   [active,done]=shared_rl.retention_handover(w(1)+2,w,done,.6,0,th);t.verifyFalse(active);t.verifyTrue(done);
   [active,done]=shared_rl.retention_handover(w(1)+3,w,done,0,0,th);t.verifyFalse(active);t.verifyTrue(done);
   [active,done]=shared_rl.retention_handover(w(2)+1,w,false,0,0,th);t.verifyFalse(active);t.verifyTrue(done);
   [active,done]=shared_rl.retention_handover(w(1),w,false,0,deg2rad(12),th);t.verifyFalse(active);t.verifyTrue(done);
  end
  function teacherAndPackedRecoveryState(t)
   p=shared_rl.retention_protocol('draft');z=source();[c,~,src]=shared_rl.retention_scenario(z.policy,p.cases(1));
   old=load(src.teacher_configuration,'c');t.verifyEqual(c.mhe,old.c.mhe);t.verifyEqual(c.nom,old.c.nom);t.verifyEqual(c.sensor,old.c.sensor);
   m=shared_rl.retention_fusion_runtime('init',c);m.recovery_done=true;
   v=shared_rl.retention_fusion_runtime('pack',c,m);again=shared_rl.retention_fusion_runtime('unpack',c,v);t.verifyEqual(m,again);
  end
  function matrixConditions(t)
   p=shared_rl.retention_protocol('draft');z=source();s=p.cases(find(string({p.cases.phase})=="MATRIX",1));
   [c,v]=shared_rl.retention_scenario(z.policy,s);a=load(fullfile(root(),p.matrix_directory,'raw_01_3.mat'),'run');
   t.verifyEqual(c.path,a.run.path);t.verifyEqual(v.plant.x0,a.run.meta.initial_state18,'AbsTol',1e-12);
   t.verifyEqual(rmfield(v.plant,{'x0','massModel'}),rmfield(a.run.meta.plant_configuration,{'x0','massModel'}));
  end
  function causalHarness(t)
   p=shared_rl.retention_protocol('draft');z=source();[c,v]=shared_rl.retention_scenario(z.policy,p.cases(1));
   [~,id]=fileparts(tempname);model=['RET_PREFLIGHT_' id];cleanup=onCleanup(@()closeModel(model)); %#ok<NASGU>
   wiring=shared_rl.retention_harness(model,c,v);t.verifyTrue(all(wiring.verified));
   ports=get_param([model '/Controller'],'PortHandles');t.verifyEqual(numel(ports.Inport),2);
  end
 end
end
function r=root(),r=fileparts(fileparts(fileparts(mfilename('fullpath'))));end
function z=source()
persistent cached
if isempty(cached),p=shared_rl.retention_protocol('draft');cached=load(fullfile(root(),p.source_checkpoint),'state','policy');end
z=cached;
end
function z=pool()
persistent cached
if isempty(cached),p=shared_rl.retention_protocol('draft');cached=load(fullfile(root(),p.training_pool),'items','recovery_mask');end
z=cached;
end
function closeModel(model),if bdIsLoaded(model),set_param(model,'Dirty','off');close_system(model,0);end,end
