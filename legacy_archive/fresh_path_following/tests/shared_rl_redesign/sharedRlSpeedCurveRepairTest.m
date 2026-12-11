classdef sharedRlSpeedCurveRepairTest < matlab.unittest.TestCase
 methods(Test)
  function inactive(t)
   p=shared_rl.speed_curve_protocol('draft');t.verifyFalse(p.approved);t.verifyEqual(p.additional_updates,[0,1800,1800]);
   t.verifyEqual(p.critic_updates,0);t.verifyEqual(p.td_actor_updates,0);
  end
  function rejectApproval(t)
   p=shared_rl.speed_curve_protocol('draft');t.verifyError(@()shared_rl.speed_curve_protocol('validate',p),'SharedRL:NotApproved');
  end
  function rejectBudgetMutation(t)
   p=shared_rl.speed_curve_protocol('draft');p.approved=true;p.approval_record="test";p.max_trajectories=145;
   t.verifyError(@()shared_rl.speed_curve_protocol('validate',p),'SharedRL:Budget');
  end
  function caseCountsAndDurations(t)
   p=shared_rl.speed_curve_protocol('draft');ph=string({p.cases.phase});
   t.verifyEqual([sum(ph=="TRAIN_FULL"),sum(ph=="TRAIN_RECOVERY"),sum(ph=="MATRIX"),sum(ph=="STARTUP"),sum(ph=="HOLDOUT")],[24,12,36,32,40]);
   t.verifyLessThanOrEqual(sum([p.cases.duration]),18000);t.verifyLessThanOrEqual(max([p.cases.duration]),600);
  end
  function splitsAreDisjoint(t)
   p=shared_rl.speed_curve_protocol('draft');train=p.cases(string({p.cases.role})=="TRAIN");held=p.cases(string({p.cases.phase})=="HOLDOUT");
   t.verifyEmpty(intersect([train.vref],[held.vref]));
   t.verifyTrue(all(arrayfun(@(s)s.path_options.radius==5.5,train)));t.verifyTrue(all(arrayfun(@(s)s.path_options.radius==5.8,held)));
  end
  function sourceFrozen(t)
   p=shared_rl.speed_curve_protocol('draft');t.verifyEqual(shared_rl.save_run('hash',fullfile(root(),p.source_checkpoint)),p.source_sha256);
   t.verifyEqual(shared_rl.save_run('hash',fullfile(root(),p.old_pool)),p.old_pool_sha256);
  end
  function originalTeacherUnchanged(t)
   [c,~,source]=context();a=load(source.teacher_configuration,'c');old=a.c;
   t.verifyEqual(c.mhe,old.mhe);t.verifyEqual(c.nom,old.nom);t.verifyEqual(c.sensor,old.sensor);
   t.verifyEqual(rmfield(c.mpc,{'uMax','meta'}),rmfield(old.mpc,{'uMax','meta'}));t.verifyTrue(c.force_mpc_only);
  end
  function initializationMatchesMatrix(t)
   p=shared_rl.speed_curve_protocol('draft');q=policy();
   for n=1:12
    s=p.cases(find(string({p.cases.phase})=="MATRIX" & [p.cases.scenario_index]==n,1));
    [c,v]=shared_rl.speed_curve_scenario(q,s);z=load(fullfile(root(),p.matrix_directory,sprintf('raw_%02d_3.mat',n)),'run');
    t.verifyEqual(c.path,z.run.path);t.verifyEqual(v.plant.x0,z.run.meta.initial_state18,'AbsTol',1e-12);
    a=rmfield(v.plant,{'x0','massModel'});b=rmfield(z.run.meta.plant_configuration,{'x0','massModel'});t.verifyEqual(a,b);
   end
  end
  function precisionOptInOnly(t)
   [c,~,~]=context();q=c.policy;q.actor.out=q.actor.out*0;q.actor.bo=dlarray(single(20));
   q.identity=shared_rl.fingerprint(struct('actor',q.actor,'cfg',q.cfg));c.policy=q;
   m=shared_rl.runtime('init',c);m.previous=.123456789;
   sensor=[1;2;.35;0;1.25;0;0;0;1.25;0;0;0];input=struct('tick',0,'sensor',sensor,'mode',"STANDALONE");
   c.exact_previous_decode=false;[~,old]=shared_rl.runtime('outputs',c,m,input);
   expected=shared_rl.policy('evaluate',q,old.observation);t.verifyEqual(old.command,expected.command);
   c.exact_previous_decode=true;[~,new]=shared_rl.runtime('outputs',c,m,input);
   t.verifyEqual(new.request,old.request);t.verifyEqual(new.observation,old.observation);
   t.verifyEqual(new.command,m.previous+c.cfg.step,'AbsTol',1e-12);
   t.verifyLessThanOrEqual(abs(new.command-m.previous),c.cfg.step+1e-12);
  end
  function analysisAdapterPreservesMetrics(t)
   p=shared_rl.speed_curve_protocol('draft');s=p.cases(find(string({p.cases.phase})=="MATRIX",1));
   [c,v]=shared_rl.speed_curve_scenario(policy(),s);z=load(fullfile(root(),p.matrix_directory,'raw_01_3.mat'),'run');rr=z.run;
   logs=rr.logs;logs.trace=logs.policy_trace;
   record=struct('scenario',v,'logs',logs,'policy_id',c.policy.identity,'role',"EVALUATION",'wall_seconds',1,'wall_timeout',false);
   [~,actual]=shared_rl.speed_curve_analysis(record,c);expected=pfcs_metrics(rr,struct('controllerTsS',.2));
   t.verifyEqual(actual.tracking_true_ey_rmse_m,expected.tracking_true_ey_rmse_m,'AbsTol',1e-12);
   t.verifyEqual(actual.tracking_true_ey_peak_abs_m,expected.tracking_true_ey_peak_abs_m,'AbsTol',1e-12);
   t.verifyEqual(actual.tracking_path_completion_percent,expected.tracking_path_completion_percent,'AbsTol',1e-12);
  end
  function recoveryWindowsBounded(t)
   p=shared_rl.speed_curve_protocol('draft');a=p.cases(string({p.cases.phase})=="TRAIN_RECOVERY");
   for s=a,t.verifyEqual(s.recovery_ticks(:,2)-s.recovery_ticks(:,1)+1,[5;5]);t.verifyLessThan(max(s.recovery_ticks(:))*.2,s.duration);end
  end
  function rejectEvaluationLabels(t)
   p=shared_rl.speed_curve_protocol('draft');z=load(fullfile(root(),p.old_pool),'items');q=policy();a=z.items{1};a.role="EVALUATION";
   t.verifyError(@()shared_rl.replay('validate',a,q.cfg),'SharedRL:Split');
  end
  function causalHarness(t)
   [c,v]=context();[~,name]=fileparts(tempname);model=['SC_PREFLIGHT_' name];
   cleanup=onCleanup(@()closeModel(model)); %#ok<NASGU>
   wiring=shared_rl.speed_curve_harness(model,c,v);t.verifyTrue(all(wiring.verified));
   ports=get_param([model '/Controller'],'PortHandles');t.verifyEqual(numel(ports.Inport),2);
  end
 end
end
function r=root()
r=fileparts(fileparts(fileparts(mfilename('fullpath'))));
end
function q=policy()
p=shared_rl.speed_curve_protocol('draft');a=load(fullfile(root(),p.source_checkpoint),'policy');q=a.policy;
end
function [c,v,s]=context()
p=shared_rl.speed_curve_protocol('draft');[c,v,s]=shared_rl.speed_curve_scenario(policy(),p.cases(1));
end
function closeModel(m)
if bdIsLoaded(m),set_param(m,'Dirty','off');close_system(m,0);end
end
