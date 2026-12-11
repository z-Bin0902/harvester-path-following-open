function [report,comparison,startup]=speed_branch_evaluation(root,g,p,policies,report,deadline)
%SPEED_BRANCH_EVALUATION Frozen policies, no learner dependency or retries.
rows=struct([]);base=struct([]);records=cell(1,212);comparison=struct([]);startup=struct([]);
report.evaluation_completed=false;
try
 matrix=load(fullfile(root,p.matrix_directory,'declaration.mat'),'weights','protected');
 for k=1:height(matrix.protected)
  file=matrix.protected.path(k);if file=="src/+shared_rl/runtime.m",continue;end
  assert(shared_rl.save_run('hash',fullfile(root,file))==matrix.protected.sha256(k),'SharedRL:SourceDrift','MPC source changed.');
 end
 previous=readtable(fullfile(root,p.previous_directory,'metrics.csv'),'TextType','string');
 original=load(fullfile(root,p.original_checkpoint),'state');
 legacy=struct('actor',original.state.actor,'cfg',original.state.cfg,'UseExplorationPolicy',false,'source_sha256',p.original_sha256);
 assert(original.state.actor_step==30 && ~legacy.UseExplorationPolicy);
 % Independently replay metrics for forty sealed MPC references and twenty shared references.
 for phase=["MATRIX","REGRESSION"]
  n=12;if phase=="REGRESSION",n=8;end
  for j=1:n
   for arm=["FIXED_MPC","MHE_MPC","FROZEN_CURRENT"]
    if phase=="MATRIX" && arm~="FROZEN_CURRENT"
     owner=1+double(arm=="MHE_MPC");file=fullfile(root,p.matrix_directory,sprintf('raw_%02d_%d.mat',j,owner));sealed(file);z=load(file,'run');rr=z.run;
    elseif arm=="FROZEN_CURRENT"
     prefix="matrix";if phase=="REGRESSION",prefix="holdout";end
     file=fullfile(root,p.previous_directory,prefix+"_"+compose('%02d',j)+"_recovery_analysis.mat");sealed(file);z=load(file,'run');rr=z.run;
    else
     file=fullfile(root,p.previous_directory,"holdout_"+compose('%02d',j)+"_"+lower(arm)+"_raw.mat");sealed(file);z=load(file,'run');rr=z.run;
    end
    mm=pfcs_metrics(rr,struct('controllerTsS',.2));ss=pfcs_performance_series(rr,mm,'METRICS_POLICY');
    row=shared_rl.speed_curve_metrics(mm,ss,rr,"reused_"+phase+"_"+j+"_"+arm,arm);row.phase=phase;row.scenario_index=j;row.initial_index=0;
    if arm=="FROZEN_CURRENT" || phase=="REGRESSION"
     prevPhase="MATRIX";if phase=="REGRESSION",prevPhase="HOLDOUT";end
     prevArm=arm;if arm=="FROZEN_CURRENT",prevArm="RECOVERY";end
     b=previous(previous.phase==prevPhase & previous.arm==prevArm & previous.scenario_index==j,:);assert(height(b)==1);
     assert(max(abs([row.rmse-b.rmse,row.after15-b.after15,row.tv-b.tv,row.rate_rms-b.rate_rms]))<1e-9);
    end
    if arm=="FROZEN_CURRENT",rows=append(rows,row);else,assert(row.operational);base=append(base,row);end
   end
  end
 end
 report.reused_mpc_trajectories=40;report.reused_current_trajectories=20;
 for k=17:212
  s=p.cases(k);assert(unixNow()<deadline-180 && report.attempts<212 && report.reserved_simulation_seconds+s.duration<=23000,'SharedRL:Budget','Budget exhausted.');
  report.attempts=report.attempts+1;report.reserved_simulation_seconds=report.reserved_simulation_seconds+s.duration;
  shared_rl.save_run('mat',g,char(s.id+"_attempt.mat"),struct('spec',s,'attempt',report.attempts,'start_unix',unixNow()));
  fprintf('SPEED_BRANCH_START attempt=%d/212 id=%s\n',report.attempts,s.id);wallLimit=min(900,deadline-unixNow()-180);
  if ismember(s.policy_stage,["FIXED_MPC","MHE_MPC"])
   path=reference_path_library(s.path_name,s.path_options);init=struct('ey',s.ey,'ePsi',s.epsi,'s',s.s);
   ctx=struct('tuning_set_id',"SPEED_BRANCH_HOLDOUT",'candidate_id',"gentle_tracking",'phase',"NOMINAL_CANDIDATE",'weights',matrix.weights);
   fixed_mpc_scenario_runner('reset');t=timer('ExecutionMode','singleShot','StartDelay',floor(wallLimit*1000)/1000,'TimerFcn',@stopMpc);
   start(t);tc=onCleanup(@()deleteTimer(t));watch=tic;
   if s.policy_stage=="FIXED_MPC",rr=fixed_mpc_scenario_runner(path,s.vref,'empty','SENS-IDEAL-SYNC',s.seed,init,struct('rhoCalpha',1.1),s.duration,ctx);
   else,rr=mhe_mpc_scenario_runner(path,s.vref,'empty','SENS-IDEAL-SYNC',s.seed,init,struct('rhoCalpha',1.1),s.duration,'M4',ctx,'JOINT_PAPER');end
   elapsed=toc(watch);clear tc;shared_rl.save_run('mat',g,char(s.id+"_raw.mat"),struct('run',rr,'spec',s,'wall_seconds',elapsed));
   report.actual_simulation_seconds=report.actual_simulation_seconds+rr.logs.truth.t(end);
   assert(elapsed<=wallLimit+5 && rr.execution_status=="COMPLETED",'SharedRL:Infrastructure','MPC execution failed.');
   mm=pfcs_metrics(rr,struct('controllerTsS',.2));ss=pfcs_performance_series(rr,mm,'METRICS_POLICY');
   row=shared_rl.speed_curve_metrics(mm,ss,rr,s.id,s.policy_stage);records{k}=rr;
   row.phase=s.phase;row.scenario_index=s.scenario_index;row.initial_index=s.initial_index;
   shared_rl.save_run('mat',g,char(s.id+"_analysis.mat"),struct('row',row,'metrics',mm,'series',ss));
  else
   arm=find(p.arms==s.policy_stage);if isempty(arm),arm=1;end
   [c,v]=shared_rl.speed_branch_scenario(policies{arm},s);v.wallLimit=wallLimit;
   if s.policy_stage=="ORIGINAL",c.legacy_policy=legacy;end
   shared_rl.save_run('mat',g,char(s.id+"_configuration.mat"),struct('context',c,'scenario',v));
   record=shared_rl.speed_branch_collect(c,v,shared_rl.save_run('path',g,char(s.id+".slx")));
   shared_rl.save_run('mat',g,char(s.id+"_raw.mat"),struct('record',record));records{k}=record;
   report.actual_simulation_seconds=report.actual_simulation_seconds+record.logs.truth.t(end);
   if s.policy_stage=="ORIGINAL",audit=shared_rl.retention_legacy_audit(record,c);else,audit=shared_rl.speed_branch_audit(record,c);end
   [rr,mm,ss,row]=shared_rl.speed_curve_analysis(record,c);row.phase=s.phase;row.scenario_index=s.scenario_index;row.initial_index=s.initial_index;
   row.fallback=audit.fallback;row.faults=audit.fault;row.operational=row.operational && audit.boundaries_passed && audit.fallback==0 && audit.fault==0;
   shared_rl.save_run('mat',g,char(s.id+"_analysis.mat"),struct('run',rr,'row',row,'metrics',mm,'series',ss,'audit',audit));
   assert(~record.wall_timeout,'SharedRL:Budget','Trajectory wall limit reached.');
   if s.phase=="MATRIX"
    z=load(fullfile(root,p.matrix_directory,sprintf('raw_%02d_1.mat',s.scenario_index)),'run');other=z.run;
   elseif s.phase=="REGRESSION"
    z=load(fullfile(root,p.previous_directory,sprintf('holdout_%02d_fixed_mpc_raw.mat',s.scenario_index)),'run');other=z.run;
   elseif s.phase=="HOLDOUT"
    partner=find(string({p.cases.phase})==s.phase & [p.cases.scenario_index]==s.scenario_index & string({p.cases.policy_stage})=="FIXED_MPC");other=records{partner};
   else,other=[];end
   if ~isempty(other),assert(max(abs(other.logs.truth.values(1,:)-record.logs.truth.values(1,:)))<1e-10 && max(abs(other.logs.sensor.values(1,:)-record.logs.sensor.values(1,:)))<1e-10,'SharedRL:Pairing','Initial states differ.');end
  end
  assert(report.actual_simulation_seconds<=p.max_simulation_seconds);
  rows=append(rows,row);fprintf('SPEED_BRANCH_DONE id=%s complete=%d rmse=%.6f\n',s.id,row.complete,row.rmse);
 end
 prior=readtable(fullfile(root,p.prior_directory,'metrics.csv'),'TextType','string');
 refined=readtable(fullfile(root,'results/shared_rl_teacher_refinement/check_20261017_052544_279/metrics.csv'),'TextType','string');
 old=readtable(fullfile(root,'results/shared_rl_startup_repair/check_20261017_043734_576/metrics.csv'),'TextType','string');
 [comparison,startup]=shared_rl.speed_branch_compare(rows,base,[],[],[],prior,refined,old,p);
 writetable(struct2table(comparison),shared_rl.save_run('path',g,'comparison.csv'));
 writetable(struct2table(startup),shared_rl.save_run('path',g,'startup_comparison.csv'));
 report.evaluation_completed=true;report.comparison=comparison;report.startup_comparison=startup;
catch ex
 report.evaluation_exception=string(getReport(ex,'extended','hyperlinks','off'));fprintf(2,'%s\n',report.evaluation_exception);
end
if ~isempty(rows),writetable(struct2table(rows),shared_rl.save_run('path',g,'metrics.csv'));end
if ~isempty(base),writetable(struct2table(base),shared_rl.save_run('path',g,'reused_mpc_metrics.csv'));end
end
function sealed(file)
h=shared_rl.save_run('hash',file);[folder,name,ext]=fileparts(file);z=load(fullfile(folder,'run_lifecycle.mat'),'run_lifecycle');m=z.run_lifecycle.manifest;
k=find(string({m.relative_path})==string(name)+string(ext));assert(z.run_lifecycle.state=="SEALED" && isscalar(k) && string(m(k).sha256)==h);
end
function a=append(a,b),if isempty(a),a=b;else,a(end+1)=b;end,end
function t=unixNow(),t=posixtime(datetime('now','TimeZone','UTC'));end
function stopMpc(~,~)
models=find_system('SearchDepth',0,'Type','block_diagram');
for k=1:numel(models),if startsWith(string(models{k}),"PFCS_FMPSR_"),try,set_param(models{k},'SimulationCommand','stop');catch,end,end,end
end
function deleteTimer(t),if isvalid(t),stop(t);delete(t);end,end
