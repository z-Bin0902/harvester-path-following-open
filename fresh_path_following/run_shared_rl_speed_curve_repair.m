function report=run_shared_rl_speed_curve_repair(declaration)
%RUN_SHARED_RL_SPEED_CURVE_REPAIR One bounded, predeclared BC-only package.
root=fileparts(mfilename('fullpath'));addpath(root,fullfile(root,'src'),fullfile(root,'tests','shared_rl_redesign'));
if nargin==0,report=shared_rl.speed_curve_protocol('draft');return;end
p=shared_rl.speed_curve_protocol('validate',declaration);
deadline=str2double(getenv('SHARED_RL_SPEED_CURVE_DEADLINE_UNIX'));
assert(isfinite(deadline) && deadline>nowUnix()+180,'SharedRL:Budget','Absolute execution window required.');
resultRoot=char(java.io.File(fullfile(root,'results','shared_rl_speed_curve_repair')).getCanonicalPath());
g=shared_rl.save_run('create',resultRoot,p);cleanup=onCleanup(@()shared_rl.save_run('release',g)); %#ok<NASGU>
diary(shared_rl.save_run('path',g,'session.log'));diaryCleanup=onCleanup(@()diary('off')); %#ok<NASGU>
report=struct('status',"IN_PROGRESS",'passed',false,'accepted',false,'directory',string(g.directory), ...
 'declaration',p,'matlab_version',string(version),'deadline_unix',deadline,'attempts',0, ...
 'reserved_simulation_seconds',0,'actual_simulation_seconds',0,'additional_updates',[0,0,0], ...
 'critic_updates',0,'td_actor_updates',0,'arbitration_updates',0,'exception',"",'conclusion_allowed',false);
rows=struct([]);startupFits=struct([]);phaseFits=struct([]);probes=cell(1,3);policies=cell(1,3);
oldItems={};items={};recoveryMask=false(1,0);phasePools=cell(1,2);phasePools(:)={{}};
seriesAll=cell(1,144);records=cell(1,144);contexts=cell(1,144);baselineRows=struct([]);losses=nan(1800,2);
try
 shared_rl.save_run('text',g,'declaration.json',jsonencode(p,'PrettyPrint',true));
 shared_rl.save_run('mat',g,'declaration.mat',struct('p',p,'deadline',deadline));
 verifyFile(fullfile(root,p.source_checkpoint),p.source_sha256);verifyFile(fullfile(root,p.old_pool),p.old_pool_sha256);
 previous=jsondecode(fileread(fullfile(root,p.prior_directory,'report.json')));
 report.protected_before=protect(previous.protected_after);
 report.source_manifest=snapshot(root,g);
 z=load(fullfile(root,p.source_checkpoint),'state','policy');base=z.state;policies{1}=z.policy;
 assert(base.warmstart_updates==2300 && base.actor_optimizer_steps==2300 && base.actor_updates==0 && base.critic_updates==0 && ...
  base.critic_preheat_updates==0 && ~isempty(base.am) && base.cfg.learn.actor_rate==p.learning_rate);
 z=load(fullfile(root,p.old_pool),'items','index');oldItems=z.items;items=oldItems;recoveryMask=false(1,numel(items));
 matrix=load(fullfile(root,p.matrix_directory,'declaration.mat'),'scenarios','weights','protected');
 assert(string(version)==previous.matlab_version,'SharedRL:Environment','Reuse requires the same MATLAB version.');
 for k=1:height(matrix.protected)
  f=matrix.protected.path(k);if f=="src/+shared_rl/runtime.m",continue;end
  assert(shared_rl.save_run('hash',fullfile(root,f))==matrix.protected.sha256(k),'SharedRL:SourceDrift','Unapproved matrix source drift: %s',f);
 end
 baselineMetrics=readtable(fullfile(root,p.matrix_directory,'tracking_metrics.csv'),'TextType','string');
 oldBase=readtable(fullfile(root,'results/shared_rl_startup_repair/check_20261017_043734_576/metrics.csv'),'TextType','string');
 refinedBase=readtable(fullfile(root,'results/shared_rl_teacher_refinement/check_20261017_052544_279/metrics.csv'),'TextType','string');
 startupBase=readtable(fullfile(root,p.prior_directory,'metrics.csv'),'TextType','string');
 config=Simulink.fileGenControl('getConfig');configCleanup=onCleanup(@()Simulink.fileGenControl('setConfig','config',config)); %#ok<NASGU>
 Simulink.fileGenControl('set','CacheFolder',shared_rl.save_run('path',g,'cache'),'CodeGenFolder',shared_rl.save_run('path',g,'codegen'),'createDir',true);
 suite=matlab.unittest.TestSuite.fromClass(?sharedRlSpeedCurveRepairTest);tests=run(suite);
 shared_rl.save_run('mat',g,'preflight.mat',struct('tests',tests));
 report.tests_passed=sum([tests.Passed]);report.tests_total=numel(tests);
 assert(all([tests.Passed]) && ~any([tests.Incomplete]),'SharedRL:Preflight','Preflight failed; no training or trajectory retry.');
 % Reuse only sealed MPC reference evidence, with independent metric replay.
 for n=1:12
  for owner=1:2
   file=fullfile(root,p.matrix_directory,sprintf('raw_%02d_%d.mat',n,owner));verifyFile(file,"");
   z=load(file,'run');rr=z.run;mm=pfcs_metrics(rr,struct('controllerTsS',.2));ss=pfcs_performance_series(rr,mm,'METRICS_POLICY');
   arm="FIXED_MPC";if owner==2,arm="MHE_MPC";end
   row=shared_rl.speed_curve_metrics(mm,ss,rr,"reference_"+n,arm);row.phase="MATRIX";row.scenario_index=n;row.initial_index=0;
   assert(row.operational,'SharedRL:Reuse','Reference MPC did not pass operational checks.');
   label="Fixed-MPC";if owner==2,label="MHE-MPC";end
   b=baselineMetrics(baselineMetrics.scenario_order==n & baselineMetrics.controller==label,:);
   assert(height(b)==1 && max(abs([row.rmse-b.lateral_rmse_m,row.after15-b.after15_rmse_m,row.tv-b.command_tv_deg_s,row.rate_rms-b.actual_rate_rms_deg_s]))<1e-9);
   baselineRows=append(baselineRows,row);
  end
 end
 report.reused_mpc_trajectories=24;
 % Collect all usable teacher data before either optimizer is allowed to run.
 for k=1:36
  s=p.cases(k);[record,c,~,~,audit]=collectCase(k,policies{1});
  assert(audit.boundaries_passed && audit.fallback==0 && audit.fault==0 && ...
   (record.end_reason=="PATH_END" || (s.phase=="TRAIN_RECOVERY" && record.end_reason=="TIME_LIMIT")), ...
   'SharedRL:Teacher','Teacher did not complete the declared collection safely; do not train.');
  selected=record.transitions;isRecovery=s.phase=="TRAIN_RECOVERY";
  if isRecovery
   tick=cellfun(@(a)a.tick,selected);alpha=cellfun(@(a)a.alpha,selected);keep=false(size(tick));
   for j=1:size(s.recovery_ticks,1),last=s.recovery_ticks(j,2);keep=keep | (tick>last & tick<=last+50);end
   selected=selected(keep & alpha==0);assert(~isempty(selected));
   assert(sum(record.logs.trace.values(:,9)==1)==10,'SharedRL:Recovery','The two fixed five-tick handovers were not completed.');
  else,assert(all(cellfun(@(a)a.alpha==0,selected)));end
  items=[items,selected];recoveryMask=[recoveryMask,repmat(isRecovery,1,numel(selected))]; %#ok<AGROW>
  phasePools{1+isRecovery}=[phasePools{1+isRecovery},selected];
 end
 index=shared_rl.speed_curve_sampling('prepare',items,1800,recoveryMask,base.cfg);
 shared_rl.save_run('mat',g,'training_pool.mat',struct('items',{items},'index',index,'recovery_mask',recoveryMask,'old_pool_sha256',p.old_pool_sha256));
 report.training_samples=numel(items);report.recovery_teacher_samples=sum(recoveryMask);
 for arm=2:3
  state=base;stream=RandStream('mt19937ar','Seed',p.sampling_seed);idsLog=zeros(1800,64);initialRng=stream.State;
  for step=1:1800
   guard();ids=shared_rl.speed_curve_sampling('sample',index,p.arms(arm),stream,step);
   [state,losses(step,arm-1)]=shared_rl.learner('warmstart_startup',state,items(ids));
   idsLog(step,:)=ids;report.additional_updates(arm)=step;
   if mod(step,100)==0,fprintf('SPEED_CURVE_BC arm=%s additional=%d loss=%.8g remaining=%.1f\n',p.arms(arm),step,losses(step,arm-1),deadline-nowUnix());end
  end
  frozen={'q1','q2','target_q1','target_q2','q1m','q1v','q2m','q2v','critic_updates','critic_preheat_updates','actor_updates','cfg','rng'};
  for j=1:numel(frozen),f=frozen{j};assert(isequaln(state.(f),base.(f)),'SharedRL:CriticMutation','Frozen state changed: %s',f);end
  assert(state.warmstart_updates==4100 && state.actor_optimizer_steps==4100);
  policies{arm}=shared_rl.policy('create',state);
  shared_rl.save_run('mat',g,char(lower(p.arms(arm))+"_state.mat"),struct('state',state,'policy',policies{arm}, ...
   'sample_indices',idsLog,'sampling_initial_rng',initialRng,'sampling_final_rng',stream.State,'loss',losses(:,arm-1),'source_sha256',p.source_sha256));
 end
 shared_rl.save_run('mat',g,'evaluation_freeze.mat',struct('policies',{policies},'updates',report.additional_updates,'acceptance_arm',p.acceptance_arm,'time_unix',nowUnix()));
 report.all_policies_frozen_before_evaluation=true;
 for arm=1:3
  probes{arm}=shared_rl.speed_curve_fit('static',policies{arm});
  for j=1:2
   source="NEW_TEACHER";if j==2,source="RECOVERY";end
   [fits,detail]=shared_rl.speed_curve_fit('phase',phasePools{j},policies{arm},source,p.arms(arm),p.acceptance);
   phaseFits=[phaseFits,fits]; %#ok<AGROW>
   shared_rl.save_run('mat',g,sprintf('phase_fit_%d_%d.mat',arm,j),struct('rows',fits,'detail',detail));
  end
 end
 episodes=unique(cellfun(@(a)a.episode_id,oldItems),'stable');assert(numel(episodes)==12);
 for e=1:12,fitOld(oldItems(cellfun(@(a)a.episode_id==episodes(e),oldItems)),"TRAIN",e);end
 oldProtocol=shared_rl.teacher_startup_protocol('draft');
 for e=1:16
  if e<=12,file=fullfile(root,oldProtocol.reused_teachers(e).raw_file);
  else,file=fullfile(root,p.prior_directory,sprintf('start3_eval_%02d_mpc_only_raw.mat',e));end
  verifyFile(file,"");z=load(file,'record');assert(z.record.role=="EVALUATION" && z.record.end_reason=="PATH_END");
  fitOld(z.record.transitions,"REGRESSION",e);
 end
 for k=37:144
  s=p.cases(k);
  if ismember(s.policy_stage,["FIXED_MPC","MHE_MPC"])
   reserve(k);path=reference_path_library(s.path_name,s.path_options);
   ctx=struct('tuning_set_id',"SPEED_CURVE_HOLDOUT",'candidate_id',"gentle_tracking",'phase',"NOMINAL_CANDIDATE",'weights',matrix.weights);
   init=struct('ey',s.ey,'ePsi',s.epsi,'s',s.s);wallLimit=min(900,deadline-nowUnix()-180);
   fixed_mpc_scenario_runner('reset');timerGuard=timer('ExecutionMode','singleShot','StartDelay',floor(wallLimit*1000)/1000,'TimerFcn',@stopMpc);
   start(timerGuard);tc=onCleanup(@()deleteTimer(timerGuard));watch=tic;
   if s.policy_stage=="FIXED_MPC"
    rr=fixed_mpc_scenario_runner(path,s.vref,'empty','SENS-IDEAL-SYNC',s.seed,init,struct('rhoCalpha',1.1),s.duration,ctx);
   else
    rr=mhe_mpc_scenario_runner(path,s.vref,'empty','SENS-IDEAL-SYNC',s.seed,init,struct('rhoCalpha',1.1),s.duration,'M4',ctx,'JOINT_PAPER');
   end
   elapsed=toc(watch);clear tc;
   shared_rl.save_run('mat',g,char(s.id+"_raw.mat"),struct('run',rr,'spec',s,'wall_seconds',elapsed));
   report.actual_simulation_seconds=report.actual_simulation_seconds+rr.termination.simulation_final_time_s;
   assert(elapsed<=wallLimit+5 && rr.execution_status=="COMPLETED",'SharedRL:Infrastructure','MPC execution or wall budget failed.');
   mm=pfcs_metrics(rr,struct('controllerTsS',.2));ss=pfcs_performance_series(rr,mm,'METRICS_POLICY');
   row=shared_rl.speed_curve_metrics(mm,ss,rr,s.id,s.policy_stage);row.phase=s.phase;row.scenario_index=s.scenario_index;row.initial_index=s.initial_index;
   rows=append(rows,row);seriesAll{k}=ss;records{k}=rr;
   shared_rl.save_run('mat',g,char(s.id+"_analysis.mat"),struct('metrics',mm,'series',ss,'row',row));
  else
   arm=find(p.arms==s.policy_stage);collectCase(k,policies{arm});
  end
 end
 [comparison,startupComparison,armAccepted]=compare(rows,baselineRows,startupFits,phaseFits,probes,startupBase,refinedBase,oldBase,p);
 report.comparison=comparison;report.startup_comparison=startupComparison;report.arm_accepted=armAccepted;
 report.accepted=armAccepted(3);report.protected_after=protect(report.protected_before);
 report.source_unchanged=checkSources(report.source_manifest);
 verifyFile(fullfile(root,p.source_checkpoint),p.source_sha256);verifyFile(fullfile(root,p.old_pool),p.old_pool_sha256);
 assert(report.attempts==144 && isequal(report.additional_updates,[0,1800,1800]) && report.actual_simulation_seconds<=18000);
 report.passed=true;report.status="FIXED_COMPARISON_COMPLETED";
 writetable(struct2table(comparison),shared_rl.save_run('path',g,'comparison.csv'));
 writetable(struct2table(startupComparison),shared_rl.save_run('path',g,'startup_comparison.csv'));
 shared_rl.save_run('mat',g,'plot_data.mat',struct('series',{seriesAll},'cases',p.cases,'metrics',rows));
 drawComparison(g,seriesAll,p);
catch exception
 report.exception=string(getReport(exception,'extended','hyperlinks','off'));report.status="STOPPED_WITH_EVIDENCE";
 fprintf(2,'%s\n',report.exception);
end
report.finished_unix=nowUnix();report.total_additional_updates=sum(report.additional_updates);
if ~isempty(rows),writetable(struct2table(rows),shared_rl.save_run('path',g,'metrics.csv'));end
if ~isempty(startupFits),writetable(struct2table(startupFits),shared_rl.save_run('path',g,'startup_action_fit.csv'));end
if ~isempty(phaseFits),writetable(struct2table(phaseFits),shared_rl.save_run('path',g,'phase_action_fit.csv'));end
shared_rl.save_run('mat',g,'report.mat',struct('report',report,'probes',{probes},'losses',losses));
shared_rl.save_run('text',g,'report.json',jsonencode(report,'PrettyPrint',true));
diary('off');shared_rl.save_run('seal',g);
fprintf('SPEED_CURVE_RESULT directory=%s passed=%d accepted=%d updates=%d attempts=%d\n',g.directory,report.passed,report.accepted,report.total_additional_updates,report.attempts);
 function guard()
  assert(nowUnix()<deadline-p.save_reserve_seconds,'SharedRL:Budget','Absolute execution window exhausted.');
 end
 function reserve(k)
  guard();s=p.cases(k);assert(report.attempts<144 && report.reserved_simulation_seconds+s.duration<=18000);
  report.attempts=report.attempts+1;report.reserved_simulation_seconds=report.reserved_simulation_seconds+s.duration;
  shared_rl.save_run('mat',g,char(s.id+"_attempt.mat"),struct('case',s,'ledger',report,'start_unix',nowUnix()));
  fprintf('SPEED_CURVE_START attempt=%d/144 id=%s speed=%.2f role=%s\n',report.attempts,s.id,s.vref,s.role);
 end
 function [record,c,row,ss,audit]=collectCase(k,q)
  reserve(k);s=p.cases(k);[c,v,source]=shared_rl.speed_curve_scenario(q,s);v.wallLimit=min(900,deadline-nowUnix()-180);
  shared_rl.save_run('mat',g,char(s.id+"_configuration.mat"),struct('context',c,'scenario',v,'source',source));
  record=shared_rl.speed_curve_collect(c,v,shared_rl.save_run('path',g,char(s.id+".slx")));
  shared_rl.save_run('mat',g,char(s.id+"_raw.mat"),struct('record',record));records{k}=record;contexts{k}=c;
  report.actual_simulation_seconds=report.actual_simulation_seconds+record.logs.truth.t(end);
  audit=shared_rl.speed_curve_audit(record,c);
  [rr,mm,ss,row]=shared_rl.speed_curve_analysis(record,c);
  row.phase=s.phase;row.scenario_index=s.scenario_index;row.initial_index=s.initial_index;
  row.fallback=audit.fallback;row.faults=audit.fault;
  row.operational=row.operational && audit.fallback==0 && audit.fault==0 && audit.boundaries_passed;
  rows=append(rows,row);seriesAll{k}=ss;
  shared_rl.save_run('mat',g,char(s.id+"_analysis.mat"),struct('run',rr,'metrics',mm,'series',ss,'row',row,'audit',audit));
  assert(~record.wall_timeout && record.end_reason~="WALL_LIMIT",'SharedRL:Budget','Per-trajectory wall budget exhausted.');
  if s.phase=="MATRIX"
   z=load(fullfile(root,p.matrix_directory,sprintf('raw_%02d_1.mat',s.scenario_index)),'run');
   assert(max(abs(z.run.logs.truth.values(1,:)-record.logs.truth.values(1,:)))<1e-10 && ...
    max(abs(z.run.logs.sensor.values(1,:)-record.logs.sensor.values(1,:)))<1e-10,'SharedRL:Pairing','Matrix initial conditions differ.');
  elseif s.phase=="HOLDOUT"
   partner=find(string({p.cases.phase})=="HOLDOUT" & [p.cases.scenario_index]==s.scenario_index & string({p.cases.policy_stage})=="FIXED_MPC",1);
   other=records{partner};assert(max(abs(other.logs.truth.values(1,:)-record.logs.truth.values(1,:)))<1e-10 && ...
    max(abs(other.logs.sensor.values(1,:)-record.logs.sensor.values(1,:)))<1e-10,'SharedRL:Pairing','Holdout initial conditions differ.');
  end
  fprintf('SPEED_CURVE_DONE id=%s reason=%s completion=%.4f rmse=%.6f wall=%.2f\n',s.id,record.end_reason,row.completion_percent,row.rmse,record.wall_seconds);
 end
 function fitOld(ts,label,initial)
  for arm=1:3
   [f,detail]=shared_rl.speed_curve_fit('startup',ts,policies{arm},label,initial,p.arms(arm),p.acceptance);
   startupFits=append(startupFits,f);
   shared_rl.save_run('mat',g,char("old_fit_"+lower(label)+"_"+initial+"_"+arm+".mat"),struct('row',f,'detail',detail));
  end
 end
end

function [out,startup,accepted]=compare(rows,base,fits,phaseFits,probes,prior,refined,old,p)
out=struct([]);startup=struct([]);accepted=false(1,3);
for arm=1:3
 for phase=["MATRIX","HOLDOUT"]
  selected=rows(string({rows.arm})==p.arms(arm) & string({rows.phase})==phase);
  for a=selected
   ref=base;if phase=="HOLDOUT",ref=rows;end
   ref=ref(string({ref.phase})==phase & [ref.scenario_index]==a.scenario_index & ismember(string({ref.arm}),["FIXED_MPC","MHE_MPC"]));
   assert(numel(ref)==2);full=p.acceptance.rmse_factor*min([ref.rmse])+p.acceptance.rmse_margin;
   tail=p.acceptance.rmse_factor*min([ref.after15])+p.acceptance.rmse_margin;peak=p.acceptance.peak_factor*min([ref.peak])+p.acceptance.peak_margin;
   variation=p.acceptance.variation_factor*min([ref.tv]);rate=p.acceptance.variation_factor*min([ref.rate_rms]);
   comparable=all([ref.complete]) && a.complete;biasApplicable=a.path=="straight";
   r=struct('phase',phase,'case_index',a.scenario_index,'arm',p.arms(arm),'speed',a.speed,'path',a.path, ...
    'complete',a.complete,'completion_percent',a.completion_percent,'operational',a.operational,'comparable',comparable, ...
    'rmse',a.rmse,'rmse_limit',full,'after15',a.after15,'after15_limit',tail,'peak',a.peak,'peak_limit',peak, ...
    'bias',a.bias,'bias_applicable',biasApplicable,'tv',a.tv,'tv_limit',variation,'rate_rms',a.rate_rms,'rate_limit',rate, ...
    'tracking_pass',comparable && a.rmse<=full && a.after15<=tail && a.peak<=peak, ...
    'bias_pass',~biasApplicable || (comparable && abs(a.bias)<=.01), ...
    'oscillation_pass',comparable && a.tv<=variation && a.rate_rms<=rate,'passed',false);
   r.passed=r.operational && r.tracking_pass && r.bias_pass && r.oscillation_pass;out=append(out,r);
  end
 end
 if arm>=2
  selected=rows(string({rows.arm})==p.arms(arm) & string({rows.phase})=="STARTUP");
  for a=selected
   k=a.initial_index;teacher=prior(prior.initial_index==k & prior.policy_stage=="MPC_ONLY",:);assert(height(teacher)==1);
   firstLimit=1.25*teacher.first10_ey_rmse_m+.01;lateLimit=.04;oldPass=true;refinedPass=true;
   if k<=12,b=refined(refined.initial_index==k & refined.policy_stage=="COVERAGE_REFINED",:);assert(height(b)==1);refinedPass=a.first10<=1.10*b.first10_ey_rmse_m && a.after15<=1.10*b.after15_ey_rmse_m;end
   if k<=8,b=old(old.initial_index==k & old.policy_stage=="BALANCED",:);assert(height(b)==1);oldPass=a.first10<=1.10*b.first10_ey_rmse_m && a.after15<=1.10*b.after15_ey_rmse_m;end
   r=struct('arm',p.arms(arm),'initial_index',k,'complete',a.complete,'operational',a.operational, ...
    'first10',a.first10,'first10_limit',firstLimit,'after15',a.after15,'after15_limit',lateLimit, ...
    'old800_pass',oldPass,'old1400_pass',refinedPass,'passed',a.operational && a.first10<=firstLimit && a.after15<=lateLimit && oldPass && refinedPass);
   startup=append(startup,r);
  end
 end
 f=fits(string({fits.arm})==p.arms(arm));ph=phaseFits(string({phaseFits.arm})==p.arms(arm));
 a=out(string({out.arm})==p.arms(arm));st=struct([]);if ~isempty(startup),st=startup(string({startup.arm})==p.arms(arm));end
 accepted(arm)=numel(f)==28 && all([f.passed]) && all([ph.passed]) && all([probes{arm}.passed]) && numel(a)==20 && all([a.passed]) && numel(st)==16 && all([st.passed]);
end
end
function a=append(a,b)
if isempty(a),a=b;else,a(end+1)=b;end
end
function verifyFile(file,expected)
hash=shared_rl.save_run('hash',file);if strlength(expected)>0,assert(hash==expected,'SharedRL:Source','Source hash changed.');end
[folder,name,ext]=fileparts(file);z=load(fullfile(folder,'run_lifecycle.mat'),'run_lifecycle');m=z.run_lifecycle.manifest;
k=find(string({m.relative_path})==string(name)+string(ext));
assert(z.run_lifecycle.state=="SEALED" && isscalar(k) && string(m(k).sha256)==hash,'SharedRL:Source','File is not sealed and matching.');
end
function p=protect(p)
for k=1:numel(p),p(k).actual=shared_rl.save_run('hash',p(k).path);assert(p(k).actual==string(p(k).expected),'SharedRL:Protected','Protected object changed.');end
end
function s=snapshot(root,g)
files=[dir(fullfile(root,'src','+shared_rl','*.m'));dir(fullfile(root,'src','shared_rl_speed_curve_fusion_sfun.m')); ...
 dir(fullfile(root,'run_shared_rl_speed_curve_repair.m'));dir(fullfile(root,'tests','shared_rl_redesign','sharedRlSpeedCurveRepairTest.m'))];
folder=shared_rl.save_run('path',g,'source_snapshot');mkdir(folder);s=struct([]);
for k=1:numel(files)
 f=fullfile(files(k).folder,files(k).name);r=struct('path',string(f),'sha256',shared_rl.save_run('hash',f));s=append(s,r);
 copyfile(f,shared_rl.save_run('path',g,fullfile('source_snapshot',sprintf('%02d_%s',k,files(k).name))));
end
end
function ok=checkSources(s)
ok=all(arrayfun(@(a)shared_rl.save_run('hash',a.path)==a.sha256,s));assert(ok,'SharedRL:SourceMutation','Source changed during execution.');
end
function value=nowUnix()
value=posixtime(datetime('now','TimeZone','UTC'));
end
function stopMpc(~,~)
models=find_system('SearchDepth',0,'Type','block_diagram');
for k=1:numel(models),if startsWith(string(models{k}),"PFCS_FMPSR_"),try,set_param(models{k},'SimulationCommand','stop');catch,end,end,end
end
function deleteTimer(t)
if isvalid(t),stop(t);delete(t);end
end
function drawComparison(g,curves,p)
labels=["Frozen + exact decode","Coverage BC","Coverage + recovery BC"];
colors=[.4,.4,.4;.1,.4,.8;.9,.25,.1];names=["Straight","Left turn","Right turn","Double Omega"];
for j=1:4
 f=figure('Visible','off','Color','w','Position',[30,30,1400,1050]);clean=onCleanup(@()close(f)); %#ok<NASGU>
 layout=tiledlayout(f,3,3,'TileSpacing','compact');title(layout,names(j)+" | fixed-budget BC comparison",'Color','k');
 for panel=1:3
  for v=1:3
   ax=nexttile(layout);hold(ax,'on');grid(ax,'on');set(ax,'Color','w','XColor','k','YColor','k');
   for arm=1:3
    k=find(string({p.cases.phase})=="MATRIX" & [p.cases.scenario_index]==(j-1)*3+v & string({p.cases.policy_stage})==p.arms(arm));
    s=curves{k};x=s.controller.t_s;
    if panel==1,y=s.controller.ey_truth_m;yl='Lateral error / m';elseif panel==2,y=rad2deg(s.controller.delta_cmd_rad);yl='Command / deg';else,x=s.truth.t_s;y=rad2deg(s.truth.delta_dot_rad_s);yl='Actual rate / (deg/s)';end
    plot(ax,x,y,'Color',colors(arm,:),'DisplayName',labels(arm));
   end
   ylabel(ax,yl);xlabel(ax,'Time / s');speeds=[.8,1.25,2];title(ax,string(speeds(v))+" m/s",'Color','k');
   if panel==1 && v==1,legend(ax,'Location','best','TextColor','k','Color','w');end
  end
 end
 exportgraphics(f,shared_rl.save_run('path',g,sprintf('tracking_%d.png',j)),'Resolution',140,'BackgroundColor','white');
end
end
