function report=run_shared_rl_speed_branch_repair(declaration)
%RUN_SHARED_RL_SPEED_BRANCH_REPAIR One bounded run with a mandatory TRAIN stop gate.
root=getenv('SHARED_RL_RUNTIME_ROOT');assert(isfolder(root));addpath(root,fullfile(root,'src'),fullfile(root,'tests','shared_rl_redesign'));
if nargin==0,report=shared_rl.speed_branch_protocol('draft');return;end
p=shared_rl.speed_branch_protocol('validate',declaration);deadline=str2double(getenv('SHARED_RL_SPEED_BRANCH_DEADLINE_UNIX'));
assert(isfinite(deadline) && deadline>unixNow()+180,'SharedRL:Budget','Fixed absolute deadline required.');
g=shared_rl.save_run('create',fullfile(root,'results','shared_rl_speed_branch_repair'),p);
cleanup=onCleanup(@()shared_rl.save_run('release',g)); %#ok<NASGU>
diary(shared_rl.save_run('path',g,'session.log'));dc=onCleanup(@()diary('off')); %#ok<NASGU>
report=struct('status',"PREPARING",'passed',false,'accepted',false,'directory',string(g.directory),'declaration',p, ...
 'matlab_version',string(version),'start_unix',unixNow(),'deadline_unix',deadline,'additional_updates',[0,0,0,0,0], ...
 'attempts',0,'reserved_simulation_seconds',0,'actual_simulation_seconds',0,'critic_updates',0,'td_actor_updates',0, ...
 'arbitration_updates',0,'exception',"",'conclusion_allowed',false);
policies=cell(1,5);states=cell(1,2);losses=nan(1200,8,2);idsLog=zeros(1200,128,2);hardLog=false(1200,128,2);items={};recoveryMask=[];
try
 shared_rl.save_run('mat',g,'declaration.mat',struct('p',p,'deadline',deadline));
 shared_rl.save_run('text',g,'declaration.json',jsonencode(p,'PrettyPrint',true));
 pairs={p.source_checkpoint,p.source_sha256;p.training_pool,p.training_pool_sha256;p.current_checkpoint,p.current_sha256;p.original_checkpoint,p.original_sha256;p.old_pool,p.old_pool_sha256;p.latest_checkpoint,p.latest_sha256};
 for k=1:size(pairs,1),verifyFile(fullfile(root,pairs{k,1}),pairs{k,2});end
 previous=jsondecode(fileread(fullfile(root,p.latest_directory,'report.json')));
 assert(string(version)==previous.matlab_version,'SharedRL:Environment','Evidence reuse requires identical MATLAB.');
 report.protected_before=protect(previous.protected_after);report.source_manifest=snapshot(root,g);
 z=load(fullfile(root,p.source_checkpoint),'state','policy');base=z.state;policies{4}=z.policy;
 assert(base.warmstart_updates==4500 && base.actor_optimizer_steps==4500 && base.critic_updates==0 && base.actor_updates==0 && ~isempty(base.am));
 z=load(fullfile(root,p.current_checkpoint),'policy');policies{1}=z.policy;
 z=load(fullfile(root,p.latest_checkpoint),'policy');policies{5}=z.policy;
 z=load(fullfile(root,p.training_pool),'items','recovery_mask');items=z.items;recoveryMask=z.recovery_mask;oldItems=items(1:1800);
 suite=matlab.unittest.TestSuite.fromClass(?sharedRlSpeedBranchRepairTest);tests=run(suite);
 shared_rl.save_run('mat',g,'preflight.mat',struct('tests',tests));report.tests_passed=sum([tests.Passed]);report.tests_total=numel(tests);
 assert(all([tests.Passed]) && ~any([tests.Incomplete]),'SharedRL:Preflight','Preflight failed before training.');
 states(:)={base};states{2}.actor.speed_residual=dlarray(zeros(3,128,'single'));
 states{2}.am.speed_residual=dlarray(zeros(3,128,'single'));states{2}.av.speed_residual=dlarray(zeros(3,128,'single'));states{2}.target_actor=states{2}.actor;
 rankingPolicy=shared_rl.speed_branch_policy('create',states{1});
 streams={RandStream('mt19937ar','Seed',p.sampling_seed),RandStream('mt19937ar','Seed',p.sampling_seed)};
 config=Simulink.fileGenControl('getConfig');cc=onCleanup(@()Simulink.fileGenControl('setConfig','config',config)); %#ok<NASGU>
 Simulink.fileGenControl('set','CacheFolder',shared_rl.save_run('path',g,'cache'),'CodeGenFolder',shared_rl.save_run('path',g,'codegen'),'createDir',true);
 report.status="COLLECTING_16_SHARED_TRAIN_RECOVERIES";
 for k=1:16
  guard();spec=p.cases(k);reserve(spec);assert(spec.policy_stage==p.arms(5));
  [c,v]=shared_rl.speed_branch_scenario(policies{5},spec);v.wallLimit=min(900,deadline-unixNow()-180);
  shared_rl.save_run('mat',g,char(spec.id+"_configuration.mat"),struct('context',c,'scenario',v));
  record=shared_rl.speed_branch_collect(c,v,shared_rl.save_run('path',g,char(spec.id+".slx")));
  shared_rl.save_run('mat',g,char(spec.id+"_raw.mat"),struct('record',record));
  report.actual_simulation_seconds=report.actual_simulation_seconds+record.logs.truth.t(end);assert(report.actual_simulation_seconds<=p.max_simulation_seconds);
  audit=shared_rl.speed_branch_audit(record,c);
  assert(~record.wall_timeout && ismember(record.end_reason,["PATH_END","TIME_LIMIT"]),'SharedRL:Collection','Recovery collection failed; no retry.');
  actor=find(record.logs.trace.values(:,9)==1);assert(~isempty(actor) && numel(actor)<=100 && all(diff(actor)==1));last=actor(end)-1;
  selected=record.transitions;keep=cellfun(@(t)t.tick>last && t.alpha==0,selected);selected=selected(keep);
  assert(numel(selected)>=25,'SharedRL:Recovery','Insufficient continuous actual teacher recovery.');
  assert(all(cellfun(@(t)t.role=="TRAIN" && t.alpha==0 && t.mode=="FUSION",selected)));
  items=[items,selected];recoveryMask=[recoveryMask,true(1,numel(selected))]; %#ok<AGROW>
  shared_rl.save_run('mat',g,char(spec.id+"_selection.mat"),struct('audit',audit,'actor_ticks',actor-1,'teacher_samples',numel(selected)));
  fprintf('SPEED_BRANCH_RECOVERY id=%s actor_ticks=%d teacher_samples=%d end=%s\n',spec.id,numel(actor),numel(selected),record.end_reason);
 end
 index=shared_rl.speed_branch_sampling('prepare',items,recoveryMask,rankingPolicy);
 reference=shared_rl.speed_branch_targets(items,recoveryMask,policies{4},policies{5},p);
 coverage=shared_rl.speed_branch_sampling_audit(index,p,16);
 shared_rl.save_run('mat',g,'training_pool.mat',struct('items',{items},'index',index,'recovery_mask',recoveryMask,'reference',reference,'ranking_policy',rankingPolicy,'coverage',coverage,'source_sha256',p.training_pool_sha256));
 report.status="FIRST_400_BC";trainRange(1,400);gates=cell(1,2);
 for arm=1:2
  policies{arm+1}=shared_rl.speed_branch_policy('create',states{arm});
  gates{arm}=shared_rl.speed_branch_fit('gate',items,recoveryMask,policies{arm+1},reference,p);saveState(arm,"gate400");
  fprintf('SPEED_BRANCH_GATE arm=%s fits=%d/12 late=%d/12 protected=%d/%d zero=%d/%d high_ratio=%.6f high_pass=%d passed=%d\n',p.arms(arm+1),gates{arm}.fit_passed,gates{arm}.late_passed,gates{arm}.protected_phase_passed,gates{arm}.protected_phase_total,gates{arm}.probe_passed,numel(gates{arm}.probes),gates{arm}.high_mse_ratio,gates{arm}.high_passed,gates{arm}.passed);
 end
 report.early_gate=gates;report.early_gate_passed=all(cellfun(@(a)a.passed,gates));
 shared_rl.save_run('mat',g,'early_gate.mat',struct('gates',{gates},'policies',{policies},'updates',report.additional_updates));
 if report.early_gate_passed
  trainRange(401,1200);
  for arm=1:2,policies{arm+1}=shared_rl.speed_branch_policy('create',states{arm});saveState(arm,"final");end
 end
 shared_rl.save_run('mat',g,'evaluation_freeze.mat',struct('policies',{policies},'updates',report.additional_updates,'time_unix',unixNow()));
 report.all_policies_frozen_before_evaluation=true;
 [fits,phaseFits,probes]=offlineFits();
 if report.early_gate_passed
  [report,comparison,startup]=shared_rl.speed_branch_evaluation(root,g,p,policies,report,deadline);
  assert(report.evaluation_completed,'SharedRL:Evaluation','Evaluation stopped; inspect attempt ledger.');
  report.arm_accepted=false(1,5);
  for arm=2:3
   a=comparison(string({comparison.arm})==p.arms(arm));st=startup(string({startup.arm})==p.arms(arm));
   f=fits(string({fits.arm})==p.arms(arm));ph=phaseFits(string({phaseFits.arm})==p.arms(arm));
   report.arm_accepted(arm)=numel(a)==28 && all([a.passed]) && numel(st)==16 && all([st.passed]) && all([f.passed]) && all([ph.passed]) && all([probes{arm}.passed]) && all([probes{arm}.structural_pass]) && report.fit_preservation(arm);
  end
  report.accepted=report.arm_accepted(3);report.status="FIXED_COMPARISON_COMPLETED";
  assert(report.attempts==212 && isequal(report.additional_updates,[0,1200,1200,0,0]));
 else
  report.status="STOPPED_AT_TRAIN_GATE";report.arm_accepted=[false,false,false,false,false];
  report.remaining_training_skipped=1600;report.remaining_trajectories_skipped=196;
 end
 report.training_samples=numel(items);report.protected_after=protect(report.protected_before);
 report.source_unchanged=all(arrayfun(@(a)shared_rl.save_run('hash',a.path)==a.sha256,report.source_manifest));assert(report.source_unchanged);
 for arm=1:2,checkFrozen(states{arm},base);end
 report.critic_state_unchanged=true;report.passed=true;
catch ex
 shared_rl.save_run('mat',g,'stopped_state.mat',struct('states',{states},'sample_indices',idsLog,'hard_flags',hardLog,'items',{items},'recovery_mask',recoveryMask,'additional_updates',report.additional_updates));
 report.exception=string(getReport(ex,'extended','hyperlinks','off'));report.status="STOPPED_WITH_EVIDENCE";fprintf(2,'%s\n',report.exception);
end
report.finished_unix=unixNow();report.total_additional_updates=sum(report.additional_updates);
shared_rl.save_run('mat',g,'report.mat',struct('report',report,'losses',losses));
shared_rl.save_run('text',g,'report.json',jsonencode(report,'PrettyPrint',true));
diary('off');shared_rl.save_run('seal',g);
fprintf('SPEED_BRANCH_RESULT directory=%s status=%s passed=%d accepted=%d updates=%d attempts=%d\n',g.directory,report.status,report.passed,report.accepted,report.total_additional_updates,report.attempts);
 function guard(),assert(unixNow()<deadline-180,'SharedRL:Budget','Absolute window exhausted.');end
 function reserve(s)
  guard();assert(report.attempts<212 && report.reserved_simulation_seconds+s.duration<=23000);
  report.attempts=report.attempts+1;report.reserved_simulation_seconds=report.reserved_simulation_seconds+s.duration;
  shared_rl.save_run('mat',g,char(s.id+"_attempt.mat"),struct('spec',s,'attempt',report.attempts,'start_unix',unixNow()));
  fprintf('SPEED_BRANCH_START attempt=%d/212 id=%s\n',report.attempts,s.id);
 end
 function trainRange(first,last)
  for arm=1:2
   for step=first:last
    guard();[ids,hard]=shared_rl.speed_branch_sampling('sample',index,streams{arm},step,p);
    [states{arm},losses(step,:,arm)]=shared_rl.speed_branch_update(states{arm},items(ids),ids,index,reference,p);
    idsLog(step,:,arm)=ids;hardLog(step,:,arm)=hard;report.additional_updates(arm+1)=step;
    if mod(step,100)==0,fprintf('SPEED_BRANCH_BC arm=%s additional=%d loss=%.8g remaining=%.1fs\n',p.arms(arm+1),step,losses(step,1,arm),deadline-unixNow());end
   end
   checkFrozen(states{arm},base);
  end
  assert(isequal(idsLog(first:last,:,1),idsLog(first:last,:,2)) && isequal(hardLog(first:last,:,1),hardLog(first:last,:,2)));
 end
 function saveState(arm,stage)
  state=states{arm};policy=policies{arm+1};n=report.additional_updates(arm+1);
  shared_rl.save_run('mat',g,char(lower(p.arms(arm+1))+"_"+stage+"_state.mat"),struct('state',state,'policy',policy, ...
   'sample_indices',idsLog(1:n,:,arm),'hard_flags',hardLog(1:n,:,arm),'loss',losses(1:n,:,arm), ...
   'sampling_rng',streams{arm}.State,'source_sha256',p.source_sha256));
 end
 function [fits,phaseFits,probes]=offlineFits()
  fits=struct([]);phaseFits=struct([]);probes=cell(1,5);oldProtocol=shared_rl.teacher_startup_protocol('draft');
  for arm=1:5
   probes{arm}=shared_rl.speed_branch_fit('probes',policies{arm},p.eval_probe_speeds,p.probe_remaining);
   for e=1:28
    label="TRAIN";n=e;
    if e<=12,ts=oldItems(cellfun(@(t)t.episode_id==reference.episodes(e),oldItems));
    else
     n=e-12;label="REGRESSION";
     if n<=12,file=fullfile(root,oldProtocol.reused_teachers(n).raw_file);else,file=fullfile(root,p.prior_directory,sprintf('start3_eval_%02d_mpc_only_raw.mat',n));end
     verifyFile(file,"");z=load(file,'record');assert(z.record.role=="EVALUATION");ts=z.record.transitions;
    end
    [f,detail]=shared_rl.speed_branch_action_fit('startup',ts,policies{arm},label,n,p.arms(arm),p.acceptance);fits=append(fits,f);
    shared_rl.save_run('mat',g,sprintf('fit_%d_%02d.mat',arm,e),struct('row',f,'detail',detail));
   end
   for kind=1:2
    selection=(1:numel(items)>1800) & ~recoveryMask;label="NEW_TEACHER";
    if kind==2,selection=recoveryMask;label="RECOVERY";end
    ph=shared_rl.speed_branch_fit('phase',items(selection),policies{arm},label,p.arms(arm),p);phaseFits=[phaseFits,ph]; %#ok<AGROW>
   end
  end
  writetable(struct2table(fits),shared_rl.save_run('path',g,'startup_action_fit.csv'));
  writetable(struct2table(phaseFits),shared_rl.save_run('path',g,'phase_action_fit.csv'));
  shared_rl.save_run('mat',g,'static_probes.mat',struct('probes',{probes}));
  report.old_fit_passed=arrayfun(@(a)sum([fits(string({fits.arm})==a).passed]),p.arms);
  report.fit_preservation=fitPreservation(fits,p);
  report.static_passed=cellfun(@(a)sum([a.passed]),probes);report.static_total=numel(probes{1});
 end
end
function checkFrozen(s,base)
f={'q1','q2','target_q1','target_q2','q1m','q1v','q2m','q2v','critic_updates','critic_preheat_updates','actor_updates','cfg','rng'};
for k=1:numel(f),assert(isequaln(s.(f{k}),base.(f{k})),'SharedRL:CriticMutation','Frozen state changed.');end
end
function verifyFile(file,expected)
h=shared_rl.save_run('hash',file);if strlength(expected)>0,assert(h==expected,'SharedRL:Source','Source hash changed.');end
[folder,name,ext]=fileparts(file);z=load(fullfile(folder,'run_lifecycle.mat'),'run_lifecycle');m=z.run_lifecycle.manifest;
k=find(string({m.relative_path})==string(name)+string(ext));assert(z.run_lifecycle.state=="SEALED" && isscalar(k) && string(m(k).sha256)==h);
end
function p=protect(p)
for k=1:numel(p),p(k).actual=shared_rl.save_run('hash',p(k).path);assert(p(k).actual==string(p(k).expected));end
end
function s=snapshot(root,g)
files=[dir(fullfile(root,'src','+shared_rl','*.m'));dir(fullfile(root,'src','shared_rl_speed_branch_*_sfun.m')); ...
 dir(fullfile(root,'run_shared_rl_speed_branch_repair.m'));dir(fullfile(root,'tests','shared_rl_redesign','sharedRlSpeedBranchRepairTest.m'))];
mkdir(shared_rl.save_run('path',g,'source_snapshot'));s=struct([]);
for k=1:numel(files)
 f=fullfile(files(k).folder,files(k).name);s=append(s,struct('path',string(f),'sha256',shared_rl.save_run('hash',f)));
 copyfile(f,shared_rl.save_run('path',g,fullfile('source_snapshot',sprintf('%02d_%s',k,files(k).name))));
end
end
function a=append(a,b),if isempty(a),a=b;else,a(end+1)=b;end,end
function t=unixNow(),t=posixtime(datetime('now','TimeZone','UTC'));end

function ok=fitPreservation(fits,p)
ok=true(1,5);fields={'first_passed','first_three_passed','early_passed','late_passed'};
for arm=2:3
 candidate=fits(string({fits.arm})==p.arms(arm));
 for b=[1,4,5]
  base=fits(string({fits.arm})==p.arms(b));assert(numel(base)==28 && numel(candidate)==28);
  for k=1:numel(fields),f=fields{k};ok(arm)=ok(arm) && all(~[base.(f)] | [candidate.(f)]);end
 end
end
end
