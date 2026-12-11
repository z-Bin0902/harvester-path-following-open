function report=run_shared_rl_equilibrium_repair(declaration)
%RUN_SHARED_RL_EQUILIBRIUM_REPAIR One bounded run with a mandatory TRAIN stop gate.
root=getenv('SHARED_RL_RUNTIME_ROOT');assert(isfolder(root));addpath(root,fullfile(root,'src'),fullfile(root,'tests','shared_rl_redesign'));
if nargin==0,report=shared_rl.equilibrium_protocol('draft');return;end
p=shared_rl.equilibrium_protocol('validate',declaration);deadline=str2double(getenv('SHARED_RL_EQUILIBRIUM_DEADLINE_UNIX'));
assert(isfinite(deadline) && deadline>unixNow()+180,'SharedRL:Budget','Fixed absolute deadline required.');
g=shared_rl.save_run('create',fullfile(root,'results','shared_rl_equilibrium_repair'),p);
cleanup=onCleanup(@()shared_rl.save_run('release',g)); %#ok<NASGU>
diary(shared_rl.save_run('path',g,'session.log'));dc=onCleanup(@()diary('off')); %#ok<NASGU>
report=struct('status',"PREPARING",'passed',false,'accepted',false,'directory',string(g.directory),'declaration',p, ...
 'matlab_version',string(version),'start_unix',unixNow(),'deadline_unix',deadline,'additional_updates',[0,0,0,0], ...
 'attempts',0,'reserved_simulation_seconds',0,'actual_simulation_seconds',0,'critic_updates',0,'td_actor_updates',0, ...
 'arbitration_updates',0,'exception',"",'conclusion_allowed',false);
policies=cell(1,4);states=cell(1,2);losses=nan(1200,16,2);idsLog=zeros(1200,64,2);seqLog=zeros(10,8,1200,2);
try
 shared_rl.save_run('mat',g,'declaration.mat',struct('p',p,'deadline',deadline));
 shared_rl.save_run('text',g,'declaration.json',jsonencode(p,'PrettyPrint',true));
 pairs={p.source_checkpoint,p.source_sha256;p.training_pool,p.training_pool_sha256;p.current_checkpoint,p.current_sha256;p.original_checkpoint,p.original_sha256;p.old_pool,p.old_pool_sha256};
 for k=1:size(pairs,1),verifyFile(fullfile(root,pairs{k,1}),pairs{k,2});end
 previous=jsondecode(fileread(fullfile(root,p.retention_directory,'report.json')));
 assert(string(version)==previous.matlab_version,'SharedRL:Environment','Evidence reuse requires identical MATLAB.');
 report.protected_before=protect(previous.protected_after);report.source_manifest=snapshot(root,g);
 z=load(fullfile(root,p.source_checkpoint),'state','policy');base=z.state;policies{4}=z.policy;
 assert(base.warmstart_updates==4500 && base.actor_optimizer_steps==4500 && base.critic_updates==0 && base.actor_updates==0 && ~isempty(base.am));
 anchorPolicy=policies{4};z=load(fullfile(root,p.current_checkpoint),'policy');policies{1}=z.policy;
 z=load(fullfile(root,p.training_pool),'items','recovery_mask');items=z.items;recoveryMask=z.recovery_mask;oldItems=items(1:1800);
 index=shared_rl.equilibrium_sampling('prepare',items,recoveryMask,base.cfg);
 anchor=shared_rl.equilibrium_fit('anchor',oldItems,anchorPolicy,p);
 shared_rl.save_run('mat',g,'anchor_train_evidence.mat',struct('anchor',anchor,'source_sha256',p.source_sha256));
 suite=matlab.unittest.TestSuite.fromClass(?sharedRlEquilibriumRepairTest);tests=run(suite);
 shared_rl.save_run('mat',g,'preflight.mat',struct('tests',tests));report.tests_passed=sum([tests.Passed]);report.tests_total=numel(tests);
 assert(all([tests.Passed]) && ~any([tests.Incomplete]),'SharedRL:Preflight','Preflight failed before training.');
 states(:)={base};streams={RandStream('mt19937ar','Seed',p.sampling_seed),RandStream('mt19937ar','Seed',p.sampling_seed)};
 report.status="FIRST_400_BC";
 trainRange(1,400);
 gates=cell(1,2);
 for arm=1:2
  policies{arm+1}=shared_rl.equilibrium_policy('create',states{arm});gates{arm}=shared_rl.equilibrium_fit('gate',oldItems,policies{arm+1},anchor,p);
  saveState(arm,"gate400");
  fprintf('EQUILIBRIUM_GATE arm=%s fits=%d/12 late=%d/12 zero=%d/%d passed=%d\n',p.arms(arm+1),gates{arm}.fit_passed,gates{arm}.late_passed,gates{arm}.probe_passed,numel(gates{arm}.probes),gates{arm}.passed);
 end
 report.early_gate=gates;report.early_gate_passed=all(cellfun(@(a)a.passed,gates));
 shared_rl.save_run('mat',g,'early_gate.mat',struct('gates',{gates},'policies',{policies},'updates',report.additional_updates));
 if report.early_gate_passed
  config=Simulink.fileGenControl('getConfig');cc=onCleanup(@()Simulink.fileGenControl('setConfig','config',config)); %#ok<NASGU>
  Simulink.fileGenControl('set','CacheFolder',shared_rl.save_run('path',g,'cache'),'CodeGenFolder',shared_rl.save_run('path',g,'codegen'),'createDir',true);
  for k=1:32
   guard();s=p.cases(k);reserve(s);a=find(p.arms==s.policy_stage);
   [c,v]=shared_rl.equilibrium_scenario(policies{a},s);v.wallLimit=min(900,deadline-unixNow()-180);
   shared_rl.save_run('mat',g,char(s.id+"_configuration.mat"),struct('context',c,'scenario',v));
   record=shared_rl.equilibrium_collect(c,v,shared_rl.save_run('path',g,char(s.id+".slx")));
   shared_rl.save_run('mat',g,char(s.id+"_raw.mat"),struct('record',record));
   report.actual_simulation_seconds=report.actual_simulation_seconds+record.logs.truth.t(end);assert(report.actual_simulation_seconds<=p.max_simulation_seconds);
   audit=shared_rl.equilibrium_audit(record,c);
   assert(~record.wall_timeout && ismember(record.end_reason,["PATH_END","TIME_LIMIT"]),'SharedRL:Collection','Recovery collection failed; no retry.');
   actor=find(record.logs.trace.values(:,9)==1);assert(~isempty(actor) && numel(actor)<=100 && all(diff(actor)==1));last=actor(end)-1;
   selected=record.transitions;keep=cellfun(@(t)t.tick>last && t.alpha==0,selected);selected=selected(keep);
   assert(numel(selected)>=25,'SharedRL:Recovery','Insufficient continuous actual teacher recovery.');
   items=[items,selected];recoveryMask=[recoveryMask,true(1,numel(selected))]; %#ok<AGROW>
   shared_rl.save_run('mat',g,char(s.id+"_selection.mat"),struct('audit',audit,'actor_ticks',actor-1,'teacher_samples',numel(selected)));
  end
  index=shared_rl.equilibrium_sampling('prepare',items,recoveryMask,base.cfg);
  shared_rl.save_run('mat',g,'training_pool.mat',struct('items',{items},'index',index,'recovery_mask',recoveryMask,'source_sha256',p.training_pool_sha256));
  trainRange(401,1200);
  for arm=1:2,policies{arm+1}=shared_rl.equilibrium_policy('create',states{arm});saveState(arm,"final");end
 end
 shared_rl.save_run('mat',g,'evaluation_freeze.mat',struct('policies',{policies},'updates',report.additional_updates,'time_unix',unixNow()));
 report.all_policies_frozen_before_evaluation=true;
 [fits,phaseFits,probes]=offlineFits();
 if report.early_gate_passed
  [report,comparison,startup]=shared_rl.equilibrium_evaluation(root,g,p,policies,report,deadline);
  assert(report.evaluation_completed,'SharedRL:Evaluation','Evaluation stopped; inspect attempt ledger.');
  for arm=2:3
   a=comparison(string({comparison.arm})==p.arms(arm));st=startup(string({startup.arm})==p.arms(arm));
   f=fits(string({fits.arm})==p.arms(arm));ph=phaseFits(string({phaseFits.arm})==p.arms(arm));
   report.arm_accepted(arm)=numel(a)==28 && all([a.passed]) && numel(st)==16 && all([st.passed]) && all([f.passed]) && all([ph.passed]) && all([probes{arm}.passed]) && all([probes{arm}.structural_pass]) && report.fit_preservation(arm);
  end
  report.accepted=report.arm_accepted(2);report.status="FIXED_COMPARISON_COMPLETED";
  assert(report.attempts==200 && isequal(report.additional_updates,[0,1200,1200,0]));
 else
  report.status="STOPPED_AT_TRAIN_GATE";report.arm_accepted=[false,false,false,false];
  report.remaining_training_skipped=1600;report.remaining_trajectories_skipped=200;
 end
 report.training_samples=numel(items);report.protected_after=protect(report.protected_before);
 report.source_unchanged=all(arrayfun(@(a)shared_rl.save_run('hash',a.path)==a.sha256,report.source_manifest));assert(report.source_unchanged);
 for arm=1:2,checkFrozen(states{arm},base);end
 report.critic_state_unchanged=true;report.passed=true;
catch ex
 shared_rl.save_run('mat',g,'stopped_state.mat',struct('states',{states},'sample_indices',idsLog,'sequence_indices',seqLog,'additional_updates',report.additional_updates));
 report.exception=string(getReport(ex,'extended','hyperlinks','off'));report.status="STOPPED_WITH_EVIDENCE";fprintf(2,'%s\n',report.exception);
end
report.finished_unix=unixNow();report.total_additional_updates=sum(report.additional_updates);
shared_rl.save_run('mat',g,'report.mat',struct('report',report,'losses',losses));
shared_rl.save_run('text',g,'report.json',jsonencode(report,'PrettyPrint',true));
diary('off');shared_rl.save_run('seal',g);
fprintf('EQUILIBRIUM_RESULT directory=%s status=%s passed=%d accepted=%d updates=%d attempts=%d\n',g.directory,report.status,report.passed,report.accepted,report.total_additional_updates,report.attempts);
 function guard(),assert(unixNow()<deadline-180,'SharedRL:Budget','Absolute window exhausted.');end
 function reserve(s)
  guard();assert(report.attempts<200 && report.reserved_simulation_seconds+s.duration<=22000);
  report.attempts=report.attempts+1;report.reserved_simulation_seconds=report.reserved_simulation_seconds+s.duration;
  shared_rl.save_run('mat',g,char(s.id+"_attempt.mat"),struct('spec',s,'attempt',report.attempts,'start_unix',unixNow()));
  fprintf('EQUILIBRIUM_START attempt=%d/200 id=%s\n',report.attempts,s.id);
 end
 function trainRange(first,last)
  for arm=1:2
   for step=first:last
    guard();[ids,seq]=shared_rl.equilibrium_sampling('sample',index,streams{arm},step,p);
    aux=shared_rl.equilibrium_aux(items,ids,seq,index,anchor,base.cfg);
    [states{arm},losses(step,:,arm)]=shared_rl.equilibrium_update(states{arm},items(ids),aux,p,p.arms(arm+1));
    idsLog(step,:,arm)=ids;seqLog(:,:,step,arm)=seq;report.additional_updates(arm+1)=step;
    if mod(step,100)==0,fprintf('EQUILIBRIUM_BC arm=%s additional=%d loss=%.8g remaining=%.1fs\n',p.arms(arm+1),step,losses(step,1,arm),deadline-unixNow());end
   end
   checkFrozen(states{arm},base);
  end
  assert(isequal(idsLog(first:last,:,1),idsLog(first:last,:,2)) && isequal(seqLog(:,:,first:last,1),seqLog(:,:,first:last,2)));
 end
 function saveState(arm,stage)
  state=states{arm};policy=policies{arm+1};n=report.additional_updates(arm+1);
  shared_rl.save_run('mat',g,char(lower(p.arms(arm+1))+"_"+stage+"_state.mat"),struct('state',state,'policy',policy, ...
   'sample_indices',idsLog(1:n,:,arm),'sequence_indices',seqLog(:,:,1:n,arm),'loss',losses(1:n,:,arm), ...
   'sampling_rng',streams{arm}.State,'source_sha256',p.source_sha256));
 end
 function [fits,phaseFits,probes]=offlineFits()
  fits=struct([]);phaseFits=struct([]);probes=cell(1,4);oldProtocol=shared_rl.teacher_startup_protocol('draft');
  for arm=1:4
   probes{arm}=shared_rl.equilibrium_fit('probes',policies{arm},p.eval_probe_speeds,p.probe_remaining);
   for e=1:28
    label="TRAIN";n=e;
    if e<=12,ts=oldItems(cellfun(@(t)t.episode_id==anchor.episodes(e),oldItems));
    else
     n=e-12;label="REGRESSION";
     if n<=12,file=fullfile(root,oldProtocol.reused_teachers(n).raw_file);else,file=fullfile(root,p.prior_directory,sprintf('start3_eval_%02d_mpc_only_raw.mat',n));end
     verifyFile(file,"");z=load(file,'record');assert(z.record.role=="EVALUATION");ts=z.record.transitions;
    end
    [f,detail]=shared_rl.equilibrium_action_fit('startup',ts,policies{arm},label,n,p.arms(arm),p.acceptance);fits=append(fits,f);
    shared_rl.save_run('mat',g,sprintf('fit_%d_%02d.mat',arm,e),struct('row',f,'detail',detail));
   end
   for kind=1:2
    selection=(1:numel(items)>1800) & ~recoveryMask;label="NEW_TEACHER";
    if kind==2,selection=recoveryMask;label="RECOVERY";end
    ph=shared_rl.equilibrium_fit('phase',items(selection),policies{arm},label,p.arms(arm),p);phaseFits=[phaseFits,ph]; %#ok<AGROW>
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
files=[dir(fullfile(root,'src','+shared_rl','*.m'));dir(fullfile(root,'src','shared_rl_equilibrium_*_sfun.m')); ...
 dir(fullfile(root,'run_shared_rl_equilibrium_repair.m'));dir(fullfile(root,'tests','shared_rl_redesign','sharedRlEquilibriumRepairTest.m'))];
mkdir(shared_rl.save_run('path',g,'source_snapshot'));s=struct([]);
for k=1:numel(files)
 f=fullfile(files(k).folder,files(k).name);s=append(s,struct('path',string(f),'sha256',shared_rl.save_run('hash',f)));
 copyfile(f,shared_rl.save_run('path',g,fullfile('source_snapshot',sprintf('%02d_%s',k,files(k).name))));
end
end
function a=append(a,b),if isempty(a),a=b;else,a(end+1)=b;end,end
function t=unixNow(),t=posixtime(datetime('now','TimeZone','UTC'));end

function ok=fitPreservation(fits,p)
ok=true(1,4);fields={'first_passed','first_three_passed','early_passed','late_passed'};
for arm=2:3
 candidate=fits(string({fits.arm})==p.arms(arm));
 for b=[1,4]
  base=fits(string({fits.arm})==p.arms(b));assert(numel(base)==28 && numel(candidate)==28);
  for k=1:numel(fields),f=fields{k};ok(arm)=ok(arm) && all(~[base.(f)] | [candidate.(f)]);end
 end
end
end
