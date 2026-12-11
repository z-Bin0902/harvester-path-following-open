function runEquilibriumIndependentAudit(sourceDirectory)
% Read-only independent checks; never calls an optimizer or a simulation.
root=getenv('SHARED_RL_RUNTIME_ROOT');addpath(root,fullfile(root,'src'));
source=fullfile(root,sourceDirectory);r=jsondecode(fileread(fullfile(source,'report.json')));
z=load(fullfile(source,'declaration.mat'),'p');p=z.p;
g=shared_rl.save_run('create',fullfile(root,'results/shared_rl_equilibrium_repair'), ...
 struct('purpose',"INDEPENDENT_READ_ONLY_AUDIT",'source',string(source),'conclusion_allowed',false));
clean=onCleanup(@()shared_rl.save_run('release',g)); %#ok<NASGU>
a=struct('source',string(source),'passed',false,'conclusion_allowed',false);
try
 z=load(fullfile(source,'run_lifecycle.mat'),'run_lifecycle');life=z.run_lifecycle;assert(life.state=="SEALED");
 for k=1:numel(life.manifest),assert(shared_rl.save_run('hash',fullfile(source,life.manifest(k).relative_path))==string(life.manifest(k).sha256));end
 a.manifest_files=numel(life.manifest);a.source_sealed=true;
 assert(r.passed && r.attempts<=200 && r.reserved_simulation_seconds<=22000 && r.actual_simulation_seconds<=22000);
 assert(numel(p.cases)==200 && sum([p.cases.duration])<=22000 && p.acceptance_arm=="EQUILIBRIUM");
 if r.early_gate_passed
  assert(isequal(r.additional_updates(:).',[0,1200,1200,0]) && r.attempts==200 && r.evaluation_completed);stage="final";n=1200;
 else
  assert(~r.accepted && r.status=="STOPPED_AT_TRAIN_GATE" && r.attempts==0 && isequal(r.additional_updates(:).',[0,400,400,0]));
  assert(isempty(dir(fullfile(source,'*_attempt.mat'))) && isempty(dir(fullfile(source,'*_final_state.mat'))));stage="gate400";n=400;
 end
 base=load(fullfile(root,p.source_checkpoint),'state','policy');current=load(fullfile(root,p.current_checkpoint),'policy');
 pool=load(fullfile(root,p.training_pool),'items','recovery_mask');
 initialPool=pool;if n>400,pool=load(fullfile(source,'training_pool.mat'),'items','recovery_mask');end
 ix0=shared_rl.equilibrium_sampling('prepare',initialPool.items,initialPool.recovery_mask,base.state.cfg);ix=ix0;
 if n>400,ix=shared_rl.equilibrium_sampling('prepare',pool.items,pool.recovery_mask,base.state.cfg);end
 q={current.policy,[],[],base.policy};states=cell(1,2);
 frozen={'q1','q2','target_q1','target_q2','q1m','q1v','q2m','q2v','critic_updates','critic_preheat_updates','actor_updates','cfg','rng'};
 for arm=1:2
  s=load(fullfile(source,lower(p.arms(arm+1))+"_"+stage+"_state.mat"));states{arm}=s;q{arm+1}=s.policy;
  shared_rl.equilibrium_policy('validate',s.policy,'EVALUATION');assert(s.state.warmstart_updates==4500+n && s.state.actor_optimizer_steps==4500+n);
  for k=1:numel(frozen),assert(isequaln(s.state.(frozen{k}),base.state.(frozen{k})));end
  assert(~isequaln(s.state.actor,base.state.actor) && ~isequaln(s.state.am,base.state.am));
  assert(isequal(size(s.sample_indices),[n,64]) && isequal(size(s.sequence_indices),[10,8,n]));
  stream=RandStream('mt19937ar','Seed',p.sampling_seed);firstCounts=zeros(1,36);
  for step=1:n
   index=ix0;if step>400,index=ix;end
   [expected,sequence]=shared_rl.equilibrium_sampling('sample',index,stream,step,p);
   ids=s.sample_indices(step,:);assert(isequal(ids,expected) && isequal(s.sequence_indices(:,:,step),sequence));
   ticks=index.tick(ids);old=ids<=1800;rec=pool.recovery_mask(ids);fresh=~old & ~rec;
   assert(isequal([sum(old & ticks<=2),sum(old & ticks>=3 & ticks<=9),sum(old & ticks>=10 & ticks<60),sum(old & ticks>=60),sum(fresh),sum(rec)],[12,8,4,8,16,16]));
   for j=1:36,firstCounts(j)=firstCounts(j)+sum(ids==ix0.first_cycle(j));end
   assert(sum(index.speed(ids(rec))==2)>=8 && sum(index.speed(ids(fresh))==2)==8);
   if step<=400,assert(sum(index.speed(ids(rec))==.8)==4 && sum(index.speed(ids(rec))==1.25)==4);end
   for k=1:8
    ts=pool.items(sequence(:,k));assert(numel(unique(cellfun(@(x)x.episode_id,ts)))==1);
    assert(all(diff(cellfun(@(x)x.tick,ts))==1) && all(cellfun(@(x)x.role=="TRAIN" && x.alpha==0 && x.mode=="FUSION",ts)));
    assert(~any(cellfun(@(x)x.terminated || x.truncated,ts(1:9))));
    assert(max(abs(cellfun(@(x)x.applied_command,ts(1:9))-cellfun(@(x)double(x.obs.previous),ts(2:10))))<1e-6);
   end
   assert(all(index.tick(sequence(1,1:2))==0) && all(index.tick(sequence(1,3:4))>=60) && all(index.speed(sequence(1,[5,7]))==2));
  end
  assert(max(firstCounts)-min(firstCounts)<=1);a.first_three_sample_counts(arm,:)=firstCounts;
  assert(isequal(s.sampling_rng,stream.State));
 end
 a.critic_unchanged=true;a.quotas_and_sequences_passed=true;
 a.same_batches=isequal(states{1}.sample_indices,states{2}.sample_indices) && isequal(states{1}.sequence_indices,states{2}.sequence_indices);assert(a.same_batches);
 L=states{2}.loss;assert(all(isfinite(L),'all') && max(abs(L(:,4)-.5*L(:,5)-.25*L(:,6)-.25*L(:,7)))<1e-6);
 conflict=any(L(:,13:15)<0,2);assert(isequal(L(:,12)>0,conflict) && all(L(conflict,11)==0));
 assert(all(L(:,16)<=.25*L(:,9)+1e-8) && max(abs(L(:,16)-L(:,11).*L(:,10)))<1e-8);
 cap=min(1,.25*L(:,9)./max(L(:,10),eps));cap(conflict)=0;
 % The diagnostic vector was concatenated with single dlarray loss terms.
 % Ratios recomputed from those rounded norms need the single rounding bound.
 a.cap_reconstruction_max_difference=max(abs(cap-L(:,11)));
 a.cap_reconstruction_rounding_bound=4*double(eps('single'));
 fprintf('CAP_RECONSTRUCTION difference=%.12g bound=%.12g\n',a.cap_reconstruction_max_difference,a.cap_reconstruction_rounding_bound);
 assert(a.cap_reconstruction_max_difference<=a.cap_reconstruction_rounding_bound);
 a.dynamic_disabled_batches=sum(conflict);a.dynamic_enabled_batches=sum(~conflict);a.dynamic_capped_enabled_batches=sum(~conflict & cap<1);
 a.dynamic_disabled_fraction=mean(conflict);a.dynamic_max_relative_gradient=max(L(:,16)./max(L(:,9),eps));
 a.dynamic_conflict_counts=sum(L(:,13:15)<0,1);a.updates=r.additional_updates;a.trajectories=r.attempts;
 fits=readtable(fullfile(source,'startup_action_fit.csv'),'TextType','string');a.fit_rows_checked=0;
 for arm=1:4
  for e=1:28
   z=load(fullfile(source,sprintf('fit_%d_%02d.mat',arm,e)),'detail');d=z.detail;err=d.actor_delta_deg-d.teacher_delta_deg;tick=d.tick;
   first=abs(err(tick==0));three=max(abs(err(tick<=2)));early=sqrt(mean(err(tick<10).^2));late=sqrt(mean(err(tick>=60).^2));
   label="TRAIN";j=e;if e>12,label="REGRESSION";j=e-12;end
   row=fits(fits.arm==p.arms(arm) & fits.source==label & fits.initial_index==j,:);assert(height(row)==1);
   assert(max(abs([first-row.first_error_deg,three-row.first_three_max_error_deg,early-row.early_rmse_deg,late-row.late_rmse_deg]))<1e-10);
   flags=[d.actor_delta_deg(tick==0)*d.teacher_delta_deg(tick==0)>0 && first<=.32,three<=.32,early<=.20,late<=.04];
   assert(isequal(flags,[logical(row.first_passed),logical(row.first_three_passed),logical(row.early_passed),logical(row.late_passed)]) && all(flags)==row.passed);
   a.fit_rows_checked=a.fit_rows_checked+1;
  end
 end
 saved=load(fullfile(source,'static_probes.mat'),'probes');probeRows=struct([]);a.single_vs_batch_max_deg=0;
 for arm=1:4
  o=shared_rl.equilibrium_sampling('probes',p.eval_probe_speeds,p.probe_remaining);cmd=independentCommand(q{arm},o);
  value=rad2deg(cmd);stored=saved.probes{arm};assert(max(abs(value-[stored.step_deg]))<1e-4);
  assert(isequal(abs(value)<=.02,[stored.passed]));
  if ismember(arm,[2,3]),assert(all(abs(value)<=1e-6));end
  for k=1:numel(stored)
   row=stored(k);row.arm=p.arms(arm);probeRows=append(probeRows,row);
   if row.remaining==0
    singleObs=struct('history',o.history(:,:,k),'mask',o.mask(:,k),'preview',o.preview(:,k),'previous',o.previous(k));
    scalar=rad2deg(independentCommand(q{arm},singleObs));a.single_vs_batch_max_deg=max(a.single_vs_batch_max_deg,abs(scalar-value(k)));
    assert((abs(scalar)<=.02)==row.passed);
   end
  end
 end
 assert(a.single_vs_batch_max_deg<1e-4);a.probe_rows_checked=numel(probeRows);
 writetable(struct2table(probeRows),shared_rl.save_run('path',g,'static_probes.csv'));
 gateFile=load(fullfile(source,'early_gate.mat'),'gates');gates=gateFile.gates;
 episodes=cellfun(@(t)t.episode_id,initialPool.items(1:1800));ep=unique(episodes,'stable');
 for arm=1:2
  for e=1:12
   ts=initialPool.items(episodes==ep(e));obs=shared_rl.equilibrium_sampling('observations',ts);
   cmd=independentCommand(base.policy,obs);target=cellfun(@(t)t.applied_command,ts);late=cellfun(@(t)t.tick>=60,ts);
   value=sqrt(mean(rad2deg(cmd(late)-target(late)).^2));limit=min(.04,1.10*value);
   assert(abs(gates{arm}.late_rows(e).limit_deg-limit)<1e-6);
   assert(gates{arm}.late_rows(e).passed==(gates{arm}.late_rows(e).late_rmse_deg<=limit));
  end
  assert(gates{arm}.passed==(all([gates{arm}.fits.passed]) && all([gates{arm}.late_rows.passed]) && all([gates{arm}.probes.passed]) && all([gates{arm}.probes.structural_pass])));
 end
 assert(r.early_gate_passed==all(cellfun(@(x)x.passed,gates)));
 phase=readtable(fullfile(source,'phase_action_fit.csv'),'TextType','string');
 assert(all(phase.passed==(phase.rmse_deg<=.20 & (phase.active_samples==0 | phase.sign_accuracy>=.95))));
 a.phase_rows_checked=height(phase);a.zero_active_direction_rows=sum(phase.active_samples==0);
 for k=1:numel(r.source_manifest),assert(shared_rl.save_run('hash',r.source_manifest(k).path)==string(r.source_manifest(k).sha256));end
 for k=1:numel(r.protected_after),assert(shared_rl.save_run('hash',r.protected_after(k).path)==string(r.protected_after(k).expected));end
 a.source_files_unchanged=numel(r.source_manifest);a.protected_unchanged=numel(r.protected_after);
 for folder=[p.previous_directory,p.retention_directory]
  prev=jsondecode(fileread(fullfile(root,folder,'report.json')));
  for k=1:numel(prev.source_manifest),assert(shared_rl.save_run('hash',prev.source_manifest(k).path)==string(prev.source_manifest(k).sha256));end
 end
 a.previous_source_files_unchanged=true;
 original=load(fullfile(root,p.original_checkpoint),'state');assert(original.state.actor_step==30);
 assert(shared_rl.save_run('hash',fullfile(root,p.original_checkpoint))==p.original_sha256);
 historical=readtable(fullfile(root,'results/rl_td3_preview_result_audit/current_mpc_tracking_20260915_164012_526/tracking_comparison.csv'),'TextType','string');
 a.original_historical_completed=sum(historical.rl_completion_percent>=100 & historical.rl_outcome=="SUCCESS");a.original_historical_cases=height(historical);
 a.new_closed_loop_comparison_available=r.early_gate_passed;
 if r.early_gate_passed
  cmp=readtable(fullfile(source,'comparison.csv'),'TextType','string');assert(height(cmp)==112);
  truth=cmp.operational & cmp.comparable & cmp.rmse<=cmp.rmse_limit & cmp.after15<=cmp.after15_limit & cmp.peak<=cmp.peak_limit & ...
   (~cmp.bias_applicable | abs(cmp.bias)<=.01) & cmp.tv<=cmp.tv_limit & cmp.rate_rms<=cmp.rate_limit & ...
   cmp.original_complete & cmp.rmse<=1.10*cmp.original_rmse & cmp.after15<=1.10*cmp.original_after15;
  assert(all(cmp.passed==truth));a.closed_loop_comparisons_checked=height(cmp);
 end
 window=jsondecode(fileread('/private/tmp/shared_rl_equilibrium_window_20261019.json'));
 a.elapsed_since_window_start=posixtime(datetime('now','TimeZone','UTC'))-window.start_unix;assert(a.elapsed_since_window_start<10800);
 a.passed=true;
catch ex
 a.exception=string(getReport(ex,'extended','hyperlinks','off'));fprintf(2,'%s\n',a.exception);
end
shared_rl.save_run('mat',g,'audit.mat',struct('audit',a));shared_rl.save_run('text',g,'audit.json',jsonencode(a,'PrettyPrint',true));
shared_rl.save_run('seal',g);fprintf('EQUILIBRIUM_AUDIT directory=%s passed=%d\n',g.directory,a.passed);
assert(a.passed,'SharedRL:Audit','Read-only verification failed; preserve evidence.');
end
function cmd=independentCommand(q,o)
input=o;
if isfield(q,'transform')
 input.preview(7,:)=0;eq=input;eq.history=zeros(size(input.history),'single');b=size(input.history,3);mask=reshape(input.mask,1,11,b);
 eq.history(3,:,:)=mask;eq.history(13,:,:)=mask;eq.history(4,:,:)=input.history(4,:,:).*mask;eq.history(11,:,:)=input.history(11,:,:).*mask;
 eq.preview=zeros(size(input.preview),'single');eq.previous=zeros(size(input.previous),'single');
 z=shared_rl.networks('actor_logit',q.actor,input,q.cfg)-shared_rl.networks('actor_logit',q.actor,eq,q.cfg);
 request=double(extractdata(tanh(z)));
else,request=double(extractdata(shared_rl.networks('actor',q.actor,input,q.cfg)));end
cmd=min(max(double(o.previous)+q.cfg.step*request,-q.cfg.command_max),q.cfg.command_max);
end
function a=append(a,b),if isempty(a),a=b;else,a(end+1)=b;end,end
