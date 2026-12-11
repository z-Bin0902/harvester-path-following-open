function runSpeedBranchIndependentAudit(sourceDirectory)
% Audit sealed evidence only. No optimizer update or new Plant trajectory.
root=getenv('SHARED_RL_RUNTIME_ROOT');addpath(root,fullfile(root,'src'));source=fullfile(root,sourceDirectory);
r=jsondecode(fileread(fullfile(source,'report.json')));z=load(fullfile(source,'declaration.mat'),'p');p=z.p;
g=shared_rl.save_run('create',fullfile(root,'results/shared_rl_speed_branch_repair'),struct('purpose',"INDEPENDENT_READ_ONLY_AUDIT",'source',string(source),'conclusion_allowed',false));
clean=onCleanup(@()shared_rl.save_run('release',g)); %#ok<NASGU>
a=struct('source',string(source),'passed',false,'conclusion_allowed',false);
try
 z=load(fullfile(source,'run_lifecycle.mat'),'run_lifecycle');life=z.run_lifecycle;assert(life.state=="SEALED");
 for k=1:numel(life.manifest),assert(shared_rl.save_run('hash',fullfile(source,life.manifest(k).relative_path))==string(life.manifest(k).sha256));end
 a.manifest_files=numel(life.manifest);a.source_sealed=true;
 assert(r.passed && r.attempts<=212 && r.reserved_simulation_seconds<=23000 && r.actual_simulation_seconds<=23000);
 assert(numel(p.cases)==212 && sum([p.cases.duration])<=23000 && p.acceptance_arm=="SPEED_BRANCH");
 if r.early_gate_passed
  assert(isequal(r.additional_updates(:).',[0,1200,1200,0,0]) && r.attempts==212 && r.evaluation_completed);stage="final";n=1200;
 else
  assert(~r.accepted && r.status=="STOPPED_AT_TRAIN_GATE" && r.attempts==16 && isequal(r.additional_updates(:).',[0,400,400,0,0]));
  assert(numel(dir(fullfile(source,'*_attempt.mat')))==16 && isempty(dir(fullfile(source,'*_final_state.mat'))));
  assert(r.remaining_training_skipped==1600 && r.remaining_trajectories_skipped==196);stage="gate400";n=400;
 end
 base=load(fullfile(root,p.source_checkpoint),'state','policy');current=load(fullfile(root,p.current_checkpoint),'policy');latest=load(fullfile(root,p.latest_checkpoint),'policy');
 old=load(fullfile(root,p.training_pool),'items','recovery_mask');pool=load(fullfile(source,'training_pool.mat'));ix=pool.index;ref=pool.reference;
 assert(isequaln(pool.items(1:13137),old.items) && isequal(pool.recovery_mask(1:13137),old.recovery_mask));
 ranking=shared_rl.speed_branch_policy('create',base.state);assert(pool.ranking_policy.identity==ranking.identity);
 a.collection_samples=zeros(1,16);a.actor_ticks=zeros(1,16);totalSeconds=0;reservedSeconds=0;collected={};
 for k=1:16
  s=p.cases(k);z=load(fullfile(source,s.id+"_raw.mat"),'record');v=z.record;
  config=load(fullfile(source,s.id+"_configuration.mat"),'context');selection=load(fullfile(source,s.id+"_selection.mat"));
  assert(config.context.policy.identity==latest.policy.identity && v.policy_id==latest.policy.identity);
  assert(v.role=="TRAIN" && v.origin=="TRAIN_ROLLOUT" && ~v.wall_timeout && ismember(v.end_reason,["PATH_END","TIME_LIMIT"]));
  ticks=find(v.logs.trace.values(:,9)==1)-1;assert(numel(ticks)>0 && numel(ticks)<=100 && all(diff(ticks)==1));
  ts=v.transitions(cellfun(@(t)t.tick>ticks(end) && t.alpha==0,v.transitions));assert(numel(ts)>=25 && numel(ts)==selection.teacher_samples);
  assert(all(cellfun(@(t)t.role=="TRAIN" && t.mode=="FUSION" && t.alpha==0,ts)) && all(diff(cellfun(@(t)t.tick,ts))==1));
  audit=shared_rl.speed_branch_audit(v,config.context);assert(audit.boundaries_passed && audit.fallback==0 && audit.fault==0);
  collected=[collected,ts];a.collection_samples(k)=numel(ts);a.actor_ticks(k)=numel(ticks); %#ok<AGROW>
  totalSeconds=totalSeconds+v.logs.truth.t(end);reservedSeconds=reservedSeconds+s.duration;
 end
 assert(isequaln(pool.items(13138:end),collected) && all(pool.recovery_mask(13138:end)));
 if ~r.early_gate_passed,assert(abs(totalSeconds-r.actual_simulation_seconds)<1e-9 && reservedSeconds==r.reserved_simulation_seconds);end
 a.recovery_trajectories_checked=16;a.training_samples=numel(pool.items);a.training_only=all(cellfun(@(t)t.role=="TRAIN",pool.items));assert(a.training_only);
 q={current.policy,[],[],base.policy,latest.policy};states=cell(1,2);
 frozen={'q1','q2','target_q1','target_q2','q1m','q1v','q2m','q2v','critic_updates','critic_preheat_updates','actor_updates','cfg','rng'};
 for arm=1:2
  s=load(fullfile(source,lower(p.arms(arm+1))+"_"+stage+"_state.mat"));states{arm}=s;q{arm+1}=s.policy;
  shared_rl.speed_branch_policy('validate',s.policy,'EVALUATION');assert(s.state.warmstart_updates==4500+n && s.state.actor_optimizer_steps==4500+n);
  for k=1:numel(frozen),assert(isequaln(s.state.(frozen{k}),base.state.(frozen{k})));end
  assert(~isequaln(s.state.actor,base.state.actor) && ~isequaln(s.state.am,base.state.am));
  assert(isequal(size(s.sample_indices),[n,128]) && isequal(size(s.hard_flags),[n,128]) && all(isfinite(s.loss),'all'));
  assert(isfield(s.state.actor,'speed_residual')==(arm==2));
  if arm==2,assert(numel(s.state.actor.speed_residual)==384 && sum(abs(extractdata(s.state.actor.speed_residual)),'all')>0);end
  stream=RandStream('mt19937ar','Seed',p.sampling_seed);
  for step=1:n
   [expected,hard]=shared_rl.speed_branch_sampling('sample',ix,stream,step,p);ids=s.sample_indices(step,:);
   assert(isequal(ids,expected) && isequal(s.hard_flags(step,:),hard));
   ticks=ix.tick(ids);oldmask=ids<=1800;rec=pool.recovery_mask(ids);fresh=~oldmask & ~rec;
   assert(isequal([sum(oldmask & ticks<10),sum(oldmask & ticks>=10 & ticks<60),sum(oldmask & ticks>=60),sum(fresh),sum(rec)],[40,8,16,32,32]));
   assert(sum(ix.speed(ids(fresh))==2)==16 && sum(ix.speed(ids(rec))==2)==16 && sum(ix.speed(ids(rec))==1.6)==8);
   for j=1:4
    ts=pool.items(ids((j-1)*10+(1:10)));assert(isequal(cellfun(@(t)t.tick,ts),0:9) && numel(unique(cellfun(@(t)t.episode_id,ts)))==1);
    assert(max(abs(cellfun(@(t)t.applied_command,ts(1:9))-cellfun(@(t)double(t.obs.previous),ts(2:10))))<1e-6);
   end
  end
  assert(isequal(s.sampling_rng,stream.State));
 end
 a.critic_unchanged=true;a.same_batches=isequal(states{1}.sample_indices,states{2}.sample_indices) && isequal(states{1}.hard_flags,states{2}.hard_flags);assert(a.same_batches);
 a.coverage=shared_rl.speed_branch_sampling_audit(ix,p,n);a.batch_rows_checked=2*n;a.updates=r.additional_updates;a.trajectories=r.attempts;
 fits=readtable(fullfile(source,'startup_action_fit.csv'),'TextType','string');a.fit_rows_checked=0;
 for arm=1:5,for e=1:28
  z=load(fullfile(source,sprintf('fit_%d_%02d.mat',arm,e)),'detail');d=z.detail;err=d.actor_delta_deg-d.teacher_delta_deg;tick=d.tick;
  first=abs(err(tick==0));three=max(abs(err(tick<=2)));early=sqrt(mean(err(tick<10).^2));late=sqrt(mean(err(tick>=60).^2));
  label="TRAIN";j=e;if e>12,label="REGRESSION";j=e-12;end
  row=fits(fits.arm==p.arms(arm) & fits.source==label & fits.initial_index==j,:);assert(height(row)==1);
  assert(max(abs([first-row.first_error_deg,three-row.first_three_max_error_deg,early-row.early_rmse_deg,late-row.late_rmse_deg]))<1e-10);
  flags=[d.actor_delta_deg(tick==0)*d.teacher_delta_deg(tick==0)>0 && first<=.32,three<=.32,early<=.20,late<=.04];
  assert(isequal(flags,[logical(row.first_passed),logical(row.first_three_passed),logical(row.early_passed),logical(row.late_passed)]) && all(flags)==row.passed);
  a.fit_rows_checked=a.fit_rows_checked+1;
 end,end
 saved=load(fullfile(source,'static_probes.mat'),'probes');probeRows=struct([]);a.single_vs_batch_max_deg=0;
 for arm=1:5
  o=shared_rl.speed_branch_sampling('probes',p.eval_probe_speeds,p.probe_remaining);cmd=independentCommand(q{arm},o);value=rad2deg(cmd);stored=saved.probes{arm};
  assert(max(abs(value-[stored.step_deg]))<1e-4 && isequal(abs(value)<=.02,[stored.passed]));
  if ismember(arm,[2,3]),assert(all(abs(value)<=1e-6));end
  for k=1:numel(stored)
   row=stored(k);row.arm=p.arms(arm);probeRows=append(probeRows,row);
   if row.remaining==0
    one=struct('history',o.history(:,:,k),'mask',o.mask(:,k),'preview',o.preview(:,k),'previous',o.previous(k));scalar=rad2deg(independentCommand(q{arm},one));
    a.single_vs_batch_max_deg=max(a.single_vs_batch_max_deg,abs(scalar-value(k)));assert((abs(scalar)<=.02)==row.passed);
   end
  end
 end
 assert(a.single_vs_batch_max_deg<1e-4);a.probe_rows_checked=numel(probeRows);writetable(struct2table(probeRows),shared_rl.save_run('path',g,'static_probes.csv'));
 phase=readtable(fullfile(source,'phase_action_fit.csv'),'TextType','string');a.phase_max_recompute_error=0;
 for arm=1:5
  o=shared_rl.retention_sampling('observations',pool.items);command=independentCommand(q{arm},o);previous=cellfun(@(t)double(t.obs.previous),pool.items);
  pred=rad2deg(command-previous);target=rad2deg(cellfun(@(t)t.applied_command,pool.items)-previous);err=pred-target;
  rows=phase(phase.arm==p.arms(arm),:);
  for k=1:height(rows)
   row=rows(k,:);mask=ix.speed==row.speed & (1:ix.count)>1800;
   if row.source=="RECOVERY",mask=mask & ix.recovery;else,mask=mask & ~ix.recovery & ix.phase==row.phase;end
   rmse=sqrt(mean(err(mask).^2));active=mask & abs(target)>=.20;acc=NaN;if any(active),acc=mean(sign(pred(active))==sign(target(active)));end
   a.phase_max_recompute_error=max(a.phase_max_recompute_error,abs(rmse-row.rmse_deg));
   assert(abs(rmse-row.rmse_deg)<1e-4 && sum(active)==row.active_samples && (isnan(acc)&&isnan(row.sign_accuracy) || abs(acc-row.sign_accuracy)<1e-12));
   assert(row.passed==(rmse<=.20 && (~any(active) || acc>=.95)));
  end
 end
 a.phase_rows_checked=height(phase);a.zero_active_direction_rows=sum(phase.active_samples==0);
 gateFile=load(fullfile(source,'early_gate.mat'),'gates');gates=gateFile.gates;
 for arm=1:2
  gate=gates{arm};limit=min(.04,1.10*min([ref.old_rows{1}.late_rmse_deg],[ref.old_rows{2}.late_rmse_deg]));
  assert(max(abs([gate.late_rows.limit_deg]-limit))<1e-10);
  assert(isequal([gate.late_rows.passed],[gate.late_rows.rmse_deg]<=limit));
  protected=[ref.phase_limits.protected];assert(isequal(gate.protected_phase_mask,protected));
  values=[gate.high_rows.rmse_deg];baseline=[ref.high_speed_reference.rmse_deg];ratio=mean(values.^2)/mean(baseline.^2);
  assert(abs(ratio-gate.high_mse_ratio)<1e-12 && gate.high_passed==(all(values<=baseline) && ratio<=.9));
  assert(gate.passed==(all([gate.fits.passed]) && all([gate.late_rows.passed]) && all([gate.phase_rows(protected).passed]) && gate.high_passed && all([gate.probes.passed]) && all([gate.probes.structural_pass])));
 end
 assert(r.early_gate_passed==all(cellfun(@(x)x.passed,gates)));
 for k=1:numel(r.source_manifest),assert(shared_rl.save_run('hash',r.source_manifest(k).path)==string(r.source_manifest(k).sha256));end
 for k=1:numel(r.protected_after),assert(shared_rl.save_run('hash',r.protected_after(k).path)==string(r.protected_after(k).expected));end
 a.source_files_unchanged=numel(r.source_manifest);a.protected_unchanged=numel(r.protected_after);
 for folder=[p.previous_directory,p.retention_directory,p.latest_directory]
  prev=jsondecode(fileread(fullfile(root,folder,'report.json')));
  for k=1:numel(prev.source_manifest),assert(shared_rl.save_run('hash',prev.source_manifest(k).path)==string(prev.source_manifest(k).sha256));end
 end
 a.previous_source_files_unchanged=true;
 original=load(fullfile(root,p.original_checkpoint),'state');assert(original.state.actor_step==30 && shared_rl.save_run('hash',fullfile(root,p.original_checkpoint))==p.original_sha256);
 historical=readtable(fullfile(root,'results/rl_td3_preview_result_audit/current_mpc_tracking_20260915_164012_526/tracking_comparison.csv'),'TextType','string');
 a.original_historical_completed=sum(historical.rl_completion_percent>=100 & historical.rl_outcome=="SUCCESS");a.original_historical_cases=height(historical);a.new_closed_loop_comparison_available=r.early_gate_passed;
 if r.early_gate_passed
  cmp=readtable(fullfile(source,'comparison.csv'),'TextType','string');assert(height(cmp)==140);
  truth=cmp.operational & cmp.comparable & cmp.rmse<=cmp.rmse_limit & cmp.after15<=cmp.after15_limit & cmp.peak<=cmp.peak_limit & ...
   (~cmp.bias_applicable | abs(cmp.bias)<=.01) & cmp.tv<=cmp.tv_limit & cmp.rate_rms<=cmp.rate_limit & ...
   cmp.original_complete & cmp.rmse<=1.10*cmp.original_rmse & cmp.after15<=1.10*cmp.original_after15;
  assert(all(cmp.passed==truth));a.closed_loop_comparisons_checked=height(cmp);
 end
 window=jsondecode(fileread('/private/tmp/shared_rl_speed_branch_window_20261019.json'));
 a.elapsed_since_window_start=posixtime(datetime('now','TimeZone','UTC'))-window.start_unix;assert(a.elapsed_since_window_start<10800);a.passed=true;
catch ex
 a.exception=string(getReport(ex,'extended','hyperlinks','off'));fprintf(2,'%s\n',a.exception);
end
shared_rl.save_run('mat',g,'audit.mat',struct('audit',a));shared_rl.save_run('text',g,'audit.json',jsonencode(a,'PrettyPrint',true));shared_rl.save_run('seal',g);
fprintf('SPEED_BRANCH_AUDIT directory=%s passed=%d\n',g.directory,a.passed);assert(a.passed,'SharedRL:Audit','Verification failed; preserve evidence.');
end
function cmd=independentCommand(q,o)
x=o;
if isfield(q,'transform')
 if q.transform=="CENTERED_LOGIT_MASK_REMAINING_V1",x.preview(7,:)=0;end
 eq=x;b=size(x.history,3);mask=reshape(x.mask,1,11,b);eq.history=zeros(size(x.history),'single');
 eq.history(3,:,:)=mask;eq.history(13,:,:)=mask;eq.history(4,:,:)=x.history(4,:,:).*mask;eq.history(11,:,:)=x.history(11,:,:).*mask;
 eq.preview(1:6,:)=0;eq.previous=zeros(size(x.previous),'single');
 z=shared_rl.networks('actor_logit',q.actor,x,q.cfg)-shared_rl.networks('actor_logit',q.actor,eq,q.cfg);
 if isfield(q.actor,'speed_residual')
  h=shared_rl.speed_branch_features(q.actor,x,q.cfg);he=shared_rl.speed_branch_features(q.actor,eq,q.cfg);v=reshape(x.history(11,end,:),1,[])*q.cfg.scale.vx;
  low=min(max((1.25-v)/.45,0),1);high=min(max((v-1.25)/.75,0),1);eta=[low;1-low-high;high];
  z=z+sum(eta.*(q.actor.speed_residual*(h-he)),1);
 end
 request=double(extractdata(tanh(z)));
else,request=double(extractdata(shared_rl.networks('actor',q.actor,x,q.cfg)));end
cmd=min(max(double(o.previous)+q.cfg.step*request,-q.cfg.command_max),q.cfg.command_max);
end
function a=append(a,b),if isempty(a),a=b;else,a(end+1)=b;end,end
