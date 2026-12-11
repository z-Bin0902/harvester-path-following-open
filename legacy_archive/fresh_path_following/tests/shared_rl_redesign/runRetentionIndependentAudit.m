function runRetentionIndependentAudit()
% Read-only verification of stopped checkpoints; no training or simulation.
root=getenv('SHARED_RL_RUNTIME_ROOT');addpath(root,fullfile(root,'src'));
source=fullfile(root,'results/shared_rl_retention_repair/check_20261019_054318_267');
r=jsondecode(fileread(fullfile(source,'report.json')));p=r.declaration;
g=shared_rl.save_run('create',fullfile(root,'results/shared_rl_retention_repair'),struct('purpose',"INDEPENDENT_READ_ONLY_AUDIT",'source',string(source),'conclusion_allowed',false));
clean=onCleanup(@()shared_rl.save_run('release',g)); %#ok<NASGU>
a=struct('source',string(source),'source_sealed',false,'critic_unchanged',false,'quotas_passed',false, ...
 'same_batches',false,'fit_rows_checked',0,'probe_rows_checked',0,'updates',[0,400,400], ...
 'trajectories',0,'passed',false,'conclusion_allowed',false);
z=load(fullfile(source,'run_lifecycle.mat'),'run_lifecycle');life=z.run_lifecycle;assert(life.state=="SEALED");
for k=1:numel(life.manifest)
 f=fullfile(source,life.manifest(k).relative_path);assert(shared_rl.save_run('hash',f)==string(life.manifest(k).sha256));
end
a.source_sealed=true;a.manifest_files=numel(life.manifest);
assert(r.passed && ~r.accepted && r.status=="STOPPED_AT_TRAIN_GATE" && r.attempts==0 && isequal(r.additional_updates(:).',[0,400,400]));
assert(isempty(dir(fullfile(source,'*_attempt.mat'))) && isempty(dir(fullfile(source,'*_final_state.mat'))));
base=load(fullfile(root,p.source_checkpoint),'state','policy');pool=load(fullfile(root,p.training_pool),'items','recovery_mask');
anchor=load(fullfile(root,p.anchor_checkpoint),'policy');savedAnchor=load(fullfile(source,'anchor_train_evidence.mat'),'anchor');
files={'protected_gate400_state.mat','dynamic_gate400_state.mat'};states=cell(1,2);q={base.policy};
for arm=1:2
 s=load(fullfile(source,files{arm}));states{arm}=s;shared_rl.policy('validate',s.policy,'EVALUATION');q{arm+1}=s.policy;
 assert(s.state.warmstart_updates==4500 && s.state.actor_optimizer_steps==4500);
 frozen={'q1','q2','target_q1','target_q2','q1m','q1v','q2m','q2v','critic_updates','critic_preheat_updates','actor_updates','cfg','rng'};
 for k=1:numel(frozen),assert(isequaln(s.state.(frozen{k}),base.state.(frozen{k})));end
 assert(~isequaln(s.state.actor,base.state.actor) && ~isequaln(s.state.am,base.state.am));
 assert(isequal(size(s.sample_indices),[400,64]) && isequal(size(s.sequence_indices),[10,8,400]));
 for step=1:400
  ids=s.sample_indices(step,:);ticks=cellfun(@(x)x.tick,pool.items(ids));old=ids<=1800;rec=pool.recovery_mask(ids);new=~old & ~rec;
  assert(isequal([sum(old & ticks<=2),sum(old & ticks>=3 & ticks<=9),sum(old & ticks>=10 & ticks<60),sum(old & ticks>=60),sum(new),sum(rec)],[8,8,4,12,16,16]));
  for k=1:8
   ix=s.sequence_indices(:,k,step);ts=pool.items(ix);assert(numel(unique(cellfun(@(x)x.episode_id,ts)))==1);
   assert(all(diff(cellfun(@(x)x.tick,ts))==1) && all(cellfun(@(x)x.role=="TRAIN" && x.alpha==0 && x.mode=="FUSION",ts)));
   assert(~any(cellfun(@(x)x.terminated || x.truncated,ts(1:9))));
   assert(max(abs(cellfun(@(x)x.applied_command,ts(1:9))-cellfun(@(x)double(x.obs.previous),ts(2:10))))<1e-6);
  end
 end
end
a.critic_unchanged=true;a.quotas_passed=true;
a.same_batches=isequal(states{1}.sample_indices,states{2}.sample_indices) && isequal(states{1}.sequence_indices,states{2}.sequence_indices);assert(a.same_batches);
fits=readtable(fullfile(source,'startup_action_fit.csv'),'TextType','string');probeRows=struct([]);a.single_vs_batch_max_deg=0;
for arm=1:3
 for e=1:28
  z=load(fullfile(source,sprintf('fit_%d_%02d.mat',arm,e)),'detail');d=z.detail;err=d.actor_delta_deg-d.teacher_delta_deg;tick=d.tick;
  first=abs(err(tick==0));three=max(abs(err(tick<=2)));early=sqrt(mean(err(tick<10).^2));late=sqrt(mean(err(tick>=60).^2));
  sourceLabel="TRAIN";n=e;if e>12,sourceLabel="REGRESSION";n=e-12;end
  row=fits(fits.arm==string(p.arms{arm}) & fits.source==sourceLabel & fits.initial_index==n,:);assert(height(row)==1);
  assert(max(abs([first-row.first_error_deg,three-row.first_three_max_error_deg,early-row.early_rmse_deg,late-row.late_rmse_deg]))<1e-10);
  passed=d.actor_delta_deg(tick==0)*d.teacher_delta_deg(tick==0)>0 && first<=.32 && three<=.32 && early<=.20 && late<=.04;
  assert(passed==row.passed);a.fit_rows_checked=a.fit_rows_checked+1;
 end
 for speed=p.eval_probe_speeds(:).'
  for remaining=p.probe_remaining(:).'
   f=zeros(13,1,'single');f(3)=1;f(4)=speed/2;f(11)=speed/2;f(13)=1;
   obs=struct('history',repmat(f,1,11),'mask',ones(11,1,'single'),'preview',single([zeros(6,1);remaining]),'previous',single(0));
   output=shared_rl.policy('evaluate',q{arm},obs);value=rad2deg(output.command);
   row=struct('arm',string(p.arms{arm}),'speed',speed,'remaining',remaining,'step_deg',value,'passed',abs(value)<=.02);
   if isempty(probeRows),probeRows=row;else,probeRows(end+1)=row;end
   a.probe_rows_checked=a.probe_rows_checked+1;
   if arm>=2 && ismember(speed,p.train_probe_speeds)
    gate=r.early_gate(arm-1);if iscell(r.early_gate),gate=r.early_gate{arm-1};end
    j=find([gate.probes.speed]==speed & abs([gate.probes.remaining]-remaining)<1e-9);assert(isscalar(j));
    a.single_vs_batch_max_deg=max(a.single_vs_batch_max_deg,abs(value-gate.probes(j).step_deg));
    assert(row.passed==gate.probes(j).passed,'SharedRL:ProbeDecision','Independent scalar probe changes a gate decision.');
   end
  end
 end
end
assert(a.single_vs_batch_max_deg<1e-4,'SharedRL:ProbeNumeric','Unexpected scalar versus batch difference.');
fprintf('PROBE_NUMERIC max_scalar_batch_difference_deg=%.12g decisions_unchanged=1\n',a.single_vs_batch_max_deg);
% Independently verify TRAIN gate limits against the frozen 2300-step anchor.
episodes=cellfun(@(t)t.episode_id,pool.items(1:1800));uniqueEpisodes=unique(episodes,'stable');
for arm=2:3
 gate=r.early_gate(arm-1);if iscell(r.early_gate),gate=r.early_gate{arm-1};end
 for e=1:12
  ts=pool.items(find(episodes==uniqueEpisodes(e)));obs=shared_rl.retention_sampling('observations',ts);
  out=shared_rl.policy('evaluate',anchor.policy,obs);target=cellfun(@(t)t.applied_command-double(t.obs.previous),ts);
  late=cellfun(@(t)t.tick>=60,ts);anchorRmse=sqrt(mean(rad2deg(double(out.effective(late))*anchor.policy.cfg.step-target(late)).^2));
  assert(abs(gate.late_rows(e).limit_deg-min(.04,1.10*anchorRmse))<1e-10);
 end
end
writetable(struct2table(probeRows),shared_rl.save_run('path',g,'static_probes.csv'));
phase=readtable(fullfile(source,'phase_action_fit.csv'),'TextType','string');
assert(all(phase.passed==(phase.rmse_deg<=.20 & (phase.active_samples==0 | phase.sign_accuracy>=.95))));
a.phase_rows_checked=height(phase);a.zero_active_direction_rows=sum(phase.active_samples==0);
for k=1:numel(r.source_manifest),assert(shared_rl.save_run('hash',r.source_manifest(k).path)==string(r.source_manifest(k).sha256));end
for k=1:numel(r.protected_after),assert(shared_rl.save_run('hash',r.protected_after(k).path)==string(r.protected_after(k).expected));end
a.source_files_unchanged=numel(r.source_manifest);a.protected_unchanged=numel(r.protected_after);
previous=jsondecode(fileread(fullfile(root,p.previous_directory,'report.json')));
for k=1:numel(previous.source_manifest),assert(shared_rl.save_run('hash',previous.source_manifest(k).path)==string(previous.source_manifest(k).sha256));end
a.previous_source_files_unchanged=numel(previous.source_manifest);
original=load(fullfile(root,p.original_checkpoint),'state');assert(original.state.actor_step==30);
assert(shared_rl.save_run('hash',fullfile(root,p.original_checkpoint))==string(p.original_sha256));
originalTable=readtable(fullfile(root,'results/rl_td3_preview_result_audit/current_mpc_tracking_20260915_164012_526/tracking_comparison.csv'),'TextType','string');
a.original_historical_completed=sum(originalTable.rl_completion_percent>=100 & originalTable.rl_outcome=="SUCCESS");
a.original_historical_cases=height(originalTable);a.new_closed_loop_comparison_available=false;
window=jsondecode(fileread('/private/tmp/shared_rl_retention_window_20261019.json'));
a.elapsed_since_window_start=posixtime(datetime('now','TimeZone','UTC'))-window.start_unix;assert(a.elapsed_since_window_start<10800);
a.passed=true;
shared_rl.save_run('mat',g,'audit.mat',struct('audit',a));shared_rl.save_run('text',g,'audit.json',jsonencode(a,'PrettyPrint',true));
shared_rl.save_run('seal',g);fprintf('RETENTION_AUDIT directory=%s passed=%d updates=800 trajectories=0\n',g.directory,a.passed);
end
