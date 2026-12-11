function runApprovedRestoredBaselineSession()
root=getenv('SHARED_RL_RUNTIME_ROOT'); assert(isfolder(root));
addpath(root,fullfile(root,'src'));
p=restored_shared_rl_baseline_protocol('draft');p.approved=true;
p.approval_record="User approved original Actor shared baseline restoration: max 48 trajectories, 120 minutes; first 24 preservation gate; no training or Critic changes.";
recovery=fullfile(root,'results','restored_shared_rl_baseline','check_20261020_063150_486');
report=run_restored_shared_rl_baseline(p,recovery);
assert(report.passed,'PFCS:RestoredRL:Execution','The bounded execution stopped with an infrastructure or budget issue.');
end
