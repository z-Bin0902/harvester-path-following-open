function a=speed_branch_audit(r,c)
cmd=r.logs.applied.values;previous=[0;cmd(1:end-1)];tr=r.logs.trace.values;d=r.logs.controller.values;
truth=r.logs.truth.values;initial=truth(1,[1:6,9:16,7:8,34:35]).';
a=struct('initial_error',max(abs(initial-r.scenario.plant.x0)),'replay_error',0, ...
 'history_error',max(abs(tr(:,11)-previous)),'command_step_peak',max(abs(cmd-previous)), ...
 'command_peak',max(abs(cmd)),'physical_angle_peak',max(abs(truth(:,7))), ...
 'physical_rate_peak',max(abs(truth(:,8))),'fallback',sum(d(:,7)~=1),'fault',sum(d(:,10)>.5), ...
 'finite',all(isfinite(truth),'all'),'truth_isolation_wiring',all(r.wiring.verified),'passed',false);
assert(isequal(r.logs.sensor.t,r.logs.trace.t,r.logs.applied.t,r.logs.controller.t));
m=shared_rl.speed_branch_runtime('init',c);
for k=1:numel(cmd)
 input=struct('tick',k-1,'sensor',r.logs.sensor.values(k,:).','mode',"STANDALONE");
 if tr(k,5)>.5
  input.mode="FUSION";input.mpc_command=tr(k,8);input.mpc_previous=tr(k,11);input.healthy=true;input.force_mpc_only=true;
 end
 [m,o]=shared_rl.speed_branch_runtime('outputs',c,m,input);m=shared_rl.speed_branch_runtime('commit',c,m,k-1);
 [~,expected]=shared_rl.trace(o,c.cfg);a.replay_error=max(a.replay_error,max(abs(expected-tr(k,:).')));
end
a.passed=max([a.initial_error,a.replay_error,a.history_error])<1e-9 && a.finite && a.truth_isolation_wiring;
a.boundaries_passed=a.command_peak<=c.cfg.command_max+1e-9 && a.command_step_peak<=c.cfg.step+1e-9 && ...
 a.physical_angle_peak<=r.scenario.plant.deltaMax+1e-6 && a.physical_rate_peak<=r.scenario.plant.deltaRateMax+1e-6;
assert(a.passed,'SharedRL:Audit','Identity, wiring or frozen replay audit failed.');
if c.purpose=="TRAIN"
 assert(a.boundaries_passed && a.fault==0 && a.fallback==0 && all(truth(:,31)>.5),'SharedRL:Teacher','Teacher collection violates physical/solver checks.');
end
end
