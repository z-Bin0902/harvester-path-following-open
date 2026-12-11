function a=retention_legacy_audit(r,c)
%RETENTION_LEGACY_AUDIT Reproduce original Actor from causal Sensor only.
q=c.legacy_policy;state=[];previous=0;delta=0;valid=false;error=0;
for k=1:numel(r.logs.applied.t)
 sensor=r.logs.sensor.values(k,:).';
 [obs,ref,state,enabled]=rl_td3_preview_observation(sensor,c.path,state,c.reference,q.cfg,previous,delta,valid);
 request=0;if enabled && ref.refValid>.5,request=double(extractdata(predict(q.actor,dlarray(single(obs),'CB'))));end
 [u,action]=rl_td3_preview_action(request,previous,q.cfg);
 error=max(error,max(abs([obs;action;u]-r.logs.trace.values(k,:).')));previous=u;delta=sensor(8);valid=enabled;
end
truth=r.logs.truth.values;initial=truth(1,[1:6,9:16,7:8,34:35]).';cmd=r.logs.applied.values;
a=struct('initial_error',max(abs(initial-r.scenario.plant.x0)),'replay_error',error, ...
 'fallback',sum(r.logs.controller.values(:,7)~=1),'fault',sum(r.logs.controller.values(:,10)>.5), ...
 'boundaries_passed',max(abs(cmd))<=c.cfg.command_max+1e-9 && max(abs(diff([0;cmd])))<=c.cfg.step+1e-9 && ...
 max(abs(truth(:,7)))<=r.scenario.plant.deltaMax+1e-6 && max(abs(truth(:,8)))<=r.scenario.plant.deltaRateMax+1e-6);
assert(a.initial_error<1e-9 && error<1e-9 && all(r.wiring.verified),'SharedRL:LegacyAudit','Original Actor identity/history mismatch.');
end
