function result=candidate_check_trace(r,frozen,weightFile)
% Independently verify the deployed residual uses the previous logged sample.
% Vectorize baseline prediction only; history below uses zero across a restart.
p=jsondecode(fileread(weightFile)); assert(p.history);
[time,i]=unique(r.logs.policy_trace.t(:),'last');
trace=r.logs.policy_trace.values(i,:);
keep=time<=r.termination.logical_time_s+1e-8;
trace=trace(keep,:); time=time(keep);
assert(max(abs(diff(time)-.2))<1e-6);
obs=trace(:,1:12)'; assert(size(trace,2)==14);
z=extractdata(predict(frozen.actor,dlarray(single(obs),'CB')));
ii=p.history_indices_one_based;
lag=[zeros(numel(ii),1),diff(obs(ii,:),1,2)];
f=min(4,max(-4,([obs;lag]-p.center(:))./p.scale(:)));
base=double(z(:)');
d=min(p.step_limit,max(-p.step_limit,p.beta(1)+p.beta(2:end)'*f));
expected=min(1,max(-1,base+d));
err=max(abs(expected-trace(:,13)'));
f0=min(4,max(-4,([obs;0*lag]-p.center(:))./p.scale(:)));
d0=min(p.step_limit,max(-p.step_limit,p.beta(1)+p.beta(2:end)'*f0));
nostate=min(1,max(-1,base+d0));
contribution=max(abs(nostate-expected));
result=struct('ticks',numel(time),'max_action_error',err,'largest_history_effect',contribution);
assert(err<4e-6 && contribution>1e-5,'Causal window replay failed, residual=%g, history effect=%g',err,contribution);
end
