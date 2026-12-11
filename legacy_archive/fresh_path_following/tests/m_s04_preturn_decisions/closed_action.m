function a=closed_action(policy,obs,t)
% obs is the live right-side observation, logged before any coordinate change.
tick=round(t/policy.cfg.Ts);
assert(abs(t-tick*policy.cfg.Ts)<1e-7 && ~policy.UseExplorationPolicy);
c=policy.intervention;
active=tick>=c.first_tick && tick<c.end_tick;
if active && strcmp(c.mode,'mirror')
    reflected=single(obs); reflected([1 2 4:12])=-reflected([1 2 4:12]);
    a=-double(extractdata(predict(policy.actor,dlarray(reflected,'CB'))));
elseif active && ~strcmp(c.mode,'original')
    a=closed_extra_action(policy,obs,c.mode);
else
    a=double(extractdata(predict(policy.actor,dlarray(single(obs),'CB'))));
end
end
