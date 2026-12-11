function loss=startup_objective(z,effective,target,early,previous,c)
%STARTUP_OBJECTIVE Fixed MSE plus first-three-tick logit auxiliary loss.
% No deployment change; clipping below only removes floating-point target overshoot.
assert(isequal(size(z),size(effective),size(target),size(early),size(previous)) && ...
    all(ismember(early,[0,1])),'SharedRL:StartupLoss','Mismatched auxiliary loss tensors.');
assert(all(abs(target)<=1+1e-6),'SharedRL:StartupTarget','Teacher increments exceed the physical step.');
assert(all(abs(previous(logical(early)))+c.step<=c.command_max+1e-7), ...
    'SharedRL:StartupClipping','Auxiliary loss requires inactive absolute command clipping.');
y=min(max(target,-1),1);
penalty=abs(z)+log(1+exp(-2*abs(z)))-y.*z;
loss=mean((effective-target).^2+early.*penalty,'all');
end
