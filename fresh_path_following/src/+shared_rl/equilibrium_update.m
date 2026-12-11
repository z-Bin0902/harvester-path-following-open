function [s,detail]=equilibrium_update(s,items,aux,p,arm)
assert(ismember(arm,["EQUILIBRIUM","CONTROLLED_DYNAMIC"]) && s.origin=="TRAIN_ROLLOUT" && s.critic_updates==0);
b=shared_rl.replay('batch',items,s.cfg);b.action=b.action/s.cfg.step;
early=single(cellfun(@(t)t.tick<=2,items));
[loss,g,parts]=dlfeval(@shared_rl.equilibrium_objective,s.actor,b,early,aux,p,s.cfg,arm);
next=s.actor_optimizer_steps+1;
[s.actor,s.am,s.av]=adam(s.actor,g,s.am,s.av,next,p.learning_rate,s.cfg);
s.actor_optimizer_steps=next;s.warmstart_updates=s.warmstart_updates+1;
s.target_actor=s.actor;detail=double(extractdata([loss,parts]));
end
function [p,m,v]=adam(p,g,m,v,t,rate,c)
names=fieldnames(p);norm2=0;
for k=1:numel(names),a=extractdata(g.(names{k}));assert(all(isfinite(a),'all'));norm2=norm2+sum(double(a(:)).^2);end
factor=min(1,c.learn.gradient_clip/max(sqrt(norm2),eps));
assert(isstruct(m) && isstruct(v),'SharedRL:Adam','Inherited Adam moments required.');
for k=1:numel(names)
 f=names{k};grad=g.(f)*factor;m.(f)=.9*m.(f)+.1*grad;v.(f)=.999*v.(f)+.001*grad.^2;
 p.(f)=p.(f)-rate*(m.(f)/(1-.9^t))./(sqrt(v.(f)/(1-.999^t))+1e-8);
 assert(all(isfinite(extractdata(p.(f))),'all'));
end
end
