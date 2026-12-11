function [s,detail]=speed_branch_update(s,items,ids,index,reference,p)
assert(s.origin=="TRAIN_ROLLOUT" && s.critic_updates==0 && numel(items)==128);
b=shared_rl.replay('batch',items,s.cfg);b.action=b.action/s.cfg.step;
aux=struct('old',ids<=1800,'tick',index.tick(ids),'episode',index.episode_index(ids), ...
 'speed',index.speed(ids),'phase',index.phase(ids),'recovery',index.recovery(ids),'reference',reference);
[loss,g,parts]=dlfeval(@shared_rl.speed_branch_objective,s.actor,b,aux,s.cfg);
next=s.actor_optimizer_steps+1;[s.actor,s.am,s.av]=adam(s.actor,g,s.am,s.av,next,p.learning_rate,s.cfg);
s.actor_optimizer_steps=next;s.warmstart_updates=s.warmstart_updates+1;s.target_actor=s.actor;
detail=double(extractdata([loss,parts]));
end
function [w,m,v]=adam(w,g,m,v,t,rate,c)
names=fieldnames(w);norm2=0;for k=1:numel(names),a=double(extractdata(g.(names{k})));assert(all(isfinite(a),'all'));norm2=norm2+sum(a.^2,'all');end
factor=min(1,c.learn.gradient_clip/max(sqrt(norm2),eps));
for k=1:numel(names)
 f=names{k};grad=g.(f)*factor;m.(f)=.9*m.(f)+.1*grad;v.(f)=.999*v.(f)+.001*grad.^2;
 age=t;if f=="speed_residual",age=t-4500;end
 w.(f)=w.(f)-rate*(m.(f)/(1-.9^age))./(sqrt(v.(f)/(1-.999^age))+1e-8);
 assert(all(isfinite(extractdata(w.(f))),'all'));
end
end
