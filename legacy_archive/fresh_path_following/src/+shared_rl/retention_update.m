function [s,detail]=retention_update(s,items,aux,p,arm)
%RETENTION_UPDATE Actor-only BC. No Critic reads or synthetic replay insertion.
assert(ismember(arm,["PROTECTED","DYNAMIC"]) && s.origin=="TRAIN_ROLLOUT" && s.critic_updates==0);
b=shared_rl.replay('batch',items,s.cfg);b.action=b.action/s.cfg.step;
early=single(cellfun(@(t)t.tick<=2,items));
[loss,g,parts]=dlfeval(@objective,s.actor,b,early,aux,p,s.cfg,arm);
s.actor_optimizer_steps=s.actor_optimizer_steps+1;s.warmstart_updates=s.warmstart_updates+1;
[s.actor,s.am,s.av]=adam(s.actor,g,s.am,s.av,s.actor_optimizer_steps,p.learning_rate,s.cfg);
s.target_actor=s.actor;detail=double(extractdata([loss,parts]));
end
function [loss,g,parts]=objective(w,b,early,aux,p,c,arm)
z=shared_rl.networks('actor_logit',w,b.obs,c);[~,a]=shared_rl.action(tanh(z),b.obs.previous,c);
bc=shared_rl.startup_objective(z,a,b.action,early,b.obs.previous,c);
anchor=sum((a-aux.anchor_target).^2.*aux.anchor_mask,'all')/max(1,sum(aux.anchor_mask));
zero=shared_rl.networks('actor',w,aux.zero,c);zero=mean(zero.^2,'all');
altered=b.obs;altered.preview(7,:)=1-altered.preview(7,:);
request=shared_rl.networks('actor',w,altered,c);[~,other]=shared_rl.action(request,altered.previous,c);
invariance=sum((a-other).^2.*aux.invariance_mask,'all')/max(1,sum(aux.invariance_mask));
dynamic=bc*0;difference=dynamic;sum5=dynamic;sum10=dynamic;
if arm=="DYNAMIC"
 r=shared_rl.networks('actor',w,aux.sequence_obs,c);[~,effective]=shared_rl.action(r,aux.sequence_obs.previous,c);
 e=reshape(effective-aux.sequence_target,10,8);
 difference=mean((e(2:end,:)-e(1:end-1,:)).^2,'all');
 sum5=mean([sum(e(1:5,:),1),sum(e(6:10,:),1)].^2,'all');sum10=mean(sum(e,1).^2,'all');
 dynamic=p.loss.difference*difference+p.loss.sum5*sum5+p.loss.sum10*sum10;
end
loss=bc+p.loss.anchor*anchor+p.loss.zero*zero+p.loss.invariance*invariance+dynamic;
parts=[bc,anchor,zero,invariance,difference,sum5,sum10];g=dlgradient(loss,w);
end
function [p,m,v]=adam(p,g,m,v,t,rate,c)
names=fieldnames(p);norm2=0;
for k=1:numel(names),a=extractdata(g.(names{k}));assert(all(isfinite(a),'all'));norm2=norm2+sum(double(a(:)).^2);end
factor=min(1,c.learn.gradient_clip/max(sqrt(norm2),eps));
assert(isstruct(m) && isstruct(v),'SharedRL:Adam','Existing Adam moments required.');
for k=1:numel(names)
 f=names{k};grad=g.(f)*factor;m.(f)=.9*m.(f)+.1*grad;v.(f)=.999*v.(f)+.001*grad.^2;
 p.(f)=p.(f)-rate*(m.(f)/(1-.9^t))./(sqrt(v.(f)/(1-.999^t))+1e-8);
 assert(all(isfinite(extractdata(p.(f))),'all'));
end
end
