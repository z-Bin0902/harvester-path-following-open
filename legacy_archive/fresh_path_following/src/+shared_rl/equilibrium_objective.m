function [loss,g,parts]=equilibrium_objective(w,b,early,aux,p,c,arm)
%EQUILIBRIUM_OBJECTIVE Teacher-only supervision; no Critic input or update.
z=shared_rl.equilibrium_actor(w,b.obs,c);[~,a]=shared_rl.action(tanh(z),b.obs.previous,c);
error=a-b.action;
weight=1+(p.loss.hard_sample_weight-1)*single(abs(extractdata(error))>aux.error_bound);
y=min(max(b.action,-1),1);penalty=abs(z)+log(1+exp(-2*abs(z)))-y.*z;
bc=mean(weight.*(error.^2+early.*penalty),'all');
retention=sum(max(abs(error)-aux.retention_bound,0).^2.*aux.retention_mask,'all')/max(1,sum(aux.retention_mask));
loss=bc+p.loss.retention*retention;
g=dlgradient(loss,w,'RetainData',true);
dynamic=loss*0;difference=dynamic;mean5=dynamic;mean10=dynamic;info=zeros(1,8);
if arm=="CONTROLLED_DYNAMIC"
 zs=shared_rl.equilibrium_actor(w,aux.sequence_obs,c);[~,effective]=shared_rl.action(tanh(zs),aux.sequence_obs.previous,c);
 e=reshape(effective-aux.sequence_target,10,8);
 difference=mean((e(2:end,:)-e(1:end-1,:)).^2,'all');
 mean5=mean([mean(e(1:5,:),1),mean(e(6:10,:),1)].^2,'all');
 mean10=mean(mean(e,1).^2,'all');
 dynamic=p.loss.difference*difference+p.loss.mean5*mean5+p.loss.mean10*mean10;
 gd=dlgradient(dynamic,w,'RetainData',true);gp=cell(1,3);
 for j=1:3
  mask=aux.protection_masks(j,:);v=sum(weight.*error.^2.*mask,'all')/max(1,sum(mask));
  gp{j}=dlgradient(v,w,'RetainData',true);
 end
 [g,info]=shared_rl.equilibrium_gradient(g,gd,gp,p.loss.dynamic_gradient_fraction);
end
parts=[bc,retention,dynamic,difference,mean5,mean10,mean(weight,'all'),info];
end
