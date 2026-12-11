function [z,eq,eta]=speed_branch_actor(w,o,c)
%SPEED_BRANCH_ACTOR Preserve measured context, subtract the matching equilibrium.
eq=o;eq.history=zeros(size(o.history),'like',o.history);b=size(o.history,3);valid=reshape(o.mask,1,c.history_length,b);
eq.history([3,13],:,:)=repmat(valid,2,1,1);
eq.history(4,:,:)=o.history(4,:,:).*valid;eq.history(11,:,:)=o.history(11,:,:).*valid;
eq.preview(1:6,:)=0;eq.previous=zeros(size(o.previous),'like',o.previous);
h=shared_rl.speed_branch_features(w,o,c);he=shared_rl.speed_branch_features(w,eq,c);
z=(w.out*h+w.bo)-(w.out*he+w.bo);
v=reshape(o.history(11,end,:),1,[])*c.scale.vx;
eta=[min(max((1.25-v)/.45,0),1);zeros(size(v),'like',v);min(max((v-1.25)/.75,0),1)];eta(2,:)=1-eta(1,:)-eta(3,:);
if isfield(w,'speed_residual'),z=z+sum(eta.*(w.speed_residual*h-w.speed_residual*he),1);end
end
