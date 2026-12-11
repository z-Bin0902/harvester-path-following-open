function [z,masked,equilibrium]=equilibrium_actor(w,o,c)
%EQUILIBRIUM_ACTOR Opt-in exact straight equilibrium; original tensors untouched.
masked=o;masked.preview(end,:)=0;
equilibrium=masked;equilibrium.history=zeros(size(o.history),'like',o.history);
b=size(o.history,3);valid=reshape(o.mask,1,c.history_length,b);
equilibrium.history(3,:,:)=valid;equilibrium.history(13,:,:)=valid;
equilibrium.history(4,:,:)=o.history(4,:,:).*valid;
equilibrium.history(11,:,:)=o.history(11,:,:).*valid;
equilibrium.preview=zeros(size(o.preview),'like',o.preview);
equilibrium.previous=zeros(size(o.previous),'like',o.previous);
z=shared_rl.networks('actor_logit',w,masked,c)-shared_rl.networks('actor_logit',w,equilibrium,c);
end
