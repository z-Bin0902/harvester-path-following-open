function [value,gradients,detail]=fusion_td3_losses(mode,models,batch,cfg,extra)
%FUSION_TD3_LOSSES TD3 targets and differentiable losses; no BC/MC mixing.
if isfield(cfg,'phase')
    assert(string(mode)~="actor",'PFCS:FusionTD3:FrozenActor','Actor gradients are not authorized.');
    batch=fusion_td3_transition("validate_frozen_batch",batch,cfg);
else
    batch=fusion_td3_transition("validate_batch",batch,cfg);
end
n=size(batch.context,2); gradients=[]; detail=struct();
assert(n<=cfg.batch_size,'PFCS:FusionTD3:BatchSize','Optimizer batch exceeds the declared size.');
switch string(mode)
    case "target"
        validateattributes(extra,{'double'},{'real','finite','size',[1,n]});
        noise=min(cfg.target_noise_clip,max(-cfg.target_noise_clip,cfg.target_noise_std*extra));
        nextObs=dlarray(batch.next_context(1:10,:),'CB');
        request=forward(models.target_actor,nextObs)+noise;
        [action,command]=fusion_td3_projection(request,batch.next_context,cfg);
        input=[dlarray(batch.next_context,'CB');action];
        q1=double(extractdata(forward(models.target_critic1,input)));
        q2=double(extractdata(forward(models.target_critic2,input)));
        % Detach the entire target, including target networks and projection.
        value=batch.reward+cfg.gamma*double(~batch.terminal).*min(q1,q2);
        assert(all(isfinite(value)),'PFCS:FusionTD3:Target','Nonfinite TD target.');
        detail=struct('target_action',double(extractdata(action)), ...
            'target_command_rad',double(extractdata(command)),'target_noise',noise, ...
            'target_q1',q1,'target_q2',q2,'bootstrap',~batch.terminal);
    case "critic"
        validateattributes(extra,{'double'},{'real','finite','size',[1,n]});
        input=dlarray([batch.context;batch.action],'CB');
        q1=forward(models.critic1,input); q2=forward(models.critic2,input);
        y=dlarray(extra,'CB');
        l1=mean((q1-y).^2,'all'); l2=mean((q2-y).^2,'all');
        [g1,g2]=dlgradient(l1+l2,models.critic1.Learnables,models.critic2.Learnables);
        value=struct('critic1',l1,'critic2',l2,'total',l1+l2);
        gradients=struct('critic1',g1,'critic2',g2);
        detail=struct('q1',double(extractdata(q1)),'q2',double(extractdata(q2)));
    case "actor"
        mask=batch.context(cfg.index.enabled,:)==1 & batch.context(cfg.index.alpha,:)>0;
        detail.eligible_samples=sum(mask);
        if ~any(mask)
            value=dlarray(0); return
        end
        context=batch.context(:,mask);
        request=forward(models.actor,dlarray(context(1:10,:),'CB'));
        action=fusion_td3_projection(request,context,cfg);
        q=forward(models.critic1,[dlarray(context,'CB');action]);
        value=-mean(q,'all');
        gradients=dlgradient(value,models.actor.Learnables);
        detail.action=double(extractdata(action));
    otherwise
        error('PFCS:FusionTD3:LossMode','Unknown loss mode.');
end
end
