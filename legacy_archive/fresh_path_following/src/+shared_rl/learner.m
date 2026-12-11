function varargout = learner(op,varargin)
%LEARNER Recurrent TD3. Targets always continue with the standalone Actor.
% Fusion behavior may supply actual-action off-policy transitions, never
% a counterfactual RL candidate paired with a mixed-command successor.
switch string(op)
    case "init"
        c=varargin{1}; [a,q1,q2]=shared_rl.networks("initialize",c);
        old=rng; cleanup=onCleanup(@()rng(old)); %#ok<NASGU>
        rng(c.network.seed+1,'twister');
        s=struct('cfg',c,'actor',a,'q1',q1,'q2',q2,'target_actor',a, ...
            'target_q1',q1,'target_q2',q2,'critic_updates',0,'actor_updates',0, ...
            'actor_optimizer_steps',0,'warmstart_updates',0,'critic_preheat_updates',0, ...
            'origin',"UNTRAINED",'rng',rng, ...
            'am',[],'av',[],'q1m',[],'q1v',[],'q2m',[],'q2v',[]);
        varargout={s};
    case {"update","critic_preheat"}
        s=varargin{1}; b=checkedBatch(varargin{2},s.cfg); c=s.cfg;
        preheat=string(op)=="critic_preheat";
        assert(~preheat || s.actor_updates==0,'SharedRL:Warmstart','Critic preheat must precede TD Actor updates.');
        assert(s.origin=="UNTRAINED" || s.origin==b.origin, ...
            'SharedRL:Origin','Learner cannot mix synthetic and real experience.');
        s.origin=b.origin; old=rng; cleanup=onCleanup(@()rng(old)); %#ok<NASGU>
        rng(s.rng); ids=b.next_indices; target=b.reward;
        % Unknown terminal successors are never materialized or evaluated.
        if ~isempty(ids)
            request=extractdata(shared_rl.networks("actor",s.target_actor,b.next,c));
            noise=min(max(single(randn(1,numel(ids)))*c.learn.target_noise,-c.learn.noise_clip),c.learn.noise_clip);
            [~,a]=shared_rl.action(min(max(request+noise,-1),1),b.next.previous,c);
            q1=extractdata(shared_rl.networks("critic",s.target_q1,b.next,a,c));
            q2=extractdata(shared_rl.networks("critic",s.target_q2,b.next,a,c));
            target(ids)=b.reward(ids)+c.learn.gamma*min(q1,q2);
        end
        [loss1,g1]=dlfeval(@criticLoss,s.q1,b,target,c);
        [loss2,g2]=dlfeval(@criticLoss,s.q2,b,target,c);
        s.critic_updates=s.critic_updates+1;
        [s.q1,s.q1m,s.q1v]=adam(s.q1,g1,s.q1m,s.q1v,s.critic_updates,c.learn.critic_rate,c);
        [s.q2,s.q2m,s.q2v]=adam(s.q2,g2,s.q2m,s.q2v,s.critic_updates,c.learn.critic_rate,c);
        detail=struct('critic_loss',double([extractdata(loss1),extractdata(loss2)]), ...
            'actor_updated',false,'actor_loss',NaN,'target',double(target), ...
            'target_semantics',"STANDALONE_CONTINUATION",'origin',b.origin);
        if preheat
            s.critic_preheat_updates=s.critic_preheat_updates+1;
            s.target_q1=blend(s.target_q1,s.q1,c.learn.tau);
            s.target_q2=blend(s.target_q2,s.q2,c.learn.tau);
        elseif mod(s.critic_updates-s.critic_preheat_updates,c.learn.delay)==0
            [loss,g]=dlfeval(@actorLoss,s.actor,s.q1,b,c);
            s.actor_updates=s.actor_updates+1; s.actor_optimizer_steps=s.actor_optimizer_steps+1;
            [s.actor,s.am,s.av]=adam(s.actor,g,s.am,s.av,s.actor_optimizer_steps,c.learn.actor_rate,c);
            s.target_actor=blend(s.target_actor,s.actor,c.learn.tau);
            s.target_q1=blend(s.target_q1,s.q1,c.learn.tau);
            s.target_q2=blend(s.target_q2,s.q2,c.learn.tau);
            detail.actor_updated=true; detail.actor_loss=double(extractdata(loss));
        end
        s.rng=rng; varargout={s,detail};
    case {"warmstart","warmstart_startup"}
        s=varargin{1}; b=checkedBatch(varargin{2},s.cfg);
        assert(s.critic_updates==0 && (s.origin=="UNTRAINED" || s.origin==b.origin), ...
            'SharedRL:Warmstart','Warmstart precedes all TD updates and uses one data origin.');
        if string(op)=="warmstart_startup"
            early=single(cellfun(@(t)t.tick<=2,varargin{2}));
            [loss,g]=dlfeval(@startupCloneLoss,s.actor,b,early,s.cfg);
        else
            [loss,g]=dlfeval(@cloneLoss,s.actor,b,s.cfg);
        end
        s.actor_optimizer_steps=s.actor_optimizer_steps+1;
        s.warmstart_updates=s.warmstart_updates+1;
        [s.actor,s.am,s.av]=adam(s.actor,g,s.am,s.av,s.actor_optimizer_steps,s.cfg.learn.actor_rate,s.cfg);
        s.target_actor=s.actor; s.origin=b.origin;
        varargout={s,double(extractdata(loss))};
    case "gradients"
        s=varargin{1}; b=checkedBatch(varargin{2},s.cfg);
        [loss,g]=dlfeval(@actorLoss,s.actor,s.q1,b,s.cfg);
        varargout={g,double(extractdata(loss))};
    otherwise
        error('SharedRL:LearnerOperation','Unknown learner operation.');
end
end
function b=checkedBatch(ts,c)
% Accept original transitions, not caller-asserted already-approved tensors.
assert(iscell(ts),'SharedRL:Batch','Pass original validated transitions.');
b=shared_rl.replay("batch",ts,c);
b.action=b.action/c.step;
end
function [loss,g]=criticLoss(p,b,target,c)
q=shared_rl.networks("critic",p,b.obs,b.action,c);
loss=mean((q-target).^2,'all'); g=dlgradient(loss,p);
end
function [loss,g]=actorLoss(p,q,b,c)
r=shared_rl.networks("actor",p,b.obs,c);
[~,a]=shared_rl.action(r,b.obs.previous,c);
value=-mean(shared_rl.networks("critic",q,b.obs,a,c),'all');
smooth=value*0;
if ~isempty(b.next_indices)
    rn=shared_rl.networks("actor",p,b.next,c); [~,an]=shared_rl.action(rn,b.next.previous,c);
    mask=single(~b.truncated(b.next_indices));
    smooth=sum((an-a(:,b.next_indices)).^2.*mask,'all')/max(1,sum(mask));
end
loss=value+c.learn.smooth_weight*smooth; g=dlgradient(loss,p);
end
function [loss,g]=cloneLoss(p,b,c)
r=shared_rl.networks("actor",p,b.obs,c); [~,a]=shared_rl.action(r,b.obs.previous,c);
loss=mean((a-b.action).^2,'all'); g=dlgradient(loss,p);
end
function [loss,g]=startupCloneLoss(p,b,early,c)
z=shared_rl.networks("actor_logit",p,b.obs,c);
[~,effective]=shared_rl.action(tanh(z),b.obs.previous,c);
loss=shared_rl.startup_objective(z,effective,b.action,early,b.obs.previous,c);
g=dlgradient(loss,p);
end
function p=blend(p,q,tau)
names=fieldnames(p);
for k=1:numel(names), f=names{k}; p.(f)=(1-tau)*p.(f)+tau*q.(f); end
end
function [p,m,v]=adam(p,g,m,v,t,rate,c)
names=fieldnames(p); norm2=0;
for k=1:numel(names)
    a=extractdata(g.(names{k})); assert(all(isfinite(a),'all'),'SharedRL:Gradient','Nonfinite gradient.');
    norm2=norm2+sum(double(a(:)).^2);
end
factor=min(1,c.learn.gradient_clip/max(sqrt(norm2),eps));
if isempty(m), m=struct(); v=struct(); end
for k=1:numel(names)
    f=names{k}; grad=g.(f)*factor;
    if ~isfield(m,f), m.(f)=grad*0; v.(f)=grad*0; end
    m.(f)=.9*m.(f)+.1*grad; v.(f)=.999*v.(f)+.001*grad.^2;
    p.(f)=p.(f)-rate*(m.(f)/(1-.9^t))./(sqrt(v.(f)/(1-.999^t))+1e-8);
    assert(all(isfinite(extractdata(p.(f))),'all'),'SharedRL:Gradient','Nonfinite parameter update.');
end
end
