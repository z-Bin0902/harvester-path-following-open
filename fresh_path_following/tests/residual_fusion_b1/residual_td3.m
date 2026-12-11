function varargout=residual_td3(action,varargin)
%RESIDUAL_TD3 Compact TD3 for the B1 residual (17-dim observation, 1-dim action).
%   s = residual_td3("init",seed)            actor/critics, zero-output actor
%   W = residual_td3("zero_actor")            plain-matrix zero actor
%   W = residual_td3("weights",s)             plain matrices of the current actor
%   [s,info] = residual_td3("update",s,batch,allowActor)
% batch: obs (17xB), act (1xB), rew (1xB), next (17xB), done (1xB).
% Hyperparameters per docs/RESIDUAL_FUSION_B1_PROTOCOL.md.
switch string(action)
    case "init", varargout={init(varargin{:})};
    case "zero_actor", varargout={zeroActor()};
    case "weights", varargout={weights(varargin{1}.actor)};
    case "update", [varargout{1:2}]=update(varargin{:});
    otherwise, error('PFCS:ResidualB1:TD3','Unknown action.');
end
end

function p=params()
p=struct('gamma',.99,'actorRate',1e-4,'criticRate',3e-4,'tau',.005,'targetNoise',.2, ...
    'targetClip',.5,'policyDelay',2,'hidden',64,'obs',17);
end

function s=init(seed)
p=params(); previous=rng; restore=onCleanup(@()rng(previous)); rng(seed,'twister');
s.actor=dlupdate(@double,dlnetwork([featureInputLayer(p.obs,'Normalization','none'); ...
    fullyConnectedLayer(p.hidden); reluLayer; fullyConnectedLayer(p.hidden); reluLayer; ...
    fullyConnectedLayer(1,'WeightsInitializer','zeros','BiasInitializer','zeros'); tanhLayer]));
s.critic1=critic(p); s.critic2=critic(p);
s.targetActor=s.actor; s.targetCritic1=s.critic1; s.targetCritic2=s.critic2;
s.adam=struct('a1',[],'a2',[],'c11',[],'c12',[],'c21',[],'c22',[]);
s.criticUpdates=0; s.actorUpdates=0; s.seed=seed;
end

function net=critic(p)
net=dlupdate(@double,dlnetwork([featureInputLayer(p.obs+1,'Normalization','none'); ...
    fullyConnectedLayer(p.hidden); reluLayer; fullyConnectedLayer(p.hidden); reluLayer; fullyConnectedLayer(1)]));
end

function W=zeroActor()
W=struct('W1',zeros(64,17),'b1',zeros(64,1),'W2',zeros(64,64),'b2',zeros(64,1),'W3',zeros(1,64),'b3',0);
end

function W=weights(net)
L=net.Learnables; get=@(i)double(extractdata(L.Value{i}));
W=struct('W1',get(1),'b1',get(2),'W2',get(3),'b2',get(4),'W3',get(5),'b3',get(6));
end

function [s,info]=update(s,b,allowActor)
p=params(); B=size(b.obs,2);
noise=min(max(p.targetNoise*randn(1,B),-p.targetClip),p.targetClip);
aNext=min(max(double(extractdata(predict(s.targetActor,dlarray(b.next,'CB'))))+noise,-1),1);
x=dlarray([b.next;aNext],'CB');
q=min(double(extractdata(predict(s.targetCritic1,x))),double(extractdata(predict(s.targetCritic2,x))));
y=b.rew+p.gamma*(1-b.done).*q;
xin=dlarray([b.obs;b.act],'CB'); target=dlarray(y,'CB');
[g1,l1]=dlfeval(@criticLoss,s.critic1,xin,target);
[s.critic1,s.adam.c11,s.adam.c12]=adamupdate(s.critic1,g1,s.adam.c11,s.adam.c12,s.criticUpdates+1,p.criticRate);
[g2,l2]=dlfeval(@criticLoss,s.critic2,xin,target);
[s.critic2,s.adam.c21,s.adam.c22]=adamupdate(s.critic2,g2,s.adam.c21,s.adam.c22,s.criticUpdates+1,p.criticRate);
s.criticUpdates=s.criticUpdates+1;
info=struct('critic1',double(extractdata(l1)),'critic2',double(extractdata(l2)),'actor',NaN);
if mod(s.criticUpdates,p.policyDelay)==0
    if allowActor
        [ga,la]=dlfeval(@actorLoss,s.actor,s.critic1,dlarray(b.obs,'CB'));
        [s.actor,s.adam.a1,s.adam.a2]=adamupdate(s.actor,ga,s.adam.a1,s.adam.a2,s.actorUpdates+1,p.actorRate);
        s.actorUpdates=s.actorUpdates+1; info.actor=double(extractdata(la));
        s.targetActor=soft(s.targetActor,s.actor,p.tau);
    end
    s.targetCritic1=soft(s.targetCritic1,s.critic1,p.tau);
    s.targetCritic2=soft(s.targetCritic2,s.critic2,p.tau);
end
end

function [g,l]=criticLoss(net,x,y)
l=mean((forward(net,x)-y).^2,'all'); g=dlgradient(l,net.Learnables);
end

function [g,l]=actorLoss(actor,critic,obs)
a=forward(actor,obs); l=-mean(forward(critic,[obs;a]),'all'); g=dlgradient(l,actor.Learnables);
end

function target=soft(target,source,tau)
target=dlupdate(@(t,s)(1-tau)*t+tau*s,target,source.Learnables);
end
