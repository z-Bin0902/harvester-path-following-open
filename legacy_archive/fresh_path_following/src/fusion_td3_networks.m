function state=fusion_td3_networks(cfg,seed)
%FUSION_TD3_NETWORKS New independent double-precision CPU test networks.
if isfield(cfg,'phase')
    assert(isequaln(cfg,fusion_td3_config(cfg.fusion,cfg.phase)) && ~cfg.actor_training_authorized);
else
    assert(cfg.data_role=="SYNTHETIC_INTERFACE_TEST" && ~cfg.real_training_authorized);
end
validateattributes(seed,{'double'},{'scalar','integer','nonnegative','finite'});
previous=rng; restore=onCleanup(@() rng(previous)); rng(seed,'twister');
n=cfg.hidden_width;
actor=dlnetwork([featureInputLayer(10,'Normalization','none','Name','observation'); ...
    fullyConnectedLayer(n,'Name','actor_1'); reluLayer('Name','actor_relu1'); ...
    fullyConnectedLayer(n,'Name','actor_2'); reluLayer('Name','actor_relu2'); ...
    fullyConnectedLayer(1,'WeightsInitializer','zeros','BiasInitializer','zeros','Name','actor_output'); ...
    tanhLayer('Name','normalized_residual')]);
state.actor=dlupdate(@double,actor);
state.critic1=critic(n); state.critic2=critic(n);
state.target_actor=state.actor; state.target_critic1=state.critic1; state.target_critic2=state.critic2;
state.adam_actor_m=[]; state.adam_actor_v=[];
state.adam_critic1_m=[]; state.adam_critic1_v=[];
state.adam_critic2_m=[]; state.adam_critic2_v=[];
state.critic_updates=0; state.actor_updates=0; state.actor_skips=0;
state.target_updates=0; state.target_actor_updates=0; state.environment_steps=0;
state.data_role=cfg.data_role; state.seed=seed; state.conclusion_allowed=false;
clear restore;
end

function net=critic(n)
net=dlnetwork([featureInputLayer(35,'Normalization','none','Name','context_and_action'); ...
    fullyConnectedLayer(n,'Name','critic_1'); reluLayer('Name','critic_relu1'); ...
    fullyConnectedLayer(n,'Name','critic_2'); reluLayer('Name','critic_relu2'); ...
    fullyConnectedLayer(1,'Name','value')]);
net=dlupdate(@double,net);
end
