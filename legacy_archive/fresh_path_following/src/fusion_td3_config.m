function cfg=fusion_td3_config(fusion,phase)
%FUSION_TD3_CONFIG Approved candidate; this package permits synthetic data only.
assert(isstruct(fusion) && isscalar(fusion) && fusion.Ts==.2 && ...
    fusion.observation_width==10 && ~fusion.conclusion_allowed, ...
    'PFCS:FusionTD3:Configuration','Explicit exploratory fusion configuration required.');
cfg.schema="PFCS_FUSION_TD3_SYNTHETIC_V1";
cfg.data_role="SYNTHETIC_INTERFACE_TEST";
cfg.fusion=fusion; cfg.Ts=.2;
cfg.actor_width=10; cfg.context_width=34; cfg.critic_input_width=35;
cfg.hidden_width=64; cfg.batch_size=128; cfg.replay_capacity=50000;
cfg.gamma=.99; cfg.actor_learning_rate=1e-4; cfg.critic_learning_rate=3e-4;
cfg.policy_delay=2; cfg.target_tau=.005;
cfg.target_noise_std=.1; cfg.target_noise_clip=.2;
cfg.exploration_std=.15; cfg.exploration_correlation_s=1;
cfg.exploration_rho=exp(-cfg.Ts/cfg.exploration_correlation_s);
cfg.near_boundary_fraction=.95;
cfg.speed_scale=2; cfg.delta_scale=deg2rad(33);
cfg.base_scale=deg2rad(32); cfg.curvature_scale=1/5.2;
cfg.index=struct('actor',1:10,'theta_raw',11:14,'speed',15,'delta',16, ...
    'base',17,'alpha',18,'enabled',19,'remaining',20,'preview',21:34);
cfg.synthetic_update_call_cap=20;
cfg.proposed_budget=struct('warm_environment_steps',5000,'warm_critic_updates',2000, ...
    'joint_environment_steps',45000,'critic_updates_per_network',47000,'actor_updates',22500);
cfg.real_training_authorized=false; cfg.conclusion_allowed=false;
if nargin<2, phase="synthetic"; end
assert(ismember(string(phase),["synthetic","frozen_critic","frozen_critic_test"]), ...
    'PFCS:FusionTD3:Phase','Unknown training phase.');
if string(phase)~="synthetic"
    cfg.schema="PFCS_FUSION_TD3_FROZEN_CRITIC_V1";
    cfg.phase=string(phase); cfg.actor_training_authorized=false;
    cfg.target_noise_std=0; cfg.target_noise_clip=0; cfg.exploration_std=0;
    cfg.replay_capacity=5000; cfg.environment_step_cap=5000; cfg.critic_update_cap=2000;
    cfg.data_role="FROZEN_POLICY_TRAIN"; cfg.real_training_authorized=true;
    if string(phase)=="frozen_critic_test"
        cfg.data_role="FROZEN_CRITIC_INTERFACE_TEST";
        cfg.real_training_authorized=false; cfg.critic_update_cap=8;
    end
end
end
