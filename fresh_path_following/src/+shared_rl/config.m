function c = config()
%CONFIG Exploratory shared recurrent policy; no run authorization.
r=reference_config(); s=sensor_config("SENS-IDEAL-SYNC");
c.schema="SHARED_RECURRENT_RL_V1"; c.parameter_status="PROPOSED_UNVALIDATED";
c.Ts=0.2; c.history_length=11; c.feature_count=13;
c.preview_times=[0,.4,.8,1.2,2,2.6]; c.preview_count=7;
c.command_max=deg2rad(32); c.rate_max=deg2rad(16);
c.step=c.Ts*c.rate_max; c.velocity_lever=r.controlPointX-s.xRef;
c.scale=struct('ey',2,'vx',2,'vy',1,'r',1,'kappa',r.kappaMagMax);
c.network=struct('memory',64,'hidden',128,'seed',2026101301);
c.learn=struct('actor_rate',1e-4,'critic_rate',3e-4,'gamma',.99, ...
    'tau',.005,'delay',2,'target_noise',.2,'noise_clip',.5, ...
    'gradient_clip',10,'smooth_weight',.01,'batch_size',64,'capacity',100000);
% Fixed design candidates, not tuned using validation results.
c.reward=struct('ey_scale',.2,'course_scale',deg2rad(15), ...
    'ey',1,'course',.2,'increment',.02,'increment_change',.02, ...
    'completion',20,'failure',40);
c.arbitration=struct('alphas',[0,.2,.4,.6,.8,1],'ridge',1e-3, ...
    'minimum_gain',.01,'switch_cost',.01,'max_alpha_step',.2, ...
    'horizon_steps',25,'continuation',"ONE_ACTION_THEN_FUSION_MPC");
c.conclusion_allowed=false;
end
