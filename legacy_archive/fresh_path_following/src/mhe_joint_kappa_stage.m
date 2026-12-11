function kappaStage=mhe_joint_kappa_stage(s0,s1,cfg)
%MHE_JOINT_KAPPA_STAGE Known path curvature at every RK4 stage of one interval.
% The reference station is interpolated linearly between two measured
% endpoints, both available to the estimator when the interval is used.
% The stage times match mhe_joint_model: fraction=(j-1+[0 .5 .5 1])/steps,
% with steps=2*substeps (the verified endpoint-reconstruction grid).
% reference_path_eval is right-continuous, so fraction 0 returns exactly the
% legacy left-held kappaRef at the interval start.
if ~isfield(cfg,'curvaturePath') || isempty(cfg.curvaturePath)
    error('PFCS:JointMHE:CurvaturePath', ...
        'Path-station curvature needs the known reference path (cfg.curvaturePath).');
end
if ~(isfinite(s0) && isfinite(s1))
    error('PFCS:JointMHE:Station','Measured reference stations must be finite.');
end
steps=2*cfg.substeps;
stageTime=[0,.5,.5,1];
kappaStage=zeros(steps,4);
for j=1:steps
    for stage=1:4
        fraction=(j-1+stageTime(stage))/steps;
        q=reference_path_eval(cfg.curvaturePath,s0+fraction*(s1-s0));
        kappaStage(j,stage)=q.kappa;
    end
end
end
