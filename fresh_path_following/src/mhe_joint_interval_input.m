function input=mhe_joint_interval_input(U,i,cfg)
%MHE_JOINT_INTERVAL_INPUT Explicit sample semantics; default is legacy ZOH.
% Optional, default-off curvatureReconstruction="path_station" (2026-10-23):
% U carries a fourth row with the measured reference station sStar. The
% station is interpolated linearly between the two already-measured interval
% endpoints and the known path curvature is read at every RK4 stage time.
% The result is then a struct with fields du (the legacy 3x1/3x2 input) and
% kappaStage (integrationSteps x 4). Without the option every return value is
% identical to the previous implementation.
if mhe_joint_curvature_mode(cfg)
    if i+1>size(U,2) || size(U,1)<4
        error('PFCS:JointMHE:MissingStation', ...
            'Path-station curvature needs both measured interval endpoint stations.');
    end
    if isfield(cfg,'inputReconstruction') && string(cfg.inputReconstruction)=="linear_measured"
        du=U(1:3,i:i+1);
    else
        du=U(1:3,i);
    end
    if isfield(cfg,'kappaStageCache') && numel(cfg.kappaStageCache)>=i && ...
            ~isempty(cfg.kappaStageCache{i})
        kappaStage=cfg.kappaStageCache{i};
    else
        kappaStage=mhe_joint_kappa_stage(U(4,i),U(4,i+1),cfg);
    end
    input=struct('du',du,'kappaStage',kappaStage);
    return
end
if isfield(cfg,'inputReconstruction') && string(cfg.inputReconstruction)=="linear_measured"
    if i+1>size(U,2)
        error('PFCS:JointMHE:MissingEndpoint','Measured-input reconstruction needs both past interval endpoints.');
    end
    input=U(:,i:i+1);
else
    input=U(:,i);
end
end
