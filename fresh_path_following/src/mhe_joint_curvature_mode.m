function active=mhe_joint_curvature_mode(cfg)
%MHE_JOINT_CURVATURE_MODE True only for the opt-in path-station curvature.
% Absent field or "left_held" keeps the legacy left-held reference curvature.
active=false;
if ~isfield(cfg,'curvatureReconstruction')
    return
end
mode=string(cfg.curvatureReconstruction);
if ~isscalar(mode) || ~any(mode==["left_held","path_station"])
    error('PFCS:JointMHE:CurvatureMode', ...
        'curvatureReconstruction must be left_held or path_station.');
end
active=mode=="path_station";
end
