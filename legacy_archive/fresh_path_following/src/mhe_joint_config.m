function cfg = mhe_joint_config(nom, acfg, scfg)
%MHE_JOINT_CONFIG Fixed exploratory configuration of the paper joint MHE.
% Only the already initialized controller snapshot is accepted, never Plant.
if string(scfg.profile) ~= "SENS-IDEAL-SYNC"
    error('PFCS:JointMHE:SensorProfile', ...
        'This validation profile supports only fresh ideal synchronized data.');
end
cfg.profile = "JOINT_PAPER";
cfg.nom = struct('lf',nom.lf,'lr',nom.lr,'lc',nom.lc);
cfg.theta0 = nom.modelGain(:);
cfg.Tsync = acfg.Ts;
cfg.stateCount = 4;
cfg.Ne = 10;
cfg.substeps = 10;
cfg.vxFloor = acfg.vxFloor;
cfg.denominatorFloor = acfg.frenetDenominatorFloor;
cfg.velocityLever = nom.lr-scfg.xRef;
cfg.measurementStd = [.02;.004;.03;.004];
cfg.processStd = [.5;.2];
cfg.initialStd = [2;.5;.5;.3;.4;.4;.4;.4];
cfg.arrivalPenaltyMode = "joint"; % candidate: "state_marginal"
cfg.stateLower = [-3;-pi/2;-2;-1.5];
cfg.stateUpper = -cfg.stateLower;
cfg.processBound = [5;2];
cfg.runtime.parameterLower = -ones(4,1);
cfg.runtime.parameterUpper = .8*ones(4,1);
cfg.runtime.parameterRateLimitPerS = []; % empty: no inter-update rate bound
cfg.runtime.constraintTolerance = 1e-6;
cfg.runtime.profileId = "JOINT_PAPER_EXPLORATORY_V1";
cfg.runtime.deadlineMs = 1000*cfg.Tsync; % diagnostic only, never a gate
cfg.maxIterations = 80;
cfg.optimalityTolerance = 1e-5;
cfg.constraintTolerance = 1e-7;
cfg.stepTolerance = 1e-10;
cfg.conclusion_allowed = false;
end
