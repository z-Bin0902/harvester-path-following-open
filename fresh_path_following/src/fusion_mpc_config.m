function cfg = fusion_mpc_config(fusion)
%FUSION_MPC_CONFIG Independent paper MPC with a reserved residual range.
assert(nargin==1 && fusion.Ts==0.2,'PFCS:FusionMPC:Configuration','Explicit fusion configuration required.');
margin = fusion.alpha_max*fusion.residual_max_rad;
assert(margin<=fusion.command_increment_max_rad, ...
    'PFCS:FusionMPC:Margin','Reservation must allow re-entry from any admissible last command.');
cfg.Ts=0.2; cfg.Np=13; cfg.Nc=13; cfg.moveBlocks=ones(1,13);
cfg.predictionModelId="PAPER_FIVE_STATE_SATURATED_FIRST_ORDER_RK4_V1";
cfg.actuatorTau=0.5; cfg.frenetDenominatorFloor=0.1;
cfg.uMax=fusion.base_command_max_rad;
cfg.rateMax=deg2rad(16); cfg.deltaSoftMax=deg2rad(33); cfg.eySoftMax=1.5;
cfg.kappaSwitch=0.08; cfg.lookaheadTime=2;
cfg.qEy=6.25; cfg.qEpsi=7.5; cfg.qVy=0.5; cfg.qR=4;
cfg.qDelta=1e-3; cfg.qDeltaDot=1e-3; cfg.rDu=200;
cfg.rTerminalInput=50; cfg.slackWeight=1e5;
cfg.solver="quadprog"; cfg.solverAlgorithm="active-set";
cfg.solverMaxIterations=200; cfg.solverOptimalityTolerance=1e-8;
cfg.solverConstraintTolerance=1e-8;
cfg.solverOptions=optimoptions('quadprog','Algorithm','active-set','Display','off', ...
    'MaxIterations',200,'OptimalityTolerance',1e-8,'ConstraintTolerance',1e-8);
cfg.solverStepTolerance=cfg.solverOptions.StepTolerance;
cfg.solverObjectiveLimit=cfg.solverOptions.ObjectiveLimit;
cfg.solverFullConstraintRows=2*cfg.Nc+6*cfg.Np;
cfg.warmStartRuleId="WS_SHIFT_PROJECT_SLACK_V1";
cfg.coldStartRuleId="COLD_ZERO_PROJECT_SLACK_V1";
cfg.iterationLimitPolicyId="ITER_GE_MI_REJECT_AND_FALLBACK";
cfg.fallbackRuleId="SHIFT_PROJECT_FROM_APPLIED_THEN_RATE_ZERO";
cfg.solverProfileId="FUSION_AS_104_MI200_OT1E8_CT1E8_APPLIED_HISTORY_V1";
cfg.budgetSeconds=0.1;
cfg.budgetSplit=struct('endToEnd',0.2,'mhe',0.08,'mpc',0.1,'overhead',0.02);
cfg.runtimeProfileId="E2E200_MHE80_MPC100_OH20";
cfg.failMax=5; cfg.vxFloor=0.3; cfg.rtiSubsteps=2;
cfg.terminalSpeedQuantum=0.05;
cfg.captureQpSnapshots=false; cfg.qpSnapshotSlowSeconds=0.1;
cfg.latencyCompEnabled=true;
cfg.meta=struct('classification',"INDEPENDENT_FUSION_MPC", ...
    'weight_source',"CURRENT_PAPER_AND_SEALED_CONFIGURATION", ...
    'residual_reservation_rad',margin,'conclusion_allowed',false);
end