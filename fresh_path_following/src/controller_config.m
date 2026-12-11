function ccfg = controller_config()
%CONTROLLER_CONFIG Declared independent Fixed-MPC configuration.
%
% User-confirmed decisions (updated 2026-08-22 for the 5 Hz re-scope):
% command limit 32 deg; predicted actuator angle hard limit 33 deg
% (virtual-wheel physical envelope) and slew 16 deg/s (3.2 deg per 0.2 s
% tick); kappa-triggered hard switch (kappa_switch = 0.08 1/m, lookahead
% 2.0 s); Np = Nc = 13 with no move blocking; quadprog within the 200 ms
% E2E split above; known-latency kinematic forward push; the tuning
% protocol tunes the Fixed weights once on Plant-Known nominal scenarios.
% Model parameters do not live in this structure: Fixed-MPC receives a
% Plant-t=0 snapshot per scenario and freezes it for the complete run.
%
% The weights below are FROZEN_AFTER_TUNING_SET: they are the single
% permitted outcome of that protocol, executed once on the Plant-Known
% nominal TUNING_SET.  MHE-ANMPC carries a numerically equal copy in its
% independent configuration; no runtime controller implementation is
% shared. Freezing them here does NOT constitute the project-level freeze.

ccfg.meta.gate = "G08";
ccfg.meta.parameter_source = "USER_CONFIRMED_G08_2026_07_27";
ccfg.meta.weight_status = "FROZEN_AFTER_TUNING_SET";
ccfg.meta.conclusion_allowed = false;

% Weight-freeze provenance (2026-08-23, 5 Hz era). The selection was
% produced by run_fixed_mpc_weight_tuning on the V2_5HZ manifest made
% durable before the first simulation: six predeclared candidates x nine
% Plant-Known nominal scenarios (straight / turn_right_R52 / s_bend_R52_I10
% x 0.8 / 1.25 / 2.0 m/s, SENS-IDEAL-SYNC, empty, rho_Calpha = 1,
% ey0 = +0.4 m, first master seed) at the 0.2 s tick, 54/54 executions
% COMPLETED, 0 failed, all candidates feasible. Candidate W02 won the
% predeclared lexicographic rule (worst Truth e_y RMSE first), changing
% only rDu 50 -> 12.5 relative to the carried 0.1 s-era set. The hashes
% below are emitted by pfcs_controller_config_fingerprint, whose meta
% subtree is excluded, so this provenance block cannot alter them.
ccfg.meta.frozen_tuning_set_id = "FIXED_MPC_PK_NOMINAL_WEIGHT_TUNING_V2_5HZ";
ccfg.meta.frozen_candidate_id = "W02";
ccfg.meta.frozen_weight_set_hash = ...
    "34ef21769eb1cb16e6e3a3f808f82ef771fb68da07c599fb72a32909cda0d54d";
ccfg.meta.frozen_controller_config_hash = ...
    "b7db9a6180e7df2c18536e644d3f0c75bb06b217424846c530218873be559047";
ccfg.meta.frozen_nonweight_config_hash = ...
    "7261b025acc65c18fc42948b72dc7d096da985724bcd9dfb233ff8157d044453";
ccfg.meta.frozen_solver_profile_hash = ...
    "a2f91d0271c962aeaf0e89c0eccf86e6638d39f2d5d8be5fddf9d76586a87041";
ccfg.meta.frozen_evidence_dir = ...
    "results/fixed_mpc_weight_tuning/run_20260823_003513_362";
ccfg.meta.frozen_at_local = "2026-08-23";
ccfg.meta.frozen_scope = ...
    "G08 shared MPC weights only (5 Hz era); project freeze remains G12A";

% Paper-aligned five-state model, approved 2026-09-10.
% Historical freeze hashes above identify the previous six-state baseline.
ccfg.predictionModelId = "PAPER_FIVE_STATE_SATURATED_FIRST_ORDER_RK4_V1";
ccfg.actuatorTau = 0.5;             % nominal paper design value, not Plant truth
ccfg.frenetDenominatorFloor = 0.1;
ccfg.meta.model_status = "IMPLEMENTED_PENDING_VALIDATION";
ccfg.Ts = 0.2;                     % controller tick [s] (= G06/G07), 5 Hz
ccfg.Np = 13;                      % prediction horizon (USER, 5 Hz re-scope:
                                   % 13 steps x 0.2 s = 2.6 s, close to the
                                   % 0.1 s-era 25 x 0.1 s = 2.5 s horizon)
% Move blocking removed 2026-07-25. Every predicted ZOH transition is one
% tick apart, so the strict slew limit allows only rateMax*Ts = 3.2 deg per
% transition; 13 free moves restore a horizon travel of 41.6 deg, which
% still covers the 40 deg the 5.2 m limit turn needs. The QP grows to
% Nc+3 = 16 variables.
ccfg.Nc = 13;                      % free moves (one per predicted step)
ccfg.moveBlocks = ones(1, 13);

% Input constraints (USER 2026-07-25).
ccfg.uMax = deg2rad(32.0);         % command limit [rad]
ccfg.rateMax = deg2rad(16.0);      % command/actuator slew [rad/s]
% Physical angle/rate envelopes are hard in the five-state prediction.
% The first two legacy slack slots are fixed at zero; only e_y is soft.
ccfg.deltaSoftMax = deg2rad(33.0); % virtual-wheel physical envelope
ccfg.eySoftMax = 1.5;              % [m] (hard 2.0 m is Reference fail)

% Hard-switch trigger (USER): reference curvature only, so both chains
% switch on the same road section.
ccfg.kappaSwitch = 0.08;           % [1/m]
ccfg.lookaheadTime = 2.0;          % [s]

% Weights: frozen set W02 of the FIXED_MPC_PK_NOMINAL_WEIGHT_TUNING_V2_5HZ
% TUNING_SET (5 Hz era, frozen 2026-08-23). Relative to the carried 0.1 s
% era set only rDu changed (50 -> 12.5); the other eight weights and every
% nonweight setting are unchanged, so nonweight_config_hash and
% solver_profile_hash are identical to the pre-tuning 5 Hz values.
ccfg.qEy = 25.0;
ccfg.qEpsi = 30.0;
ccfg.qVy = 0.5;
ccfg.qR = 4.0;
ccfg.qDelta = 1.0e-3;
ccfg.qDeltaDot = 1.0e-3;            % interval-average predicted steering rate
ccfg.rDu = 12.5;                   % TUNED W02 5 Hz (was 50.0)
ccfg.rTerminalInput = 50.0;        % Riccati input weight for terminal P
ccfg.slackWeight = 1.0e5;          % price per classwise shared slack

% Solver profile (5 Hz re-scope, 2026-08-22). Full 104-row QP retained
% (2*Nc + 6*Np at the 5 Hz settings): no constraint subsampling, scaling
% or slack reformulation. For active-set, MaxIterations counts working-set
% changes; any exitflag other than exactly 1 is rejected and enters the
% unchanged fail-loud fallback below.
ccfg.solver = "quadprog";
ccfg.solverAlgorithm = "active-set";
ccfg.solverMaxIterations = 200;
ccfg.solverOptimalityTolerance = 1e-8;
ccfg.solverConstraintTolerance = 1e-8;
ccfg.warmStartRuleId = "WS_SHIFT_PROJECT_SLACK_V1";
ccfg.coldStartRuleId = "COLD_ZERO_PROJECT_SLACK_V1";
ccfg.iterationLimitPolicyId = "ITER_GE_MI_REJECT_AND_FALLBACK";
ccfg.fallbackRuleId = "SHIFT_PLAN_FAILMAX_THEN_RATE_ZERO_FAULT";
ccfg.solverProfileId = ...
    "G08_AS_FULL104_MI200_OT1E-8_CT1E-8_WS_SHIFT_PROJECT_SLACK_V2";
ccfg.solverOptions = optimoptions('quadprog', ...
    'Algorithm', char(ccfg.solverAlgorithm), ...
    'Display', 'off', ...
    'MaxIterations', ccfg.solverMaxIterations, ...
    'OptimalityTolerance', ccfg.solverOptimalityTolerance, ...
    'ConstraintTolerance', ccfg.solverConstraintTolerance);
ccfg.solverStepTolerance = ccfg.solverOptions.StepTolerance;
ccfg.solverObjectiveLimit = ccfg.solverOptions.ObjectiveLimit;
ccfg.solverFullConstraintRows = 2 * ccfg.Nc + 6 * ccfg.Np;
ccfg.meta.solver_profile_id = ccfg.solverProfileId;
% End-to-end hard limit equals one controller tick at 5 Hz: 200 ms; the
% user-approved split (2026-08-22) allocates MHE 80 ms, the shared MPC core
% 100 ms, and 20 ms for marshalling, gating, fallback and command
% publication. The 80 ms MHE sub-budget covers both the observed stable
% solve (32-33 ms) and the first-window solve (~77 ms) from the 0.1 s-era
% acceptance; it must be re-verified at 5 Hz before G09 can advance.
ccfg.budgetSeconds = 0.100;
ccfg.budgetSplit = struct('endToEnd', 0.200, 'mhe', 0.080, ...
    'mpc', 0.100, 'overhead', 0.020);
% Runtime budget profile is versioned SEPARATELY from the solver profile:
% evidence produced under the earlier E2E100 split must not be confusable
% with evidence produced under this one.
ccfg.runtimeProfileId = "E2E200_MHE80_MPC100_OH20";
ccfg.meta.runtime_profile_id = ccfg.runtimeProfileId;

% Fallback (declared): on QP failure reuse the shifted previous plan for
% at most failMax consecutive ticks, then ramp the command to zero at the
% slew limit with the fault flag raised (fail-loud, logged by Analysis).
ccfg.failMax = 5;

% Model validity floor for the speed appearing in denominators.
ccfg.vxFloor = 0.30;               % [m/s]

% RTI (nonlinear-mode) rollout integration substeps per tick.
ccfg.rtiSubsteps = 2;

% Speed grid used when building the terminal-weight Riccati pair. The
% measured vx carries sensor noise, so an exact-match cache would miss on
% every tick and redundantly re-solve the DARE. Rounding vx onto this grid
% makes the cache hit while changing P negligibly; the 2026-07-27 audit
% measured a 98%+ hit ratio and sub-2.4 ms cache misses.
ccfg.terminalSpeedQuantum = 0.05;  % [m/s]

% Audit-only diagnostic switch. Formal controller calls leave this false;
% run_g08_controller_audit enables it to copy already-solved failure/slow
% QPs into an in-memory recorder for exact offline replay.
ccfg.captureQpSnapshots = false;
ccfg.qpSnapshotSlowSeconds = ccfg.budgetSeconds;

% Known-latency kinematic forward push (USER: enabled, both chains). The
% per-channel latency values come from sensor_config (declared UNVALIDATED
% typical values; zero-delay profiles push by zero automatically).
ccfg.latencyCompEnabled = true;
end
