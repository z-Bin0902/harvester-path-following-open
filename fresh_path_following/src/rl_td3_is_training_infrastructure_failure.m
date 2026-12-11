function failure = rl_td3_is_training_infrastructure_failure(row)
%RL_TD3_IS_TRAINING_INFRASTRUCTURE_FAILURE Classify staged-run failures.
%   Policy-induced terminal outcomes such as REFERENCE_INVALID and
%   PLANT_INVALID remain valid high-fidelity learning experience. Only
%   execution failures that prevent reliable training progress contribute
%   to the consecutive-infrastructure-failure guard.

arguments
    row (1, 1) struct
end

executionStatus = string(row.execution_status);
terminationReason = string(row.termination_reason);
wallClockTimeout = logical(row.wall_clock_timeout);

failure = executionStatus == "FAILED" || wallClockTimeout || ...
    any(terminationReason == ["EXCEPTION", "WALL_CLOCK_TIMEOUT", ...
    "CONTROLLER_FAULT", "SENSOR_NEVER_ENABLED", ...
    "SIMULATION_STOPPED_EARLY"]);
end
