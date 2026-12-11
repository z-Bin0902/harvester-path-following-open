function run = mhe_mpc_scenario_runner(path, vxRef, loadId, sensorProfile, ...
        seed, initialErrors, plantOverride, tEnd, mode, runContext, estimatorProfile, plantVariant)
%MHE_MPC_SCENARIO_RUNNER Run the independent causal MHE-ANMPC controller.
%
% The externally visible Controller is a single MHE-ANMPC subsystem. It uses
% only Sensor/1 and arrived-only Sensor/3 data, commands Plant-Known, and
% keeps the Fixed-MPC source/configuration untouched for comparison. The
% default M4 mode estimates all four declared model gains.

if nargin == 1 && isTextScalar(path) && strcmpi(string(path), "reset")
    run = fixed_mpc_scenario_runner("reset");
    return;
end
if nargin < 9 || isempty(mode)
    mode = "M4";
end
options = struct();
options.enabled = true;
options.mode = mode;
options.controller_authority = "MHE_MPC";
if nargin<10, runContext=[]; end
if nargin>=11, options.estimator_profile=string(estimatorProfile); end
if nargin>=12 && ~isempty(plantVariant)
    run=fixed_mpc_scenario_runner(path,vxRef,loadId,sensorProfile,seed,initialErrors, ...
        plantOverride,tEnd,runContext,options,plantVariant);
    return;
end
run = fixed_mpc_scenario_runner(path, vxRef, loadId, sensorProfile, ...
    seed, initialErrors, plantOverride, tEnd, runContext, options);
end

function tf = isTextScalar(value)
tf = (ischar(value) && isrow(value)) || ...
    (isstring(value) && isscalar(value));
end
