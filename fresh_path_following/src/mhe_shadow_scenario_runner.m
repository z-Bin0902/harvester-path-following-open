function run = mhe_shadow_scenario_runner(path, vxRef, loadId, ...
    sensorProfile, seed, initialErrors, plantOverride, tEnd, mode)
%MHE_SHADOW_SCENARIO_RUNNER Plant-Known Fixed-MPC plus online MHE shadow.
%
%   run = mhe_shadow_scenario_runner(path,vxRef,loadId,sensorProfile, ...
%       seed,initialErrors,plantOverride,tEnd)
%   run = mhe_shadow_scenario_runner(...,tEnd,mode)
%
% mode is M0 by default and may be M0/M1/M2/M4. The wrapper enables the
% optional shadow branch of fixed_mpc_scenario_runner. Fixed-MPC retains
% sole command authority; MHE receives arrived Sensor measurements and the
% applied command, and all MHE signals terminate in Analysis logs.
%
%   mhe_shadow_scenario_runner("reset")
%
% closes the same private persistent harness owned by the Fixed runner.

if nargin == 1 && isTextScalar(path) && strcmpi(string(path), "reset")
    run = fixed_mpc_scenario_runner("reset");
    return;
end
if nargin == 8
    mode = "M0";
elseif nargin ~= 9
    error('PFCS:MheShadowRunner:InputCount', ...
        'Eight scenario inputs plus an optional mode are required.');
end

shadowOptions.enabled = true;
shadowOptions.mode = mode;
run = fixed_mpc_scenario_runner(path, vxRef, loadId, sensorProfile, ...
    seed, initialErrors, plantOverride, tEnd, [], shadowOptions);
end

function tf = isTextScalar(value)
tf = (ischar(value) && isrow(value)) || ...
    (isstring(value) && isscalar(value));
end