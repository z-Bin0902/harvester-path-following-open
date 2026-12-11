function rl_td3_controller_sfun(block)
%RL_TD3_CONTROLLER_SFUN Deploy a trained TD3 policy on the controller bus.
%
% Dialog parameters: TD3 agent, path, reference configuration, RL profile.
% Input: Sensor/1 (12); outputs: rear-steer command and a 30-field
% analysis diagnostic compatible with PFCS metrics.  Fields that belong
% only to the MPC/QP implementation are declared as zero / not applicable;
% this controller does not expose a solver or a fallback path.

setup(block);
end

function setup(block)
block.NumDialogPrms = 4;
block.DialogPrmsTunable = repmat({'Nontunable'}, 1, 4);
cfg = block.DialogPrm(4).Data;
if ~isstruct(cfg) || ~isfield(cfg, 'Ts') || cfg.Ts <= 0
    error('PFCS:RLTD3Controller:Configuration', ...
        'RL TD3 controller requires a positive declared sample time.');
end
block.NumInputPorts = 1;
block.NumOutputPorts = 2;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions = 12;
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode = 'Sample';
block.OutputPort(1).Dimensions = 1;
block.OutputPort(1).SamplingMode = 'Sample';
block.OutputPort(2).Dimensions = 30;
block.OutputPort(2).SamplingMode = 'Sample';
block.SampleTimes = [cfg.Ts 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('PostPropagationSetup', @postPropSetup);
block.RegBlockMethod('InitializeConditions', @initializeConditions);
block.RegBlockMethod('Outputs', @outputs);
block.RegBlockMethod('Update', @update);
end

function postPropSetup(block)
block.NumDworks = 6;
block.Dwork(1).Name = 'reference_state';
block.Dwork(1).Dimensions = 4; % [initialized;sPrev;suspect;latched]
block.Dwork(1).UsedAsDiscState = true;
block.Dwork(2).Name = 'reference_state_pending';
block.Dwork(2).Dimensions = 4;
block.Dwork(2).UsedAsDiscState = false;
block.Dwork(3).Name = 'action_committed';
block.Dwork(3).Dimensions = 1;
block.Dwork(3).UsedAsDiscState = true;
block.Dwork(4).Name = 'action_pending';
block.Dwork(4).Dimensions = 1;
block.Dwork(4).UsedAsDiscState = false;
block.Dwork(5).Name = 'last_policy_evaluation_time';
block.Dwork(5).Dimensions = 1;
block.Dwork(5).UsedAsDiscState = false;
block.Dwork(6).Name = 'inference_time_pending';
block.Dwork(6).Dimensions = 1;
block.Dwork(6).UsedAsDiscState = false;
for k = 1:6
    block.Dwork(k).DatatypeID = 0;
    block.Dwork(k).Complexity = 'Real';
end
end

function initializeConditions(block)
block.Dwork(1).Data = [0; 0; 0; 0];
block.Dwork(2).Data = [0; 0; 0; 0];
block.Dwork(3).Data = 0.0;
block.Dwork(4).Data = 0.0;
block.Dwork(5).Data = -inf;
block.Dwork(6).Data = 0.0;
end

function outputs(block)
agent = block.DialogPrm(1).Data;
path = block.DialogPrm(2).Data;
refCfg = block.DialogPrm(3).Data;
cfg = block.DialogPrm(4).Data;
state = unpackReferenceState(block.Dwork(1).Data);
[observation, refOut, nextState, enabled] = rl_td3_observation( ...
    block.InputPort(1).Data, path, state, refCfg, cfg);
currentTime = double(block.CurrentTime);
isNewPolicyTick = ~isfinite(block.Dwork(5).Data) || ...
    abs(currentTime - block.Dwork(5).Data) > ...
    1e-12 * max(1.0, abs(currentTime));
if ~isNewPolicyTick
    action = block.Dwork(4).Data;
    inferenceTimeS = block.Dwork(6).Data;
else
    if enabled && refOut.refValid > 0.5
        inferenceTimer = tic;
        requestedAction = rl_td3_select_action(agent, observation, cfg);
        inferenceTimeS = toc(inferenceTimer);
    else
        requestedAction = 0.0;
        inferenceTimeS = 0.0;
    end
    action = rl_td3_limit_action(requestedAction, ...
        block.Dwork(3).Data, cfg);
    block.Dwork(4).Data = action;
    block.Dwork(5).Data = currentTime;
    block.Dwork(6).Data = inferenceTimeS;
end
block.Dwork(2).Data = packReferenceState(nextState);
block.OutputPort(1).Data = action;
block.OutputPort(2).Data = analysisDiagnostic( ...
    refOut, enabled, action, inferenceTimeS);
end

function diagnostic = analysisDiagnostic(refOut, enabled, action, ...
        inferenceTimeS)
% Preserve the common controller-diagnostic field order so that the
% Analysis-only pfcs_metrics and pfcs_performance_series helpers can
% reconstruct tracking, steering and safety quantities for RL-TD3 without
% assigning MPC solver semantics to this policy.
diagnostic = zeros(30, 1);
diagnostic(1) = refOut.ey;
diagnostic(2) = refOut.ePsi;
diagnostic(3) = refOut.sStar;
if isfield(refOut, 'kappaRef') && isfinite(refOut.kappaRef)
    diagnostic(4) = refOut.kappaRef;
end
diagnostic(5) = refOut.refValid;
diagnostic(6) = 0;                    % no MPC nonlinear-mode selector
diagnostic(7) = 1;                    % policy evaluation: no solver status
diagnostic(8) = inferenceTimeS;       % policy inference, never MPC solve time
diagnostic(9) = 0;                    % no controller failure counter
diagnostic(10) = 0;                   % no controller fault
diagnostic(11) = double(enabled);     % synchronized Sensor/1 availability
diagnostic(13) = action;              % published rear-steer command
diagnostic(17) = 0;                   % terminal-cache status: not applicable
diagnostic(20) = 0;                   % QP time: not applicable
diagnostic(22) = 0;                   % QP iterations: not applicable
diagnostic(29) = 0;                   % iteration limit: not applicable
diagnostic(30) = 0;                   % fallback code: no fallback used
end

function update(block)
block.Dwork(1).Data = block.Dwork(2).Data;
block.Dwork(3).Data = block.Dwork(4).Data;
end

function state = unpackReferenceState(raw)
if raw(1) < 0.5
    state = [];
else
    state = struct('initialized', true, 'sPrev', raw(2), ...
        'suspectCount', raw(3), 'latchedInvalid', raw(4) > 0.5);
end
end

function raw = packReferenceState(state)
if isempty(state)
    raw = [0; 0; 0; 0];
else
    raw = [double(state.initialized); state.sPrev; state.suspectCount; ...
        double(state.latchedInvalid)];
end
end
