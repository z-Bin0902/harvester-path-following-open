function rl_td3_mhe_state_controller_sfun(block)
%RL_TD3_MHE_STATE_CONTROLLER_SFUN Frozen independent Actor with causal MHE states.
% Outputs: physical command; unchanged Analysis diag30; trace [obs12;a;u].
block.NumDialogPrms = 5;
block.DialogPrmsTunable = repmat({'Nontunable'}, 1, 5);
block.NumInputPorts = 2;
block.NumOutputPorts = 4;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions = 12;
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode = 'Sample';
block.InputPort(2).Dimensions = 15;
block.InputPort(2).DirectFeedthrough = true;
block.InputPort(2).SamplingMode = 'Sample';
widths = [1, 30, 14, 25];
for k = 1:4
    block.OutputPort(k).Dimensions = widths(k);
    block.OutputPort(k).SamplingMode = 'Sample';
end
block.SampleTimes = [block.DialogPrm(4).Data.Ts 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('PostPropagationSetup', @postProp);
block.RegBlockMethod('InitializeConditions', @initialize);
block.RegBlockMethod('Outputs', @outputs);
block.RegBlockMethod('Update', @update);
end

function postProp(b)
b.NumDworks = 4;
names = {'committed_history','pending_history','last_tick','cached_outputs'};
widths = [7, 7, 1, 70];
for k = 1:4
    b.Dwork(k).Name = names{k};
    b.Dwork(k).Dimensions = widths(k);
    b.Dwork(k).DatatypeID = 0;
    b.Dwork(k).Complexity = 'Real';
    b.Dwork(k).UsedAsDiscState = k == 1;
end
end

function initialize(b)
b.Dwork(1).Data = zeros(7,1);
b.Dwork(2).Data = zeros(7,1);
b.Dwork(3).Data = -inf;
b.Dwork(4).Data = zeros(70,1);
end

function outputs(b)
if ~isfinite(b.Dwork(3).Data) || abs(b.CurrentTime-b.Dwork(3).Data) > 1e-10
    policy = b.DialogPrm(1).Data;
    path = b.DialogPrm(2).Data;
    refCfg = b.DialogPrm(3).Data;
    cfg = b.DialogPrm(4).Data;
    sensor = b.InputPort(1).Data;
    h = b.Dwork(1).Data;
    state = [];
    if h(1) > 0.5
        state = struct('initialized',true,'sPrev',h(2), ...
            'suspectCount',h(3),'latchedInvalid',h(4)>0.5);
    end
    [obs,ref,state,enabled] = rl_td3_preview_observation( ...
        sensor,path,state,refCfg,cfg,h(5),h(6),h(7)>0.5);
    rawObs = obs;
    [obs,usedMhe] = rl_td3_mhe_state_observation(obs,b.InputPort(2).Data,cfg,b.DialogPrm(5).Data);
    a = 0;
    inference = 0;
    if enabled && ref.refValid > 0.5
        watch = tic;
        a = double(extractdata(predict(policy.actor,dlarray(single(obs),'CB'))));
        if policy.UseExplorationPolicy
            a = a + cfg.learn.exploration_noise*randn;
        end
        inference = toc(watch);
    end
    [u,a] = rl_td3_preview_action(a,h(5),cfg);
    diag = zeros(30,1);
    diag(1:5) = [ref.ey;ref.ePsi;ref.sStar;ref.kappaRef;ref.refValid];
    diag(7) = 1;
    diag(8) = inference;
    diag(11) = enabled;
    diag(13) = u;
    next = h;
    if ~isempty(state)
        next(1:4) = [state.initialized;state.sPrev;state.suspectCount;state.latchedInvalid];
    end
    next(5:7) = [u;sensor(8);enabled];
    b.Dwork(2).Data = next;
    b.Dwork(3).Data = b.CurrentTime;
    b.Dwork(4).Data = [u;diag;obs;a;u;rawObs;obs;double(usedMhe)];
end
cached = b.Dwork(4).Data;
b.OutputPort(1).Data = cached(1);
b.OutputPort(2).Data = cached(2:31);
b.OutputPort(3).Data = cached(32:45);
b.OutputPort(4).Data = cached(46:70);
end

function update(b)
b.Dwork(1).Data = b.Dwork(2).Data;
end
