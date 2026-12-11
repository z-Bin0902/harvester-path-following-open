function joint_rl_sfun(block)
%RL_TD3_PREVIEW_CONTROLLER_SFUN Independent TD3; no MPC or truth input.
% Outputs: physical command; unchanged Analysis diag30; trace [obs12;a;u].
block.NumDialogPrms = 4;
block.DialogPrmsTunable = repmat({'Nontunable'}, 1, 4);
block.NumInputPorts = 1;
block.NumOutputPorts = 3;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions = 12;
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode = 'Sample';
widths = [1, 30, block.DialogPrm(4).Data.observation_dimension+2];
for k = 1:3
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
widths = [7, 7, 1, b.DialogPrm(4).Data.observation_dimension+33];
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
b.Dwork(4).Data = zeros(b.DialogPrm(4).Data.observation_dimension+33,1);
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
    [obs,ref,state,enabled] = dense_runtime_observation( ...
        sensor,path,state,refCfg,cfg,h(5),h(6),h(7)>0.5);
    valid=enabled && ref.refValid>.5;
    native=0; watch=tic;
    if valid, native=double(extractdata(predict(policy.actor,dlarray(single(obs),'CB')))); end
    learner=joint_learner();
    a=learner.request(b.CurrentTime,obs,ref.sStar,ref.ey,valid,double(valid),h(5),native);
    [u,a]=rl_td3_preview_action(a,h(5),cfg); learner.issued(b.CurrentTime,u);
    inference=toc(watch);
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
    b.Dwork(4).Data = [u;diag;obs;a;u];
end
cached = b.Dwork(4).Data;
b.OutputPort(1).Data = cached(1);
b.OutputPort(2).Data = cached(2:31);
b.OutputPort(3).Data = cached(32:end);
end

function update(b)
learner=joint_learner(); learner.commit(b.CurrentTime);
b.Dwork(1).Data = b.Dwork(2).Data;
end
