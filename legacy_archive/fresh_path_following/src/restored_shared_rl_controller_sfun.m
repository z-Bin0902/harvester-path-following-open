function varargout=restored_shared_rl_controller_sfun(block,varargin)
% Same original history, observation and command decoder via shared evaluator.
% The staged operations are also exposed for tests without running a Plant.
if ischar(block) || isstring(block)
    switch string(block)
        case "init"
            varargout={struct('history',zeros(7,1),'pending',zeros(7,1), ...
                'last_tick',-inf,'cached',zeros(45,1))};
        case "outputs"
            varargout={stage(varargin{:})};
        case "commit"
            m=varargin{1}; m.history=m.pending; varargout={m};
        otherwise
            error('PFCS:RestoredRL:Operation','Unknown staged operation.');
    end
    return
end
block.NumDialogPrms=4;
block.DialogPrmsTunable=repmat({'Nontunable'},1,4);
block.NumInputPorts=1; block.NumOutputPorts=3;
block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions=12; block.InputPort(1).DirectFeedthrough=true;
block.InputPort(1).SamplingMode='Sample';
widths=[1,30,14];
for k=1:3
    block.OutputPort(k).Dimensions=widths(k);
    block.OutputPort(k).SamplingMode='Sample';
end
block.SampleTimes=[block.DialogPrm(4).Data.Ts,0];
block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('PostPropagationSetup',@postProp);
block.RegBlockMethod('InitializeConditions',@initialize);
block.RegBlockMethod('Outputs',@outputs);
block.RegBlockMethod('Update',@update);
end

function postProp(b)
b.NumDworks=4;
names={'committed_history','pending_history','last_tick','cached_outputs'};
widths=[7,7,1,45];
for k=1:4
    b.Dwork(k).Name=names{k}; b.Dwork(k).Dimensions=widths(k);
    b.Dwork(k).DatatypeID=0; b.Dwork(k).Complexity='Real';
    b.Dwork(k).UsedAsDiscState=k==1;
end
end

function initialize(b)
m=restored_shared_rl_controller_sfun("init");
b.Dwork(1).Data=m.history; b.Dwork(2).Data=m.pending;
b.Dwork(3).Data=m.last_tick; b.Dwork(4).Data=m.cached;
end

function outputs(b)
m=struct('history',b.Dwork(1).Data,'pending',b.Dwork(2).Data, ...
    'last_tick',b.Dwork(3).Data,'cached',b.Dwork(4).Data);
m=stage(m,b.CurrentTime,b.InputPort(1).Data,b.DialogPrm(1).Data, ...
    b.DialogPrm(2).Data,b.DialogPrm(3).Data);
b.Dwork(2).Data=m.pending; b.Dwork(3).Data=m.last_tick; b.Dwork(4).Data=m.cached;
b.OutputPort(1).Data=m.cached(1); b.OutputPort(2).Data=m.cached(2:31);
b.OutputPort(3).Data=m.cached(32:45);
end

function m=stage(m,time,sensor,policy,path,refCfg)
if isfinite(m.last_tick) && abs(time-m.last_tick)<=1e-10, return; end
watch=tic;
p=fusion_shared_rl_policy("evaluate",policy,sensor,path,refCfg,m.history);
elapsed=toc(watch);
assert(p.valid,'PFCS:RestoredRL:NonfiniteActor','Nonfinite frozen Actor output.');
d=zeros(30,1); r=p.reference;
d(1:5)=[r.ey;r.ePsi;r.sStar;r.kappaRef;r.refValid];
d(7)=1; d(8)=elapsed*double(p.enabled && p.reference_valid);
d(11)=p.enabled; d(13)=p.command_rad;
m.pending=p.provisional_history; m.last_tick=time;
m.cached=[p.command_rad;d;p.observation;p.normalized_action;p.command_rad];
end

function update(b)
b.Dwork(1).Data=b.Dwork(2).Data;
end
