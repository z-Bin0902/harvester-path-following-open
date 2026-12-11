function residual_controller_sfun(block)
%RESIDUAL_CONTROLLER_SFUN B1 residual fusion controller; cached Outputs, once-per-tick Update.
% Dialog: residual bundle. Inputs: sensor sync (12), MHE estimate (15).
% Outputs: command (1), controller diagnostic (30), residual trace.
block.NumDialogPrms=1; block.DialogPrmsTunable={'Nontunable'};
c=block.DialogPrm(1).Data; ix=residual_runtime("trace_index",c);
assert(c.mpc.Ts==c.fusion.Ts && c.mhe.Tsync==c.mpc.Ts && c.sensor.Tsync==c.mpc.Ts && ...
    c.reference.Ts==c.mpc.Ts,'PFCS:ResidualB1:SampleTime','All chain sample times must match.');
block.NumInputPorts=2; block.NumOutputPorts=3;
block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
widths=[12,15]; outputs=[1,30,ix.width];
for k=1:2
    block.InputPort(k).Dimensions=widths(k); block.InputPort(k).DirectFeedthrough=true;
    block.InputPort(k).SamplingMode='Sample';
end
for k=1:3
    block.OutputPort(k).Dimensions=outputs(k); block.OutputPort(k).SamplingMode='Sample';
end
block.SampleTimes=[c.mpc.Ts,0]; block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('PostPropagationSetup',@post);
block.RegBlockMethod('InitializeConditions',@initialize);
block.RegBlockMethod('Outputs',@output); block.RegBlockMethod('Update',@update);
end

function post(b)
c=b.DialogPrm(1).Data; ix=residual_runtime("trace_index",c);
v=residual_runtime("pack",c,residual_runtime("init",c));
widths=[numel(v),numel(v),31+ix.width,1];
names={'committed','pending','cached_outputs','cached_time'}; b.NumDworks=4;
for k=1:4
    b.Dwork(k).Name=names{k}; b.Dwork(k).Dimensions=widths(k);
    b.Dwork(k).DatatypeID=0; b.Dwork(k).Complexity='Real'; b.Dwork(k).UsedAsDiscState=k==1;
end
end

function initialize(b)
c=b.DialogPrm(1).Data; v=residual_runtime("pack",c,residual_runtime("init",c));
b.Dwork(1).Data=v; b.Dwork(2).Data=v;
b.Dwork(3).Data=zeros(b.Dwork(3).Dimensions,1); b.Dwork(4).Data=-inf;
end

function output(b)
if abs(b.CurrentTime-b.Dwork(4).Data)>1e-10
    c=b.DialogPrm(1).Data; m=residual_runtime("unpack",c,b.Dwork(1).Data);
    [m,u,d,f]=residual_runtime("step",c,m,b.CurrentTime,b.InputPort(1).Data,b.InputPort(2).Data);
    b.Dwork(2).Data=residual_runtime("pack",c,m);
    b.Dwork(3).Data=[u;d;f]; b.Dwork(4).Data=b.CurrentTime;
end
v=b.Dwork(3).Data;
b.OutputPort(1).Data=v(1); b.OutputPort(2).Data=v(2:31); b.OutputPort(3).Data=v(32:end);
end

function update(b)
b.Dwork(1).Data=b.Dwork(2).Data;
end
