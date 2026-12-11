function residual_command_sfun(block)
%RESIDUAL_COMMAND_SFUN Opt-in RL residual block after the MHE-ANMPC (B1R).
% Dialog: residual bundle built by fixed_mpc_scenario_runner (shadow.residual).
% Inputs: 1 sensor sync (12), 2 joint MHE estimate (15), 3 ANMPC base
% command (1), 4 ANMPC diagnostic (30). Outputs: 1 command, 2 residual trace.
% Cached Outputs, once-per-tick Update; see residual_command_runtime.
block.NumDialogPrms=1; block.DialogPrmsTunable={'Nontunable'};
c=block.DialogPrm(1).Data; ix=residual_command_runtime("trace_index",c);
assert(abs(c.refCfg.Ts-c.Ts)<=1e-12 && ix.width==c.traceWidth, ...
    'PFCS:Residual:Setup','Residual sample time or trace width does not match its bundle.');
block.NumInputPorts=4; block.NumOutputPorts=2;
block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
widths=[12,mhe_joint_output_schema().estimateWidth,1,30];
for k=1:4
    block.InputPort(k).Dimensions=widths(k); block.InputPort(k).DirectFeedthrough=true;
    block.InputPort(k).SamplingMode='Sample';
end
outputs=[1,ix.width];
for k=1:2
    block.OutputPort(k).Dimensions=outputs(k); block.OutputPort(k).SamplingMode='Sample';
end
block.SampleTimes=[c.Ts,0]; block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('PostPropagationSetup',@post);
block.RegBlockMethod('InitializeConditions',@initialize);
block.RegBlockMethod('Outputs',@output); block.RegBlockMethod('Update',@update);
end

function post(b)
c=b.DialogPrm(1).Data; ix=residual_command_runtime("trace_index",c);
v=residual_command_runtime("pack",c,residual_command_runtime("init",c));
widths=[numel(v),numel(v),1+ix.width,1];
names={'committed','pending','cached_outputs','cached_time'}; b.NumDworks=4;
for k=1:4
    b.Dwork(k).Name=names{k}; b.Dwork(k).Dimensions=widths(k);
    b.Dwork(k).DatatypeID=0; b.Dwork(k).Complexity='Real'; b.Dwork(k).UsedAsDiscState=k==1;
end
end

function initialize(b)
c=b.DialogPrm(1).Data; v=residual_command_runtime("pack",c,residual_command_runtime("init",c));
b.Dwork(1).Data=v; b.Dwork(2).Data=v;
b.Dwork(3).Data=zeros(b.Dwork(3).Dimensions,1); b.Dwork(4).Data=-inf;
end

function output(b)
if abs(b.CurrentTime-b.Dwork(4).Data)>1e-10
    c=b.DialogPrm(1).Data; m=residual_command_runtime("unpack",c,b.Dwork(1).Data);
    [m,u,tr]=residual_command_runtime("step",c,m,b.CurrentTime,b.InputPort(1).Data, ...
        b.InputPort(2).Data,b.InputPort(3).Data,b.InputPort(4).Data);
    b.Dwork(2).Data=residual_command_runtime("pack",c,m);
    b.Dwork(3).Data=[u;tr]; b.Dwork(4).Data=b.CurrentTime;
end
v=b.Dwork(3).Data;
b.OutputPort(1).Data=v(1); b.OutputPort(2).Data=v(2:end);
end

function update(b)
b.Dwork(1).Data=b.Dwork(2).Data;
end
