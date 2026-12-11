function mhe_joint_sfun(block)
%MHE_JOINT_SFUN Sensor-only wrapper; staged updates are idempotent.
% Dialogs: cfg, scfg, path, refCfg. Inputs: sync12, arrived-only batch.
block.NumDialogPrms=4;
block.DialogPrmsTunable=repmat({'Nontunable'},1,4);
cfg=block.DialogPrm(1).Data; scfg=block.DialogPrm(2).Data;
s=mhe_joint_output_schema(); b=sensor_mhe_batch_schema(scfg);
block.NumInputPorts=2; block.NumOutputPorts=2;
block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
widths=[12,b.width]; outs=[s.estimateWidth,s.diagnosticWidth];
for i=1:2
    block.InputPort(i).Dimensions=widths(i);
    block.InputPort(i).DirectFeedthrough=true;
    block.InputPort(i).SamplingMode='Sample';
    block.OutputPort(i).Dimensions=outs(i);
    block.OutputPort(i).SamplingMode='Sample';
end
block.SampleTimes=[cfg.Tsync,0]; block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('PostPropagationSetup',@post);
block.RegBlockMethod('InitializeConditions',@init);
block.RegBlockMethod('Outputs',@output);
block.RegBlockMethod('Update',@update);
end

function post(block)
cfg=block.DialogPrm(1).Data; s=mhe_joint_output_schema();
m=mhe_joint_runtime("init",cfg); v=mhe_joint_runtime("pack",cfg,m);
d=[numel(v),numel(v),s.estimateWidth,s.diagnosticWidth,1];
names={'committed','pending','estimate','diagnostic','cachedTime'};
block.NumDworks=5;
for i=1:5
    block.Dwork(i).Name=names{i}; block.Dwork(i).Dimensions=d(i);
    block.Dwork(i).DatatypeID=0; block.Dwork(i).Complexity='Real';
    block.Dwork(i).UsedAsDiscState=i==1;
end
end

function init(block)
cfg=block.DialogPrm(1).Data;
m=mhe_joint_runtime("init",cfg); v=mhe_joint_runtime("pack",cfg,m);
block.Dwork(1).Data=v; block.Dwork(2).Data=v;
block.Dwork(3).Data=zeros(block.Dwork(3).Dimensions,1);
block.Dwork(4).Data=zeros(block.Dwork(4).Dimensions,1);
block.Dwork(5).Data=-1;
end

function output(block)
t=block.CurrentTime;
if abs(block.Dwork(5).Data-t)>1e-10
    cfg=block.DialogPrm(1).Data;
    m=mhe_joint_runtime("unpack",cfg,block.Dwork(1).Data);
    [m,e,d]=mhe_joint_runtime("step",cfg,m,t, ...
        block.InputPort(1).Data,block.InputPort(2).Data, ...
        block.DialogPrm(3).Data,block.DialogPrm(4).Data,block.DialogPrm(2).Data);
    block.Dwork(2).Data=mhe_joint_runtime("pack",cfg,m);
    block.Dwork(3).Data=e; block.Dwork(4).Data=d; block.Dwork(5).Data=t;
end
block.OutputPort(1).Data=block.Dwork(3).Data;
block.OutputPort(2).Data=block.Dwork(4).Data;
end

function update(block)
block.Dwork(1).Data=block.Dwork(2).Data;
end
