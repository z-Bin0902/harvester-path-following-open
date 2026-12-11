function dualtrack_plant_sfun(block)
% Parameters: private vehicle vector, initial state, sample period, integrator step.
block.NumDialogPrms=4; block.NumInputPorts=2; block.NumOutputPorts=3;
block.SetPreCompInpPortInfoToDynamic; block.SetPreCompOutPortInfoToDynamic;
for k=1:2
    block.InputPort(k).DatatypeID=0;block.InputPort(k).DirectFeedthrough=true;
end
block.InputPort(1).Dimensions=2;block.InputPort(2).Dimensions=8;
for k=1:3
    block.OutputPort(k).DatatypeID=0;
end
block.OutputPort(1).Dimensions=10;block.OutputPort(2).Dimensions=8;block.OutputPort(3).Dimensions=10;
block.SampleTimes=[block.DialogPrm(3).Data,0];block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('PostPropagationSetup',@storage);
block.RegBlockMethod('InitializeConditions',@init);
block.RegBlockMethod('Outputs',@outputs);
block.RegBlockMethod('Update',@update);
end
function storage(b)
b.NumDworks=1;b.Dwork(1).Name='vehicleState';b.Dwork(1).Dimensions=10;
b.Dwork(1).DatatypeID=0;b.Dwork(1).Complexity='Real';b.Dwork(1).UsedAsDiscState=true;
end
function init(b)
b.Dwork(1).Data=b.DialogPrm(2).Data(:);
end
function outputs(b)
[x,y,d]=dualtrack_step(b.Dwork(1).Data,b.InputPort(1).Data,b.InputPort(2).Data,b.DialogPrm(1).Data,0,b.DialogPrm(4).Data);
b.OutputPort(1).Data=x;b.OutputPort(2).Data=y;b.OutputPort(3).Data=d;
end
function update(b)
b.Dwork(1).Data=dualtrack_step(b.Dwork(1).Data,b.InputPort(1).Data,b.InputPort(2).Data, ...
    b.DialogPrm(1).Data,b.DialogPrm(3).Data,b.DialogPrm(4).Data);
end
