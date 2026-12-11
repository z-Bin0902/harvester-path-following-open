function runner_command(block)
% Reissue the physically applied command on its original absolute 5 Hz clock.
block.NumDialogPrms=1;
block.NumInputPorts=0;
block.NumOutputPorts=1;
block.OutputPort(1).Dimensions=1;
block.OutputPort(1).DatatypeID=0;
block.OutputPort(1).Complexity='Real';
block.SampleTimes=[0.2 0];
block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('Outputs',@emit);
end

function emit(b)
data=b.DialogPrm(1).Data;
idx=round((b.CurrentTime-data(1,1))/.2)+1;
assert(idx>=1 && idx<=size(data,1) && abs(data(idx,1)-b.CurrentTime)<1e-8);
b.OutputPort(1).Data=data(idx,2);
end
