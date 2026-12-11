function mhe_sfun_test_source(block)
%MHE_SFUN_TEST_SOURCE Test-only fixed-rate source for causal MHE batches.
setup(block);
end

function setup(block)
block.NumDialogPrms = 3;
block.DialogPrmsTunable = repmat({'Nontunable'}, 1, 3);
rows = block.DialogPrm(1).Data;
commands = block.DialogPrm(2).Data;
Tsync = block.DialogPrm(3).Data;
if ~isnumeric(rows) || ~isreal(rows) || isempty(rows) || ...
        ~isnumeric(commands) || ~isreal(commands) || ...
        numel(commands) ~= size(rows, 1) || ~isscalar(Tsync) || ...
        ~isfinite(Tsync) || Tsync <= 0
    error('PFCS:MHESfunTestSource:Dialog', ...
        'rows, commands and Tsync do not satisfy the test-source contract.');
end
block.NumInputPorts = 0;
block.NumOutputPorts = 2;
block.SetPreCompOutPortInfoToDynamic;
block.OutputPort(1).Dimensions = size(rows, 2);
block.OutputPort(2).Dimensions = 1;
block.SampleTimes = [Tsync 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('Outputs', @doOutputs);
block.RegBlockMethod('Terminate', @(~) []);
end

function doOutputs(block)
rows = block.DialogPrm(1).Data;
commands = block.DialogPrm(2).Data;
Tsync = block.DialogPrm(3).Data;
index = round(block.CurrentTime / Tsync) + 1;
if index < 1 || index > size(rows, 1)
    error('PFCS:MHESfunTestSource:Tick', ...
        'Simulation time is outside the supplied test sequence.');
end
block.OutputPort(1).Data = rows(index, :).';
block.OutputPort(2).Data = commands(index);
end