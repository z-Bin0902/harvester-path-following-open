function mhe_mpc_measurement_sfun(block)
%MHE_MPC_MEASUREMENT_SFUN Causal state hand-off inside MHE-MPC.
%
% Inputs are Sensor/1 (12 synchronised fields) and the current MHE output.
% Output is the 12-field measurement consumed by the unchanged MPC core.

setup(block);
end

function setup(block)
block.NumDialogPrms = 2;
block.DialogPrmsTunable = {'Nontunable', 'Nontunable'};
mcfg = block.DialogPrm(1).Data;
scfg = block.DialogPrm(2).Data;
schema = mhe_output_schema("schema", mcfg.stateCount);
if mcfg.stateCount ~= 6 || ~isscalar(scfg.Tsync) || ...
        ~isfinite(scfg.Tsync) || scfg.Tsync <= 0
    error('PFCS:MheMpcFusionSfun:Configuration', ...
        'MHE-MPC requires a six-state MHE and a positive synchronisation period.');
end
fusionGeometry(mcfg); % Validate the declared MHE-to-control-point station.

block.NumInputPorts = 2;
block.NumOutputPorts = 1;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions = 12;
block.InputPort(1).DirectFeedthrough = true;
block.InputPort(1).SamplingMode = 'Sample';
block.InputPort(2).Dimensions = schema.estimateWidth;
block.InputPort(2).DirectFeedthrough = true;
block.InputPort(2).SamplingMode = 'Sample';
block.OutputPort(1).Dimensions = 12;
block.OutputPort(1).SamplingMode = 'Sample';
block.SampleTimes = [scfg.Tsync 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('Outputs', @doOutputs);
end

function doOutputs(block)
mcfg = block.DialogPrm(1).Data;
fused = mhe_mpc_measurement_fusion(block.InputPort(1).Data, ...
    block.InputPort(2).Data, mcfg.stateCount, fusionGeometry(mcfg));
block.OutputPort(1).Data = fused;
end

function geometry = fusionGeometry(mcfg)
if ~isstruct(mcfg) || ~isscalar(mcfg) || ~isfield(mcfg, 'xRef') || ...
        ~isnumeric(mcfg.xRef) || ~isreal(mcfg.xRef) || ...
        ~isscalar(mcfg.xRef) || ~isfinite(mcfg.xRef)
    error('PFCS:MheMpcFusionSfun:Geometry', ...
        'MHE configuration must declare a finite structural xRef station.');
end
refCfg = reference_config();
geometry = struct( ...
    'mheReferenceX', double(mcfg.xRef), ...
    'mheReferenceY', 0.0, ...
    'controlPointX', double(refCfg.controlPointX), ...
    'controlPointY', double(refCfg.controlPointY));
end
