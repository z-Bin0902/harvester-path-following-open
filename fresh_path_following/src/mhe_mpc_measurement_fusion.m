function [fused, source] = mhe_mpc_measurement_fusion(sensor, estimate, stateCount, geometry)
%MHE_MPC_MEASUREMENT_FUSION Form the MHE-MPC measurement for frozen MPC.
%
% The MHE-MPC controller is a single controller with an internal causal
% estimator.  Its MHE pose is carried at a fixed structural reference
% point, whereas the frozen MPC consumes the declared control-point pose
% [Xc,Yc,psi,vx,vy,r].  While the six-state MHE estimate is valid, this
% function first rotates the fixed, declared reference-point offset into
% G01 and then supplies the resulting control-point pose to the unchanged
% MPC core.  Steering calibration and GNSS transport fields remain the
% synchronised sensor values.  Before the MHE has a valid window, or after
% an MHE rejection, the controller uses the original sensor vector so
% control remains fail-closed and continuous.

if nargin < 4 || isempty(geometry)
    geometry = defaultGeometry();
end
geometry = validateGeometry(geometry);

if ~(isscalar(stateCount) && isnumeric(stateCount) && isreal(stateCount) && ...
        isfinite(stateCount) && stateCount == 6)
    error('PFCS:MheMpcFusion:StateCount', ...
        'MHE-MPC requires the declared six-state causal MHE output.');
end
if ~isnumeric(sensor) || ~isreal(sensor) || numel(sensor) ~= 12 || ...
        any(~isfinite(sensor(:)))
    error('PFCS:MheMpcFusion:Sensor', ...
        'sensor must be a finite real 12-element synchronised vector.');
end
schema = mhe_output_schema("schema", stateCount);
if ~isnumeric(estimate) || ~isreal(estimate) || ...
        numel(estimate) ~= schema.estimateWidth
    error('PFCS:MheMpcFusion:EstimateWidth', ...
        'estimate does not satisfy the declared MHE estimate width.');
end

sensor = double(sensor(:));
estimate = double(estimate(:));
if estimate(schema.estimate.schemaCode) ~= schema.schema_code
    error('PFCS:MheMpcFusion:SchemaCode', ...
        'estimate has an unknown MHE output schema code.');
end
valid = estimate(schema.estimate.valid);
if ~isscalar(valid) || ~isfinite(valid) || ~ismember(valid, [0, 1])
    error('PFCS:MheMpcFusion:Valid', ...
        'estimate valid must be a finite logical 0 or 1.');
end

fused = sensor;
source = "SENSOR";
if sensor(1) > 0.5 && valid > 0.5
    xHat = estimate(schema.estimate.xHat);
    if any(~isfinite(xHat))
        error('PFCS:MheMpcFusion:ValidEstimate', ...
            'A valid MHE estimate must contain finite six-state data.');
    end
    [Xc, Yc] = controlPointFromMhePose(xHat, geometry);
    fused(2:7) = [Xc; Yc; xHat(3:6)];
    source = "MHE";
end
end

function geometry = defaultGeometry()
%DEFAULTGEOMETRY Compatibility geometry for the public three-input entry.
% The runtime S-function passes its declared MHE station explicitly.  The
% public function preserves its former three-input call signature by using
% the same canonical G06/G07 structural stations.
refCfg = reference_config();
scfg = sensor_config("SENS-NOISY-SYNC");
geometry = struct( ...
    'mheReferenceX', scfg.xRef, ...
    'mheReferenceY', 0.0, ...
    'controlPointX', refCfg.controlPointX, ...
    'controlPointY', refCfg.controlPointY);
end

function geometry = validateGeometry(geometry)
names = {'mheReferenceX', 'mheReferenceY', ...
    'controlPointX', 'controlPointY'};
if ~isstruct(geometry) || ~isscalar(geometry) || ...
        ~all(isfield(geometry, names))
    error('PFCS:MheMpcFusion:Geometry', ...
        'geometry must declare the MHE and control-point planar stations.');
end
for k = 1:numel(names)
    value = geometry.(names{k});
    if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ...
            ~isfinite(value)
        error('PFCS:MheMpcFusion:Geometry', ...
            'geometry.%s must be a finite real scalar.', names{k});
    end
    geometry.(names{k}) = double(value);
end
end

function [Xc, Yc] = controlPointFromMhePose(xHat, geometry)
% xHat(1:2) is the MHE structural-point pose in G01.  Both stations are
% rigidly fixed in the body frame, so the offset must rotate with psi.
dx = geometry.controlPointX - geometry.mheReferenceX;
dy = geometry.controlPointY - geometry.mheReferenceY;
cpsi = cos(xHat(3));
spsi = sin(xHat(3));
Xc = xHat(1) + dx * cpsi - dy * spsi;
Yc = xHat(2) + dx * spsi + dy * cpsi;
end
