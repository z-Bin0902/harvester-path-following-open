function [puTruth, truth43, puOnly, meta] = ...
        plant_unknown_causal_truth_sample(logs, tq, load, PU)
%PLANT_UNKNOWN_CAUSAL_TRUTH_SAMPLE Left-hold one VDB Truth sample.
%
% Uses only the newest logged sample with t <= tq. Derivatives are backward
% differences; no right-hand sample or interpolation is permitted. The
% first output remains compatible with plant_unknown_stream_generate.

validateInputs(logs, tq);
t = double(logs.t(:));
idx = find(t <= double(tq), 1, 'last');
if isempty(idx)
    error('PFCS:PlantUnknownCausalTruth:BeforeLog', ...
        'No VDB sample is available at or before tq.');
end
if idx == 1
    prior = 1;
    deltaDot = 0;
    dv = zeros(3, 1);
    alphaBody = zeros(3, 1);
else
    prior = idx - 1;
    dt = t(idx) - t(prior);
    deltaDot = (logs.delta_virtual(idx) - ...
        logs.delta_virtual(prior)) / dt;
    dv = (logs.vb(idx, :) - logs.vb(prior, :)).' / dt;
    alphaBody = (logs.pqr(idx, :) - logs.pqr(prior, :)).' / dt;
end
vb = logs.vb(idx, :).';
pqr = logs.pqr(idx, :).';
aBody = dv + cross(pqr, vb);

sample = struct();
sample.xe = logs.xe(idx, :).';
sample.euler = logs.euler(idx, :).';
sample.vb = vb;
sample.pqr = pqr;
sample.delta_virtual = logs.delta_virtual(idx);
sample.delta_dot = deltaDot;
sample.omega_wheels = logs.omega_wheels(idx, :).';
sample.fx_wheels = logs.fx_wheels(idx, :).';
sample.fy_wheels = logs.fy_wheels(idx, :).';
sample.fz_wheels = logs.fz_wheels(idx, :).';
sample.ax = aBody(1);
sample.ay = aBody(2);
sample.angular_acceleration_body_rad_s2 = alphaBody;
sample.valid = true;
if isfield(logs, 'state_reference_x_from_rear_m')
    sample.state_reference_x_from_rear_m = ...
        logs.state_reference_x_from_rear_m;
end
if isfield(logs, 'state_reference_height_m')
    sample.state_reference_height_m = logs.state_reference_height_m;
end
if isfield(logs, 'delta_rl')
    sample.delta_rl = logs.delta_rl(idx);
end
if isfield(logs, 'delta_rr')
    sample.delta_rr = logs.delta_rr(idx);
end
if isfield(logs, 'axl_trq_front')
    sample.axl_trq_front = logs.axl_trq_front(idx);
end
[truth43, puOnly] = plant_unknown_vdb_truth_adapter(sample, load, PU);

% Truth43 wheel order is [FL FR RL RR], unlike the VDB output order
% [FR FL RR RL]. Build the legacy PU measurement Truth from the audited
% adapter so both measurement paths use the same causal physical sample.
x14 = [truth43(1:12); truth43(31); load.cg_from_rear_m];
puTruth = plant_unknown_truth_layer(x14, PU);
puTruth.common(13:14) = truth43(29:30);
puTruth.pu_only = puOnly;

meta = struct( ...
    'query_time_s', double(tq), ...
    'selected_index', idx, ...
    'selected_time_s', t(idx), ...
    'derivative_start_index', prior, ...
    'derivative_end_index', idx, ...
    'state_input_reference_point', "BODY_CG", ...
    'truth_output_reference_point', "TOTAL_VEHICLE_CG", ...
    'future_lead_s', max(0, t(idx) - double(tq)), ...
    'used_right_sample', false, ...
    'derivative_is_backward', true);
end

function validateInputs(logs, tq)
if ~isstruct(logs) || ~isscalar(logs)
    error('PFCS:PlantUnknownCausalTruth:Logs', ...
        'logs must be a scalar structure.');
end
names = {'t', 'xe', 'euler', 'vb', 'pqr', 'delta_virtual', ...
    'omega_wheels', 'fx_wheels', 'fy_wheels', 'fz_wheels'};
for k = 1:numel(names)
    if ~isfield(logs, names{k})
        error('PFCS:PlantUnknownCausalTruth:Field', ...
            'logs.%s is required.', names{k});
    end
end
if ~isnumeric(tq) || ~isreal(tq) || ~isscalar(tq) || ~isfinite(tq)
    error('PFCS:PlantUnknownCausalTruth:Query', ...
        'tq must be a finite real scalar.');
end
t = logs.t(:);
if ~isnumeric(t) || ~isreal(t) || isempty(t) || ...
        any(~isfinite(t)) || any(diff(t) <= 0)
    error('PFCS:PlantUnknownCausalTruth:Time', ...
        'logs.t must be finite and strictly increasing.');
end
if tq < t(1) || tq > t(end)
    error('PFCS:PlantUnknownCausalTruth:QueryRange', ...
        'tq must lie inside the logged time interval.');
end
n = numel(t);
validateMatrix(logs.xe, n, 3, 'xe');
validateMatrix(logs.euler, n, 3, 'euler');
validateMatrix(logs.vb, n, 3, 'vb');
validateMatrix(logs.pqr, n, 3, 'pqr');
validateMatrix(logs.delta_virtual, n, 1, 'delta_virtual');
validateMatrix(logs.omega_wheels, n, 4, 'omega_wheels');
validateMatrix(logs.fx_wheels, n, 4, 'fx_wheels');
validateMatrix(logs.fy_wheels, n, 4, 'fy_wheels');
validateMatrix(logs.fz_wheels, n, 4, 'fz_wheels');
requiredReference = {'state_reference_point', ...
    'state_reference_x_from_rear_m', 'state_reference_height_m'};
for k = 1:numel(requiredReference)
    if ~isfield(logs, requiredReference{k})
        error('PFCS:PlantUnknownCausalTruth:Reference', ...
            'logs.%s is required for the BODY_CG reference.', ...
            requiredReference{k});
    end
end
if ~isstring(logs.state_reference_point) || ...
        ~isscalar(logs.state_reference_point) || ...
        logs.state_reference_point ~= "BODY_CG" || ...
        ~isnumeric(logs.state_reference_x_from_rear_m) || ...
        ~isscalar(logs.state_reference_x_from_rear_m) || ...
        ~isfinite(logs.state_reference_x_from_rear_m) || ...
        ~isnumeric(logs.state_reference_height_m) || ...
        ~isscalar(logs.state_reference_height_m) || ...
        ~isfinite(logs.state_reference_height_m)
    error('PFCS:PlantUnknownCausalTruth:Reference', ...
        'logs must explicitly describe a finite BODY_CG reference.');
end
optional = {'delta_rl', 'delta_rr', 'axl_trq_front'};
for k = 1:numel(optional)
    if isfield(logs, optional{k})
        validateMatrix(logs.(optional{k}), n, 1, optional{k});
    end
end
end

function validateMatrix(value, n, width, name)
if ~isnumeric(value) || ~isreal(value) || ...
        ~isequal(size(value), [n, width]) || any(~isfinite(value(:)))
    error('PFCS:PlantUnknownCausalTruth:Signal', ...
        'logs.%s must be a finite %d-by-%d real matrix.', ...
        name, n, width);
end
end
