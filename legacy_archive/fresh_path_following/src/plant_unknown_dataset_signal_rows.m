function rows = plant_unknown_dataset_signal_rows(values, targetTime, width)
%PLANT_UNKNOWN_DATASET_SIGNAL_ROWS Rowize one audited Dataset signal.
%
% Accepts the two logged layouts used by the Plant-Unknown VDB model:
% [N,W] and [W,1,N]. A single logged sample is treated as a declared
% constant and broadcast over TARGETTIME. Non-singleton signals must use
% exactly TARGETTIME; no interpolation or time-axis repair is performed.

if ~isnumeric(targetTime) || ~isreal(targetTime) || ...
        isempty(targetTime) || any(~isfinite(targetTime(:))) || ...
        any(diff(targetTime(:)) <= 0)
    error('PFCS:PlantUnknownDatasetRows:TargetTime', ...
        'targetTime must be a finite, real, strictly increasing vector.');
end
if ~isnumeric(width) || ~isreal(width) || ~isscalar(width) || ...
        ~isfinite(width) || width < 1 || width ~= floor(width)
    error('PFCS:PlantUnknownDatasetRows:WidthArgument', ...
        'width must be a positive integer scalar.');
end
try
    rawTime = values.Time;
    rawData = values.Data;
catch
    error('PFCS:PlantUnknownDatasetRows:Input', ...
        'values must expose numeric Time and Data properties or fields.');
end
if ~isnumeric(rawTime) || ~isreal(rawTime) || isempty(rawTime) || ...
        any(~isfinite(rawTime(:))) || ...
        ~isnumeric(rawData) || ~isreal(rawData) || ...
        any(~isfinite(rawData(:)))
    error('PFCS:PlantUnknownDatasetRows:Input', ...
        'values.Time and values.Data must be finite real numeric data.');
end

t = double(rawTime(:));
raw = double(rawData);
nt = numel(t);
if nt > 1 && any(diff(t) <= 0)
    error('PFCS:PlantUnknownDatasetRows:Time', ...
        'The logged signal time axis must be strictly increasing.');
end
if nt == 1
    rows = repmat(reshape(raw, 1, []), numel(targetTime), 1);
elseif ndims(raw) <= 2 && size(raw, 1) == nt
    rows = reshape(raw, nt, []);
elseif size(raw, ndims(raw)) == nt
    order = [ndims(raw), 1:ndims(raw) - 1];
    rows = reshape(permute(raw, order), nt, []);
else
    error('PFCS:PlantUnknownDatasetRows:Shape', ...
        'Cannot identify the Dataset time dimension.');
end
if size(rows, 2) ~= width
    error('PFCS:PlantUnknownDatasetRows:Width', ...
        'Expected output width %d, got %s.', width, mat2str(size(rows)));
end
if nt ~= 1 && ~isequal(t, double(targetTime(:)))
    error('PFCS:PlantUnknownDatasetRows:Time', ...
        'Output time bases do not match.');
end
end
