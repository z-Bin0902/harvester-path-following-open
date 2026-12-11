function streams = plant_unknown_stream_generate(truthFcnPU, tEnd, scfg, seed)
%PLANT_UNKNOWN_STREAM_GENERATE PU per-channel raw-sample streams (G07, PU impl).
%
%   streams = PLANT_UNKNOWN_STREAM_GENERATE(truthFcnPU, tEnd, scfg, seed)
%
% PU-side independent implementation of the G07 sampling + error semantics
% (G05 section 6). The hardware specification (rate, sigma, quant, delay)
% comes from the shared sensor_config; the sampling, noise-stream draw,
% quantization and delay stamping are implemented here independently from
% sensor_stream_generate. Each channel draws from its own substream of a
% counter-based generator so the same seed reproduces the same realization.
%
% truthFcnPU : @(t) -> puTruth struct (plant_unknown_truth_layer output)
% tEnd       : stream duration [s], samples at t = 0 : 1/rate : tEnd
% scfg       : shared sensor_config(profile)
% seed       : scenario random seed
%
% Output streams(i): name, tSample, tAvail (= tSample + delay), values
% (dim x n, noise/quantization applied), rate, delay, ageMax.

if ~isa(truthFcnPU, 'function_handle')
    error('PFCS:PlantUnknownStream:TruthFcn', ...
        'truthFcnPU must be a function handle @(t) -> puTruth struct.');
end
if ~isstruct(scfg) || ~isscalar(scfg) || ~isfield(scfg, 'channels')
    error('PFCS:PlantUnknownStream:Config', ...
        'scfg must be a sensor_config struct with channels.');
end

nChan = numel(scfg.channels);
streams = repmat(struct('name', "", 'tSample', [], 'tAvail', [], ...
    'values', [], 'rate', 0, 'delay', 0, 'ageMax', 0), nChan, 1);

for i = 1:nChan
    ch = scfg.channels(i);
    tSample = (0:1/ch.rate:tEnd);
    n = numel(tSample);
    values = zeros(ch.dim, n);
    for k = 1:n
        values(:, k) = plant_unknown_measurement_model( ...
            truthFcnPU(tSample(k)), scfg, ch.name);
    end

    if scfg.applyNoise
        rs = RandStream('threefry', 'Seed', seed);
        rs.Substream = i;
        values = values + ch.sigma .* randn(rs, ch.dim, n);
    end
    if scfg.applyQuant
        for d = 1:ch.dim
            if ch.quant(d) > 0
                values(d, :) = ch.quant(d) * ...
                    round(values(d, :) / ch.quant(d));
            end
        end
    end

    streams(i).name = ch.name;
    streams(i).tSample = tSample;
    streams(i).tAvail = tSample + ch.delay;
    streams(i).values = values;
    streams(i).rate = ch.rate;
    streams(i).delay = ch.delay;
    streams(i).ageMax = ch.ageMax;
end
end
