function streams = sensor_stream_generate(truthFcn, tEnd, scfg, seed)
%SENSOR_STREAM_GENERATE Timestamped per-channel sample streams (G07).
%
% truthFcn : @(t) -> truth struct (see sensor_measurement_model). Both the
%            offline audit and the future closed-loop wrapper feed the same
%            measurement model; this generator is the declared sampling +
%            error semantics (rate, gain, noise, quantization, delay).
% tEnd     : stream duration [s], samples at t = 0 : 1/rate : tEnd
% scfg     : sensor_config(profile)
% seed     : scenario random seed. Each channel draws from its own
%            substream of a counter-based generator, so the SAME seed
%            reproduces the SAME realization bit for bit (paired C0/C1
%            runs) and different channels are independent.
%
% Output streams(i): name, tSample (sensor-clock timestamp), tAvail
% (= tSample + delay, availability on the vehicle bus), values
% (dim x nSamples, noise/quantization applied), plus the declared rate,
% delay and ageMax echoed for the synchronizer.

if ~isa(truthFcn, 'function_handle')
    error('PFCS:G07SensorStream:TruthFcn', ...
        'truthFcn must be a function handle @(t) -> truth struct.');
end

nChan = numel(scfg.channels);
streams = repmat(struct('name', "", 'tSample', [], 'tAvail', [], ...
    'values', [], 'sampleId', [], 'rate', 0, 'delay', 0, ...
    'ageMax', 0), nChan, 1);

for i = 1:nChan
    ch = scfg.channels(i);
    tSample = (0:1/ch.rate:tEnd);
    n = numel(tSample);
    values = zeros(ch.dim, n);
    for k = 1:n
        values(:, k) = sensor_measurement_model(truthFcn(tSample(k)), ...
            scfg, ch.name);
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
    streams(i).sampleId = 1:n;
    streams(i).rate = ch.rate;
    streams(i).delay = ch.delay;
    streams(i).ageMax = ch.ageMax;
end
end
