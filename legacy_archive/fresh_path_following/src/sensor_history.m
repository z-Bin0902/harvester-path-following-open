function histWin = sensor_history(streams, tTick, tWindow, scfg)
%SENSOR_HISTORY Causal raw-sample window for the MHE (G07).
%
% Returns, per channel, every sample that is BOTH available on the vehicle
% bus by the tick (tAvail <= tTick, causality) AND sampled within the
% window (tSample >= tTick - tWindow). Timestamps ride along, so the MHE
% cost can place each residual at its true sample time (G09).
%
% Profile rule (declared in G07): only SENS-MULTIRATE entitles the MHE to
% this full-rate raw history. Under the other profiles the MHE is limited
% to the log of the 10 Hz synchronized snapshots (same physical data as
% Fixed-MPC, current value plus history); hist.multirateAllowed carries the
% flag so G09 cannot silently upgrade its information set.
%
% The window length tWindow is owned by G09; G07 fixes only the semantics.

histWin.tTick = tTick;
histWin.tWindow = tWindow;
histWin.multirateAllowed = scfg.multirate;
if ~scfg.multirate
    error('PFCS:G07SensorHistory:InformationSet', ...
        ['Raw asynchronous history is available only under ' ...
         'SENS-MULTIRATE. Other profiles must use synchronized history.']);
end

nChan = numel(streams);
histWin.channels = repmat(struct('name', "", 'tSample', [], ...
    'tAvail', [], 'sampleId', [], 'rate', 0, 'delay', 0, ...
    'values', []), nChan, 1);
for i = 1:nChan
    s = streams(i);
    keep = s.tAvail <= tTick + 1e-12 & ...
        s.tSample >= tTick - tWindow - 1e-12;
    % tAvail and the stream-index provenance ride along: a consumer must be
    % able to re-check causality and detect duplicated or reordered samples
    % itself rather than trusting that this filter was applied.
    histWin.channels(i).name = s.name;
    histWin.channels(i).tSample = s.tSample(keep);
    histWin.channels(i).tAvail = s.tAvail(keep);
    if isfield(s, 'sampleId') && numel(s.sampleId) == numel(s.tSample)
        histWin.channels(i).sampleId = s.sampleId(keep);
    else
        histWin.channels(i).sampleId = find(keep);
    end
    histWin.channels(i).rate = s.rate;
    histWin.channels(i).delay = s.delay;
    histWin.channels(i).values = s.values(:, keep);
end
end
